"""Finite cyclic programs on the in-process virtual bus; no adapters, sockets or real devices."""
import contextlib
import csv
import io
import json
from pathlib import Path
import sys
import tempfile
import unittest
from types import SimpleNamespace
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import ethercat_runtime as rt
import virtual_ethercat as ve
import zeroerr_ethercat as cli
from test_virtual_ethercat import Clock


class InlineWriter:
    def __init__(self, target, **kwargs):
        self.target = target
    def start(self):
        self.target()


def decode_output(raw):
    values, offset = {}, 0
    for index, sub, size in rt.pdo_layout(rt.RX_PDOS):
        obj = cli.dictionary().get(cli.key(index, sub), {})
        values[index] = int.from_bytes(raw[offset:offset + size], "little", signed=obj.get("datatype") in rt.SIGNED)
        offset += size
    return values


def fields(mode="csp", samples=None):
    result = dict(slave=1, mode=mode, after="disable", limit_count=10000, max_step=1000,
                  stop_window=2, stop_speed_window=1, stop_seconds=0.01, stop_timeout=0.06,
                  trajectory=dict(period_ms=2, samples=samples if samples is not None else [0, 2, 5, 2, 0]))
    if mode == "csp":
        result["position_window"] = 2
    else:
        result["max_target"] = 1000
    return result


class CyclicRuntimeTests(unittest.TestCase):
    def setUp(self):
        self.clock = Clock()
        for p in (patch.object(rt.time, "perf_counter", self.clock.perf_counter),
                  patch.object(rt.time, "sleep", self.clock.sleep),
                  patch.object(rt, "backend", lambda *a, **k: ve.backend()),
                  patch.object(rt.threading, "Thread", InlineWriter)):
            p.start()
            self.addCleanup(p.stop)

    def make(self, interface="virtual:2;pos=1:300,2:700"):
        master = ve.Master(clock=self.clock.perf_counter)
        master.open(interface)
        master.config_init()
        self.addCleanup(master.close)
        conn = SimpleNamespace(master=master, interface=interface, api=ve.backend(), simulated=True)
        runtime = rt.Runtime(conn, 2)
        sent, send = [], master.send_processdata
        def capture():
            sent.append([decode_output(d.output) for d in master.slaves])
            return send()
        master.send_processdata = capture
        return runtime, master, sent

    def until(self, runtime, predicate, seconds=15):
        deadline = self.clock.now + seconds
        while not predicate() and self.clock.now < deadline:
            runtime.cycle()
        self.assertTrue(predicate(), "virtual deadline exceeded")

    def start(self, runtime, mode="csp", samples=None, **changes):
        payload = fields(mode, samples)
        payload.update(changes)
        answer = runtime.handle(dict(action="cyclic-run", **payload))
        self.assertEqual(answer["max_duration_s"], changes.get("total_timeout", 600))
        return runtime.jobs[answer["job_id"]]

    def finish(self, runtime, job):
        self.until(runtime, lambda: job["done"])
        return runtime.handle(dict(action="job-result", job_id=job["id"]))

    def test_three_modes_actual_pdo_samples_and_recording(self):
        for mode, values, index in (("csp", [0, 2, 5, 2, 0], 0x607A),
                                    ("csv", [0, 200, -200, 0], 0x60FF),
                                    ("cst", [0, 0.6, -0.6, 0], 0x6071)):
            with self.subTest(mode=mode), tempfile.TemporaryDirectory() as tmp:
                runtime, master, sent = self.make()
                other = dict(runtime.axes[1].outputs)
                job = self.start(runtime, mode, values, record_output=str(Path(tmp) / "trace.csv"))
                result = self.finish(runtime, job)
                self.assertTrue(result["ok"], result)
                self.assertTrue(result["simulated"])
                self.assertEqual(result["samples_sent"], len(values))
                self.assertEqual(result["samples_valid"], len(values))
                self.assertEqual(result["final_mode"], rt.CYCLIC_MODES[mode][0])
                self.assertIsNone(result["halt_sent"])
                self.assertTrue(result["disable_sent"])
                self.assertTrue(result["disable_confirmed"])
                self.assertTrue(result["stopped"])
                self.assertEqual(runtime.axes[1].outputs, other)
                with (Path(tmp) / "trace.csv").open(encoding="utf-8-sig") as stream:
                    rows = list(csv.DictReader(stream))
                samples = [row for row in rows if row["cyclic_sample_index"]]
                self.assertEqual(len(samples), len(values))
                expected = [v + result["seed"]["position"] for v in values] if mode == "csp" else \
                           [round(v) for v in values] if mode == "cst" else values
                self.assertEqual([int(row["target_encoded"]) for row in samples], expected)
                self.assertEqual([float(row["target_input"]) for row in samples], values)
                wire = [frame[0] for frame in sent if frame[0][0x6060] == rt.CYCLIC_MODES[mode][0]]
                self.assertTrue(all(not value[0x6040] & 0x110 for value in wire))  # neither PP trigger nor Halt
                for value in expected:
                    self.assertTrue(any(frame[index] == value for frame in wire))

    def test_same_mode_enabled_uses_fresh_position_not_old_target(self):
        runtime, _, sent = self.make()
        runtime.enable(runtime.axes[0], 8)
        runtime.axes[0].outputs[0x607A] = 90000
        job = self.start(runtime)
        result = self.finish(runtime, job)
        self.assertTrue(result["ok"], result)
        self.assertEqual(result["seed"]["position"], 300)
        self.assertEqual(result["q0"][1], 300)
        self.assertEqual(result["first_sample_delta"], 0)
        self.assertEqual(result["seed_command"]["controlword"], 15)

    def test_validation_rejects_before_outputs_change(self):
        runtime, master, _ = self.make()
        original = dict(runtime.axes[0].outputs)
        invalid = [dict(trajectory=dict(period_ms=3, samples=[0, 1, 0])),
                   dict(trajectory=dict(period_ms=2, samples=[0, float("nan"), 0])),
                   dict(trajectory=dict(period_ms=2, samples=[0, float("inf"), 0])),
                   dict(trajectory=dict(period_ms=2, samples=[0, 2**31, 0])),
                   dict(trajectory=dict(period_ms=2, samples=[0] * 50001)),
                   dict(trajectory=dict(period_ms=2, reference="absolute", samples=[300, 301])),
                   dict(after="preserve"), dict(max_step=0), dict(max_cycle_ms=1), dict(total_timeout=601)]
        for change in invalid:
            with self.subTest(change=str(change)[:100]), self.assertRaises((ValueError, OverflowError)):
                self.start(runtime, **change)
            self.assertEqual(runtime.axes[0].outputs, original)
        master.slaves[0]._values[(0x6502, 0)] = 0x0D
        with self.assertRaises(ValueError):
            self.start(runtime)
        self.assertEqual(runtime.axes[0].outputs, original)

    def test_cst_invalid_rated_current_and_encoded_overflow(self):
        runtime, master, _ = self.make()
        master.slaves[0]._values[(0x60B2, 0)] = 1
        with self.assertRaises(ValueError):
            self.start(runtime, "cst", [0, 0.6, 0])
        master.slaves[0]._values[(0x60B2, 0)] = 0
        master.slaves[0]._values[(0x6075, 0)] = 0
        with self.assertRaises(ValueError):
            self.start(runtime, "cst", [0, 0.6, 0])
        master.slaves[0]._values[(0x6075, 0)] = 1
        with self.assertRaises((OverflowError, ValueError)):
            self.start(runtime, "cst", [0, 100, 0])
        self.assertEqual(runtime.axes[0].outputs[0x6040], 0)

    def test_csv_velocity_offset_rejected_before_outputs_change(self):
        runtime, master, sent = self.make()
        original = [dict(axis.outputs) for axis in runtime.axes]
        count = len(sent)
        master.slaves[0]._values[(0x60B1, 0)] = 1
        with self.assertRaisesRegex(ValueError, "0x60B1"):
            self.start(runtime, "csv", [0, 200, 0])
        self.assertEqual([axis.outputs for axis in runtime.axes], original)
        self.assertEqual(len(sent), count)
        self.assertEqual(runtime.jobs, {})

    def test_csp_offset_overflow_never_enables(self):
        runtime, _, sent = self.make("virtual:1;pos=1:2147483645")
        job = self.start(runtime, samples=[0, 5, 0])
        result = self.finish(runtime, job)
        self.assertFalse(result["ok"])
        self.assertEqual(result["samples_sent"], 0)
        self.assertTrue(all(frame[0][0x6040] != 15 for frame in sent))

    def test_mode_echo_mismatch_at_start_and_during_run(self):
        for when in ("start", "run"):
            with self.subTest(when=when):
                runtime, master, _ = self.make()
                device = master.slaves[0]
                if when == "start":
                    write = device._write
                    device._write = lambda i,s,v,t: None if i == 0x6060 else write(i,s,v,t)
                job = self.start(runtime, samples=[0] + [2]*30 + [0])
                if when == "run":
                    self.until(runtime, lambda: job["samples_sent"] == 2)
                    device._mode = 3
                result = self.finish(runtime, job)
                self.assertFalse(result["ok"])
                self.assertEqual(result["fail_tag"], "mode")
                self.assertLess(result["samples_sent"], 32)

    def test_one_bad_frame_freezes_samples_and_no_stale_stop_confirmation(self):
        for malformed in (False, True):
            with self.subTest(short_pdo=malformed):
                runtime, master, _ = self.make()
                job = self.start(runtime, samples=[0] + [2]*30 + [0])
                self.until(runtime, lambda: job["samples_sent"] == 2)
                receive = master.receive_processdata
                def invalid(*args):
                    value = receive(*args)
                    if malformed:
                        master.slaves[0]._input = b"\0"
                        return value
                    return 0
                master.receive_processdata = invalid
                runtime.cycle()
                sent_count = job["samples_sent"]
                result = self.finish(runtime, job)
                self.assertEqual(result["samples_sent"], sent_count)
                self.assertFalse(result["ok"])
                self.assertIsNone(result["disable_confirmed"])
                self.assertIsNone(result["stopped"])

    def test_long_cycle_aborts_before_next_sample_without_catchup(self):
        runtime, _, _ = self.make()
        job = self.start(runtime, samples=[0] + [2]*30 + [0])
        self.until(runtime, lambda: job["samples_sent"] == 2)
        before = job["samples_sent"]
        self.clock.now += 0.11
        result = self.finish(runtime, job)
        self.assertEqual(result["samples_sent"], before)
        self.assertEqual(result["fail_tag"], "cycle-timeout")
        self.assertTrue(result["disable_confirmed"])

    def test_single_invalid_frame_recovers_but_does_not_resume(self):
        runtime, master, _ = self.make()
        job = self.start(runtime, samples=[0] + [2]*30 + [0])
        self.until(runtime, lambda: job["samples_sent"] == 2)
        receive = master.receive_processdata
        with patch.object(master, "receive_processdata", side_effect=lambda *a: (receive(*a), 0)[1]):
            runtime.cycle()
        frozen = job["samples_sent"]
        result = self.finish(runtime, job)
        self.assertEqual(result["samples_sent"], frozen)
        self.assertEqual(result["fail_tag"], "feedback")
        self.assertTrue(result["disable_confirmed"])
        self.assertFalse(result["ok"])

    def test_send_failure_is_not_counted_as_sent_and_cleans_up(self):
        runtime, master, _ = self.make()
        job = self.start(runtime, samples=[0] + [2]*30 + [0])
        self.until(runtime, lambda: job["samples_sent"] == 2)
        before = job["samples_sent"]
        with patch.object(master, "send_processdata", side_effect=OSError("send failed")):
            runtime.cycle()
        self.assertFalse(runtime.axes[0].snapshot["output_sent"])
        self.assertIsNone(runtime.axes[0].snapshot["Controlword"])
        result = self.finish(runtime, job)
        self.assertEqual(result["samples_sent"], before)
        self.assertEqual(result["fail_tag"], "transport")
        self.assertTrue(result["disable_confirmed"])
        self.assertFalse(result["ok"])

    def test_receive_failure_records_frozen_sent_frame_in_all_modes(self):
        for mode, value, index, field in (("csp", 2, 0x607A, "TargetPosition"),
                                         ("csv", 200, 0x60FF, "TargetVelocity"),
                                         ("cst", 10, 0x6071, "TargetTorque")):
            with self.subTest(mode=mode), tempfile.TemporaryDirectory() as tmp:
                runtime, master, wire = self.make()
                path = Path(tmp) / "trace.csv"
                job = self.start(runtime, mode, [0, value, -value, 0], record_output=str(path))
                self.until(runtime, lambda: job["samples_sent"] == 1)
                with patch.object(master, "receive_processdata", side_effect=OSError("receive failed")):
                    runtime.cycle()
                actual = wire[-1][0]
                recorded = job["record"]["rows"][-1]
                self.assertTrue(recorded["output_sent"])
                self.assertEqual(recorded["cyclic_sample_index"], 2)
                self.assertEqual(recorded["target_encoded"], actual[index])
                self.assertEqual(recorded["s1_" + field], actual[index])
                self.assertEqual(recorded["s1_Controlword"], 15)
                self.assertEqual(actual[0x6040], 15)
                self.assertEqual(recorded["feedback_valid"], 0)
                self.assertEqual(runtime.axes[0].outputs[0x6040], 0)  # staged only for the next frame
                result = self.finish(runtime, job)
                with path.open(encoding="utf-8-sig") as stream:
                    row = next(row for row in csv.DictReader(stream) if row["cyclic_sample_index"] == "2")
                self.assertEqual(int(row["target_encoded"]), actual[index])
                self.assertEqual(int(row["s1_Controlword"]), 15)
                self.assertEqual(result["samples_sent"], 2)
                self.assertEqual(result["samples_valid"], 1)
                self.assertFalse(result["ok"])

    def test_public_cleanup_fails_when_feedback_is_lost_after_initial_disable_ack(self):
        for action in ("disable", "disable-all", "close"):
            with self.subTest(action=action):
                runtime, master, _ = self.make()
                job = self.start(runtime, samples=[0] + [2]*100 + [0])
                self.until(runtime, lambda: job["samples_sent"] == 2)
                receive = master.receive_processdata
                disabled_frames = 0
                def lose_after_three_frames(*args):
                    nonlocal disabled_frames
                    value = receive(*args)
                    if job["phase"] in ("disabling", "postcheck") or job["done"]:
                        disabled_frames += 1
                        if disabled_frames > 3:
                            return 0
                    return value
                with patch.object(master, "receive_processdata", side_effect=lose_after_three_frames):
                    reply = runtime.handle(dict(action=action, slave=1))
                self.assertFalse(reply["ok"], reply)
                self.assertFalse(reply["control_cleanup_confirmed"])
                self.assertIn("error", reply)
                row = reply if action == "disable" else reply["slaves"][0]
                self.assertTrue(row["disable_sent"])
                self.assertIsNone(row["disable_confirmed"])
                self.assertIsNot(row["stopped"], True)
                self.assertEqual(row["pdo"]["valid"], 0)
                if action == "close":
                    self.assertTrue(reply["service_close_requested"])
                    self.assertFalse(runtime.running)
                    self.assertFalse(reply["cyclic_results"][0]["ok"])
                else:
                    self.assertTrue(runtime.running)

    def test_stop_during_samples_handles_missing_or_delayed_disable_feedback(self):
        for action in ("stop", "stop-all"):
            for recover_after in (None, 75):  # 150 ms is beyond stop_axes' initial 100 ms pump.
                with self.subTest(action=action, recover_after=recover_after):
                    runtime, master, sent = self.make("virtual:1")
                    job = self.start(runtime, samples=[0] + [2]*100 + [0])
                    self.until(runtime, lambda: job["samples_sent"] == 2)
                    count, wire_start = job["samples_sent"], len(sent)
                    receive = master.receive_processdata
                    frames = 0

                    def missing_then_recover(*args):
                        nonlocal frames
                        value = receive(*args)
                        frames += 1
                        return 0 if recover_after is None or frames <= recover_after else value

                    with patch.object(master, "receive_processdata", side_effect=missing_then_recover):
                        reply = runtime.handle(dict(action=action, slave=1))
                    row = reply if action == "stop" else reply["slaves"][0]
                    self.assertEqual(job["samples_sent"], count)
                    self.assertTrue(job["done"])
                    self.assertIn(job["id"], reply["cancelled_jobs"])
                    self.assertTrue(row["disable_sent"])
                    self.assertIsNone(row["halt_sent"])
                    self.assertTrue(all(frame[0][0x6040] == 0 for frame in sent[wire_start:]))
                    if recover_after is None:
                        self.assertFalse(reply["ok"])
                        self.assertIn("error", reply)
                        self.assertNotIn("Halt sent", reply["error"])
                        self.assertIsNone(row["disable_confirmed"])
                        self.assertIsNone(row["stopped"])
                        self.assertEqual(row["pdo"]["valid"], 0)
                    else:
                        self.assertTrue(reply["ok"], reply)
                        self.assertTrue(row["disable_confirmed"])
                        self.assertTrue(row["stopped"])

    def test_public_cleanup_is_not_success_when_settle_returns_with_pending_job(self):
        for action in ("disable", "disable-all", "close"):
            with self.subTest(action=action):
                runtime, _, _ = self.make("virtual:1")
                job = self.start(runtime, samples=[0] + [2]*100 + [0], stop_seconds=1, stop_timeout=2)
                self.until(runtime, lambda: job["samples_sent"] == 2)
                settle = runtime.settle
                # Exercise settle's actual bounded return while the post-disable hold is incomplete.
                with patch.object(runtime, "settle", side_effect=lambda jobs, limit: settle(jobs, 0)):
                    reply = runtime.handle(dict(action=action, slave=1))
                self.assertFalse(job["done"])
                self.assertIsNone(job["result"])
                row = reply if action == "disable" else reply["slaves"][0]
                self.assertTrue(row["disable_confirmed"])
                self.assertIsNot(row["stopped"], True)
                self.assertFalse(reply["ok"])
                self.assertFalse(reply["control_cleanup_confirmed"])

    def test_public_cst_cleanup_off_but_moving_is_not_success(self):
        runtime, _, _ = self.make("virtual:1")
        job = self.start(runtime, "cst", [0] + [10]*100 + [0], stop_speed_window=0.1)
        self.until(runtime, lambda: job["samples_sent"] == 2)
        axis = runtime.axes[0]
        decode = axis.decode_inputs

        def off_but_moving():
            row = decode()
            if row["Statusword"] & 0x4F == 0x40:
                row["SpdActual"] = 2  # Fresh feedback can report external motion with the drive off.
            return row

        with patch.object(axis, "decode_inputs", side_effect=off_but_moving):
            reply = runtime.handle(dict(action="disable", slave=1))
        self.assertTrue(job["done"])
        self.assertTrue(axis.powered_off())
        self.assertEqual(reply["pdo"]["valid"], 1)
        self.assertTrue(reply["disable_confirmed"])
        self.assertFalse(reply["stopped"])
        self.assertFalse(reply["ok"])
        self.assertFalse(reply["control_cleanup_confirmed"])

    def test_noncyclic_cleanup_final_invalid_frame_is_not_success(self):
        for action in ("disable", "disable-all", "close"):
            with self.subTest(action=action):
                runtime, master, _ = self.make("virtual:1")
                runtime.enable(runtime.axes[0], 3)
                receive = master.receive_processdata
                frames = 0

                def acknowledge_once_then_lose(*args):
                    nonlocal frames
                    value = receive(*args)
                    frames += 1
                    return value if frames == 1 else 0

                with patch.object(master, "receive_processdata", side_effect=acknowledge_once_then_lose):
                    reply = runtime.handle(dict(action=action, slave=1))
                row = reply if action == "disable" else reply["slaves"][0]
                self.assertTrue(row["disable_sent"])
                self.assertIsNone(row["disable_confirmed"])
                self.assertEqual(row["pdo"]["valid"], 0)
                self.assertFalse(reply["ok"])
                self.assertFalse(reply["control_cleanup_confirmed"])

    def test_loss_after_disable_ack_invalidates_final_confirmation(self):
        runtime, master, _ = self.make()
        job = self.start(runtime)
        self.until(runtime, lambda: job["phase"] == "postcheck")
        receive = master.receive_processdata
        master.receive_processdata = lambda *a: (receive(*a), 0)[1]
        result = self.finish(runtime, job)
        self.assertIsNotNone(result["disable_confirmation"])
        self.assertIsNone(result["disable_confirmed"])
        self.assertFalse(result["ok"])

    def test_normal_jitter_is_recorded_without_following_error_gate(self):
        runtime, _, _ = self.make()
        job = self.start(runtime, samples=[0, 500, 0])
        self.until(runtime, lambda: job["phase"] == "samples")
        self.clock.now += 0.04
        result = self.finish(runtime, job)
        self.assertTrue(result["ok"], result)
        self.assertGreater(result["max_cycle_interval_s"], 0.03)

    def test_cst_zero_target_is_not_proof_of_standstill(self):
        runtime, _, _ = self.make()
        job = self.start(runtime, "cst", [0, 10, 10, 0], stop_speed_window=0.1)
        result = self.finish(runtime, job)
        self.assertFalse(result["ok"])
        self.assertEqual(result["fail_tag"], "stop-timeout")
        self.assertIsNone(result["pre_disable_stop"])
        self.assertTrue(result["disable_confirmed"])

    def test_csv_is_not_profile_velocity_ramp(self):
        runtime, master, _ = self.make()
        master.slaves[0]._values[(0x6083, 0)] = 1
        master.slaves[0]._values[(0x6084, 0)] = 1
        job = self.start(runtime, "csv", [0, 800, 800, 0])
        speeds = []
        while not job["done"]:
            runtime.cycle()
            speeds.append(runtime.axes[0].snapshot.get("SpdActual"))
        self.assertIn(800, speeds)
        self.assertTrue(job["result"]["ok"], job["result"])

    def test_all_public_cleanup_paths_stop_advancing(self):
        for action in ("job-cancel", "stop", "stop-all", "disable", "disable-all", "close", "abandoned", "shutdown"):
            with self.subTest(action=action):
                runtime, _, sent = self.make()
                job = self.start(runtime, samples=[0] + [2]*60 + [0])
                self.until(runtime, lambda: job["samples_sent"] == 2)
                before, wire_start = job["samples_sent"], len(sent)
                if action == "abandoned":
                    rt.withdraw_abandoned(runtime, dict(action="cyclic-run"), dict(job_id=job["id"]))
                elif action == "shutdown":
                    runtime.shutdown()
                else:
                    runtime.handle(dict(action=action, slave=1, job_id=job["id"]))
                if not job["done"]:
                    self.finish(runtime, job)
                self.assertEqual(job["samples_sent"], before)
                self.assertTrue(job["result"]["disable_confirmed"], job["result"])
                self.assertTrue(all(not f[0][0x6040] & 0x100 for f in sent[wire_start:]))
                self.assertFalse(job["result"]["ok"])

    def test_blocking_requests_refused_while_cyclic_runs(self):
        runtime, _, _ = self.make()
        job = self.start(runtime)
        for action in ("state", "save", "motion", "param-roundtrip", "cyclic-run"):
            with self.subTest(action=action), self.assertRaises(ValueError):
                runtime.handle(dict(action=action, slave=1))
        self.assertTrue(runtime.handle(dict(action="status"))["ok"])
        runtime.handle(dict(action="job-cancel", job_id=job["id"]))

    def test_total_timeout_and_record_save_failure_are_failures(self):
        runtime, _, _ = self.make()
        job = self.start(runtime, total_timeout=0.5)
        result = self.finish(runtime, job)
        self.assertFalse(result["ok"])
        self.assertEqual(result["fail_tag"], "timeout")
        with tempfile.TemporaryDirectory() as tmp, patch.object(rt, "write_csv", side_effect=OSError("disk full")):
            job = self.start(runtime, record_output=str(Path(tmp) / "data.csv"))
            result = self.finish(runtime, job)
            self.assertFalse(result["ok"])
            self.assertFalse(result["recording"]["ok"])
            self.assertIn("disk full", result["error"])


class CyclicClientTests(unittest.TestCase):
    def test_cli_public_cleanup_failure_has_nonzero_exit_status(self):
        for action in ("disable", "disable-all", "close"):
            with self.subTest(action=action), patch.object(rt, "request", return_value={
                    "ok": False, "control_cleanup_confirmed": False, "disable_confirmed": None,
                    "error": "final feedback missing"}), contextlib.redirect_stdout(io.StringIO()):
                self.assertNotEqual(cli.main(["--interface", "virtual:1", "--slave", "1", action]), 0)

    def test_python_lost_start_reply_disables_without_job_id(self):
        calls = []
        def request(port, payload):
            calls.append(payload)
            if payload["action"] == "cyclic-run":
                raise RuntimeError("start reply lost")
            return dict(ok=True, disable_sent=True, disable_confirmed=True, stopped=None)
        with patch.object(rt, "request", side_effect=request):
            result = rt.Client(1, "virtual:1").run_job("cyclic-run", **fields())
        self.assertEqual([p["action"] for p in calls], ["cyclic-run", "disable"])
        self.assertTrue(result["disable_confirmed"])
        self.assertFalse(result["ok"])

    def test_ctrl_c_cancels_and_preserves_disable_evidence(self):
        calls = []
        def request(port, payload):
            calls.append(payload["action"])
            if payload["action"] == "cyclic-run":
                return dict(ok=True, job_id="test", max_duration_s=600)
            if payload["action"] == "job-result":
                raise KeyboardInterrupt()
            return dict(ok=False, halt_sent=None, disable_sent=True, disable_confirmed=True,
                        stopped=True, cancelled=True)
        with patch.object(rt, "request", side_effect=request), self.assertRaises(rt.Interrupted) as caught:
            rt.Client(1).run_job("cyclic-run", **fields())
        self.assertEqual(calls, ["cyclic-run", "job-result", "job-cancel"])
        self.assertTrue(caught.exception.result["disable_confirmed"])
        self.assertNotIn("Halt transmission was not confirmed", caught.exception.result["error"])

    def test_cli_parses_trajectory_and_start_loss_disables(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "trajectory.json"
            path.write_text(json.dumps(fields()["trajectory"]), encoding="utf-8")
            args = ["--interface", "virtual:1", "--slave", "1", "cyclic-run", "--mode", "csp",
                    "--trajectory", str(path), "--after", "disable", "--limit-count", "100",
                    "--max-step", "20", "--position-window", "2", "--stop-window", "2",
                    "--stop-speed-window", "1"]
            calls = []
            def request(port, payload):
                calls.append(payload)
                if payload["action"] == "cyclic-run":
                    raise RuntimeError("lost reply")
                return dict(ok=True, disable_sent=True, disable_confirmed=True, stopped=None)
            with patch.object(rt, "request", side_effect=request), contextlib.redirect_stdout(io.StringIO()):
                self.assertNotEqual(cli.main(args), 0)
            self.assertEqual([p["action"] for p in calls], ["cyclic-run", "disable"])
            self.assertIsInstance(calls[0]["trajectory"], dict)


if __name__ == "__main__":
    unittest.main()
