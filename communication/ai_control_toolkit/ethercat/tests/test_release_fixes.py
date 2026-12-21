"""Offline regression tests for V2.0 release-closing fixes (EtherCAT): each case targets a review finding.
All tests run on a virtual clock + FakeDrive or mocks without touching a NIC or starting a real service;
FakeDrive numbers are simulated values."""
import contextlib
import io
import json
import os
import sys
import unittest
import urllib.error
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
sys.path.insert(0, str(Path(__file__).resolve().parent))
import zeroerr_ethercat as cli
import ethercat_runtime as runtime
from test_multislave import FakeDrive, MultiSlaveCase, TX, WAIT, pack

DOCS = Path(__file__).resolve().parents[1] / "references/communication.md"


class AtTargetButFast(FakeDrive):
    """Simulation: position stays constant at target, while SpdActual alternates +/-5000 count/s (zero spread, high speed)."""

    def step(self, now):
        super().step(now)
        if self.latched is not None and round(self.position) == self.latched:
            self.sign = -getattr(self, "sign", 1)
            self.input = pack(TX, {"Statusword": self.statusword(), "Pos": round(self.position),
                                   "SpdActual": 5000 * self.sign, "ModeDisplay": self.mode,
                                   "ErrorCode": self.error_code, "CurrentActual": 100})


class PreserveStoppedNeedsSpeedTests(MultiSlaveCase):
    """stop-speed review (major): top-level stopped:true on --after preserve success cannot rely on position spread alone."""

    REPRO = {"speed": 3000, "accel": 400000, "decel": 400000, "position_window": 30000, "stable_seconds": 0.1,
             "stable_window": 400, "timeout": 10, "after": "preserve", "stop_speed_window": 291}

    def test_preserve_success_is_not_stopped_while_the_axis_still_moves(self):
        rt, _, _ = self.make(0)
        started = rt.handle({"action": "move-wait", "slave": 1, "target": 20000, "relative": True, **self.REPRO})
        result = self.run_job(rt, started["job_id"], 30)
        speed = rt.axes[0].snapshot["SpdActual"]
        if result["stopped"] is True:  # a stopped claim must hold for the speed too
            self.assertLessEqual(abs(speed), 291, result)
        self.assertTrue(result["ok"], result.get("error"))
        self.assertIs(result["stopped"], True)
        self.assertEqual(result["position"], 20000)  # arrival = settled at the target, not passing through
        segment = result["segments"][0]
        self.assertLessEqual(segment["max_abs_speed_in_hold"], 291)

    def test_arrival_hold_needs_every_frame_within_the_speed_threshold(self):
        rt, _, _ = self.make(0, drive=AtTargetButFast)
        started = rt.handle({"action": "move-wait", "slave": 1, "target": 1000, **{**WAIT, "stop_speed_window": 291}})
        result = self.run_job(rt, started["job_id"], 30)
        self.assertFalse(result["ok"])  # position spread 0, SpdActual ±5000: never stable, the segment times out
        self.assertNotEqual(result["stopped"], True)
        self.assertIn("did not arrive", result["error"])

    def test_stable_seconds_zero_still_claims_nothing(self):
        rt, _, _ = self.make(0)
        started = rt.handle({"action": "move-wait", "slave": 1, "target": 1000, **{**WAIT, "stable_seconds": 0}})
        result = self.run_job(rt, started["job_id"], 30)
        self.assertTrue(result["ok"])
        self.assertIsNone(result["stopped"])

    def test_criteria_rule_names_the_speed_condition(self):
        rt, _, _ = self.make(0)
        started = rt.handle({"action": "move-wait", "slave": 1, "target": 1000, **WAIT})
        result = self.run_job(rt, started["job_id"], 30)
        self.assertIn("SpdActual", result["criteria"]["arrival_rule"])
        self.assertIn("stop_speed_window", result["criteria"]["arrival_rule"])


class StopRefusalSaysNoHaltTests(MultiSlaveCase):
    """stop-speed review (minor): refusing stop/stop-all with only --stop-window must explicitly state 'Halt not sent'."""

    def test_runtime_refusal_says_no_halt_and_sends_none(self):
        rt, drives, _ = self.make(0, 0)
        self.velocity(rt, 1, 1000)
        for payload in ({"action": "stop", "slave": 1, "stop_window": 291},
                        {"action": "stop-all", "stop_window": 291},
                        {"action": "stop", "slave": 1, "stop_speed_window": 291}):
            with self.subTest(payload=payload), self.assertRaisesRegex(ValueError, "Halt not sent"):
                rt.handle(payload)
        self.assertFalse(rt.axes[0].outputs[0x6040] & 0x100)
        self.assertFalse(drives[0].controlword & 0x100)

    def test_cli_refusal_says_no_halt(self):
        base = ["--interface", "en5", "--slave", "1"]
        for argv in (["stop", "--stop-window", "291"], ["stop-all", "--stop-window", "291"]):
            with self.subTest(argv=argv), patch.object(runtime, "request") as request, \
                    contextlib.redirect_stdout(io.StringIO()) as out:
                self.assertEqual(cli.main(base + argv), 1)
            request.assert_not_called()
            self.assertIn("Halt not sent", json.loads(out.getvalue())["error"])

    def test_client_refusal_says_no_halt(self):
        client = runtime.Client(port=1)
        with patch.object(runtime, "request") as request, self.assertRaisesRegex(ValueError, "Halt not sent"):
            client.stop(1, stop_window=291)
        request.assert_not_called()


class StopAllTopLevelStoppedTests(MultiSlaveCase):
    """docs-sweep (suggestion): stop-all without either window must also report top-level stopped:null (matching stop)."""

    def test_halt_only_stop_all_reports_stopped_null(self):
        rt, _, _ = self.make(0, 0)
        result = rt.handle({"action": "stop-all"})
        self.assertIn("stopped", result)
        self.assertIsNone(result["stopped"])
        self.assertFalse(result["ok"])

    def test_confirmed_stop_all_reports_stopped_true(self):
        rt, _, _ = self.make(0, 0)
        result = rt.handle({"action": "stop-all", "stop_window": 5, "stop_speed_window": 100})
        self.assertIs(result["stopped"], True)


class InterruptedStartIsMarkedSimulatedTests(unittest.TestCase):
    """stop-speed review (minor): Ctrl+C during an in-flight start request (before job_id) must still mark virtual results as simulated."""

    @staticmethod
    def request(port, payload):
        if payload["action"] == "move-wait":
            raise KeyboardInterrupt
        return {"ok": True, "slave": 1, "halt_sent": True, "stopped": True}

    # speed 1/10 -> 1000 (release_wf_last-1): threshold 10 must be below motion speed, otherwise rejected locally before Ctrl+C path.
    def test_client_result(self):
        client = runtime.Client(port=1, interface="virtual:1")
        with patch.object(runtime, "request", side_effect=self.request), \
                self.assertRaises(KeyboardInterrupt) as caught:
            client.move_wait(1, 5, speed=1000, position_window=20, stable_seconds=0, timeout=1, after="stop",
                             stop_speed_window=10)
        self.assertIs(caught.exception.result["simulated"], True)
        self.assertIn("simulation_note", caught.exception.result)

    def test_cli_result(self):
        argv = ["--interface", "virtual:1", "--port", "1", "--slave", "1", "move-wait", "--target", "5",
                "--speed", "1000", "--position-window", "20", "--stable-seconds", "0", "--timeout", "1",
                "--after", "stop", "--stop-speed-window", "10"]
        with patch.object(runtime, "request", side_effect=self.request) as request, \
                contextlib.redirect_stdout(io.StringIO()) as out:
            self.assertEqual(cli.main(argv), 1)
        self.assertIs(json.loads(out.getvalue())["simulated"], True)
        self.assertEqual(request.call_args_list[0].args[1]["action"], "move-wait")  # the Ctrl+C path really ran

    def test_real_interface_result_is_not_marked(self):
        client = runtime.Client(port=1, interface="en5")
        with patch.object(runtime, "request", side_effect=self.request), \
                self.assertRaises(KeyboardInterrupt) as caught:
            client.move_wait(1, 5, speed=1000, position_window=20, stable_seconds=0, timeout=1, after="stop",
                             stop_speed_window=10)
        self.assertNotIn("simulated", caught.exception.result)


class ConnectAndServiceHintTests(unittest.TestCase):
    """cleanroom-3.11/3.14 (minor): connect failure exit code and unavailable-service hint."""

    def test_connect_failure_exits_one(self):
        reply = {"ok": False, "error": "ValueError: Requested interface differs from the service interface"}
        with patch.object(runtime, "connect_service", return_value=reply), \
                contextlib.redirect_stdout(io.StringIO()) as out:
            code = cli.main(["--interface", "virtual:3", "--port", "1", "connect"])
        self.assertEqual(code, 1)
        self.assertFalse(json.loads(out.getvalue())["ok"])
        with patch.object(runtime, "connect_service", return_value={"ok": True}), \
                contextlib.redirect_stdout(io.StringIO()):
            self.assertEqual(cli.main(["--interface", "virtual:3", "--port", "1", "connect"]), 0)

    def test_unavailable_service_points_to_connect_not_serve(self):
        with patch.object(runtime.urllib.request, "urlopen", side_effect=urllib.error.URLError("refused")), \
                self.assertRaises(RuntimeError) as caught:
            runtime.request(18999, {"action": "status"})
        text = str(caught.exception)
        self.assertIn("connect", text)
        self.assertNotIn("run serve first", text)
        self.assertIn("--port", text)


class ServeShutdownTests(unittest.TestCase):
    """cleanroom-3.14 (suggestion): foreground serve calls shutdown before server_close on close to avoid half thread tracebacks."""

    def serve(self, connection):
        server = Mock()
        args = SimpleNamespace(port=1, interface="virtual:1", period_ms=2.0, sync="free", slave=None)
        rt = Mock(simulated=True)
        rt.handle.return_value = {"ok": True}
        with patch.object(runtime, "make_server", return_value=server), \
                patch.object(runtime, "Connection", return_value=connection), \
                patch.object(runtime, "Runtime", return_value=rt), \
                patch.object(runtime, "run_loop"), \
                patch.object(runtime, "ctypes", SimpleNamespace()), \
                patch.object(runtime.threading, "Thread", Mock()), \
                contextlib.redirect_stdout(io.StringIO()):
            try:
                runtime.serve(args)
            except RuntimeError:
                pass
        return [name for name, *_ in server.method_calls]

    def test_shutdown_before_close(self):
        connection = Mock()
        connection.__enter__ = Mock(return_value=connection)
        connection.__exit__ = Mock(return_value=False)
        calls = self.serve(connection)
        self.assertIn("shutdown", calls)
        self.assertLess(calls.index("shutdown"), calls.index("server_close"))

    def test_no_shutdown_when_the_loop_never_started(self):
        connection = Mock()
        connection.__enter__ = Mock(side_effect=RuntimeError("Adapter open failed (simulated)"))
        connection.__exit__ = Mock(return_value=False)
        calls = self.serve(connection)
        self.assertNotIn("shutdown", calls)  # shutdown() would wait forever for a loop that never ran
        self.assertIn("server_close", calls)


class ResultFieldTests(MultiSlaveCase):
    """cleanroom (suggestion): move-wait final_error_count field name and discover state_name."""

    def test_move_wait_reports_final_error_count(self):
        rt, _, _ = self.make(0)
        started = rt.handle({"action": "move-wait", "slave": 1, "target": 10000, **WAIT})
        result = self.run_job(rt, started["job_id"])
        self.assertEqual(result["final_error_count"], result["position"] - result["target"])
        self.assertEqual(result["distance"], result["final_error_count"])  # legacy name kept, same value
        text = DOCS.read_text(encoding="utf-8")
        self.assertIn("final_error_count", text)
        self.assertIn("distance", text)

    def test_discover_names_the_state(self):
        slaves = [SimpleNamespace(name="eRob", man=0x5A65726F, id=0x1, rev=0x2, state=state, al_status=0)
                  for state in (2, 8, 0x14)]
        master = SimpleNamespace(slaves=slaves, read_state=lambda: None)
        connection = SimpleNamespace(master=master, interface="virtual:3", simulated=True,
                                     read=lambda number, refs: [{"value": None}])
        result = cli.discover_direct(connection, None)
        self.assertEqual([s["state_name"] for s in result["slaves"]], ["PRE-OP", "OP", "SAFE-OP+ERROR"])
        self.assertEqual([s["state"] for s in result["slaves"]], [2, 8, 0x14])


INVALID_THRESHOLD = cli.SPEED_THRESHOLD_INVALID


class SpeedThresholdBelowMotionSpeedTests(MultiSlaveCase):
    """release_wf_last-1 (major): standstill speed threshold >= motion speed makes the criterion invalid; refuse before any command.
    Repro: on virtual:1, move-wait --target 20000 --relative --speed 3000 ... --after preserve --stop-speed-window 5000
    reported stopped:true while moving at 3000 count/s."""

    WAIT_ARGS = ["--position-window", "30000", "--stable-window", "400", "--stable-seconds", "0.1",
                 "--timeout", "10"]
    BASE = ["--interface", "virtual:1", "--port", "18990", "--slave", "1"]

    def cli_refused(self, argv):
        with patch.object(runtime, "request") as request, contextlib.redirect_stdout(io.StringIO()) as out:
            code = cli.main(self.BASE + argv)
        request.assert_not_called()  # nothing reaches the service, so no command reaches a drive
        self.assertEqual(code, 1)
        result = json.loads(out.getvalue())
        self.assertIn(INVALID_THRESHOLD, result["error"])
        return result

    def test_cli_reproduction_is_refused_before_any_request(self):
        result = self.cli_refused(["move-wait", "--target", "20000", "--relative", "--speed", "3000",
                                   *self.WAIT_ARGS, "--after", "preserve", "--stop-speed-window", "5000"])
        self.assertIn("5000", result["error"])
        self.assertIn("3000", result["error"])

    def test_cli_refuses_every_command_with_a_standstill_check(self):
        lane = ["--slaves", "1", "--point", "q0+3000"]
        cases = {
            "equal": ["move-wait", "--target", "1000", "--speed", "3000", *self.WAIT_ARGS, "--after", "stop",
                      "--stop-speed-window", "3000"],
            "sequence": ["sequence", "--point", "q0+3000", "--point", "q0", "--speed", "3000", *self.WAIT_ARGS,
                         "--after", "stop", "--stop-speed-window", "5000"],
            "queue": ["queue", *lane, "--speed", "3000", *self.WAIT_ARGS, "--after", "stop",
                      "--stop-speed-window", "5000"],
            "multi-move": ["multi-move", *lane, "--speed", "3000", *self.WAIT_ARGS, "--total-timeout", "20",
                           "--after", "stop", "--stop-speed-window", "5000"],
            "velocity-run": ["velocity-run", "--speed", "3000", "--duration", "1", "--limit", "100000",
                             "--after", "stop", "--stop-window", "291", "--stop-speed-window", "3000"],
            "velocity-run negative": ["velocity-run", "--speed=-3000", "--duration", "1", "--limit", "100000",
                                      "--after", "stop", "--stop-window", "291", "--stop-speed-window", "5000"],
            "motion velocity stop": ["motion", "velocity", "--speed=-3000", "--seconds", "1", "--after", "stop",
                                     "--stop-window", "291", "--stop-speed-window", "3000"],
            "motion position stop": ["motion", "position", "--target", "20000", "--relative", "--speed", "3000",
                                     "--seconds", "1", "--after", "stop", "--stop-window", "291",
                                     "--stop-speed-window", "5000"],
        }
        for name, argv in cases.items():
            with self.subTest(case=name):
                self.cli_refused(argv)

    def test_cli_accepts_a_threshold_below_the_motion_speed(self):
        argv = self.BASE + ["move-wait", "--target", "20000", "--relative", "--speed", "3000", *self.WAIT_ARGS,
                            "--after", "preserve", "--stop-speed-window", "291"]
        with patch.object(runtime, "request", return_value={"ok": False, "error": "Simulated: service refused"}) as request, \
                contextlib.redirect_stdout(io.StringIO()):
            cli.main(argv)
        request.assert_called_once()
        argv = self.BASE + ["motion", "velocity", "--speed", "3000", "--after", "preserve"]
        with patch.object(runtime, "request", return_value={"ok": False, "error": "Simulated: service refused"}) as request, \
                contextlib.redirect_stdout(io.StringIO()):
            cli.main(argv)  # no standstill check at all: nothing to compare
        request.assert_called_once()

    def assert_service_refuses(self, payload, *positions):
        rt, drives, _ = self.make(*(positions or (0,)))
        before = [(len(d.writes), len(d.history)) for d in drives]
        with self.assertRaisesRegex(ValueError, INVALID_THRESHOLD):
            rt.handle(payload)
        rt.cycle()
        self.assertEqual([(len(d.writes), len(d.history)) for d in drives], before)  # no SDO, no controlword
        self.assertFalse(any(axis.enabled for axis in rt.axes))
        self.assertEqual(rt.jobs, {})

    def test_service_refuses_the_reproduction_before_touching_the_drive(self):
        self.assert_service_refuses({"action": "move-wait", "slave": 1, "target": 20000, "relative": True,
                                     **{**PreserveStoppedNeedsSpeedTests.REPRO, "stop_speed_window": 5000}})

    def test_service_refuses_other_commands(self):
        lanes = [{"slave": 1, "points": Q0}, {"slave": 2, "points": Q0}]
        stop = {"stop_window": 291, "stop_speed_window": 3000}
        for payload in (
                {"action": "sequence", "slave": 1, "points": Q0, **{**WAIT, "speed": 100}},
                {"action": "queue", "lanes": lanes, **{**WAIT, "speed": 100}},
                {"action": "multi-move", "lanes": lanes, "total_timeout": 10, **{**WAIT, "speed": 100}},
                {"action": "velocity-run", "slave": 1, "speed": -3000, "duration": 1, "limit": 100000,
                 "after": "stop", **stop},
                {"action": "motion", "slave": 1, "mode": "velocity", "speed": 3000, "seconds": 1, "after": "stop",
                 **stop},
                {"action": "motion", "slave": 1, "mode": "position", "target": 1000, "relative": True,
                 "speed": 2000, "seconds": 1, "after": "stop", **stop}):
            with self.subTest(action=payload["action"], mode=payload.get("mode")):
                self.assert_service_refuses(payload, 0, 0)

    def test_service_still_runs_with_a_threshold_below_the_motion_speed(self):
        rt, _, _ = self.make(0)
        started = rt.handle({"action": "move-wait", "slave": 1, "target": 1000, **WAIT})
        self.assertTrue(self.run_job(rt, started["job_id"])["ok"])

    def test_client_refuses_locally(self):
        client = runtime.Client(port=18990, interface="virtual:1")
        wait = dict(position_window=30000, stable_seconds=0.1, timeout=10)
        calls = (
            lambda: client.move_wait(1, 20000, relative=True, speed=3000, after="preserve", stop_speed_window=5000,
                                     stable_window=400, **wait),
            lambda: client.move_wait(1, 20000, speed=3000, after="stop", stop_speed_window=3000, **wait),
            lambda: client.run_job("queue", after="stop", lanes=[{"slave": 1, "points": Q0}], speed=3000,
                                   stop_speed_window=5000, **wait),
            lambda: client.run_job("velocity-run", after="stop", slave=1, speed=-3000, duration=1, limit=100000,
                                   stop_window=291, stop_speed_window=3000),
            lambda: client.motion(1, "velocity", after="stop", seconds=1, speed=3000, stop_window=291,
                                  stop_speed_window=5000),
            lambda: client.motion(1, "position", after="stop", seconds=1, speed=3000, target=1000, relative=True,
                                  stop_window=291, stop_speed_window=3000),
        )
        for index, call in enumerate(calls):
            with self.subTest(call=index), patch.object(runtime, "request") as request, \
                    self.assertRaisesRegex(ValueError, INVALID_THRESHOLD):
                call()
            request.assert_not_called()

    def test_docs_state_the_rule(self):
        root = Path(__file__).resolve().parents[2]
        self.assertIn("--stop-speed-window", (root / "README.md").read_text(encoding="utf-8"))
        skill = (root / "SKILL.md").read_text(encoding="utf-8")
        self.assertIn("--stop-speed-window", skill)
        self.assertIn("strictly smaller than motion speed", skill)
        self.assertIn("--stop-speed-window", DOCS.read_text(encoding="utf-8"))


Q0 = [{"target": 3000, "relative": False, "reference": "q0", "dwell_s": 0}]


class AsciiOutputTests(unittest.TestCase):
    """cleanroom-3.11/3.14 (major): terminal JSON is pure ASCII so any console code page can parse it."""

    def test_emit_is_ascii_and_round_trips(self):
        with contextlib.redirect_stdout(io.StringIO()) as out:
            cli.emit({"error": cli.STOP_SPEED_REQUIRED, "unit": "\u2264 0.2\u00b0/s"})
        text = out.getvalue()
        text.encode("ascii")  # raises if any non-ASCII character is printed
        parsed = json.loads(text)
        self.assertEqual(parsed["error"], cli.STOP_SPEED_REQUIRED)
        self.assertEqual(parsed["unit"], "\u2264 0.2\u00b0/s")

    def test_help_prog_follows_the_entry(self):
        with patch.dict(os.environ, {"ZEROERR_PROG": "zeroerr.py ethercat"}):
            self.assertEqual(cli.parser().prog, "zeroerr.py ethercat")
        with patch.dict(os.environ, {}, clear=False):
            os.environ.pop("ZEROERR_PROG", None)
            self.assertNotEqual(cli.parser().prog, "zeroerr.py ethercat")


class ZeroSpeedIsNotComparedTests(unittest.TestCase):
    """Final review (suggestion): speed 0 means no motion, so threshold comparison does not apply."""

    def test_zero_speed_is_not_compared(self):
        cli.check_speed_threshold(291, 0)
        cli.check_speed_threshold(291, 0.0)
        cli.check_motion_speed_threshold("motion", {"mode": "velocity", "speed": 0, "stop_speed_window": 291})

    def test_nonzero_speed_is_still_compared(self):
        with self.assertRaisesRegex(ValueError, INVALID_THRESHOLD):
            cli.check_speed_threshold(291, 100)
        with self.assertRaisesRegex(ValueError, INVALID_THRESHOLD):
            cli.check_motion_speed_threshold("motion", {"mode": "velocity", "speed": -291,
                                                        "stop_speed_window": 291})

    def test_position_jobs_need_a_positive_profile_speed(self):
        # Consistent with CANopen: reject zero or negative speed on position jobs before sending any command.
        for action in ("move-wait", "sequence", "queue", "multi-move"):
            for speed in (0, -3000):
                with self.subTest(action=action, speed=speed), \
                        self.assertRaisesRegex(ValueError, r"0x6081 ProfileVelocity, count/s\) must be positive"):
                    cli.check_motion_speed_threshold(action, {"speed": speed, "stop_speed_window": 291})
        cli.check_motion_speed_threshold("velocity-run", {"speed": 0, "stop_speed_window": 291})

    def test_cli_refuses_zero_speed_position_job_before_any_request(self):
        with patch.object(runtime, "request") as request, contextlib.redirect_stdout(io.StringIO()) as out:
            code = cli.main(["--interface", "virtual:1", "--port", "18990", "--slave", "1", "move-wait",
                             "--target", "1000", "--relative", "--speed", "0", "--position-window", "100",
                             "--stable-window", "50", "--stable-seconds", "0.5", "--timeout", "3",
                             "--after", "stop", "--stop-speed-window", "291"])
        request.assert_not_called()
        self.assertEqual(code, 1)
        self.assertIn("must be positive", json.loads(out.getvalue())["error"])


if __name__ == "__main__":
    unittest.main()
