"""motion_jobs offline tests: in-memory virtual CAN bus plus the simulated drive defined in this
file. Every drive number here is a simulation value, not a property of any real joint.
Never opens hardware, a network adapter or virtual_drive.py."""
import contextlib
import csv
import io
import json
import logging
import math
from pathlib import Path
import sys
import tempfile
import threading
import time
import unittest
from types import SimpleNamespace
from unittest.mock import patch
import uuid

import can
import canopen
from canopen.sdo.exceptions import SdoAbortedError

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import zeroerr_canopen as co
import motion_jobs as jobs

logging.getLogger("canopen").setLevel(logging.CRITICAL)

# Fast arrival rule for the simulation (count, s); not a recommendation for real joints.
WAIT = ["--speed", "200000", "--position-window", "5", "--stable-seconds", "0.03",
        "--wait-timeout", "2", "--poll-ms", "2"]
STOP = ["--stop-timeout", "1", "--stop-stable-seconds", "0.05"]


def parse(*argv):
    return co.parser().parse_args([str(v) for v in argv])


class SimDrive:
    """Simulated CiA402 drive on a canopen LocalNode: state machine, PP set-point handshake
    (bit4/bit12/bit10), PV constant speed, Halt, fault and fault reset. Simulation values only."""

    def __init__(self, network, node_id, position=0, mode=None):
        self.id, self.network = node_id, network
        self.node = canopen.LocalNode(node_id, str(co.EDS))
        network.add_node(self.node)
        network.unsubscribe(self.node.sdo.rx_cobid, self.node.sdo.on_request)
        network.subscribe(self.node.sdo.rx_cobid, self.on_sdo_request)
        for obj in co.variables(self.node.object_dictionary):
            if obj.default is None:
                self.store_obj(obj, 0)
        self.lock = threading.RLock()
        self.silent = False
        self.state, self.mode, self.control = 0x40, 0, 0
        self.position, self.velocity = float(position), 0.0
        self.pp_target, self.ack, self.fault_code = None, False, 0
        self.stuck = self.ignore_halt = self.persist_fault = False
        self.limit, self.drift, self.trip = None, 0.0, None
        self.on_setpoint, self.setpoints = None, 0
        self.reject_once, self.writes = {}, []
        self.last = time.monotonic()
        self.store("VendorId", 0x5A65726F)  # public EDS vendor ID
        self.store("ProductCode", 0x5000 + node_id)  # simulation value
        self.store("RevisionNumber", 0x00010002)  # simulation value
        self.store("RatedCurrent", 1000)  # simulation value
        self.store("ProfileVelocity", 10000)  # simulation value
        self.store("TargetPosition", int(position))
        self.node.add_read_callback(self.on_read)
        self.node.add_write_callback(self.on_write)
        if mode is not None:
            self.preset(0x27, mode, 0x0F)

    def resolve(self, ref):
        return co.resolve(self.node.object_dictionary, ref)

    def store_obj(self, obj, value):
        self.node.data_store.setdefault(obj.index, {})[obj.subindex] = obj.encode_raw(value)

    def store(self, ref, value):
        self.store_obj(self.resolve(ref), value)

    def get(self, ref):
        obj = self.resolve(ref)
        raw = self.node.data_store.get(obj.index, {}).get(obj.subindex)
        return obj.decode_raw(raw) if raw is not None else (obj.default or 0)

    def preset(self, state, mode, control):
        with self.lock:
            self.state, self.mode, self.control = state, mode, control
            self.store("OperationMode", mode)
            self.store("Controlword", control)

    def enter_fault(self, code):
        with self.lock:
            self.fault_code, self.velocity, self.pp_target, self.ack = code, 0.0, None, False

    def schedule_fault(self, code, delay):
        self.trip = (code, time.monotonic() + delay)

    def on_sdo_request(self, can_id, data, timestamp):
        if not self.silent:  # silent = node lost: no SDO answer at all
            self.node.sdo.on_request(can_id, data, timestamp)

    def advance(self):
        now = time.monotonic()
        dt, self.last = now - self.last, now
        self.position += self.drift * dt
        if self.trip and now >= self.trip[1]:
            self.enter_fault(self.trip[0])
            self.trip = None
        halted = self.control & 0x100 and not self.ignore_halt
        if self.state != 0x27 or self.fault_code or self.stuck or halted:
            self.velocity = 0.0
            return
        if self.mode == 1 and self.pp_target is not None:
            speed = max(abs(self.get("ProfileVelocity")), 1)
            delta = self.pp_target - self.position
            if abs(delta) <= speed * dt:
                self.position, self.velocity = float(self.pp_target), 0.0
            else:
                self.velocity = math.copysign(speed, delta)
                self.position += self.velocity * dt
        elif self.mode == 3:
            self.velocity = float(self.get("Speed"))
            self.position += self.velocity * dt
        else:
            self.velocity = 0.0
        if self.limit is not None:
            clamped = min(max(self.position, self.limit[0]), self.limit[1])
            if clamped != self.position:
                self.position, self.velocity = clamped, 0.0

    def statusword(self):
        if self.fault_code:
            return 0x08
        status = self.state
        if self.state == 0x27 and self.mode == 1:
            if self.ack:
                status |= 0x1000
            if self.pp_target is None or abs(self.pp_target - self.position) < .5:
                status |= 0x400
        return status

    def on_read(self, index, subindex, od):
        with self.lock:
            self.advance()
            # Ideal follower: the simulated trajectory demand equals its position.
            return {0x6041: self.statusword(), 0x6064: int(round(self.position)),
                    0x6062: int(round(self.position)),
                    0x606C: int(round(self.velocity)), 0x6061: self.mode, 0x603F: self.fault_code}.get(index)

    def on_write(self, index, subindex, od, data):
        with self.lock:
            if index in self.reject_once:
                raise SdoAbortedError(self.reject_once.pop(index))
            self.advance()
            value = od.decode_raw(data)
            self.writes.append((index, subindex, value))
            if index == 0x6060:
                self.mode = value
            elif index == 0x6040:
                self.controlword(value)

    def controlword(self, value):
        previous, self.control = self.control, value
        if self.fault_code:
            if value & 0x80 and not previous & 0x80 and not self.persist_fault:
                self.fault_code, self.state = 0, 0x40
            return
        if value & 0x82 == 0:
            self.state = 0x40
        elif value & 0x87 == 0x06:
            self.state = 0x21
        elif value & 0x8F == 0x07 and self.state in (0x21, 0x23, 0x27):
            self.state = 0x23
        elif value & 0x8F == 0x0F and self.state in (0x23, 0x27):
            self.state = 0x27
        if self.state != 0x27:
            self.pp_target, self.ack = None, False
            return
        if self.mode == 1:
            if value & 0x10 and not previous & 0x10:
                self.pp_target, self.ack = self.get("TargetPosition"), True
                self.setpoints += 1
                if self.on_setpoint:
                    self.on_setpoint(self)
            elif not value & 0x10:
                self.ack = False

    def controls(self):
        return [v for i, _, v in self.writes if i == 0x6040]


class Bench:
    """One in-memory CAN channel: simulated drives on a server network, sessions as clients."""

    def __init__(self):
        self.channel = "motion-jobs-" + uuid.uuid4().hex
        self.server = canopen.Network(bus=can.Bus(interface="virtual", channel=self.channel))
        self.drives, self.sessions = {}, []

    def add(self, node_id, position=0, mode=None):
        self.drives[node_id] = SimDrive(self.server, node_id, position, mode)
        return self.drives[node_id]

    def start(self):
        self.server.connect()
        return self

    def bus(self):
        return can.Bus(interface="virtual", channel=self.channel)

    def session(self, can_id=None):
        args = SimpleNamespace(can_id=can_id, timeout=.1, stop_timeout=1.0, stop_speed_tolerance=10,
                               stop_position_tolerance=2, stop_stable_seconds=.05)
        session = co.Session(args, bus=self.bus())
        self.sessions.append(session)
        return session

    def close(self):
        for session in self.sessions:
            with contextlib.suppress(Exception):
                session.close()
        self.server.disconnect()


def run_job(session, *argv):
    args = parse(*argv)
    jobs.validate(args)
    return jobs.run(session, args)


class ParsingTests(unittest.TestCase):
    def test_point_forms(self):
        self.assertEqual(jobs.parse_point("3000:rel")["relative"], True)
        self.assertEqual(jobs.parse_point("-3000:rel:0.5")["value"], -3000)
        self.assertEqual(jobs.parse_point("-3000:rel:0.5")["dwell_s"], .5)
        point = jobs.parse_point("q0-3000:abs:1")
        self.assertEqual((point["kind"], point["offset"], point["relative"]), ("q0", -3000, False))
        self.assertEqual(jobs.parse_point("q0")["offset"], 0)
        self.assertEqual(jobs.parse_point("100")["kind"], "abs")

    def test_point_errors(self):
        for text in ("q0+5:rel", "x", "1:foo", "1:abs:-1", "1:abs:nan", "", "1.5", "q1"):
            with self.subTest(text=text), self.assertRaises(ValueError):
                jobs.parse_point(text)

    def test_plan_and_labels(self):
        plan = jobs.parse_plan(["1=q0+3000,q0", "2=-2000:rel,q0:abs:1"])
        self.assertEqual([p["spec"] for p in plan[2]], ["-2000:rel", "q0:abs:1"])
        for bad in (["1=q0", "1=q0"], ["x=q0"], ["1="], ["0=q0"]):
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                jobs.parse_plan(bad)
        self.assertEqual(jobs.parse_labels("1=J1,2=J2", [1, 2]), {1: "J1", 2: "J2"})
        with self.assertRaises(ValueError):
            jobs.parse_labels("3=J3", [1, 2])

    def test_wait_criteria_tolerance_defaults_to_window(self):
        args = parse("--can-id", 1, "move-wait", "--target", 1, *WAIT, "--after", "stop")
        self.assertEqual(jobs.wait_criteria(args)["stable_tolerance_count"], 5)
        args = parse("--can-id", 1, "move-wait", "--target", 1, *WAIT, "--stable-window", 1, "--after", "stop")
        self.assertEqual(jobs.wait_criteria(args)["stable_tolerance_count"], 1)

    def test_arrival_needs_window_and_stable_spread(self):
        criteria = {"position_window_count": 5, "stable_tolerance_count": 2, "stable_seconds": .1}
        arrival = jobs.Arrival(100, criteria)
        self.assertFalse(arrival.update(0.00, 100))
        self.assertFalse(arrival.update(0.05, 104))  # inside window, but spread 4 > 2
        self.assertFalse(arrival.update(0.10, 104))
        self.assertTrue(arrival.update(0.16, 104))  # last 0.1 s all at 104
        arrival = jobs.Arrival(100, criteria)
        self.assertFalse(arrival.update(0.0, 100))
        self.assertFalse(arrival.update(0.05, 110))  # left the window: timer restarts
        self.assertFalse(arrival.update(0.12, 100))
        self.assertTrue(arrival.update(0.23, 100))
        immediate = jobs.Arrival(100, dict(criteria, stable_seconds=0))
        self.assertTrue(immediate.update(0.0, 103))

    def test_mean_speed_window_no_interpolation(self):
        samples = [(0.1, 0), (1.5, 900), (1.8, 1000), (2.0, 1100), (2.1, 5000)]
        result = co.mean_speed(samples, 1.5, 2.0, 1000)
        self.assertEqual((result["samples"], result["mean_speed"], result["difference"]), (3, 1000, 0))
        self.assertIsNone(co.mean_speed(samples, 3, 4, 1000)["mean_speed"])

    def test_drive_state_names(self):
        self.assertEqual(jobs.drive_state(0x1427), "operation_enabled")
        self.assertEqual(jobs.drive_state(0x0040), "switch_on_disabled")
        self.assertEqual(jobs.drive_state(0x0008), "fault")
        self.assertEqual(jobs.drive_state(0x0021), "ready_to_switch_on")

    def test_target_range_checked(self):
        with self.assertRaises(jobs.JobFailure):
            jobs.target_for(jobs.parse_point("2147483000:rel"), 0, 1000, 1)

    def test_point_q0_suffix_form_matches_ethercat_spelling(self):
        # F19: N:q0 (EtherCAT spelling) is the same point as q0+N.
        for text, offset, dwell in (("4369:q0", 4369, 0), ("-4369:q0:1", -4369, 1.0), ("0:q0", 0, 0),
                                    ("+20:q0:0.5", 20, .5)):
            with self.subTest(text=text):
                point = jobs.parse_point(text)
                self.assertEqual((point["kind"], point["offset"], point["relative"], point["dwell_s"]),
                                 ("q0", offset, False, dwell))
                self.assertEqual(point["spec"], text)
        self.assertEqual(jobs.parse_point("4369:q0")["offset"], jobs.parse_point("q0+4369")["offset"])
        for text in ("q0+5:q0", "q0:q0", "x:q0", "1.5:q0"):
            with self.subTest(text=text), self.assertRaises(ValueError):
                jobs.parse_point(text)
        for text in ("1:foo", "x"):
            with self.subTest(text=text), self.assertRaises(ValueError) as caught:
                jobs.parse_point(text)
            self.assertIn("q0+N", str(caught.exception))
            self.assertIn("N:q0", str(caught.exception))


class CliValidationTests(unittest.TestCase):
    """J11: ambiguous or incomplete commands are refused before any bus is opened."""

    def refused(self, *argv):
        with patch.object(co, "make_bus") as bus, contextlib.redirect_stdout(io.StringIO()) as output:
            code = co.main(["--interface", "virtual", "--channel", "empty", *[str(v) for v in argv]])
        self.assertEqual(code, 1, argv)
        self.assertFalse(json.loads(output.getvalue())["ok"])
        bus.assert_not_called()

    def test_ambiguous_commands_rejected_before_connection(self):
        run = ["--run-seconds", 1, "--rest-seconds", 1, "--position-guard", 1000, "--after", "stop"]
        cases = [
            ["move-wait", "--target", 100, *WAIT, "--after", "stop"],
            ["--can-ids", "1,2", "move-wait", "--target", 100, *WAIT, "--after", "stop"],
            ["--can-ids", "1,2", "stop"],
            ["--can-ids", "1,2", "motion", "velocity", "--speed", 10, "--seconds", 1, "--after", "stop"],
            ["stop-all"],
            ["--can-id", 1, "stop-all"],
            ["--can-ids", "1,2", "queue", *WAIT, "--after", "stop"],
            ["--can-ids", "1,2", "queue", "--point", "q0", "--plan", "1=q0", *WAIT, "--after", "stop"],
            ["--can-ids", "1,2", "axis-move", "--axis", 3, "--point", "q0", "--other-tolerance", 5, *WAIT,
             "--after", "stop"],
            ["--can-ids", "1,2", "multi-move", "--plan", "1=q0", "--plan", "3=q0", *WAIT, "--after", "stop"],
            ["--can-id", 1, "sequence", "--point", "q0+5:rel", *WAIT, "--after", "stop"],
            ["--can-id", 1, "move-wait", "--target", 100, *WAIT[:-4], "--wait-timeout", 0, "--after", "stop"],
            ["--can-id", 1, "param-roundtrip", "--object", "Controlword", "--value", 15],
            ["--can-id", 1, "param-roundtrip", "--object", "TargetPosition", "--value", 15],
            ["--can-id", 1, "param-roundtrip", "--object", "0x1017", "--value", 100],
            ["--can-id", 1, "param-roundtrip", "--object", "Pos", "--value", 1],
            ["--can-ids", "1,2", "identity", "--expect-count", 3],
            ["--can-id", 1, "velocity-run", "--speed", 0, *run],
            ["--can-id", 1, "velocity-run", "--speed", 100, *run, "--mean-window-start", 0.5,
             "--mean-window-end", 1.5],
            ["monitor", "--seconds", 1],
            ["--can-id", 1, "--can-ids", "1,2", "monitor", "--seconds", 1],
            ["--can-id", 1, "monitor", "--seconds", 1, "--sources", "Pos,0x6064"],
            ["--can-id", 1, "motion", "position", "--target", 1, "--speed", 1, "--seconds", 1, "--after", "stop",
             "--mean-window-start", 0, "--mean-window-end", 1],
        ]
        for argv in cases:
            with self.subTest(argv=argv):
                self.refused(*argv)

    def test_end_action_must_be_explicit(self):
        cases = [["--can-id", 1, "move-wait", "--target", 1, *WAIT],
                 ["--can-id", 1, "sequence", "--point", "q0", *WAIT],
                 ["--can-id", 1, "velocity-run", "--speed", 1, "--run-seconds", 1, "--rest-seconds", 1,
                  "--position-guard", 10],
                 ["--can-ids", "1,2", "axis-move", "--axis", 1, "--point", "q0", "--other-tolerance", 1, *WAIT],
                 ["--can-ids", "1,2", "queue", "--point", "q0", *WAIT],
                 ["--can-ids", "1,2", "multi-move", "--point", "q0", *WAIT]]
        for argv in cases:
            with self.subTest(argv=argv), contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
                parse(*argv)

    def test_existing_output_never_overwritten(self):
        with tempfile.TemporaryDirectory(dir=Path(__file__).parent) as directory:
            path = Path(directory) / "taken.json"
            path.write_text("{}", encoding="utf-8")
            self.refused("--can-id", 1, "sequence", "--point", "q0", *WAIT, "--after", "stop", "--output", path)
            self.assertEqual(path.read_text(encoding="utf-8"), "{}")

    def test_gcan_read_only_whitelist_only_adds_monitor(self):
        # Read-only whitelist = monitor and identity (S11/F3/G1). identity only reads
        # IDENTITY_REFS + STATE_REFS (+ MONITOR_SOURCES when observing), all inside
        # gcan212_bus.READ_OBJECTS, i.e. 0x40 SDO uploads only; no write, no NMT.
        gcan = ["--interface", "gcan212", "--channel", "192.168.1.10:4001"]
        co.validate_gcan_action(parse(*gcan, "--can-id", 1, "monitor", "--seconds", 1))
        co.validate_gcan_action(parse(*gcan, "--can-ids", "1,2", "monitor", "--seconds", 1,
                                      "--sources", "Statusword,ErrorCode,Pos"))
        co.validate_gcan_action(parse(*gcan, "--can-ids", "1,2", "identity", "--expect-count", 2))
        co.validate_gcan_action(parse(*gcan, "--can-ids", "1,2", "identity", "--expect-count", 2,
                                      "--observe-seconds", 1))
        co.validate_gcan_action(parse(*gcan, "--can-id", 1, "monitor", "--seconds", 1,
                                      "--sources", "Pos,CurrentActual"))
        co.validate_gcan_action(parse(*gcan, "--can-id", 1, "inspect"))
        co.validate_gcan_action(parse(*gcan, "--can-id", 1, "state", "read", "Controlword"))
        commands = [
            ["--can-id", 1, "move-wait", "--target", 1, *WAIT, "--after", "stop"],
            ["--can-id", 1, "sequence", "--point", "q0", *WAIT, "--after", "preserve"],
            ["--can-id", 1, "velocity-run", "--speed", 1, "--run-seconds", 1, "--rest-seconds", 1,
             "--position-guard", 10, "--after", "stop"],
            ["--can-id", 1, "param-roundtrip", "--object", "ProfileVelocity", "--value", 1],
            ["--can-id", 1, "fault-reset"],
            ["--can-ids", "1,2", "stop-all"],
            ["--can-ids", "1,2", "disable-all"],
            ["--can-ids", "1,2", "axis-move", "--axis", 1, "--point", "q0", "--other-tolerance", 1, *WAIT,
             "--after", "stop"],
            ["--can-ids", "1,2", "queue", "--point", "q0", *WAIT, "--after", "stop"],
            ["--can-ids", "1,2", "multi-move", "--point", "q0", *WAIT, "--after", "stop"],
        ]
        for argv in commands:
            with self.subTest(argv=argv):
                with self.assertRaisesRegex(ValueError, "read-only by default"):
                    co.validate_gcan_action(parse(*gcan, *argv))
                co.validate_gcan_action(parse(*gcan, "--gcan-allow-control", *argv))
                with patch.object(co, "make_bus") as bus, contextlib.redirect_stdout(io.StringIO()) as output:
                    self.assertEqual(co.main([*gcan, *[str(v) for v in argv]]), 1)
                self.assertFalse(json.loads(output.getvalue())["ok"])
                bus.assert_not_called()


class SingleAxisTests(unittest.TestCase):
    def setUp(self):
        self.bench = Bench()
        self.drive = self.bench.add(3, position=1000, mode=1)  # simulated PP, already enabled
        self.bench.start()
        self.session = self.bench.session(3)

    def tearDown(self):
        self.bench.close()

    def test_move_wait_absolute_then_explicit_stop(self):
        result = run_job(self.session, "--can-id", 3, "move-wait", "--target", 5000, *WAIT, "--after", "stop")
        self.assertTrue(result["ok"], result.get("error"))
        self.assertEqual((result["target"], result["mode"], result["result"]), (5000, "absolute", "ok"))
        self.assertLessEqual(abs(result["actual"] - 5000), 5)
        self.assertGreater(result["arrival_s"], 0)
        self.assertTrue(result["stop"]["halt_sent"] and result["stop"]["stopped"])
        segment = result["segments"][0]
        self.assertIn("wall_time", segment["setpoint_sent"])
        self.assertIn("monotonic_s", segment["setpoint_acknowledged"])
        self.assertIn(0x3F, self.drive.controls())
        self.assertTrue(self.drive.controls()[-1] & 0x100)
        self.assertEqual(set(result["commands_by_node"]), {"3"})

    def test_move_wait_relative_preserve_sends_no_halt(self):
        result = run_job(self.session, "--can-id", 3, "move-wait", "--target", 2000, "--relative", *WAIT,
                         "--after", "preserve")
        self.assertTrue(result["ok"], result.get("error"))
        self.assertEqual((result["target"], result["mode"]), (3000, "relative"))
        self.assertNotIn("stop", result)
        self.assertLessEqual(abs(result["final_state"][0]["Pos"] - 3000), 5)
        self.assertFalse(any(v & 0x100 for v in self.drive.controls()))

    def test_move_wait_timeout_halts_and_reports_halt_and_stop_separately(self):
        self.drive.limit = (-10 ** 6, 2000)  # simulated obstruction
        result = run_job(self.session, "--can-id", 3, "move-wait", "--target", 5000, *WAIT[:-4],
                         "--wait-timeout", 0.3, "--after", "preserve")
        self.assertFalse(result["ok"])
        self.assertEqual((result["failure"]["kind"], result["failure"]["can_id"]), ("timeout", 3))
        self.assertEqual(result["result"], "timeout")
        self.assertTrue(result["stop"]["halt_sent"])
        self.assertTrue(result["stop"]["stopped"])
        self.assertTrue(self.drive.controls()[-1] & 0x100)

    def test_fault_during_move_halts(self):
        self.drive.store("ProfileVelocity", 20000)
        self.drive.on_setpoint = lambda d: d.schedule_fault(0x2310, .02)
        result = run_job(self.session, "--can-id", 3, "move-wait", "--target", 90000, "--speed", 20000,
                         *WAIT[2:], "--after", "stop")
        self.assertFalse(result["ok"])
        self.assertEqual(result["failure"]["kind"], "fault")
        self.assertIn("0x2310", result["error"])
        axis = result["stop"]["axes"][0]
        self.assertTrue(axis["halt_sent"] and axis["stopped"] and axis["drive_fault_seen"])

    def test_cancel_halts(self):
        with patch.object(jobs.Mover, "step", side_effect=KeyboardInterrupt):
            result = run_job(self.session, "--can-id", 3, "move-wait", "--target", 5000, *WAIT, "--after", "preserve")
        self.assertFalse(result["ok"])
        self.assertTrue(result["cancelled"])
        self.assertEqual(result["failure"]["kind"], "cancelled")
        self.assertTrue(result["stop"]["halt_sent"])

    def test_stale_target_under_halt_is_not_resumed(self):
        self.drive.preset(0x27, 1, 0x12F)  # enabled, Halt set
        self.drive.store("TargetPosition", 50000)
        self.drive.pp_target = 50000  # clearing Halt would continue towards it
        result = run_job(self.session, "--can-id", 3, "move-wait", "--target", 2000, *WAIT, "--after", "stop")
        self.assertFalse(result["ok"])
        self.assertEqual(result["failure"]["kind"], "stale_target")
        self.assertTrue(all(v & 0x100 for v in self.drive.controls()))  # Halt never cleared
        self.assertEqual(self.drive.setpoints, 0)
        self.assertEqual(round(self.drive.position), 1000)

    def test_sequence_j03_relative_and_absolute_alternating(self):
        with tempfile.TemporaryDirectory(dir=Path(__file__).parent) as directory:
            path = Path(directory) / "j03.json"
            result = run_job(self.session, "--can-id", 3, "sequence", "--point", "3000:rel", "--point", "q0:abs",
                             "--point=-3000:rel", "--point", "q0:abs", "--rounds", 2, *WAIT, "--after", "stop",
                             "--output", path)
            self.assertTrue(result["ok"], result.get("error"))
            saved = json.loads(path.read_text(encoding="utf-8"))
        self.assertEqual([s["target"] for s in result["segments"]], [4000, 1000, -2000, 1000] * 2)
        self.assertEqual([s["mode"] for s in result["segments"]], ["relative", "absolute_q0"] * 4)
        self.assertEqual((result["completed_rounds"], result["completed_segments"]), (2, 8))
        self.assertTrue(all(s["arrival_s"] > 0 and abs(s["error_at_arrival"]) <= 5 for s in result["segments"]))
        self.assertEqual(len(saved["segments"]), 8)

    def test_sequence_j09_dwell(self):
        result = run_job(self.session, "--can-id", 3, "sequence", "--point", "q0+3000:abs:0.1",
                         "--point", "q0-3000:abs:0.1", "--point", "q0:abs:0.1", *WAIT, "--after", "stop")
        self.assertTrue(result["ok"], result.get("error"))
        self.assertTrue(all(s["dwell_actual_s"] >= .1 for s in result["segments"]))
        self.assertEqual([s["target"] for s in result["segments"]], [4000, -2000, 1000])

    def test_sequence_failure_stops_the_rest(self):
        self.drive.limit = (-10 ** 6, 3500)
        result = run_job(self.session, "--can-id", 3, "sequence", "--point", "q0+2000", "--point", "q0+4000",
                         "--point", "q0", *WAIT[:-4], "--wait-timeout", 0.2, "--after", "stop")
        self.assertFalse(result["ok"])
        self.assertEqual([s["result"] for s in result["segments"]], ["ok", "timeout"])
        self.assertEqual(self.drive.setpoints, 2)
        self.assertTrue(result["stop"]["halt_sent"])

    def test_sequence_j10_repeat_counts(self):
        result = run_job(self.session, "--can-id", 3, "sequence", "--point", "q0+2000", "--point", "q0:abs:0.02",
                         "--rounds", 3, *WAIT, "--after", "stop")
        self.assertTrue(result["ok"], result.get("error"))
        self.assertEqual((result["completed_rounds"], result["completed_segments"]), (3, 6))
        self.assertLessEqual(result["max_abs_position_error"], 5)
        self.assertGreater(result["total_elapsed_s"], 0)

    def velocity_args(self, *extra):
        return ("--can-id", 3, "velocity-run", "--speed", 20000, "--run-seconds", 0.25, "--rest-seconds", 0.1,
                "--interval-ms", 5, *STOP, *extra)

    def test_velocity_run_j04_timestamps_and_mean_window(self):
        self.drive.preset(0x27, 3, 0x0F)
        result = run_job(self.session, *self.velocity_args("--rounds", 2, "--reverse", "--position-guard", 100000,
                                                           "--mean-window-start", 0.1, "--mean-window-end", 0.25,
                                                           "--after", "stop"))
        self.assertTrue(result["ok"], result.get("error"))
        segments = result["segments"]
        self.assertEqual([s["direction"] for s in segments], ["forward", "reverse"] * 2)
        for segment in segments:
            for key in ("speed_command", "halt_command"):
                self.assertIn("monotonic_s", segment[key]["sent"])
                self.assertIn("wall_time", segment[key]["sent"])
            self.assertGreaterEqual(segment["run_s"], .25)
            self.assertEqual(segment["mean_window"]["mean_speed"], segment["target_speed"])
            self.assertTrue(segment["stop"]["stopped"])
        speeds = [v for i, _, v in self.drive.writes if i == 0x60FF]
        self.assertEqual(speeds, [0, 20000, 0, -20000] * 2)  # target zeroed before Halt is cleared
        self.assertFalse(result["position_guard"]["violated"])
        self.assertEqual(len(result["command_timestamps"]), 4)

    def test_velocity_run_guard_violation_halts(self):
        self.drive.preset(0x27, 3, 0x0F)
        result = run_job(self.session, *self.velocity_args("--position-guard", 1000, "--after", "stop"))
        self.assertFalse(result["ok"])
        self.assertEqual(result["failure"]["kind"], "position_guard")
        self.assertTrue(result["position_guard"]["violated"])
        self.assertGreater(abs(result["position_guard"]["excursion"]), 1000)
        self.assertTrue(result["stop"]["halt_sent"] and result["stop"]["stopped"])
        self.assertEqual(result["segments"][0]["result"], "position_guard")

    def test_halt_ignored_reports_halt_sent_but_not_stopped(self):
        self.drive.preset(0x27, 3, 0x0F)
        self.drive.ignore_halt = True
        result = run_job(self.session, *self.velocity_args("--position-guard", 1000, "--after", "stop"))
        self.assertFalse(result["ok"])
        self.assertTrue(result["stop"]["halt_sent"])
        self.assertFalse(result["stop"]["stopped"])

    def test_velocity_preserve_keeps_last_segment_running(self):
        self.drive.preset(0x27, 3, 0x0F)
        result = run_job(self.session, *self.velocity_args("--position-guard", 100000, "--after", "preserve"))
        self.assertTrue(result["ok"], result.get("error"))
        self.assertTrue(result["segments"][0]["left_running"])
        self.assertFalse(any(v & 0x100 for v in self.drive.controls()))
        self.assertEqual(self.session.read("SpdActual"), 20000)

    def test_param_roundtrip_j07_restores_and_never_saves(self):
        self.drive.preset(0x40, 1, 0)
        result = run_job(self.session, "--can-id", 3, "param-roundtrip", "--object", "ProfileVelocity",
                         "--value", 12345)
        self.assertTrue(result["ok"], result.get("error"))
        self.assertEqual([s["step"] for s in result["steps"]],
                         ["read_original", "write_test", "read_test", "restore", "read_restored"])
        self.assertTrue(all(s["ok"] for s in result["steps"]))
        self.assertEqual((result["original"], result["test_readback"], result["restored_readback"]),
                         (10000, 12345, 10000))
        self.assertFalse(result["saved"] or result["store_parameters_written"])
        self.assertEqual([v for i, _, v in self.drive.writes if i == 0x6081], [12345, 10000])
        self.assertFalse(any(i == 0x1010 for i, _, _ in self.drive.writes))

    def test_param_roundtrip_refused_while_enabled(self):
        with self.assertRaisesRegex(ValueError, "disabled"):
            run_job(self.session, "--can-id", 3, "param-roundtrip", "--object", "ProfileVelocity", "--value", 12345)
        self.assertFalse(self.drive.writes)

    def test_param_roundtrip_failed_write_still_restores(self):
        self.drive.preset(0x40, 1, 0)
        self.drive.reject_once[0x6081] = 0x06090030
        result = run_job(self.session, "--can-id", 3, "param-roundtrip", "--object", "ProfileVelocity",
                         "--value", 12345)
        self.assertFalse(result["ok"])
        self.assertTrue(result["restored"])
        self.assertIn("SdoAbortedError", result["error"])
        self.assertEqual(self.drive.get("ProfileVelocity"), 10000)

    def test_param_roundtrip_refuses_rpdo_mapped_object(self):
        self.drive.preset(0x40, 1, 0)
        od = self.drive.node.object_dictionary
        self.drive.store_obj(od[0x1400][1], 0x200 + 3)
        self.drive.store_obj(od[0x1600][0], 1)
        self.drive.store_obj(od[0x1600][1], 0x60810020)
        with self.assertRaisesRegex(ValueError, "RxPDO"):
            run_job(self.session, "--can-id", 3, "param-roundtrip", "--object", "ProfileVelocity", "--value", 1)
        self.assertFalse(any(i == 0x6081 for i, _, _ in self.drive.writes))

    def test_fault_reset_j13_reads_before_after_and_never_enables(self):
        self.drive.preset(0x40, 1, 0)
        self.drive.enter_fault(0x7500)
        args = parse("--can-id", 3, "fault-reset", "--observe-seconds", 0.15, "--interval-ms", 20)
        jobs.validate(args)
        result = jobs.fault_reset(self.session, 3, args)
        self.assertTrue(result["ok"], result.get("error"))
        self.assertEqual(result["before"]["values"]["ErrorCode"], 0x7500)
        self.assertTrue(result["before"]["fault"])
        self.assertEqual(result["after"]["values"]["ErrorCode"], 0)
        self.assertEqual(result["after"]["state"], "switch_on_disabled")
        self.assertFalse(result["auto_enable_seen"])
        self.assertEqual(self.drive.controls(), [0, 0x80, 0])

    def test_fault_reset_persistent_fault_reported(self):
        self.drive.enter_fault(0x7500)
        self.drive.persist_fault = True
        args = parse("--can-id", 3, "fault-reset", "--reset-timeout", 0.1)
        result = jobs.fault_reset(self.session, 3, args)
        self.assertFalse(result["ok"])
        self.assertFalse(result["fault_cleared"])
        self.assertEqual(result["after"]["values"]["ErrorCode"], 0x7500)

    def test_timed_run_velocity_timestamps_guard_and_mean(self):
        self.drive.preset(0x27, 3, 0x0F)
        args = parse("--can-id", 3, "motion", "velocity", "--speed", 20000, "--seconds", 0.2, "--after", "stop",
                     "--position-guard", 100000, "--mean-window-start", 0.05, "--mean-window-end", 0.2,
                     "--sources", "Pos")
        result = co.timed_run(self.session, args, motion=True)
        self.assertTrue(result["ok"], result.get("error"))
        stamps = result["command_timestamps"]
        self.assertEqual(stamps["motion"]["t0_source"], "speed_write")
        self.assertIn("wall_time", stamps["motion"]["t0"])
        self.assertIn("monotonic_s", stamps["halt"]["sent"])
        self.assertEqual(result["mean_window"]["mean_speed"], 20000)
        self.assertFalse(result["position_guard"]["violated"])
        self.assertIn("wall_time_s", result["time_base"])

    def test_timed_run_guard_violation_halts(self):
        self.drive.preset(0x27, 3, 0x0F)
        args = parse("--can-id", 3, "motion", "velocity", "--speed", 20000, "--seconds", 1, "--after", "preserve",
                     "--position-guard", 500, "--sources", "Pos")
        result = co.timed_run(self.session, args, motion=True)
        self.assertFalse(result["ok"])
        self.assertIn("limit exceeded", result["error"])
        self.assertTrue(result["position_guard"]["violated"])
        self.assertTrue(result["stop"]["halt_sent"])

    def test_motion_position_still_uses_handshake(self):
        args = SimpleNamespace(mode="position", speed=200000, target=500, relative=True, accel=None, decel=None)
        self.session.motion(args)
        self.assertEqual(self.session.read("TargetPosition"), 1500)
        self.assertEqual(self.drive.controls()[-3:], [0x2F, 0x3F, 0x2F])
        self.assertEqual(self.session.motion_command["t0_source"], "pp_setpoint")

    def test_motion_position_stale_target_under_halt_is_not_resumed(self):
        # Same stale_target rule as the jobs: clearing Halt would resume the old target first.
        self.drive.preset(0x27, 1, 0x12F)  # enabled, Halt set
        self.drive.store("TargetPosition", 50000)
        self.drive.pp_target = 50000
        args = parse("--can-id", 3, "motion", "position", "--target", 2000, "--speed", 200000, "--seconds", 0.1,
                     "--after", "stop", "--sources", "Pos", *STOP)
        result = co.timed_run(self.session, args, motion=True)
        self.assertFalse(result["ok"])
        self.assertIn("previous target", result["error"])
        self.assertTrue(all(v & 0x100 for v in self.drive.controls()))  # Halt never cleared
        self.assertEqual(self.drive.setpoints, 0)
        self.assertEqual(round(self.drive.position), 1000)

    def test_param_roundtrip_cancel_still_restores(self):
        # S4: Ctrl+C between writing the test value and reading it back must still restore.
        self.drive.preset(0x40, 1, 0)
        real_read, calls = self.session.read, []

        def read(ref):
            if ref == "ProfileVelocity":
                calls.append(ref)
                if len(calls) == 2:  # read_original, then read_test -> interrupted
                    raise KeyboardInterrupt
            return real_read(ref)
        with patch.object(self.session, "read", side_effect=read):
            result = run_job(self.session, "--can-id", 3, "param-roundtrip", "--object", "ProfileVelocity",
                             "--value", 12345)
        self.assertFalse(result["ok"])
        self.assertTrue(result["cancelled"])
        self.assertTrue(result["restored"])
        self.assertEqual(result["restored_readback"], 10000)
        self.assertEqual(self.drive.get("ProfileVelocity"), 10000)
        self.assertEqual([s["step"] for s in result["steps"]],
                         ["read_original", "write_test", "read_test", "restore", "read_restored"])
        self.assertFalse(result["steps"][2]["ok"])
        self.assertIn("KeyboardInterrupt", result["steps"][2]["error"])
        self.assertEqual([v for i, _, v in self.drive.writes if i == 0x6081], [12345, 10000])

    def test_velocity_run_rest_counts_from_confirmed_standstill(self):
        # F6/C1: rest starts after the standstill is confirmed; no rest after the last segment
        # (as EtherCAT velocity-run). Halt->standstill and the rest are reported separately.
        self.drive.preset(0x27, 3, 0x0F)
        self.session.args.stop_stable_seconds = .15  # confirmation alone outlasts the rest below
        result = run_job(self.session, *self.velocity_args("--rounds", 1, "--reverse", "--position-guard", 100000,
                                                           "--after", "stop"))
        self.assertTrue(result["ok"], result.get("error"))
        first, last = result["segments"]
        self.assertGreaterEqual(first["halt_to_standstill_s"], .15)
        self.assertGreaterEqual(first["standstill_rest_s"], .1)
        gap = last["speed_command"]["sent"]["monotonic_s"] - first["halt_command"]["sent"]["monotonic_s"]
        self.assertGreaterEqual(gap, first["halt_to_standstill_s"] + .1)
        self.assertIsNotNone(last["halt_to_standstill_s"])
        self.assertIsNone(last["standstill_rest_s"])

    def test_capture_uses_fine_clock_and_fixed_cadence(self):
        # C2: capture times come from perf_counter (not the ~15.6 ms Windows tick of monotonic)
        # and samples sit on a fixed grid start + k*interval (due += interval, no drift).
        coarse = lambda: math.floor(time.perf_counter() / .015625) * .015625
        rows, interval = [], .025
        args = parse("--can-id", 3, "capture", "--seconds", 0.5, "--interval-ms", 25, "--sources", "Pos",
                     "--after", "preserve")
        with patch.object(co, "emit", side_effect=rows.append), patch.object(co.time, "monotonic", side_effect=coarse):
            result = co.timed_run(self.session, args)
        self.assertTrue(result["ok"], result.get("error"))
        self.assertGreater(len(rows), 10)
        self.assertTrue(all(r["read_duration_s"] > 0 for r in rows))
        # On the grid every read starts just after start + k*interval (loop latency only); a drifting
        # now+interval cadence spreads the phases over the whole interval.
        phases = [(r["host_elapsed_s"] - r["read_duration_s"]) % interval for r in rows]
        self.assertGreaterEqual(sum(p < interval / 3 for p in phases) / len(phases), .8, phases)

    def test_sequence_accepts_ethercat_q0_spelling(self):
        result = run_job(self.session, "--can-id", 3, "sequence", "--point", "2000:q0", "--point=-500:q0:0.01",
                         "--point", "0:q0", *WAIT, "--after", "preserve")
        self.assertTrue(result["ok"], result.get("error"))
        self.assertEqual([s["target"] for s in result["segments"]], [3000, 500, 1000])
        self.assertEqual({s["mode"] for s in result["segments"]}, {"absolute_q0"})

    def test_recording_covers_halt_and_standstill_confirmation(self):
        # R2-2: --record-* keeps sampling through the Halt and the standstill confirmation, up to the
        # end of the job, so the stop after an error (M04/M07) is in the record.
        with tempfile.TemporaryDirectory(dir=Path(__file__).parent) as directory:
            path = Path(directory) / "rec.csv"
            result = run_job(self.session, "--can-id", 3, "sequence", "--point", "q0+60000", "--speed", 20000,
                             *WAIT[2:-4], "--wait-timeout", 0.2, "--after", "stop",
                             "--record-sources", "Pos,SpdActual", "--record-interval-ms", 10,
                             "--record-output", path)
            with path.open(encoding="utf-8-sig") as handle:
                rows = list(csv.DictReader(handle))
        self.assertFalse(result["ok"])
        self.assertEqual(result["failure"]["kind"], "timeout")
        axis = result["stop"]["axes"][0]
        self.assertTrue(axis["halt_sent"] and axis["stopped"])
        halt_at = axis["halt_command"]["sent"]["monotonic_s"]
        before = [r for r in rows if float(r["monotonic_s"]) < halt_at]
        after = [r for r in rows if float(r["monotonic_s"]) > halt_at]
        self.assertTrue(any(r["name"] == "SpdActual" and r["value"] == "20000" for r in before))
        self.assertGreaterEqual(len([r for r in after if r["name"] == "SpdActual"]), 2, after)
        self.assertTrue(any(r["name"] == "SpdActual" and r["value"] == "0" for r in after))
        # Samples reach the end of the confirmation (verification_elapsed_s is counted after the Halt).
        last = max(float(r["monotonic_s"]) for r in after)
        self.assertGreaterEqual(last, halt_at + axis["verification_elapsed_s"] - .03)
        origin = result["recording"]["time_base"]["monotonic_s"]
        for channel in result["recording"]["channels"]:
            self.assertGreater(channel["last_sample_s"], halt_at - origin)
        self.assertFalse(result["recording"]["lost_nodes"])

    def test_timed_run_stop_unconfirmed_reports_error_text(self):
        # R2-6: motion/capture --after stop with ok=false always says why (same wording as the jobs).
        self.drive.preset(0x27, 3, 0x0F)
        self.drive.ignore_halt = True
        self.session.args.stop_timeout = .2
        args = parse("--can-id", 3, "motion", "velocity", "--speed", 20000, "--seconds", 0.05, "--after", "stop",
                     "--sources", "Pos")
        result = co.timed_run(self.session, args, motion=True)
        self.assertFalse(result["ok"])
        self.assertTrue(result["stop"]["halt_sent"])
        self.assertFalse(result["stop"]["stopped"])
        self.assertEqual(result["error"], "Halt sent, but node 3 was not confirmed stationary within 0.2 s")
        # Halt not delivered: halt_sent false, error says so, the cause is kept.
        self.drive.ignore_halt = False
        failure = co.SdoCommunicationError("No SDO response received")
        with patch.object(self.session, "send_halt", side_effect=failure):
            result = co.timed_run(self.session, args, motion=True)
        self.assertFalse(result["ok"])
        self.assertIs(result["stop"]["halt_sent"], False)
        self.assertIs(result["stop"]["stopped"], False)
        self.assertTrue(result["error"].startswith("Halt was not delivered to node 3"), result["error"])
        self.assertIn("No SDO response received", result["error"])
        # Failure path (guard violation) whose Halt is not confirmed: the stop text is appended.
        self.drive.ignore_halt = True
        guard = parse("--can-id", 3, "motion", "velocity", "--speed", 20000, "--seconds", 1, "--after", "preserve",
                      "--position-guard", 500, "--sources", "Pos")
        result = co.timed_run(self.session, guard, motion=True)
        self.assertFalse(result["ok"])
        self.assertIn("limit exceeded", result["error"])
        self.assertIn("Halt sent, but node 3 was not confirmed stationary within 0.2 s", result["error"])

    def test_job_stop_unconfirmed_error_names_node_and_timeout(self):
        # R2-6: the jobs use the same wording (velocity-run whose Halt is ignored by the drive).
        self.drive.preset(0x27, 3, 0x0F)
        self.drive.ignore_halt = True
        result = run_job(self.session, *self.velocity_args("--position-guard", 100000, "--after", "stop"))
        self.assertFalse(result["ok"])
        self.assertIn("Halt sent, but node 3 was not confirmed stationary within 1 s", result["error"])
        self.assertNotIn("simulated", result)  # real-bus sessions are never marked simulated


class MultiNodeTests(unittest.TestCase):
    def setUp(self):
        self.bench = Bench()
        for node_id, position in ((1, 0), (2, 10000), (3, -5000)):
            self.bench.add(node_id, position, mode=1)
        self.bench.start()
        self.session = self.bench.session()
        self.drives = self.bench.drives

    def tearDown(self):
        self.bench.close()

    def test_monitor_multi_node_is_read_only(self):
        for read_only in (False, True):  # True takes the GCAN read-only SDO path
            with self.subTest(read_only=read_only):
                self.session.read_only = read_only
                result = jobs.monitor(self.session, [1, 2, 3], jobs.split_refs(jobs.MONITOR_SOURCES), .3, 20)
                self.assertTrue(result["ok"], result.get("error"))
                self.assertEqual(result["commands_sent"], 0)
                channels = result["recording"]["channels"]
                self.assertEqual(len(channels), 15)
                self.assertTrue(all(c["samples"] >= 5 and c["actual_hz"] for c in channels))
                self.assertEqual([s["values"]["VendorId"] for s in result["start_snapshot"]], [0x5A65726F] * 3)
                self.assertEqual(len(result["end_snapshot"]), 3)
                self.assertTrue(all(s["enabled_seen"] for s in result["summary"]))
        self.assertFalse(any(d.writes for d in self.drives.values()))

    def test_monitor_lost_node_attributed_then_recovered(self):
        self.drives[2].silent = True
        with tempfile.TemporaryDirectory(dir=Path(__file__).parent) as directory:
            path = Path(directory) / "m07.csv"
            result = jobs.monitor(self.session, [1, 2, 3], jobs.split_refs("Pos,Statusword"), .3, 20, path)
            with path.open(encoding="utf-8-sig") as handle:
                nodes = {row["can_id"] for row in csv.DictReader(handle)}
        self.assertFalse(result["ok"])
        self.assertTrue(result["node_errors"])
        self.assertTrue(all(e["can_id"] == 2 for e in result["node_errors"]))
        samples = {(c["can_id"], c["name"]): c["samples"] for c in result["recording"]["channels"]}
        self.assertEqual(samples[(2, "Pos")], 0)
        self.assertGreater(samples[(1, "Pos")], 3)
        self.assertGreater(samples[(3, "Pos")], 3)
        self.assertEqual(nodes, {"1", "3"})
        self.drives[2].silent = False
        recovered = jobs.monitor(self.session, [1, 2, 3], jobs.split_refs(jobs.MONITOR_SOURCES), .2, 20)
        self.assertTrue(recovered["ok"], recovered.get("error"))
        self.assertFalse(any(d.writes for d in self.drives.values()))

    def test_identity_m01_count_must_match(self):
        result = run_job(self.session, "--can-ids", "1,2,3", "identity", "--expect-count", 3,
                         "--labels", "1=J1,2=J2,3=J3", "--observe-seconds", 0.1, "--interval-ms", 20)
        self.assertTrue(result["ok"], result.get("error"))
        self.assertEqual([(m["label"], m["can_id"], m["product_code"]) for m in result["mapping"]],
                         [("J1", 1, 0x5001), ("J2", 2, 0x5002), ("J3", 3, 0x5003)])
        self.assertEqual({m["state"] for m in result["mapping"]}, {"operation_enabled"})
        self.assertTrue(result["observation"]["ok"])
        missing = run_job(self.session, "--can-ids", "1-4", "identity", "--expect-count", 4)
        self.assertFalse(missing["ok"])
        self.assertEqual(missing["unresponsive_ids"], [4])
        fewer = run_job(self.session, "--can-ids", "1,2,3", "identity", "--expect-count", 2)
        self.assertFalse(fewer["ok"])
        self.assertFalse(any(d.writes for d in self.drives.values()))

    def test_stop_all_then_disable_all(self):
        for drive in self.drives.values():
            drive.preset(0x27, 3, 0x0F)
            drive.store("Speed", 5000)
        result = run_job(self.session, "--can-ids", "1,2,3", "stop-all")
        self.assertTrue(result["ok"], result)
        self.assertTrue(all(a["halt_sent"] and a["stopped"] for a in result["axes"]))
        self.assertTrue(all(d.controls()[-1] & 0x100 for d in self.drives.values()))
        disabled = run_job(self.session, "--can-ids", "1,2,3", "disable-all")
        self.assertTrue(disabled["ok"], disabled)
        self.assertEqual({d.state for d in self.drives.values()}, {0x40})

    def test_stop_all_lost_node_reported_per_node(self):
        self.drives[2].silent = True
        result = run_job(self.session, "--can-ids", "1,2,3", "stop-all")
        self.assertFalse(result["ok"])
        axes = {a["can_id"]: a for a in result["axes"]}
        self.assertTrue(axes[1]["halt_sent"] and axes[3]["halt_sent"])
        self.assertFalse(axes[2]["halt_sent"])
        self.assertEqual(axes[2]["halt_error"]["can_id"], 2)

    def test_stop_all_failure_has_error_text(self):
        # R2-6 wording also for stop-all: which node got no Halt / was not confirmed.
        self.drives[2].silent = True
        result = run_job(self.session, "--can-ids", "1,2,3", "stop-all")
        self.assertFalse(result["ok"])
        self.assertTrue(result["error"].startswith("Halt was not delivered to node 2"), result["error"])

    def test_api_stop_axes_ctrl_c_still_halts_every_axis_then_reraises(self):
        # R2S1: Ctrl+C inside stop_axes never skips a Halt; the call is logged, then re-raised.
        for drive in self.drives.values():
            drive.preset(0x27, 3, 0x0F)
            drive.store("Speed", 5000)
        real_send, sent = self.session.send_halt, []

        def send_halt():
            sent.append(self.session.node.id)
            if len(sent) == 1:
                raise KeyboardInterrupt
            return real_send()
        with patch.object(self.session, "send_halt", side_effect=send_halt), \
                self.assertRaises(KeyboardInterrupt) as caught:
            jobs.stop_axes(self.session, [1, 2, 3])
        self.assertEqual(sent, [1, 1, 2, 3])  # the interrupted Halt is sent once more, no axis skipped
        self.assertTrue(all(d.controls()[-1] & 0x100 for d in self.drives.values()))
        self.assertIsInstance(caught.exception, jobs.Interrupted)
        result = caught.exception.result
        self.assertFalse(result["ok"])
        self.assertTrue(result["interrupted"] and result["halt_sent"])
        self.assertFalse(result["stopped"])  # confirmation given up after Ctrl+C, reported as such
        self.assertIn("interrupted", result["error"].lower())
        entry = self.session.api_log[-1]
        self.assertEqual(entry["call"], "stop_axes")
        self.assertTrue(entry["response"]["interrupted"])
        # Ctrl+C during the confirmation: Halts already out; the rest is not waited for.
        confirmed = []

        def confirm_stop(**kwargs):
            confirmed.append(self.session.node.id)
            raise KeyboardInterrupt
        with patch.object(self.session, "confirm_stop", side_effect=confirm_stop), \
                self.assertRaises(jobs.Interrupted) as caught:
            jobs.stop_axes(self.session, [1, 2, 3])
        self.assertEqual(confirmed, [1])
        result = caught.exception.result
        self.assertTrue(result["halt_sent"])
        self.assertFalse(any(a["stopped"] for a in result["axes"]))
        self.assertTrue(all(a["confirm_interrupted"] for a in result["axes"]))
        self.assertIn("interrupted", result["error"].lower())

    def test_axis_move_m02_never_writes_other_axes(self):
        result = run_job(self.session, "--can-ids", "1,2,3", "axis-move", "--axis", 2, "--point", "q0+3000",
                         "--point", "q0", "--rounds", 2, "--other-tolerance", 10, *WAIT, "--after", "stop")
        self.assertTrue(result["ok"], result.get("error"))
        self.assertEqual(result["axes"][0]["completed_segments"], 4)
        self.assertEqual([r["max_abs_change"] for r in result["other_axes"]], [0, 0])
        self.assertEqual(result["commands_to_other_axes"], 0)
        self.assertEqual(set(result["commands_by_node"]), {"2"})
        self.assertFalse(self.drives[1].writes or self.drives[3].writes)

    def test_axis_move_other_axis_moving_fails_without_touching_it(self):
        self.drives[3].drift = 20000  # simulated external motion of a non-target axis
        result = run_job(self.session, "--can-ids", "1,2,3", "axis-move", "--axis", 2, "--point", "q0+3000",
                         "--other-tolerance", 10, *WAIT, "--after", "stop")
        self.assertFalse(result["ok"])
        self.assertEqual((result["failure"]["kind"], result["failure"]["can_id"]), ("other_axis_moved", 3))
        self.assertEqual(result["stop"]["can_ids"], [2])
        self.assertFalse(self.drives[1].writes or self.drives[3].writes)

    def test_queue_m03_order_and_m04_recording(self):
        with tempfile.TemporaryDirectory(dir=Path(__file__).parent) as directory:
            path = Path(directory) / "m04.csv"
            result = run_job(self.session, "--can-ids", "1,2,3", "queue", "--point", "q0+2000", "--point", "q0",
                             "--rounds", 2, *WAIT, "--after", "stop", "--record-sources", "Pos,Statusword",
                             "--record-interval-ms", 20, "--record-output", path)
            with path.open(encoding="utf-8-sig") as handle:
                rows = list(csv.DictReader(handle))
        self.assertTrue(result["ok"], result.get("error"))
        self.assertEqual(result["completed_rounds"], 2)
        segments = sorted((s for a in result["axes"] for s in a["segments"]),
                          key=lambda s: s["setpoint_sent"]["elapsed_s"])
        self.assertEqual([(s["round"], s["can_id"]) for s in segments],
                         [(r, n) for r in (1, 2) for n in (1, 2, 3) for _ in range(2)])
        for before, after in zip(segments, segments[1:]):
            if before["can_id"] != after["can_id"]:
                self.assertLess(before["ended_elapsed_s"], after["setpoint_sent"]["elapsed_s"])
        channels = result["recording"]["channels"]
        self.assertEqual({(c["can_id"], c["name"]) for c in channels},
                         {(n, f) for n in (1, 2, 3) for f in ("Pos", "Statusword")})
        self.assertTrue(all(c["samples"] > 2 and c["actual_hz"] for c in channels))
        self.assertEqual({r["can_id"] for r in rows}, {"1", "2", "3"})
        self.assertTrue(all(r["wall_time_s"] and r["monotonic_s"] for r in rows))

    def test_queue_m07_lost_node_stops_queue_without_redirecting(self):
        lose = lambda drive: drive.setpoints == 2 and setattr(self.drives[2], "silent", True)
        self.drives[1].on_setpoint = lose
        result = run_job(self.session, "--can-ids", "1,2,3", "queue", "--point", "q0+2000", "--point", "q0",
                         *WAIT, "--after", "stop")
        self.assertFalse(result["ok"])
        self.assertEqual(result["failure"]["can_id"], 2)
        self.assertEqual(result["stop"]["can_ids"], [1, 3, 2])  # silent node halted last
        axes = {a["can_id"]: a for a in result["stop"]["axes"]}
        self.assertTrue(axes[1]["halt_sent"] and axes[3]["halt_sent"] and axes[1]["stopped"])
        self.assertFalse(axes[2]["halt_sent"])
        self.assertEqual(self.drives[3].setpoints, 0)
        self.assertFalse(any(i == 0x607A for i, _, _ in self.drives[3].writes))
        self.drives[2].silent = False
        recovered = jobs.monitor(self.session, [1, 2, 3], jobs.split_refs(jobs.MONITOR_SOURCES), .2, 20)
        self.assertTrue(recovered["ok"], recovered.get("error"))
        self.assertEqual(recovered["commands_sent"], 0)

    def test_multi_move_m05_reports_timing_not_sync(self):
        result = run_job(self.session, "--can-ids", "1,2", "multi-move", "--plan", "1=q0+3000,q0",
                         "--plan", "2=q0-2000,q0", "--rounds", 2, "--total-timeout", 5, *WAIT, "--after", "stop")
        self.assertTrue(result["ok"], result.get("error"))
        self.assertEqual([a["completed_segments"] for a in result["axes"]], [4, 4])
        self.assertEqual(len(result["timing"]), 4)
        self.assertTrue(all(row["setpoint_spread_s"] is not None for row in result["timing"]))
        self.assertIn("not synchronized control", result["sync_note"])
        self.assertEqual(result["axes"][1]["segments"][0]["target"], 8000)

    def test_multi_move_fault_halts_every_axis(self):
        for drive in self.drives.values():
            drive.store("ProfileVelocity", 20000)
        self.drives[2].on_setpoint = lambda d: d.schedule_fault(0x2310, .02)
        result = run_job(self.session, "--can-ids", "1,2", "multi-move", "--point", "q0+50000", "--speed", 20000,
                         *WAIT[2:], "--after", "stop")
        self.assertFalse(result["ok"])
        self.assertEqual((result["failure"]["kind"], result["failure"]["can_id"]), ("fault", 2))
        self.assertTrue(all(a["halt_sent"] and a["stopped"] for a in result["stop"]["axes"]))
        self.assertEqual(result["axes"][0]["segments"][0]["result"], "aborted")
        self.assertTrue(self.drives[1].controls()[-1] & 0x100)

    def test_queue_finished_axis_fault_halts_every_axis(self):
        # S1: node 1 already finished its turn and faults while node 2 is moving.
        drives = self.drives
        drives[2].on_setpoint = lambda d: d.setpoints == 1 and drives[1].enter_fault(0x2310)
        result = run_job(self.session, "--can-ids", "1,2", "queue", "--point", "q0+2000", "--point", "q0:abs:0.2",
                         *WAIT, "--after", "preserve")
        self.assertFalse(result["ok"])
        self.assertEqual((result["failure"]["kind"], result["failure"]["can_id"]), ("fault", 1))
        self.assertEqual(result["stop"]["can_ids"], [2, 1])  # failing node halted last
        axes = {a["can_id"]: a for a in result["stop"]["axes"]}
        self.assertTrue(axes[2]["halt_sent"] and axes[2]["stopped"])
        self.assertTrue(drives[2].controls()[-1] & 0x100)
        self.assertEqual(drives[2].setpoints, 1)  # node 2's next segment never commanded

    def test_multi_move_finished_axis_fault_halts_every_axis(self):
        drives = self.drives
        drives[2].on_setpoint = lambda d: d.setpoints == 2 and drives[1].enter_fault(0x2310)
        result = run_job(self.session, "--can-ids", "1,2", "multi-move", "--plan", "1=q0+2000",
                         "--plan", "2=q0+2000:abs:0.15,q0:abs:0.2", *WAIT, "--after", "preserve")
        self.assertFalse(result["ok"])
        self.assertEqual((result["failure"]["kind"], result["failure"]["can_id"]), ("fault", 1))
        self.assertEqual(result["axes"][0]["segments"][0]["result"], "ok")  # node 1 had finished
        self.assertEqual(result["axes"][1]["segments"][-1]["result"], "aborted")
        self.assertTrue(result["stop"]["axes"][0]["halt_sent"])
        self.assertTrue(drives[2].controls()[-1] & 0x100)

    def test_queue_waiting_axis_disabled_stops_queue(self):
        # S1: a queued (enabled, not yet started) axis drops out of Operation enabled.
        drives = self.drives
        drives[1].on_setpoint = lambda d: d.setpoints == 1 and setattr(drives[2], "state", 0x40)
        result = run_job(self.session, "--can-ids", "1,2", "queue", "--point", "q0+2000", "--point", "q0",
                         *WAIT, "--after", "preserve")
        self.assertFalse(result["ok"])
        self.assertEqual((result["failure"]["kind"], result["failure"]["can_id"]), ("disabled", 2))
        self.assertEqual(drives[2].setpoints, 0)
        self.assertTrue(drives[1].controls()[-1] & 0x100)

    def test_multi_move_total_timeout_halts_every_axis(self):
        result = run_job(self.session, "--can-ids", "1,2", "multi-move", "--point", "q0+100000", "--speed", 20000,
                         *WAIT[2:], "--total-timeout", 0.05, "--after", "stop")
        self.assertFalse(result["ok"])
        self.assertEqual(result["failure"]["kind"], "total_timeout")
        self.assertEqual(sorted(a["can_id"] for a in result["stop"]["axes"]), [1, 2])
        self.assertTrue(result["stop"]["halt_sent"] and result["stop"]["stopped"])


class NoDeviceTests(unittest.TestCase):
    """J11: an empty bus answers nothing; results say so and no motion is commanded."""

    def setUp(self):
        self.bench = Bench().start()
        self.session = self.bench.session()
        self.tap = self.bench.bus()

    def tearDown(self):
        self.tap.shutdown()
        self.bench.close()

    def test_empty_bus_reports_nothing_found(self):
        scan = co.scan_nodes(self.session, [1, 2], .05)
        self.assertEqual((scan["responding_ids"], scan["unresponsive_ids"]), ([], [1, 2]))
        found = run_job(self.session, "--can-ids", "1,2", "identity", "--expect-count", 1)
        self.assertFalse(found["ok"])
        self.assertEqual((found["identified_count"], found["unresponsive_ids"]), (0, [1, 2]))
        watched = jobs.monitor(self.session, [1, 2], jobs.split_refs(jobs.MONITOR_SOURCES), .1, 20)
        self.assertFalse(watched["ok"])
        self.assertEqual(watched["commands_sent"], 0)
        self.assertEqual({e["can_id"] for e in watched["node_errors"]}, {1, 2})
        frames = []
        while (msg := self.tap.recv(.01)) is not None:
            frames.append(msg)
        self.assertTrue(frames)
        self.assertTrue(all(bytes(m.data)[0] in (0x40, 0x80) for m in frames))  # uploads and timeout aborts only


class CliAndApiTests(unittest.TestCase):
    def setUp(self):
        self.bench = Bench()
        self.drive = self.bench.add(3, position=1000, mode=1)
        self.bench.start()

    def tearDown(self):
        self.bench.close()

    def main(self, *argv):
        with patch.object(co, "make_bus", side_effect=lambda args: self.bench.bus()), \
                contextlib.redirect_stdout(io.StringIO()) as output:
            code = co.main(["--interface", "virtual", "--channel", "sim", "--timeout", "0.1", *[str(v) for v in argv]])
        return code, json.loads(output.getvalue().strip().splitlines()[-1])

    def test_cli_move_wait_monitor_and_fault_reset(self):
        code, result = self.main("--can-id", 3, "move-wait", "--target", 4000, *WAIT, "--after", "stop", *STOP)
        self.assertEqual(code, 0, result)
        self.assertTrue(result["stop"]["stopped"])
        code, result = self.main("--can-ids", "3", "monitor", "--seconds", 0.1, "--interval-ms", 20)
        self.assertEqual(code, 0, result)
        self.assertEqual(result["commands_sent"], 0)
        self.drive.enter_fault(0x7500)
        code, result = self.main("--can-id", 3, "fault-reset")
        self.assertEqual(code, 0, result)
        self.assertEqual(result["before"]["values"]["ErrorCode"], 0x7500)

    def test_j12_customer_program_through_public_api(self):
        session = jobs.connect(interface="virtual", channel="sim", can_id=3, bus=self.bench.bus(), timeout=.1,
                               stop_timeout=1, stop_stable_seconds=.05)
        try:
            state = jobs.read_state(session, 3)
            self.assertFalse(self.drive.writes)  # connecting and reading never write
            q0 = state["values"]["Pos"]
            wait = dict(speed=200000, position_window=5, stable_seconds=.03, wait_timeout=2)
            out = jobs.move_to(session, 3, 3000, relative=True, after="preserve", **wait)
            back = jobs.move_to(session, 3, q0, after="stop", **wait)
            with self.assertRaises(TypeError):
                jobs.move_to(session, 3, q0, **wait)  # end action has no default
            with tempfile.TemporaryDirectory(dir=Path(__file__).parent) as directory:
                log = Path(directory) / "j12.json"
                log.write_text(json.dumps({"state": state, "out": out, "back": back}, ensure_ascii=False),
                               encoding="utf-8")
                self.assertEqual(json.loads(log.read_text(encoding="utf-8"))["out"]["target"], q0 + 3000)
        finally:
            session.close()
        self.assertTrue(out["ok"] and back["ok"])
        self.assertTrue(back["stop"]["halt_sent"] and back["stop"]["stopped"])
        self.assertLessEqual(abs(back["actual"] - q0), 5)

    def test_virtual_backend_results_marked_simulated(self):
        # S6: --interface virtual output (stdout and --output file) carries explicit simulation marks.
        with tempfile.TemporaryDirectory(dir=Path(__file__).parent) as directory:
            path = Path(directory) / "j03.json"
            code, result = self.main("--can-id", 3, "move-wait", "--target", 4000, *WAIT, "--after", "stop", *STOP,
                                     "--output", path)
            saved = json.loads(path.read_text(encoding="utf-8"))
        self.assertEqual(code, 0, result)
        for item in (result, saved):
            self.assertIs(item["simulated"], True)
            self.assertEqual(item["interface"], "virtual")
            self.assertIn("simulated", item["simulation_note"])
        code, result = self.main("--can-ids", "3", "identity", "--expect-count", 1)
        self.assertEqual(code, 0, result)
        self.assertIs(result["simulated"], True)
        self.assertTrue(all(m["simulated"] is True for m in result["mapping"]))
        self.assertTrue(all(n["simulated"] is True for n in result["nodes"]))
        self.assertEqual(result["mapping"][0]["product_code"], 0x5003)
        self.assertEqual(result["mapping"][0]["product_code_hex"], "0x00005003")
        self.assertEqual(result["nodes"][0]["product_code_hex"], "0x00005003")
        code, result = self.main("--can-id", 3, "velocity-run", "--speed", 1000, "--run-seconds", 0.05,
                                 "--rest-seconds", 0, "--position-guard", 100000, "--after", "preserve")
        self.assertIs(result["simulated"], True)
        code, result = self.main("--can-id", 3, "state", "read", "Pos")
        self.assertIs(result["simulated"], True)

    def test_j12_public_api_call_log_saved(self):
        # F15: the public API keeps a call log on the session; save_log writes it (like EtherCAT Client).
        session = jobs.connect(interface="virtual", channel="sim", can_id=3, bus=self.bench.bus(), timeout=.1,
                               stop_timeout=1, stop_stable_seconds=.05)
        wait = dict(speed=200000, position_window=5, stable_seconds=.03, wait_timeout=2)
        try:
            state = jobs.read_state(session, 3)
            moved = jobs.move_to(session, 3, 3000, relative=True, after="stop", **wait)
            stopped = jobs.stop_axes(session, [3])
            with self.assertRaises(ValueError):
                jobs.move_to(session, 3, 0, after="later", **wait)
            for item in (state, moved, stopped):
                self.assertIs(item["simulated"], True)  # opened with interface="virtual"
            with tempfile.TemporaryDirectory(dir=Path(__file__).parent) as directory:
                path = Path(directory) / "logs" / "j12_log.json"
                saved = jobs.save_log(session, path)
                log = json.loads(Path(saved).read_text(encoding="utf-8"))
                with self.assertRaises(FileExistsError):
                    jobs.save_log(session, path)  # never overwrites evidence by default
                jobs.save_log(session, path, overwrite=True)
        finally:
            session.close()
        self.assertEqual([e["call"] for e in log], ["connect", "read_state", "move_to", "stop_axes", "move_to"])
        self.assertTrue(all("wall_time_s" in e and "monotonic_s" in e for e in log))
        self.assertEqual(log[0]["request"]["interface"], "virtual")
        self.assertEqual((log[2]["request"]["after"], log[2]["request"]["target"]), ("stop", 3000))
        self.assertTrue(log[2]["response"]["ok"])
        self.assertEqual(log[3]["request"]["can_ids"], [3])
        self.assertFalse(log[4]["response"]["ok"])
        self.assertIn("ValueError", log[4]["response"]["error"])
        self.assertTrue(moved["ok"] and stopped["ok"])

    def api_session(self):
        return jobs.connect(interface="virtual", channel="sim", can_id=3, bus=self.bench.bus(), timeout=.1,
                            stop_timeout=1, stop_stable_seconds=.05)

    def test_api_ctrl_c_reaches_caller_after_halt_and_log(self):
        # R2S1: Ctrl+C inside move_to -> Halt, standstill confirmed, call logged, then KeyboardInterrupt
        # (jobs.Interrupted with .result) reaches the caller: a customer loop stops, no next point.
        session = self.api_session()
        real_step, fired = jobs.Mover.step, []

        def step(mover):
            # Fire once the first point is inside its window (old target near: no stale_target refusal).
            if not fired and mover.arrival is not None and mover.arrival.window_since is not None:
                fired.append(mover.segment["target"])
                raise KeyboardInterrupt
            return real_step(mover)
        wait = dict(speed=200000, position_window=5, stable_seconds=.2, wait_timeout=2)
        done = []
        try:
            q0 = jobs.read_state(session, 3)["values"]["Pos"]
            with patch.object(jobs.Mover, "step", step), self.assertRaises(KeyboardInterrupt) as caught:
                for target in (q0 + 3000, q0 + 6000):  # customer program looping over points
                    done.append(jobs.move_to(session, 3, target, after="preserve", **wait))
        finally:
            session.close()
        self.assertEqual(fired, [q0 + 3000])
        self.assertEqual(done, [])
        self.assertEqual(self.drive.setpoints, 1)  # the second point was never commanded
        self.assertTrue(self.drive.controls()[-1] & 0x100)
        self.assertIsInstance(caught.exception, jobs.Interrupted)
        result = caught.exception.result
        self.assertFalse(result["ok"])
        self.assertTrue(result["cancelled"])
        self.assertEqual(result["failure"]["kind"], "cancelled")
        self.assertTrue(result["stop"]["halt_sent"] and result["stop"]["stopped"])
        self.assertIs(result["simulated"], True)
        calls = [e for e in session.api_log if e["call"] == "move_to"]
        self.assertEqual(len(calls), 1)
        self.assertEqual(calls[0]["request"]["target"], q0 + 3000)
        self.assertTrue(calls[0]["response"]["cancelled"])
        self.assertTrue(calls[0]["response"]["stop"]["halt_sent"] and calls[0]["response"]["stop"]["stopped"])

    def test_api_read_state_ctrl_c_reaches_caller(self):
        # R2S1 (guard): read_state never swallows Ctrl+C either; the call is logged first.
        session = self.api_session()
        try:
            with patch.object(session, "read", side_effect=KeyboardInterrupt), \
                    self.assertRaises(KeyboardInterrupt):
                jobs.read_state(session, 3)
        finally:
            session.close()
        self.assertEqual(session.api_log[-1]["call"], "read_state")
        self.assertIn("KeyboardInterrupt", session.api_log[-1]["response"]["error"])
        self.assertFalse(self.drive.writes)

    def test_cli_move_wait_ctrl_c_still_prints_result_exit_1(self):
        # R2S1: the CLI keeps printing the result JSON with exit code 1 (no exception escapes).
        with patch.object(jobs.Mover, "step", side_effect=KeyboardInterrupt):
            code, result = self.main("--can-id", 3, "move-wait", "--target", 4000, *WAIT, "--after", "stop", *STOP)
        self.assertEqual(code, 1, result)
        self.assertTrue(result["cancelled"])
        self.assertTrue(result["stop"]["halt_sent"] and result["stop"]["stopped"])

    def test_cli_stop_unconfirmed_or_undelivered_reports_error(self):
        # R2-6: the stop command says why ok=false, with the same wording as the jobs.
        self.drive.preset(0x27, 3, 0x0F)
        self.drive.store("Speed", 5000)
        self.drive.ignore_halt = True
        code, result = self.main("--can-id", 3, "stop", "--stop-timeout", 0.2, "--stop-stable-seconds", 0.05)
        self.assertEqual(code, 1, result)
        self.assertTrue(result["halt_sent"])
        self.assertFalse(result["stopped"])
        self.assertEqual(result["error"], "Halt sent, but node 3 was not confirmed stationary within 0.2 s")
        self.drive.silent = True
        code, result = self.main("--can-id", 3, "stop", "--stop-timeout", 0.2)
        self.assertEqual(code, 1, result)
        self.assertIs(result["halt_sent"], False)
        self.assertIs(result["stopped"], False)
        self.assertTrue(result["error"].startswith("Halt was not delivered to node 3"), result["error"])
        self.assertIs(result["simulated"], True)


if __name__ == "__main__":
    unittest.main()
