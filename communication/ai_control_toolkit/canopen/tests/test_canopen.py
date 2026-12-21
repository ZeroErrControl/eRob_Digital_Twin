"""In-memory CAN bus and a CANopen SDO server; never opens physical hardware."""
import contextlib
import ctypes
import io
import logging
from pathlib import Path
import sys
import time
import unittest
from types import SimpleNamespace
from unittest.mock import patch, Mock
import uuid
import json
import csv
import tempfile

import can
import canopen
from canopen.sdo.exceptions import SdoCommunicationError

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import zeroerr_canopen as co
from ecan_bus import Frame, Config, bundled_dll, resolve_dll

logging.getLogger("canopen").setLevel(logging.ERROR)


class PublicDictionaryTests(unittest.TestCase):
    def setUp(self):
        self.od = canopen.import_od(str(co.EDS))

    def test_aliases_all_public(self):
        for name in co.ALIASES:
            self.assertIsNotNone(co.resolve(self.od, name))

    def test_signed_speed(self):
        obj = co.resolve(self.od, "Speed")
        self.assertEqual(co.check_value(obj, -10000), b"\xf0\xd8\xff\xff")

    def test_read_only(self):
        with self.assertRaises(ValueError):
            co.check_value(co.resolve(self.od, "Pos"), 1)

    def test_scan_range(self):
        self.assertEqual(co.candidates("1-64"), list(range(1, 65)))
        with self.assertRaises(ValueError):
            co.candidates("0-128")

    def test_pdo_layout(self):
        layout = co.pdo_layout(self.od, co.DEFAULT_SOURCES.split(","))
        self.assertEqual([[v.index for v in g] for g in layout], [[0x6064, 0x606c], [0x6078, 0x6077, 0x6041]])

    def test_pdo_capacity(self):
        with self.assertRaises(ValueError):
            co.pdo_layout(self.od, ["Pos"] * 9)

    def test_explicit_completion(self):
        with contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
            co.parser().parse_args(["capture", "--seconds", "1"])
        self.assertEqual(co.parser().parse_args(["capture", "--seconds", "1", "--after", "stop"]).after, "stop")

    def test_gcan_public_structures(self):
        self.assertEqual(ctypes.sizeof(Frame), 24)
        self.assertEqual(ctypes.sizeof(Config), 16)

    def test_bundled_dll_architectures(self):
        for bits, machine in ((32, 0x14c), (64, 0x8664)):
            raw = bundled_dll(bits).read_bytes()
            offset = int.from_bytes(raw[0x3c:0x40], "little")
            self.assertEqual(raw[offset:offset+4], b"PE\0\0")
            self.assertEqual(int.from_bytes(raw[offset+4:offset+6], "little"), machine)

    def test_dll_override(self):
        with patch.dict(co.os.environ, {"ZEROERR_ECAN_DLL": "custom.dll"}):
            self.assertEqual(resolve_dll().name, "custom.dll")
            self.assertEqual(resolve_dll("explicit.dll").name, "explicit.dll")

    def test_windows_default_backend(self):
        args = SimpleNamespace(interface=None, channel=None, bitrate=1000000)
        with patch.object(co.sys, "platform", "win32"), patch.dict(co.os.environ, {}, clear=True):
            self.assertEqual(co.bus_options(args), {"interface": "ecan", "channel": 0, "bitrate": 1000000})

    def test_nan_duration(self):
        with self.assertRaises(Exception):
            co.positive("nan")

    def test_capture_failure_obeys_explicit_stop(self):
        session = Mock()
        session.args = SimpleNamespace(can_id=3)
        session.phase.side_effect = lambda _: contextlib.nullcontext()
        session.error_context.return_value = {"stage": "sampling", "can_id": 3}
        session.stop.return_value = {"stopped": True, "final_state": {"SpdActual": 0}}
        args = SimpleNamespace(sources="Pos", output=None, method="sdo", interval_ms=10, seconds=1, after="stop")
        cap = Mock()
        cap.begin.side_effect = lambda seconds: setattr(cap, "start", time.perf_counter())
        cap.sample.side_effect = OSError("disconnected")
        cap.data.finish.side_effect = lambda metadata, intervals: metadata
        with patch.object(co, "Capture", return_value=cap):
            result = co.timed_run(session, args)
        self.assertFalse(result["ok"])
        self.assertFalse(result["acquisition_completed"])
        self.assertIn("disconnected", result["error"])
        session.stop.assert_called_once()

    def test_pdo_interval_range_checked_before_access(self):
        session = co.Session.__new__(co.Session)
        for value in (0, 6554):
            with self.assertRaisesRegex(ValueError, "Inhibit Time"):
                session.configure_pdo(["Pos"], value)

    def test_discovery_multichannel_scope_and_continuation(self):
        args = co.parser().parse_args(["--interface", "ecan", "--channel", "0", "discover",
                                       "--device-indices", "0,1", "--channels", "0,1", "--candidates", "64-66"])
        sessions = [Mock() for _ in range(3)]
        with patch.object(co, "Session", side_effect=[OSError("adapter unavailable"), *sessions]), \
                patch.object(co, "scan_nodes", return_value={"scan_complete": True, "responding_ids": [65]}) as scan:
            result = co.discover(args)
        self.assertEqual(len(result["probes"]), 4)
        self.assertFalse(result["scan_complete"])
        self.assertTrue(result["ok"])
        self.assertEqual(scan.call_count, 3)
        self.assertEqual(result["probes"][-1]["scope"]["requested_ids"], [64, 65, 66])
        self.assertIn("--device-index", result["probes"][-1]["backend_args"])
        for session in sessions:
            session.close.assert_called_once()


class VirtualProtocolTests(unittest.TestCase):
    def setUp(self):
        channel = "public-canopen-test-" + uuid.uuid4().hex
        self.server = canopen.Network(bus=can.Bus(interface="virtual", channel=channel))
        self.local = canopen.LocalNode(3, str(co.EDS))
        self.server.add_node(self.local)
        for obj in co.variables(self.local.object_dictionary):
            if obj.default is None:
                self.local.set_data(obj.index, obj.subindex, obj.encode_raw(0))
        self.set("Statusword", 0x40)
        self.set("Pos", 123456)
        self.set("RatedCurrent", 10000)
        self.writes = []
        self.local.add_write_callback(self.on_write)
        self.server.connect()
        args = SimpleNamespace(can_id=3, timeout=.2)
        self.session = co.Session(args, bus=can.Bus(interface="virtual", channel=channel))
        self.tap = can.Bus(interface="virtual", channel=channel)

    def set(self, ref, value):
        obj = co.resolve(self.local.object_dictionary, ref)
        self.local.set_data(obj.index, obj.subindex, obj.encode_raw(value))

    def on_write(self, index, subindex, od, data):
        value = od.decode_raw(data)
        self.writes.append((index, subindex, value))
        if index == 0x6060:
            self.set("ModeDisplay", value)
        elif index == 0x6040:
            self.set("Statusword", {0: 0x40, 6: 0x21, 7: 0x23, 15: 0x27, 0x3f: 0x1027, 0x2f: 0x27}.get(value, 0x27))

    def tearDown(self):
        self.tap.shutdown()
        self.session.close()
        self.server.disconnect()

    def test_sdo_roundtrip_and_wire_frames(self):
        self.assertEqual(self.session.read("Pos"), 123456)
        self.assertEqual(self.session.write("Speed", -10000), -10000)
        frames = []
        while True:
            msg = self.tap.recv(.01)
            if msg is None:
                break
            frames.append((msg.arbitration_id, bytes(msg.data)))
        self.assertTrue(any(i == 0x603 and data[:4] == b"\x40\x64\x60\0" for i, data in frames))
        self.assertTrue(any(i == 0x603 and data == b"\x23\xff\x60\0\xf0\xd8\xff\xff" for i, data in frames))

    def test_velocity_state_machine(self):
        args = SimpleNamespace(mode="velocity", speed=-10000, accel=None, decel=None)
        self.session.motion(args)
        self.assertEqual(self.session.read("Speed"), -10000)
        controls = [v for idx, _, v in self.writes if idx == 0x6040]
        self.assertEqual(controls, [0, 6, 7, 15, 15])

    def test_current_units(self):
        args = SimpleNamespace(mode="current", ma=-250, accel=None, decel=None)
        self.session.motion(args)
        self.assertEqual(self.session.read("TargetTorque"), -25)

    def test_relative_position_and_edge(self):
        args = SimpleNamespace(mode="position", speed=10000, target=1000, relative=True, accel=None, decel=None)
        self.session.motion(args)
        self.assertEqual(self.session.read("TargetPosition"), 124456)
        self.assertIn((0x6040, 0, 0x3f), self.writes)

    def test_tpdo_mapping_and_capture(self):
        layout = self.session.configure_pdo(["Pos", "SpdActual", "Statusword"], 10)
        self.assertEqual(layout[0]["objects"], ["0x6064:0", "0x606C:0"])
        self.assertEqual(layout[0]["event_timer_ms"], 10)
        self.assertEqual(layout[0]["inhibit_time_100us"], 100)
        self.assertEqual(self.session.nmt_requested, "PRE-OPERATIONAL")
        self.assertEqual(self.session.read("0x1800:3"), 100)
        cap = co.Capture(self.session, ["Pos", "SpdActual"], "pdo")
        try:
            cap.subscribe()
            cap.begin(1)
            pdo = self.session.node.tpdo[1]
            self.server.send_message(pdo.cob_id, (123456).to_bytes(4, "little", signed=True) + (-10000).to_bytes(4, "little", signed=True))
            deadline = time.monotonic() + .5
            while cap.events.qsize() < 1 and time.monotonic() < deadline:
                time.sleep(.005)
            rows = []
            cap.data.output_batch = rows.extend
            cap.sample()
            self.assertEqual([r["value"] for r in rows], [123456, -10000])
            self.assertEqual(rows[0]["receive_timestamp_s"], rows[1]["receive_timestamp_s"])
        finally:
            cap.close()
            cap.close()

    def test_subscription_precedes_operational_and_motion(self):
        order = []
        subscribe = co.Capture.subscribe
        set_nmt = self.session.set_nmt
        motion = self.session.motion
        def subscribed(cap):
            self.assertEqual(self.session.nmt_requested, "PRE-OPERATIONAL")
            subscribe(cap)
            order.append("subscribed")
        def nmt(state):
            order.append(state)
            set_nmt(state)
        def move(args):
            order.append("motion")
            motion(args)
        with tempfile.TemporaryDirectory(dir=Path(__file__).parent) as directory:
            args = co.parser().parse_args(["--can-id", "3", "motion", "velocity", "--speed", "1000",
                "--seconds", ".03", "--method", "pdo", "--configure-pdo", "--sources", "Pos,SpdActual",
                "--output", str(Path(directory) / "run.csv"), "--after", "preserve"])
            with patch.object(co.Capture, "subscribe", subscribed), patch.object(self.session, "set_nmt", nmt), \
                    patch.object(self.session, "motion", move):
                result = co.timed_run(self.session, args, motion=True)
            self.assertTrue(result["ok"])
            self.assertTrue(result["acquisition_completed"])
            self.assertFalse(result["capture_complete"])
            self.assertTrue(Path(result["output"]).name.endswith(".partial.csv"))
        self.assertLess(order.index("subscribed"), order.index("OPERATIONAL"))
        self.assertLess(order.index("OPERATIONAL"), order.index("motion"))

    def test_short_sdo_reply_does_not_abort_other_nodes(self):
        self.set("VendorId", 0x5a65726f)
        self.server.subscribe(0x604, lambda can_id, data, timestamp: self.server.send_message(0x584, b"\x43\x18"))
        result = co.scan_nodes(self.session, [4, 3], .1)
        self.assertTrue(result["scan_complete"])
        self.assertEqual(result["responding_ids"], [3])
        err = result["errors"][0]
        self.assertEqual((err["stage"], err["can_id"], err["object"]), ("discovery", 4, "0x1018:1"))
        self.assertEqual(err["last_sdo_response"]["length"], 2)

    def test_sdo_timeout_context_contains_stage_node_object_and_state(self):
        self.session.read("Statusword")
        node = self.session.get_node(4)
        node.sdo.RESPONSE_TIMEOUT = .01
        with self.assertRaises(SdoCommunicationError) as caught:
            with self.session.phase("pdo_subscription"):
                node.sdo.upload(0x1800, 1)
        ctx = caught.exception.context
        self.assertEqual((ctx["stage"], ctx["can_id"], ctx["object"]), ("pdo_subscription", 4, "0x1800:1"))
        self.assertEqual(ctx["current_state"]["last_observed"]["0x6041:0"]["value"], 0x40)

    def test_halt_ack_is_not_stopped(self):
        self.set("SpdActual", 500)
        self.session.args.stop_timeout = .06
        self.session.args.stop_stable_seconds = .02
        result = self.session.stop()
        self.assertTrue(result["halt_sent"])
        self.assertFalse(result["stopped"])
        self.assertEqual(result["final_state"]["SpdActual"], 500)

    def test_interrupt_retains_partial_files_and_metadata(self):
        with tempfile.TemporaryDirectory(dir=Path(__file__).parent) as directory:
            args = co.parser().parse_args(["--can-id", "3", "capture", "--sources", "Pos", "--seconds", "10",
                "--output", str(Path(directory) / "run10s.csv"), "--after", "preserve"])
            with patch.object(self.session, "fault_check", side_effect=KeyboardInterrupt):
                result = co.timed_run(self.session, args)
            self.assertFalse(result["ok"])
            self.assertFalse(result["capture_complete"])
            self.assertFalse((Path(directory) / "run10s.csv").exists())
            self.assertTrue(Path(result["output"]).exists())
            meta = json.loads(Path(result["metadata_output"]).read_text(encoding="utf-8"))
            self.assertEqual(meta["rated_current_mA"], 10000)
            self.assertIn("KeyboardInterrupt", meta["error"])

    def test_completion_stop_and_preserve(self):
        self.set("Statusword", 0x27)
        self.set("ModeDisplay", 3)
        for after in ("preserve", "stop"):
            args = SimpleNamespace(mode="velocity", speed=10000, accel=None, decel=None, seconds=.03,
                sources="Pos", output=None, method="sdo", interval_ms=10, after=after, configure_pdo=False)
            co.timed_run(self.session, args, motion=True)
            self.assertEqual(bool(self.session.read("Controlword") & 0x100), after == "stop")

    def test_disconnect_no_motion_command(self):
        self.set("Statusword", 0x27)
        self.set("Speed", 10000)
        self.session.close()
        self.assertFalse(any(idx == 0x6040 for idx, _, _ in self.writes))
        self.session.close = lambda: None

    def test_unknown_node_times_out(self):
        node = self.session.get_node(4)
        node.sdo.RESPONSE_TIMEOUT = .02
        with self.assertRaises(canopen.SdoCommunicationError):
            node.sdo.upload(0x1018, 1)


class SimulationMarkTests(unittest.TestCase):
    """S6: results produced by the offline simulator (--interface virtual) say so explicitly."""

    def main(self, *argv):
        with contextlib.redirect_stdout(io.StringIO()) as output:
            code = co.main(["--interface", "virtual", *argv])
        return code, json.loads(output.getvalue().strip().splitlines()[-1])

    def test_virtual_identity_and_discover_marked_simulated(self):
        code, result = self.main("--channel", "1,2", "--timeout", "0.2", "--can-ids", "1,2", "identity",
                                 "--expect-count", "2")
        self.assertEqual(code, 0, result)
        self.assertIs(result["simulated"], True)
        self.assertEqual(result["interface"], "virtual")
        self.assertIn("simulated", result["simulation_note"])
        for row in result["mapping"] + result["nodes"]:
            self.assertIs(row["simulated"], True)
            self.assertEqual(row["product_code_hex"], f"0x{row['product_code']:08X}")
        code, result = self.main("--channel", "empty", "discover", "--candidates", "1-2")
        self.assertIs(result["simulated"], True)
        self.assertEqual(result["responding_ids"], [])

    def test_real_backend_error_not_marked(self):
        with patch.object(co, "make_bus", side_effect=OSError("adapter unavailable")), \
                contextlib.redirect_stdout(io.StringIO()) as output:
            co.main(["--interface", "ecan", "--channel", "0", "--can-id", "1", "state", "read", "Pos"])
        self.assertNotIn("simulated", json.loads(output.getvalue()))


class HelpTextTests(unittest.TestCase):
    """R2-3: canopen --help names the offline simulator and the --channel syntax (SKILL: follow --help)."""

    def option(self, name):
        return next(a for a in co.parser()._actions if name in a.option_strings)

    def test_interface_and_channel_help_cover_virtual(self):
        self.assertIn("virtual (offline simulation; results carry simulated)", self.option("--interface").help)
        channel = self.option("--channel").help or ""
        for token in ("ecan", "gcan212", "IP:port", "virtual", "empty", "1,2", ";lost=", ";fault=", ";trip=",
                      ";pos=", "virtual_drive.py"):
            self.assertIn(token, channel)
        text = co.parser().format_help()  # also proves the help strings format (no stray %)
        self.assertIn("--channel", text)
        self.assertIn("virtual_drive.py", text)


if __name__ == "__main__":
    unittest.main()
