"""Offline simulated drives (``--interface virtual``); no adapter, network card or hardware is opened."""
import contextlib
import io
import json
import logging
from pathlib import Path
import struct
import sys
import tempfile
import threading
import time
import unittest
import uuid

import can
import canopen
from canopen.sdo.exceptions import SdoAbortedError, SdoCommunicationError

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import zeroerr_canopen as co
import virtual_drive as vd

logging.getLogger("canopen").setLevel(logging.ERROR)
logging.getLogger("can").setLevel(logging.ERROR)

FAST = ["--accel", "400000", "--decel", "400000"]


def run(*argv):
    """Run the real command line against the simulator; return (exit code, last JSON, all JSON lines)."""
    out = io.StringIO()
    with contextlib.redirect_stdout(out):
        code = co.main(["--interface", "virtual", *argv])
    lines = [json.loads(line) for line in out.getvalue().splitlines() if line.strip()]
    return code, lines[-1], lines


def rows(result):
    return {row["ref"]: row["value"] for row in result["rows"]}


class NoThreadLeak(unittest.TestCase):
    def setUp(self):
        self.threads_before = set(threading.enumerate())

    def tearDown(self):
        leftover = [t.name for t in threading.enumerate() if t not in self.threads_before and t.is_alive()]
        self.assertEqual(leftover, [], "No threads may remain after shutting down the simulated bus")


class ChannelSyntaxTests(unittest.TestCase):
    def test_nodes_and_options(self):
        spec = vd.parse_channel("1,3-4;lost=3@1.5;fault=1:0x7500:persist;trip=4:0x2310@0.8;pos=1:-5;share=a.b")
        self.assertEqual(spec.nodes, [1, 3, 4])
        self.assertEqual(spec.lost, {3: 1.5})
        self.assertEqual(spec.faults, {1: (0x7500, True)})
        self.assertEqual(spec.trips, {4: (0x2310, 0.8)})
        self.assertEqual(spec.positions, {1: -5})
        self.assertEqual(spec.share, "a.b")
        self.assertEqual(vd.parse_channel("empty").nodes, [])
        self.assertEqual(vd.parse_channel("1,2;lost=2").lost, {2: 0.0})

    def test_rejects_bad_channels(self):
        for text in ("", "0", "128", "x", "1;lost=2", "1;fault=1", "1;fault=1:0x7500:later",
                     "1;trip=1:0x2310", "1;color=red", "1;share=a b", "1;rated_ma=0"):
            with self.subTest(text=text), self.assertRaises(ValueError):
                vd.parse_channel(text)

    def test_lost_window_syntax(self):
        spec = vd.parse_channel("1,2,3;lost=2@1-6,3@0.5")
        self.assertEqual(spec.lost, {2: 1.0, 3: 0.5})
        self.assertEqual(spec.lost_until, {2: 6.0})           # 3 stays lost; 2 answers again from 6 s
        spec = vd.parse_channel("1,2;lost=2@0-0.25")
        self.assertEqual((spec.lost, spec.lost_until), ({2: 0.0}, {2: 0.25}))
        spec = vd.parse_channel("1,2;lost=2@1-3;lost=2@5")      # last entry wins, window included
        self.assertEqual((spec.lost, spec.lost_until), ({2: 5.0}, {}))
        for text in ("1,2;lost=2@6-1", "1,2;lost=2@1-1", "1,2;lost=2@1-", "1,2;lost=2@-6",
                     "1,2;lost=2@1-x", "1,2;lost=2@1-6-9", "1,2;lost=2@1-inf"):
            with self.subTest(text=text), self.assertRaises(ValueError):
                vd.parse_channel(text)

    def test_bad_channel_is_an_adapter_open_error(self):
        code, result, _ = run("--channel", "1;lost=9", "--can-id", "1", "state", "read", "Statusword")
        self.assertEqual(code, 1)
        self.assertEqual(result["stage"], "adapter_open")
        self.assertIn("not in simulated node list", result["error"])


class CommandLineFlowTests(NoThreadLeak):
    """Full zeroerr_canopen.main() flows with existing commands only."""

    def setUp(self):
        super().setUp()
        self.share = "t" + uuid.uuid4().hex[:12]
        self.addCleanup(vd.release_shared, self.share)

    def test_empty_bus_discovery(self):
        code, result, _ = run("--channel", "empty", "discover", "--candidates", "1-3", "--probe-timeout", ".05")
        self.assertEqual(code, 0)
        self.assertTrue(result["ok"])            # ok = scan completed, not "a device answered"
        self.assertTrue(result["scan_complete"])
        self.assertEqual(result["responding_ids"], [])
        self.assertEqual(result["nodes"], [])
        self.assertEqual(result["errors"], [])
        self.assertEqual(result["probes"][0]["unresponsive_ids"], [1, 2, 3])

    def test_discover_and_state_read_identity(self):
        code, result, _ = run("--channel", "1", "discover", "--candidates", "1-2", "--probe-timeout", ".05")
        self.assertEqual((code, result["responding_ids"]), (0, [1]))
        self.assertEqual(result["nodes"][0], {"can_id": 1, "vendor_id": 0x5A65726F, "zeroerr": True})
        self.assertEqual(result["probes"][0]["unresponsive_ids"], [2])
        code, result, _ = run("--channel", "1", "--can-id", "1", "state", "read", "VendorId", "ProductCode",
                              "RevisionNumber", "DeviceType", "Statusword", "ErrorCode", "ModeDisplay", "Pos")
        self.assertEqual(code, 0, result)
        values = rows(result)
        self.assertEqual(values["ProductCode"].to_bytes(4, "big"), b"VIRT")   # marked as simulated
        self.assertEqual(values["RevisionNumber"].to_bytes(4, "big"), b"SIM1")
        self.assertEqual(values["DeviceType"], 0x420192)                     # public EDS default
        self.assertEqual(values["Statusword"] & 0x6F, 0x40)                  # Switch on disabled
        self.assertEqual((values["ErrorCode"], values["ModeDisplay"], values["Pos"]), (0, 0, 0))

    def test_state_write_and_drive_rejections(self):
        code, result, _ = run("--channel", "1", "--can-id", "1", "state", "write", "ProfileVelocity=12345")
        self.assertEqual(code, 0, result)
        self.assertEqual(result["rows"], [{"ref": "ProfileVelocity", "before": 10000, "after": 12345}])
        code, result, _ = run("--channel", "1", "--can-id", "1", "state", "write", "OperationMode=8")
        self.assertEqual(code, 1)
        self.assertIn("SdoAbortedError", result["error"])
        self.assertIn("0x06090030", result["error"])

    def test_relative_position_then_halt(self):
        code, result, _ = run("--channel", "1;pos=1:1000", "--can-id", "1", "motion", "position", "--relative",
                              "--target", "5000", "--speed", "20000", *FAST, "--seconds", ".5", "--after", "stop")
        self.assertEqual(code, 0, result)
        self.assertTrue(result["ok"])
        self.assertTrue(result["stop"]["halt_sent"])
        self.assertTrue(result["stop"]["stopped"])
        final = result["final_state"]
        self.assertEqual((final["Pos"], final["SpdActual"], final["ModeDisplay"]), (6000, 0, 1))
        self.assertEqual(final["Statusword"] & 0x6F, 0x27)   # Halt stops but keeps the drive enabled
        self.assertTrue(final["Statusword"] & 0x400)

    def test_velocity_one_second_then_halt(self):
        code, result, _ = run("--channel", f"1;share={self.share}", "--can-id", "1", "motion", "velocity",
                              "--speed", "3000", *FAST, "--seconds", "1", "--after", "stop")
        self.assertEqual(code, 0, result)
        self.assertTrue(result["stop"]["halt_sent"])
        self.assertTrue(result["stop"]["stopped"])
        self.assertGreater(result["final_state"]["Pos"], 2500)
        self.assertLess(result["final_state"]["Pos"], 4500)
        self.assertEqual(result["final_state"]["SpdActual"], 0)
        node = vd.shared_snapshot(self.share)["nodes"][1]
        self.assertEqual((node["cia402"], node["halt"], node["velocity"]), ("OPERATION ENABLED", True, 0))

    def test_current_mode_uses_simulated_rated_current(self):
        code, result, _ = run("--channel", "1;rated_ma=2000", "--can-id", "1", "motion", "current", "--ma", "100",
                              *FAST, "--seconds", ".3", "--after", "stop")
        self.assertEqual(code, 0, result)
        self.assertTrue(result["stop"]["stopped"])
        self.assertEqual(result["final_state"]["ModeDisplay"], 4)

    def test_lost_node_times_out_with_node_id(self):
        channel = "1,2;lost=2"
        code, result, _ = run("--channel", channel, "--can-id", "2", "--timeout", ".1", "state", "read", "Statusword")
        self.assertEqual(code, 1)
        self.assertFalse(result["ok"])
        self.assertEqual(result["can_id"], 2)
        self.assertEqual(result["object"], "0x6041:0")
        self.assertIn("SdoCommunicationError", result["error"])
        self.assertIsNone(result["last_sdo_response"])
        code, result, _ = run("--channel", channel, "--can-id", "1", "state", "read", "Statusword")
        self.assertEqual(code, 0, result)
        self.assertEqual(rows(result)["Statusword"] & 0x6F, 0x40)
        code, result, _ = run("--channel", channel, "discover", "--candidates", "1-2", "--probe-timeout", ".05")
        self.assertEqual((result["responding_ids"], result["probes"][0]["unresponsive_ids"]), ([1], [2]))

    def test_fault_injection_then_fault_reset(self):
        channel = f"1;fault=1:0x7500;share={self.share}"
        code, result, _ = run("--channel", channel, "--can-id", "1", "state", "read",
                              "Statusword", "ErrorCode", "ErrorRegister")
        values = rows(result)
        self.assertEqual(values["Statusword"] & 0x4F, 0x08)
        self.assertEqual(values["ErrorCode"], 0x7500)
        self.assertTrue(values["ErrorRegister"] & 1)
        code, result, _ = run("--channel", channel, "--can-id", "1", "motion", "velocity", "--speed", "100",
                              "--seconds", ".2", "--after", "stop")
        self.assertEqual(code, 1)
        self.assertIn("0x7500", result["error"])
        self.assertEqual(vd.shared_snapshot(self.share)["nodes"][1]["cia402"], "FAULT")  # never enabled
        code, result, _ = run("--channel", channel, "--can-id", "1", "fault-reset")
        self.assertEqual(code, 0, result)
        code, result, _ = run("--channel", channel, "--can-id", "1", "state", "read", "Statusword", "ErrorCode")
        values = rows(result)
        self.assertEqual((values["Statusword"] & 0x6F, values["ErrorCode"]), (0x40, 0))

    def test_reconnect_keeps_motion_until_explicit_stop(self):
        channel = f"1;share={self.share}"
        code, result, _ = run("--channel", channel, "--can-id", "1", "motion", "velocity", "--speed", "2000",
                              *FAST, "--seconds", ".2", "--after", "preserve")
        self.assertEqual(code, 0, result)
        self.assertEqual(result["final_state"]["SpdActual"], 2000)
        node = vd.shared_snapshot(self.share)["nodes"][1]
        self.assertEqual((node["cia402"], node["velocity"]), ("OPERATION ENABLED", 2000))
        code, result, _ = run("--channel", channel, "--can-id", "1", "stop")
        self.assertEqual(code, 0, result)
        self.assertTrue(result["halt_sent"])
        self.assertTrue(result["stopped"])
        code, result, _ = run("--channel", channel, "--can-id", "1", "disable")
        self.assertEqual(code, 0, result)
        code, result, _ = run("--channel", channel, "--can-id", "1", "state", "read", "Statusword", "SpdActual")
        values = rows(result)
        self.assertEqual((values["Statusword"] & 0x6F, values["SpdActual"]), (0x40, 0))  # no auto re-enable

    def test_fault_during_motion_reports_and_stops(self):
        channel = f"1;trip=1:0x2310@0.8;share={self.share}"
        code, result, _ = run("--channel", channel, "--can-id", "1", "motion", "velocity", "--speed", "2000",
                              *FAST, "--seconds", "3", "--after", "preserve")
        self.assertEqual(code, 1)
        self.assertFalse(result["ok"])
        self.assertIn("0x2310", result["error"])
        # Error ends the job with Halt even though --after preserve was given; both results are reported.
        self.assertTrue(result["stop"]["halt_sent"])
        self.assertTrue(result["stop"]["stopped"])
        self.assertLess(result["observed_window_s"], 2)
        node = vd.shared_snapshot(self.share)["nodes"][1]
        self.assertEqual((node["cia402"], node["velocity"], node["error_code"]), ("FAULT", 0, 0x2310))

    def test_capture_sdo(self):
        code, result, lines = run("--channel", "1;pos=1:42", "--can-id", "1", "capture", "--method", "sdo",
                                  "--sources", "Pos,Statusword,CurrentActual", "--interval-ms", "20",
                                  "--seconds", ".3", "--after", "preserve")
        self.assertEqual(code, 0, result)
        samples = lines[:-1]
        self.assertGreater(len(samples), 5)
        self.assertTrue(all(row["method"] == "sdo" for row in samples))
        self.assertEqual({row["value"] for row in samples if row["name"] == "Pos"}, {42})
        self.assertEqual(result["rated_current_mA"], vd.DEFAULT_RATED_MA)
        self.assertTrue(result["acquisition_completed"])

    def test_motion_with_tpdo_capture(self):
        with tempfile.TemporaryDirectory() as directory:
            code, result, _ = run("--channel", "1", "--can-id", "1", "motion", "velocity", "--speed", "1000", *FAST,
                                  "--seconds", ".5", "--method", "pdo", "--configure-pdo", "--sources", "Pos,SpdActual",
                                  "--interval-ms", "10", "--output", str(Path(directory) / "run.csv"), "--after", "stop")
        self.assertEqual(code, 0, result)
        first = result["pdo_configuration"][0]
        self.assertEqual((first["objects"], first["event_timer_ms"], first["inhibit_time_100us"]),
                         (["0x6064:0", "0x606C:0"], 10, 100))
        self.assertFalse(result["pdo_configuration"][1]["enabled"])
        self.assertGreater(result["quality"]["channels"]["0x6064:0"]["samples"], 30)
        self.assertTrue(result["stop"]["stopped"])


class ProtocolTests(NoThreadLeak):
    """CiA301/CiA402 behaviour seen through canopen plus a second (sniffer) port on the same segment."""

    def setUp(self):
        super().setUp()
        self.share = "p" + uuid.uuid4().hex[:12]
        channel = f"1,2,3;fault=2:0x3210:persist,3:0x2310;share={self.share}"
        self.bus = vd.open_virtual_bus(channel)
        self.sniffer = vd.open_virtual_bus(channel)
        self.network = canopen.Network(bus=self.bus)
        self.network.connect()
        self.node = self.network.add_node(1, str(co.EDS))
        self.node.sdo.RESPONSE_TIMEOUT = .2

    def tearDown(self):
        # Close before the thread-leak check in super().tearDown(); addCleanup would run too late.
        self.network.disconnect()
        self.sniffer.shutdown()
        vd.release_shared(self.share)
        super().tearDown()

    def read(self, ref, node=None):
        node = node or self.node
        obj = co.resolve(node.object_dictionary, ref)
        return obj.decode_raw(node.sdo.upload(obj.index, obj.subindex))

    def write(self, ref, value, node=None):
        node = node or self.node
        obj = co.resolve(node.object_dictionary, ref)
        node.sdo.download(obj.index, obj.subindex, obj.encode_raw(value))

    def wait(self, predicate, seconds=2.0):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            if predicate():
                return
            time.sleep(.005)
        self.fail("Timed out waiting for simulated drive state")

    def sniff(self, seconds, cob=None):
        frames, end = [], time.monotonic() + seconds
        while time.monotonic() < end:
            msg = self.sniffer.recv(.02)
            if msg is not None and (cob is None or msg.arbitration_id == cob):
                frames.append(msg)
        return frames

    def drain(self):
        while self.sniffer.recv(0) is not None:
            pass

    def enable(self, mode):
        self.write("OperationMode", mode)
        for command, state in ((6, 0x21), (7, 0x23), (15, 0x27)):
            self.write("Controlword", command)
            self.assertEqual(self.read("Statusword") & 0x6F, state)

    def abort_code(self, call):
        with self.assertRaises(SdoAbortedError) as caught:
            call()
        return caught.exception.code

    def test_sdo_aborts_and_segmented_download(self):
        self.assertEqual(self.abort_code(lambda: self.node.sdo.upload(0x2FFF, 0)), 0x06020000)
        self.assertEqual(self.abort_code(lambda: self.node.sdo.upload(0x1018, 9)), 0x06090011)
        self.assertEqual(self.abort_code(lambda: self.node.sdo.download(0x6041, 0, b"\0\0")), 0x06010002)
        self.assertEqual(self.abort_code(lambda: self.node.sdo.download(0x6040, 0, b"\0\0\0\0")), 0x06070012)
        self.assertEqual(self.abort_code(lambda: self.write("OperationMode", 8)), 0x06090030)
        self.assertEqual(self.abort_code(lambda: self.write("0x6085", 0)), 0x06090032)
        self.node.sdo.download(0x6081, 0, struct.pack("<I", 4321), force_segment=True)
        self.assertEqual(self.read("ProfileVelocity"), 4321)

    def test_cia402_state_machine(self):
        self.write("Controlword", 15)                     # not valid from Switch on disabled
        self.assertEqual(self.read("Statusword") & 0x6F, 0x40)
        self.enable(3)
        self.write("Controlword", 7)                      # disable operation
        self.assertEqual(self.read("Statusword") & 0x6F, 0x23)
        self.write("Controlword", 15)
        self.write("Controlword", 0x0B)                   # quick stop, then Switch on disabled
        self.wait(lambda: self.read("Statusword") & 0x6F == 0x40)
        self.enable(3)
        self.write("Controlword", 0)                      # disable voltage
        self.assertEqual(self.read("Statusword") & 0x6F, 0x40)

    def test_profile_position_handshake_relative_and_halt(self):
        for ref, value in (("ProfileVelocity", 100000), ("Accel", 2000000), ("Decel", 2000000)):
            self.write(ref, value)
        self.enable(1)
        self.write("TargetPosition", 100)
        self.write("Controlword", 0x1F)                   # bit4 rising edge: take the set-point
        self.assertTrue(self.read("Statusword") & 0x1000)
        self.write("Controlword", 0x0F)
        self.assertFalse(self.read("Statusword") & 0x1000)
        self.wait(lambda: self.read("Statusword") & 0x400)
        self.assertEqual(self.read("Pos"), 100)
        self.write("TargetPosition", 50)
        # bit6 (relative) is "not supported" in manual V1.10 Table 5-9 and Section 5.6.1 note: the simulator ignores it,
        # so 50 is an absolute target (was 100 + 50 = 150 before finding V1).
        self.write("Controlword", 0x5F)
        self.write("Controlword", 0x4F)
        self.wait(lambda: self.read("Statusword") & 0x400 and self.read("Pos") == 50)
        self.write("TargetPosition", 30000)
        self.write("Controlword", 0x1F)
        self.write("Controlword", 0x0F)
        self.wait(lambda: self.read("SpdActual") > 0)
        self.write("Controlword", 0x10F)                  # Halt: decelerate, stay enabled
        self.wait(lambda: self.read("SpdActual") == 0 and self.read("Statusword") & 0x400)
        halted = self.read("Pos")
        self.assertLess(halted, 30000)
        self.assertEqual(self.read("Statusword") & 0x6F, 0x27)
        self.write("Controlword", 0x0F)                   # release Halt: continue to the target
        self.wait(lambda: self.read("Pos") == 30000 and self.read("Statusword") & 0x400)

    def fast_pp(self, velocity=100000):
        for ref, value in (("ProfileVelocity", velocity), ("Accel", 2000000), ("Decel", 2000000)):
            self.write(ref, value)
        self.enable(1)

    def test_pp_bit6_relative_is_ignored(self):
        # Finding V1: manual V1.10 Table 5-9 "Bit6=1: relative motion (not supported)", Section 5.6.1 "Note: relative position commands are not currently supported".
        self.fast_pp()
        self.write("TargetPosition", 100)
        self.write("Controlword", 0x3F)
        self.write("Controlword", 0x2F)
        self.wait(lambda: self.read("Statusword") & 0x400 and self.read("Pos") == 100)
        for word, target in ((0x7F, 40), (0x5F, -30)):   # bit6 with and without bit5
            self.write("TargetPosition", target)
            self.write("Controlword", word)
            self.assertTrue(self.read("Statusword") & 0x1000)
            self.write("Controlword", word & ~0x10)
            self.wait(lambda: self.read("Statusword") & 0x400 and self.read("Pos") == target)
            self.assertEqual(self.read("0x6062"), target)                  # demand = absolute target

    def test_pp_setpoint_handshake_bit12(self):
        # Finding E6 check, manual V1.10 §5.6.1 steps 3)-5) (immediate update, bit5=1).
        self.fast_pp()
        self.assertFalse(self.read("Statusword") & 0x1000)                 # bit12=0: ready for a set-point
        self.write("TargetPosition", 100)
        self.write("Controlword", 0x3F)                                    # bit4 rising edge with bit12=0
        self.assertTrue(self.read("Statusword") & 0x1000)                  # accepted: bit12 0 -> 1
        self.write("TargetPosition", 500)
        self.write("Controlword", 0x3F)                                    # bit4 still 1: no edge, not taken
        self.wait(lambda: self.read("Statusword") & 0x400)
        self.assertEqual(self.read("Pos"), 100)
        self.assertTrue(self.read("Statusword") & 0x1000)                  # held while bit4 stays 1
        self.write("Controlword", 0x2F)                                    # release bit4
        status = self.read("Statusword")
        self.assertFalse(status & 0x1000)                                  # bit12 always cleared
        self.assertTrue(status & 0x400)                                    # releasing bit4 starts nothing
        self.assertEqual(self.read("Pos"), 100)
        self.write("Controlword", 0x3F)                                    # new rising edge takes 500
        self.assertTrue(self.read("Statusword") & 0x1000)
        self.write("Controlword", 0x2F)
        self.wait(lambda: self.read("Statusword") & 0x400 and self.read("Pos") == 500)
        # Immediate update: a new set-point interrupts the running one; it ends at the new target.
        self.write("ProfileVelocity", 2000)
        self.write("TargetPosition", 100000)
        self.write("Controlword", 0x3F)
        self.write("Controlword", 0x2F)
        self.wait(lambda: self.read("SpdActual") > 0)
        self.write("TargetPosition", 400)
        self.write("Controlword", 0x3F)
        self.assertTrue(self.read("Statusword") & 0x1000)
        self.write("Controlword", 0x2F)
        self.wait(lambda: self.read("Statusword") & 0x400 and self.read("Pos") == 400)
        self.write("Controlword", 0x3F)                                    # bit12 only in Operation enabled
        self.write("Controlword", 0x27)                                    # disable operation (bit4 still 1)
        self.assertEqual(self.read("Statusword") & 0x106F, 0x23)

    def test_velocity_and_torque_models(self):
        self.write("Accel", 1000000)
        self.write("Decel", 1000000)
        self.enable(3)
        self.assertTrue(self.read("Statusword") & 0x1000)      # PV bit12: speed is zero
        self.write("Speed", -5000)
        self.wait(lambda: self.read("SpdActual") == -5000 and self.read("Statusword") & 0x400)
        self.assertFalse(self.read("Statusword") & 0x1000)
        before = self.read("Pos")
        time.sleep(.05)
        self.assertLess(self.read("Pos"), before)
        self.write("Controlword", 0)
        self.enable(4)
        self.write("TargetTorque", 50)
        self.wait(lambda: self.read("TorqueActual") == 50 and self.read("CurrentActual") == 50)
        self.wait(lambda: self.read("SpdActual") > 1000)

    def test_faults_emcy_and_persistence(self):
        node2 = self.network.add_node(2, str(co.EDS))
        node3 = self.network.add_node(3, str(co.EDS))
        self.assertEqual(self.read("Statusword", node2) & 0x4F, 0x08)
        self.assertEqual((self.read("ErrorCode", node2), self.read("ErrorRegister", node2)), (0x3210, 0x05))
        self.write("Controlword", 0x80, node2)
        self.assertEqual(self.read("ErrorCode", node2), 0x3210)          # persistent cause: reset fails
        self.assertEqual(self.read("0x1003:0", node2), 1)
        self.drain()
        self.write("Controlword", 0x80, node3)
        self.assertEqual(self.read("Statusword", node3) & 0x6F, 0x40)
        emcy = self.sniff(.05, 0x83)
        self.assertEqual(bytes(emcy[0].data), bytes(8))                  # EMCY 0x0000: error reset

    def test_nmt_tpdo_timing_and_mapping_rules(self):
        tpdo = self.node.sdo
        self.assertEqual(self.abort_code(lambda: setattr(tpdo[0x1A00][0], "raw", 0)), 0x06010000)
        self.assertEqual(self.abort_code(lambda: setattr(tpdo[0x1800][1], "raw", 0x182)), 0x06090030)
        tpdo[0x1800][1].raw = 0x80000181
        tpdo[0x1A00][0].raw = 0
        self.assertEqual(self.abort_code(lambda: setattr(tpdo[0x1A00][1], "raw", 0x10180120)), 0x06040041)
        tpdo[0x1A00][1].raw = 0x60640020
        tpdo[0x1A00][0].raw = 1
        tpdo[0x1800][2].raw = 255
        tpdo[0x1800][3].raw = 100
        tpdo[0x1800][5].raw = 10
        tpdo[0x1800][1].raw = 0x181
        self.drain()
        self.assertEqual(self.sniff(.08, 0x181), [])                     # Pre-operational: no PDO
        self.node.nmt.state = "OPERATIONAL"
        frames = self.sniff(.3, 0x181)
        self.assertTrue(25 <= len(frames) <= 36, len(frames))
        gaps = sorted(b.timestamp - a.timestamp for a, b in zip(frames, frames[1:]))
        self.assertAlmostEqual(gaps[len(gaps) // 2], .010, delta=.001)
        self.assertEqual(len(frames[0].data), 4)
        tpdo[0x1800][2].raw = 1                                          # every SYNC
        self.drain()
        for _ in range(3):
            self.network.sync.transmit()
        self.assertEqual(len(self.sniff(.05, 0x181)), 3)
        self.node.nmt.state = "PRE-OPERATIONAL"
        self.drain()
        self.network.sync.transmit()
        self.assertEqual(self.sniff(.05, 0x181), [])
        self.node.nmt.state = "STOPPED"
        with self.assertRaises(SdoCommunicationError):
            self.read("Statusword")
        self.node.nmt.state = "PRE-OPERATIONAL"
        tpdo[0x1017].raw = 20
        heartbeats = self.sniff(.1, 0x701)
        self.assertGreaterEqual(len(heartbeats), 3)
        self.assertEqual(bytes(heartbeats[0].data), b"\x7f")

    def test_rpdo_and_reset_node(self):
        self.write("OperationMode", 3)
        self.node.nmt.state = "OPERATIONAL"
        self.network.send_message(0x201, b"\x06\x00")                 # default RPDO1 maps the controlword
        self.wait(lambda: self.read("Statusword") & 0x6F == 0x21)
        self.drain()
        self.node.nmt.state = "RESET"
        boot = self.sniff(.05, 0x701)
        self.assertEqual(bytes(boot[0].data), b"\x00")
        self.assertEqual(self.read("Statusword") & 0x6F, 0x40)
        self.assertEqual(self.read("Controlword"), 0)

    def test_delayed_loss_and_closed_bus(self):
        bus = vd.open_virtual_bus("4;lost=4@0.3")
        network = canopen.Network(bus=bus)
        network.connect()
        try:
            node = network.add_node(4, str(co.EDS))
            node.sdo.RESPONSE_TIMEOUT = .1
            self.assertEqual(self.read("Statusword", node) & 0x6F, 0x40)
            time.sleep(.35)
            with self.assertRaises(SdoCommunicationError):
                self.read("Statusword", node)
        finally:
            network.disconnect()
        self.assertIsNone(bus.recv(0))
        with self.assertRaises(can.CanOperationError):
            bus.send(can.Message(arbitration_id=0x604, data=bytes(8), is_extended_id=False))


class LostWindowTests(NoThreadLeak):
    """Finding F14: ``lost=N@a-b`` loses node N from a to b seconds after the bus opened, then it answers
    again as the same drive (communication loss only, not a power cycle)."""

    def setUp(self):
        super().setUp()
        self.share = "w" + uuid.uuid4().hex[:12]
        self.addCleanup(vd.release_shared, self.share)

    def open(self, options):
        channel = f"4;{options};share={self.share}"
        bus, sniffer = vd.open_virtual_bus(channel), vd.open_virtual_bus(channel)
        network = canopen.Network(bus=bus)
        network.connect()
        node = network.add_node(4, str(co.EDS))
        node.sdo.RESPONSE_TIMEOUT = .1

        def close():
            network.disconnect()
            sniffer.shutdown()
        self.close = close
        drive = bus.network.drives[4]
        return bus, sniffer, node, drive

    def tearDown(self):
        if hasattr(self, "close"):
            self.close()
        super().tearDown()

    @staticmethod
    def until(moment):
        time.sleep(max(0.0, moment - time.perf_counter()))

    @staticmethod
    def write(node, ref, value):
        obj = co.resolve(node.object_dictionary, ref)
        node.sdo.download(obj.index, obj.subindex, obj.encode_raw(value))

    @staticmethod
    def read(node, ref):
        obj = co.resolve(node.object_dictionary, ref)
        return obj.decode_raw(node.sdo.upload(obj.index, obj.subindex))

    def test_window_loses_then_recovers_same_drive(self):
        bus, sniffer, node, drive = self.open("lost=4@0.5-1.0")
        lost_at, found_at = drive.lost_at, drive.found_at
        self.assertAlmostEqual(found_at - lost_at, .5)
        for ref, value in (("Accel", 1000000), ("Decel", 1000000), ("OperationMode", 3)):
            self.write(node, ref, value)
        for command in (6, 7, 15):
            self.write(node, "Controlword", command)
        self.write(node, "Speed", 1000)
        self.assertLess(time.perf_counter(), lost_at, "Preparation steps must finish before the link-loss window")
        self.until(lost_at + .05)
        with self.assertRaises(SdoCommunicationError):
            self.read(node, "Statusword")
        with self.assertRaises(SdoCommunicationError):
            self.write(node, "Controlword", 0)              # dropped while lost; never replayed later
        during = bus.snapshot()["nodes"][4]
        self.assertTrue(during["lost"])
        self.assertEqual((during["cia402"], during["velocity"]), ("OPERATION ENABLED", 1000))
        self.assertLess(time.perf_counter(), found_at, "Checks inside the link-loss window timed out; host too slow")
        self.until(found_at + .02)
        self.assertEqual(self.read(node, "Statusword") & 0x6F, 0x27)   # same drive, still enabled
        self.assertEqual(self.read(node, "SpdActual"), 1000)
        self.assertGreater(self.read(node, "Pos"), 900)                 # kept moving through the window
        self.assertFalse(bus.snapshot()["nodes"][4]["lost"])
        node_frames = [m for m in iter(lambda: sniffer.recv(0), None)
                       if m.arbitration_id in (0x84, 0x584, 0x704)]
        silent = [m for m in node_frames if lost_at <= m.timestamp - bus.network.wall0 < found_at]
        self.assertEqual(silent, [])                                    # nothing sent while lost
        self.assertFalse([m for m in node_frames if m.arbitration_id == 0x704])  # no boot-up on return
        self.write(node, "Controlword", 0)

    def test_trip_inside_window_faults_without_emcy(self):
        # Enabled within 0.25 s of opening, so the 0.5 s trip falls inside the 0.3-0.9 s window.
        bus, sniffer, node, drive = self.open("trip=4:0x2310@0.5;lost=4@0.3-0.9")
        opened = drive.lost_at - .3
        self.write(node, "OperationMode", 3)
        for command in (6, 7, 15):
            self.write(node, "Controlword", command)
        enabled_at = time.perf_counter()
        self.assertLess(enabled_at, opened + .25, "Preparation steps must finish before the link-loss window")
        self.until(enabled_at + .5 + .05)
        during = bus.snapshot()["nodes"][4]
        self.assertTrue(during["lost"])
        self.assertEqual((during["cia402"], during["error_code"]), ("FAULT", 0x2310))  # internal timing kept
        self.until(drive.found_at + .02)
        self.assertEqual(self.read(node, "ErrorCode"), 0x2310)
        self.assertTrue(self.read(node, "Statusword") & 0x08)
        emcy = [m for m in iter(lambda: sniffer.recv(0), None) if m.arbitration_id == 0x84]
        self.assertEqual(emcy, [])                                      # sent nothing while lost, no replay

    def test_api_session_sees_loss_and_recovery_in_one_process(self):
        import motion_jobs as mj
        session = mj.connect(interface="virtual", channel=f"1,2;lost=2@0.4-0.8;share={self.share}",
                             timeout=.1)
        try:
            drive = session.network.bus.network.drives[2]
            self.assertTrue(mj.read_state(session, 2)["responded"])
            self.until(drive.lost_at + .02)
            lost = mj.read_state(session, 2)
            self.assertFalse(lost["responded"])
            self.assertIn("SdoCommunicationError", lost["errors"][0]["error"])
            self.assertTrue(mj.read_state(session, 1)["responded"])
            self.until(drive.found_at + .02)
            back = mj.read_state(session, 2)
            self.assertTrue(back["responded"], back)
            self.assertEqual(back["state"], "switch_on_disabled")
        finally:
            session.close()


class SimulationMarkTests(NoThreadLeak):
    """Results built on the simulator must be markable as simulated (zeroerr_canopen/motion_jobs read this)."""

    def test_bus_describes_itself_as_simulated(self):
        bus = vd.open_virtual_bus(" 1,2;lost=2@1-6 ")
        expected = {"simulated": True, "note": "Offline simulation; values are simulated and do not represent physical hardware", "channel": "1,2;lost=2@1-6"}
        self.assertIs(bus.simulated, True)
        self.assertIs(vd.VirtualDriveBus.simulated, True)
        self.assertEqual(bus.describe(), expected)
        bus.describe()["channel"] = "changed"                          # callers get their own copy
        bus.shutdown()
        self.assertIs(bus.simulated, True)                             # still readable after close
        self.assertEqual(bus.describe(), expected)

    def test_session_bus_exposes_the_mark(self):
        import motion_jobs as mj
        session = mj.connect(interface="virtual", channel="1")
        try:
            bus = session.network.bus
            self.assertIs(getattr(bus, "simulated", False), True)
            self.assertEqual(bus.describe()["channel"], "1")
        finally:
            session.close()


if __name__ == "__main__":
    unittest.main()
