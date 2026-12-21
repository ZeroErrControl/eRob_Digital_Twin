"""Tests for the offline EtherCAT virtual backend (virtual_ethercat): no pysoem or NIC, simulated clock.

PDO decoding always uses the toolkit's own ESI parser (ethercat_runtime.pdo_layout / zeroerr_ethercat.dictionary)
independently from the virtual backend to cross-check that layouts come from the ESI rather than hardcoded offsets."""
import contextlib
import io
import json
import struct
import sys
import threading
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import virtual_ethercat as ve
import zeroerr_ethercat as cli
from zeroerr_ethercat import ESI, Connection, dictionary, key, number, read_identity
import ethercat_runtime as runtime
from ethercat_runtime import RX_PDOS, TX_PDOS, Runtime, pdo_layout

SIGNED = ("SINT", "INT", "DINT", "LINT")
RX, TX = pdo_layout(RX_PDOS), pdo_layout(TX_PDOS)
ESI_VENDOR = number(ET.parse(ESI).getroot().findtext("Vendor/Id"))


class Clock:
    def __init__(self, start=500.0):
        self.now = start

    def perf_counter(self):
        return self.now

    def sleep(self, seconds):
        self.now += max(seconds, 0)


def configure(device):
    """Same PDO assignment as Runtime.configure (free run)."""
    for index, assignments in ((0x1C12, [0x1605]), (0x1C13, [0x1A06, 0x1A1F, 0x1A07])):
        device.sdo_write(index, 0, b"\0")
        for sub, pdo in enumerate(assignments, 1):
            device.sdo_write(index, sub, struct.pack("<H", pdo))
        device.sdo_write(index, 0, bytes([len(assignments)]))


def pack_outputs(values):
    parts = []
    for index, sub, size in RX:
        obj = dictionary().get(key(index, sub), {})
        parts.append(int(values.get(index, 0) if index else 0).to_bytes(
            size, "little", signed=obj.get("datatype") in SIGNED))
    return b"".join(parts)


def unpack_inputs(raw):
    offset, result = 0, {}
    for index, sub, size in TX:
        data = raw[offset:offset + size]
        offset += size
        if index:
            obj = dictionary()[key(index, sub)]
            result[obj.get("aliases", [obj["name"]])[0]] = int.from_bytes(
                data, "little", signed=obj["datatype"] in SIGNED)
    return result


def sdo_int(device, index, sub=0):
    obj = dictionary()[key(index, sub)]
    return int.from_bytes(device.sdo_read(index, sub), "little", signed=obj["datatype"] in SIGNED)


def sdo_set(device, index, value, sub=0):
    obj = dictionary()[key(index, sub)]
    device.sdo_write(index, sub, int(value).to_bytes((obj["bits"] + 7) // 8, "little",
                                                     signed=obj["datatype"] in SIGNED))


class Bench:
    """Drives a virtual Master the way the runtime does: one LRW frame per period, outputs per RxPDO 0x1605."""

    def __init__(self, text, clock=None, period=0.002, op=True):
        self.clock = clock or Clock()
        self.period = period
        self.t0 = self.clock.now
        self.master = ve.Master(clock=self.clock.perf_counter)
        self.master.open(text)
        self.count = self.master.config_init()
        for device in self.master.slaves:
            device.setup_func = configure
        self.io_size = self.master.config_map()
        self.outputs = [{0x607A: sdo_int(d, 0x6064), 0x6040: 0, 0x6060: 3} for d in self.master.slaves]
        self.inputs = [{} for _ in self.master.slaves]
        self.wkc = None
        if op:
            self.master.state = ve.OP_STATE
            self.master.write_state()

    def elapsed(self):
        return self.clock.now - self.t0

    def cycle(self, count=1):
        for _ in range(count):
            self.clock.now += self.period
            for device, values in zip(self.master.slaves, self.outputs):
                device.output = pack_outputs(values)
            self.master.send_processdata()
            self.wkc = self.master.receive_processdata(2000)
            self.inputs = [unpack_inputs(device.input) for device in self.master.slaves]
        return self.wkc

    def run(self, seconds):
        end = self.clock.now + seconds
        while self.clock.now < end:
            self.cycle()

    def run_until_elapsed(self, seconds):
        while self.elapsed() < seconds:
            self.cycle()

    def until(self, predicate, seconds=10.0):
        end = self.clock.now + seconds
        while self.clock.now < end:
            self.cycle()
            if predicate():
                return True
        raise AssertionError("Condition was not met within simulated time")

    def word(self, n):
        return self.inputs[n - 1]["Statusword"]

    def enable(self, n, mode):
        self.outputs[n - 1].update({0x6060: mode, 0x607A: self.inputs[n - 1].get("Pos", 0) if self.inputs[n - 1]
                                    else sdo_int(self.master.slaves[n - 1], 0x6064)})
        self.until(lambda: self.inputs[n - 1].get("ModeDisplay") == mode, 1)
        for control, state in ((6, 0x21), (7, 0x23), (15, 0x27)):
            self.outputs[n - 1][0x6040] = control
            self.until(lambda: self.word(n) & 0x6F == state, 1)


class ParsingAndBackendTests(unittest.TestCase):
    def test_is_virtual_only_for_virtual_prefix(self):
        self.assertTrue(ve.is_virtual("virtual:2"))
        self.assertTrue(ve.is_virtual("virtual:empty"))
        self.assertTrue(ve.is_virtual("virtual:3;lost=2@4-9"))
        for other in ("en5", "\\Device\\NPF_{0A1B}", "", "Virtual:2", "my-virtual"):
            self.assertFalse(ve.is_virtual(other), other)

    def test_backend_namespace_matches_pysoem_constants(self):
        b = ve.backend()
        self.assertEqual((b.INIT_STATE, b.PREOP_STATE, b.SAFEOP_STATE, b.OP_STATE), (1, 2, 4, 8))
        self.assertEqual(b.STATE_ACK, 0x10)
        self.assertIn("watchdog", b.al_status_code_to_string(0x001B).lower())
        self.assertEqual(b.al_status_code_to_string(0), "No error")
        adapters = b.find_adapters()
        self.assertEqual([a.name for a in adapters], ["virtual"])
        self.assertIn("simulated", adapters[0].desc)
        self.assertIs(b.Master, ve.Master)
        self.assertTrue(b.SIMULATED)

    def test_interface_grammar(self):
        spec = ve.parse_interface("virtual:3;lost=2@4-9,3@5;fault=1:0x2310;trip=3:0x7500@1.5;pos=1:-1000,2:7;"
                                  "fault=2:0x2310:persist;ackdelay=1:0.05")
        self.assertEqual(spec.count, 3)
        self.assertEqual(spec.lost, {2: (4.0, 9.0), 3: (5.0, None)})
        self.assertEqual(spec.faults, {1: (0x2310, False), 2: (0x2310, True)})
        self.assertEqual(spec.trips, {3: (0x7500, 1.5)})
        self.assertEqual(spec.positions, {1: -1000, 2: 7})
        self.assertEqual(spec.ack_delays, {1: 0.05})
        self.assertEqual(ve.parse_interface("virtual:empty").count, 0)
        self.assertEqual(ve.parse_interface("virtual:2;lost=02@1;pos=1:010").positions, {1: 10})
        # Windows NPF prefix added by zeroerr_ethercat.normalize_interface is tolerated.
        self.assertEqual(ve.parse_interface("\\Device\\NPF_virtual:2").count, 2)

    def test_interface_errors_are_clear_and_specific(self):
        cases = {
            "virtual": "virtual:N",
            "virtual:": "virtual:N",
            "virtual:0": "1-",
            "virtual:abc": "virtual:N",
            "virtual:2;lost=3@1": "outside simulated slaves",
            "virtual:2;lost=2@0": "greater than 0",
            "virtual:2;lost=2@3-1": "recovery time",
            "virtual:2;lost=2": "lost format",
            "virtual:2;lost=2@nan": "out of range",
            "virtual:2;fault=1:xyz": "numeric value",
            "virtual:2;fault=1": "fault format",
            "virtual:2;trip=1:0x2310": "trip format",
            "virtual:2;pos=1": "pos format",
            "virtual:2;pos=1:99999999999": "out of range",
            "virtual:2;foo=1": "Unknown virtual option",
            "virtual:2;lost": "key=value",
            "en5": "Not a virtual interface",
        }
        for text, message in cases.items():
            with self.subTest(text=text), self.assertRaisesRegex(ValueError, message):
                ve.parse_interface(text)

    def test_open_rejects_bad_interface_before_touching_anything(self):
        master = ve.Master(clock=Clock().perf_counter)
        with self.assertRaises(ValueError):
            master.open("virtual:2;lost=5@1")
        with self.assertRaises(RuntimeError):
            master.config_init()


class MasterLifecycleTests(unittest.TestCase):
    def test_empty_bus_finds_no_slave(self):
        master = ve.Master(clock=Clock().perf_counter)
        master.open("virtual:empty")
        self.assertEqual(master.config_init(), 0)
        self.assertEqual(master.slaves, [])
        self.assertEqual(master.config_map(), 0)
        self.assertEqual(master.expected_wkc, 0)
        master.send_processdata()
        self.assertEqual(master.receive_processdata(2000), 0)
        self.assertTrue(master.describe()["simulated"])
        master.close()

    def test_init_map_op_and_wkc(self):
        clock = Clock()
        master = ve.Master(clock=clock.perf_counter)
        master.open("virtual:2")
        self.assertEqual(master.config_init(), 2)
        master.read_state()
        self.assertEqual([s.state for s in master.slaves], [ve.PREOP_STATE] * 2)
        for device in master.slaves:
            device.setup_func = configure
        size = master.config_map()
        out_bytes, in_bytes = sum(s for *_, s in RX), sum(s for *_, s in TX)
        self.assertEqual(size, 2 * (out_bytes + in_bytes))
        self.assertEqual(master.state_check(ve.SAFEOP_STATE, 50000), ve.SAFEOP_STATE)
        self.assertEqual([len(s.input) for s in master.slaves], [in_bytes] * 2)
        self.assertEqual(master.expected_wkc, 6)
        for device in master.slaves:
            device.output = pack_outputs({0x6040: 6, 0x6060: 3})
        master.send_processdata()
        self.assertEqual(master.receive_processdata(2000), 6)  # SAFE-OP: outputs accepted ...
        master.send_processdata()
        master.receive_processdata(2000)
        self.assertEqual(unpack_inputs(master.slaves[0].input)["Statusword"] & 0x4F, 0x40)  # ... but not applied
        master.state = ve.OP_STATE
        master.write_state()
        self.assertEqual(master.state_check(ve.OP_STATE, 50000), ve.OP_STATE)
        for device in master.slaves:
            device.output = pack_outputs({0x6040: 0, 0x6060: 3})
        master.send_processdata()
        self.assertEqual(master.receive_processdata(2000), 6)
        self.assertEqual(master.receive_processdata(2000), -1)  # no frame pending
        clock.now += 1.0
        master.send_processdata()
        self.assertEqual(master.dc_time, 1_000_000_000)
        master.close()

    def test_layout_follows_pdo_assignment_from_esi(self):
        """Without the runtime's 0x1C12/0x1C13 writes the ESI default assignment (Sm=2/3) applies."""
        master = ve.Master(clock=Clock().perf_counter)
        master.open("virtual:1")
        master.config_init()
        master.config_map()
        device = master.slaves[0]
        root = ET.parse(ESI).getroot().find("Descriptions/Devices/Device")
        sizes = {sm.text: number(sm.get("DefaultSize")) for sm in root.findall("Sm")}
        self.assertEqual(len(device.input), sizes["Inputs"])
        self.assertEqual(len(device.output), sizes["Outputs"])
        self.assertEqual(sdo_int(device, 0x1C12, 1), number(root.find("RxPdo[@Sm='2']").findtext("Index")))
        with self.assertRaisesRegex(ValueError, "bytes"):
            device.output = bytes(16)

    def test_pdo_assignment_only_in_preop_and_only_esi_pdos(self):
        master = ve.Master(clock=Clock().perf_counter)
        master.open("virtual:1")
        master.config_init()
        device = master.slaves[0]
        with self.assertRaises(ve.SdoError) as wrong:
            device.sdo_write(0x1C12, 1, struct.pack("<H", 0x1A06))  # a TxPDO is not an RxPDO
        self.assertEqual(wrong.exception.abort_code, 0x06090030)
        device.setup_func = configure
        master.config_map()
        with self.assertRaises(ve.SdoError) as state:
            device.sdo_write(0x1C12, 0, b"\0")
        self.assertEqual(state.exception.abort_code, 0x08000022)

    def test_invalid_state_request_sets_error_flag(self):
        master = ve.Master(clock=Clock().perf_counter)
        master.open("virtual:1")
        master.config_init()
        master.state = ve.OP_STATE  # PRE-OP -> OP skips SAFE-OP
        master.write_state()
        master.read_state()
        device = master.slaves[0]
        self.assertEqual(device.state, ve.PREOP_STATE | ve.STATE_ERROR)
        self.assertEqual(device.al_status, 0x0011)
        master.state = ve.INIT_STATE  # error not acknowledged: request ignored
        master.write_state()
        master.read_state()
        self.assertEqual(device.state, ve.PREOP_STATE | ve.STATE_ERROR)
        device.state = ve.PREOP_STATE | ve.STATE_ACK
        device.write_state()
        self.assertEqual(device.state_check(ve.PREOP_STATE, 2000), ve.PREOP_STATE)
        self.assertEqual(device.al_status, 0)

    def test_closed_master_rejects_access_and_leaves_no_thread(self):
        before = set(threading.enumerate())
        bench = Bench("virtual:2")
        bench.run(0.2)
        bench.master.close()
        bench.master.close()  # idempotent
        with self.assertRaises(RuntimeError):
            bench.master.send_processdata()
        with self.assertRaises(RuntimeError):
            bench.master.slaves[0].sdo_read(0x6064, 0)
        self.assertEqual(set(threading.enumerate()), before)


class IdentityAndSdoTests(unittest.TestCase):
    def test_identity_is_marked_simulated_and_keeps_esi_vendor(self):
        bench = Bench("virtual:2", op=False)
        first, second = bench.master.slaves
        self.assertEqual(first.name, "VIRTUAL eRob (simulated)")
        self.assertEqual((first.man, second.man), (ESI_VENDOR, ESI_VENDOR))
        self.assertIn(b"VIRT", first.id.to_bytes(4, "big"))
        self.assertIn(b"SIM", first.rev.to_bytes(4, "big"))
        values, errors = read_identity(lambda ref: cli.decode(
            first.sdo_read(cli.resolve(ref)["index"], cli.resolve(ref)["subindex"]), cli.resolve(ref)))
        self.assertEqual(errors, {})
        self.assertEqual(values["DeviceName"], "VIRTUAL eRob (simulated)")
        self.assertIn("SIM", values["SoftwareVersion"])
        self.assertIn("SIM", values["HardwareVersion"])
        self.assertEqual(values["ProductCode"], hex(0x56495254))  # ASCII "VIRT"
        self.assertEqual(values["VendorId"], hex(ESI_VENDOR))
        self.assertIn(b"SIM", values["SerialNumber"].to_bytes(4, "big"))
        self.assertIn(b"SIM", values["FirmwareVersion"].to_bytes(4, "big"))
        self.assertNotEqual(values["SerialNumber"], sdo_int(second, 0x1018, 4))
        # ESI default data is used where the ESI has one (0x1000 Device type).
        root = ET.parse(ESI).getroot()
        device_type = next(o for o in root.iter("Object") if o.findtext("Index").lower() == "#x1000")
        self.assertEqual(first.sdo_read(0x1000, 0), bytes.fromhex(device_type.findtext("Info/DefaultData")))

    def test_sdo_abort_codes(self):
        device = Bench("virtual:1", op=False).master.slaves[0]
        cases = [
            (lambda: device.sdo_read(0x5FFF, 0), 0x06020000),
            (lambda: device.sdo_read(0x6064, 7), 0x06090011),
            (lambda: device.sdo_write(0x6064, 0, bytes(4)), 0x06010002),
            (lambda: device.sdo_write(0x6081, 0, bytes(2)), 0x06070010),
            (lambda: device.sdo_write(0x1010, 1, b"nope"), 0x08000020),
            (lambda: device.sdo_write(0x1A06, 1, bytes(4)), 0x06010000),
        ]
        for call, code in cases:
            with self.subTest(code=hex(code)), self.assertRaises(ve.SdoError) as raised:
                call()
            self.assertEqual(raised.exception.abort_code, code)
            self.assertIn("simulated", str(raised.exception))

    def test_save_parameters_status_and_profile_roundtrip(self):
        bench = Bench("virtual:1", op=False)
        device = bench.master.slaves[0]
        sdo_set(device, 0x6081, 12345)
        self.assertEqual(sdo_int(device, 0x6081), 12345)
        device.sdo_write(0x1010, 1, b"save")
        self.assertEqual(sdo_int(device, 0x1010, 1), 1)
        bench.clock.now += ve.SAVE_SECONDS + 0.01
        self.assertEqual(sdo_int(device, 0x1010, 1), 2)

    def test_init_position_option(self):
        bench = Bench("virtual:2;pos=1:1000,2:-7")
        bench.cycle(2)
        self.assertEqual([i["Pos"] for i in bench.inputs], [1000, -7])
        self.assertEqual(sdo_int(bench.master.slaves[1], 0x6064), -7)


class Cia402Tests(unittest.TestCase):
    def test_enable_sequence_and_mode_display(self):
        bench = Bench("virtual:1")
        bench.cycle(2)
        self.assertEqual(bench.inputs[0]["ModeDisplay"], 3)  # follows RxPDO 0x6060
        self.assertEqual(bench.word(1) & 0x4F, 0x40)  # switch on disabled
        bench.enable(1, 1)
        self.assertEqual(bench.inputs[0]["ModeDisplay"], 1)
        self.assertEqual(bench.word(1) & 0x6F, 0x27)
        bench.outputs[0][0x6040] = 15  # 15 from Operation enabled: stays enabled
        bench.run(0.05)
        self.assertEqual(bench.word(1) & 0x6F, 0x27)
        bench.outputs[0][0x6040] = 0  # disable voltage
        bench.cycle(2)
        self.assertEqual(bench.word(1) & 0x4F, 0x40)
        bench.outputs[0][0x6040] = 15  # 15 straight from switch on disabled is not a valid enable
        bench.run(0.05)
        self.assertEqual(bench.word(1) & 0x4F, 0x40)

    def test_pp_new_setpoint_handshake_bit12(self):
        """V1.10 §5.6.1 (PDF p.71): bit4 rising edge accepted only while bit12=0; then bit12=1; bit4 low -> bit12=0."""
        bench = Bench("virtual:1")
        bench.cycle()
        device = bench.master.slaves[0]
        sdo_set(device, 0x6081, 50000)
        bench.enable(1, 1)
        bench.outputs[0].update({0x607A: 10000, 0x6040: 0x2F})
        bench.cycle(3)
        self.assertFalse(bench.word(1) & 0x1000)
        self.assertEqual(bench.inputs[0]["Pos"], 0)
        bench.outputs[0][0x6040] = 0x3F
        bench.cycle()
        self.assertFalse(bench.word(1) & 0x1000)  # applied after the frame: visible one cycle later
        bench.cycle()
        self.assertTrue(bench.word(1) & 0x1000)
        bench.outputs[0][0x607A] = -5000  # no new rising edge: ignored
        bench.until(lambda: bench.word(1) & 0x400, 2)
        self.assertEqual(bench.inputs[0]["Pos"], 10000)
        self.assertTrue(bench.word(1) & 0x1000)
        bench.outputs[0][0x6040] = 0x2F
        bench.cycle(2)
        self.assertFalse(bench.word(1) & 0x1000)
        bench.outputs[0][0x6040] = 0x3F
        bench.cycle(2)
        self.assertTrue(bench.word(1) & 0x1000)
        self.assertFalse(bench.word(1) & 0x400)
        bench.until(lambda: bench.word(1) & 0x400, 2)
        self.assertEqual(bench.inputs[0]["Pos"], -5000)

    def test_rising_edge_while_bit12_still_set_is_not_accepted(self):
        bench = Bench("virtual:1;ackdelay=1:0.05")
        bench.cycle()
        sdo_set(bench.master.slaves[0], 0x6081, 50000)
        bench.enable(1, 1)
        bench.outputs[0].update({0x607A: 1000, 0x6040: 0x2F})
        bench.cycle(2)
        bench.outputs[0][0x6040] = 0x3F
        bench.until(lambda: bench.word(1) & 0x400 and bench.inputs[0]["Pos"] == 1000, 2)
        bench.outputs[0][0x6040] = 0x2F
        bench.run(0.01)  # 10 ms: shorter than the simulated 50 ms acknowledge release
        self.assertTrue(bench.word(1) & 0x1000)
        bench.outputs[0].update({0x607A: 2000, 0x6040: 0x3F})
        bench.run(0.3)
        self.assertEqual(bench.inputs[0]["Pos"], 1000)  # set-point rejected
        self.assertFalse(bench.word(1) & 0x1000)  # released 50 ms after bit4 fell, still no new edge
        bench.outputs[0][0x6040] = 0x2F
        bench.run(0.01)
        bench.outputs[0][0x6040] = 0x3F
        bench.until(lambda: bench.inputs[0]["Pos"] == 2000, 2)

    def test_bit6_relative_is_not_supported_and_handled_as_absolute(self):
        """V1.10 L2565-2568 / L2680: relative positioning not supported; the simulator ignores bit6."""
        bench = Bench("virtual:1;pos=1:1000")
        bench.cycle()
        sdo_set(bench.master.slaves[0], 0x6081, 50000)
        bench.enable(1, 1)
        bench.outputs[0].update({0x607A: 5000, 0x6040: 0x2F})
        bench.cycle(2)
        bench.outputs[0][0x6040] = 0x7F
        bench.cycle(3)
        bench.until(lambda: bench.word(1) & 0x400, 2)
        self.assertEqual(bench.inputs[0]["Pos"], 5000)

    def test_pp_trapezoid_follows_profile_objects(self):
        bench = Bench("virtual:1")
        bench.cycle()
        device = bench.master.slaves[0]
        for index, value in ((0x6081, 20000), (0x6083, 100000), (0x6084, 100000)):
            sdo_set(device, index, value)
        bench.enable(1, 1)
        bench.outputs[0].update({0x607A: 10000, 0x6040: 0x2F})
        bench.cycle(2)
        bench.outputs[0][0x6040] = 0x3F
        start = bench.clock.now
        speeds = []
        while not (bench.word(1) & 0x400 and bench.word(1) & 0x1000) or bench.clock.now - start < 0.01:
            bench.cycle()
            speeds.append((bench.clock.now - start, bench.inputs[0]["SpdActual"]))
            self.assertLess(bench.clock.now - start, 2)
        took = bench.clock.now - start
        self.assertEqual(bench.inputs[0]["Pos"], 10000)
        # 0.2 s ramp up + 0.3 s cruise + 0.2 s ramp down (one frame of latency on each side).
        self.assertAlmostEqual(took, 0.7, delta=0.02)
        self.assertLessEqual(max(v for _, v in speeds), 20000)
        early = [v for t, v in speeds if t <= 0.1]
        self.assertLessEqual(max(early), 100000 * 0.1 + 1)
        self.assertGreaterEqual(max(early), 100000 * 0.08)

    def test_halt_decelerates_on_profile_deceleration_and_keeps_enabled(self):
        bench = Bench("virtual:1")
        bench.cycle()
        sdo_set(bench.master.slaves[0], 0x6083, 1000000)
        sdo_set(bench.master.slaves[0], 0x6084, 100000)
        bench.enable(1, 3)
        bench.outputs[0][0x60FF] = 50000
        bench.until(lambda: bench.inputs[0]["SpdActual"] == 50000, 1)
        self.assertTrue(bench.word(1) & 0x400)  # PV: velocity reached
        bench.outputs[0][0x6040] = 15 | 0x100
        bench.cycle()
        bench.run(0.2)
        self.assertAlmostEqual(bench.inputs[0]["SpdActual"], 30000, delta=500)
        self.assertFalse(bench.word(1) & 0x400)
        bench.until(lambda: bench.inputs[0]["SpdActual"] == 0, 1)
        self.assertEqual(bench.word(1) & 0x6F, 0x27)  # still Operation enabled
        self.assertTrue(bench.word(1) & 0x400)
        held = bench.inputs[0]["Pos"]
        bench.run(0.2)
        self.assertEqual(bench.inputs[0]["Pos"], held)
        bench.outputs[0][0x6040] = 15  # release Halt: PV resumes the commanded velocity
        bench.until(lambda: bench.inputs[0]["SpdActual"] == 50000, 1)

    def test_pv_integrates_velocity_and_pt_is_a_simplified_model(self):
        bench = Bench("virtual:1")
        bench.cycle()
        bench.enable(1, 3)
        bench.outputs[0][0x60FF] = -4000
        bench.until(lambda: bench.inputs[0]["SpdActual"] == -4000, 1)
        before = bench.inputs[0]["Pos"]
        bench.run(1.0)
        self.assertAlmostEqual(bench.inputs[0]["Pos"] - before, -4000, delta=20)
        self.assertTrue(bench.word(1) & 0x400)
        bench.outputs[0].update({0x60FF: 0, 0x6040: 0})
        bench.cycle(2)
        bench.enable(1, 4)
        bench.outputs[0][0x6071] = 50
        bench.run(0.5)
        self.assertEqual(bench.inputs[0]["TorqueActual"], 50)
        self.assertGreater(bench.inputs[0]["SpdActual"], 0)

    def test_fault_option_and_fault_reset_rising_edge(self):
        bench = Bench("virtual:2;fault=2:0x2310")
        bench.cycle(2)
        self.assertTrue(bench.word(2) & 8)
        self.assertEqual(bench.inputs[1]["ErrorCode"], 0x2310)
        self.assertFalse(bench.word(1) & 8)
        self.assertEqual(sdo_int(bench.master.slaves[1], 0x603F), 0x2310)
        bench.outputs[1][0x6040] = 6
        bench.run(0.05)
        self.assertTrue(bench.word(2) & 8)  # no transition out of Fault without bit7
        bench.outputs[1][0x6040] = 0x80
        bench.cycle(2)
        self.assertFalse(bench.word(2) & 8)
        self.assertEqual(bench.inputs[1]["ErrorCode"], 0)
        self.assertEqual(bench.word(2) & 0x4F, 0x40)
        bench.outputs[1][0x6040] = 0x80  # level, not edge: nothing more happens
        bench.cycle(2)
        self.assertEqual(bench.word(2) & 0x4F, 0x40)

    def test_persistent_fault_survives_reset(self):
        bench = Bench("virtual:1;fault=1:0x7500:persist")
        bench.outputs[0][0x6040] = 0x80
        bench.cycle(3)
        self.assertTrue(bench.word(1) & 8)
        self.assertEqual(bench.inputs[0]["ErrorCode"], 0x7500)

    def test_trip_raises_fault_at_the_given_time_and_stops(self):
        bench = Bench("virtual:1;trip=1:0x2310@1.0")
        bench.cycle()
        bench.enable(1, 3)
        bench.outputs[0][0x60FF] = 10000
        tripped = None
        while bench.elapsed() < 1.5:
            bench.cycle()
            if tripped is None and bench.word(1) & 8:
                tripped = bench.elapsed()
        self.assertGreaterEqual(tripped, 1.0)
        self.assertLess(tripped, 1.01)
        self.assertEqual(bench.inputs[0]["ErrorCode"], 0x2310)
        self.assertEqual(bench.inputs[0]["SpdActual"], 0)
        held = bench.inputs[0]["Pos"]
        bench.run(0.2)
        self.assertEqual(bench.inputs[0]["Pos"], held)


class LostAndRecoveredTests(unittest.TestCase):
    def test_lost_window_lowers_wkc_and_recovers_into_safeop_error(self):
        bench = Bench("virtual:3;lost=2@1.0-2.0")
        bench.cycle()
        bench.enable(2, 3)
        bench.outputs[1][0x60FF] = 3000
        bench.run_until_elapsed(0.9)
        self.assertEqual(bench.wkc, bench.master.expected_wkc)
        self.assertEqual(bench.master.expected_wkc, 9)
        bench.run_until_elapsed(1.1)
        self.assertEqual(bench.wkc, 6)
        self.assertEqual(bench.master.read_state(), ve.NONE_STATE)
        self.assertEqual([s.state for s in bench.master.slaves], [ve.OP_STATE, ve.NONE_STATE, ve.OP_STATE])
        with self.assertRaises(ve.WkcError):
            bench.master.slaves[1].sdo_read(0x6064, 0)
        self.assertEqual(sdo_int(bench.master.slaves[0], 0x6064), 0)  # neighbours still answer
        frozen = bench.inputs[1]["Pos"]
        bench.run(0.5)
        self.assertEqual(bench.inputs[1]["Pos"], frozen)  # stale input image while lost
        bench.run_until_elapsed(2.1)
        self.assertEqual(bench.wkc, 9)  # answers again with a full working counter ...
        bench.master.read_state()
        device = bench.master.slaves[1]
        self.assertEqual(device.state, ve.SAFEOP_STATE | ve.STATE_ERROR)  # ... yet sits in SAFE-OP + ERROR
        self.assertEqual(device.al_status, 0x001B)
        # Manual V1.10 §7.2.27: enabled drive + EtherCAT communication interruption -> 0xA000.
        self.assertTrue(bench.word(2) & 8)
        self.assertEqual(bench.inputs[1]["ErrorCode"], 0xA000)
        bench.outputs[1][0x6040] = 0x80  # outputs are not handed to the drive outside OP
        bench.run(0.1)
        self.assertTrue(bench.word(2) & 8)
        bench.outputs[1][0x6040] = 15
        bench.master.state = ve.OP_STATE  # broadcast request without acknowledge: refused
        bench.master.write_state()
        bench.master.read_state()
        self.assertEqual(device.state, ve.SAFEOP_STATE | ve.STATE_ERROR)
        device.state = ve.SAFEOP_STATE | ve.STATE_ACK
        device.write_state()
        device.state = ve.OP_STATE
        device.write_state()
        self.assertEqual(device.state_check(ve.OP_STATE, 2000), ve.OP_STATE)
        bench.run(0.2)
        self.assertEqual(bench.wkc, 9)
        self.assertTrue(bench.word(2) & 8)  # the old controlword 15 does not re-enable a faulted drive
        bench.outputs[1][0x6040] = 0x80
        bench.cycle(2)
        self.assertEqual(bench.word(2) & 0x4F, 0x40)
        bench.outputs[1][0x6040] = 15
        bench.run(0.2)
        self.assertEqual(bench.word(2) & 0x4F, 0x40)  # never enabled again without 6/7/15

    def test_lost_without_recovery_stays_lost(self):
        bench = Bench("virtual:2;lost=2@0.5")
        bench.run_until_elapsed(5)
        self.assertEqual(bench.wkc, 3)
        bench.master.read_state()
        self.assertEqual(bench.master.slaves[1].state, ve.NONE_STATE)

    def test_lost_while_disabled_comes_back_without_drive_fault(self):
        bench = Bench("virtual:2;lost=2@0.5-1.0")
        bench.run_until_elapsed(1.1)
        device = bench.master.slaves[1]
        device.state = ve.SAFEOP_STATE | ve.STATE_ACK
        device.write_state()
        device.state = ve.OP_STATE
        device.write_state()
        bench.cycle(2)
        self.assertEqual(bench.wkc, 6)
        self.assertFalse(bench.word(2) & 8)
        self.assertEqual(bench.word(2) & 0x4F, 0x40)

    def test_leaving_op_while_enabled_faults_with_a000(self):
        bench = Bench("virtual:2")
        bench.cycle()
        bench.enable(1, 3)
        bench.master.state = ve.SAFEOP_STATE
        bench.master.write_state()
        bench.cycle(2)
        bench.master.read_state()
        self.assertEqual([s.state for s in bench.master.slaves], [ve.SAFEOP_STATE] * 2)
        self.assertTrue(bench.word(1) & 8)
        self.assertEqual(bench.inputs[0]["ErrorCode"], 0xA000)
        self.assertFalse(bench.word(2) & 8)  # slave 2 was not enabled


class RuntimeOnVirtualBusTests(unittest.TestCase):
    """ethercat_runtime.Runtime unchanged, pysoem replaced by the virtual backend."""

    # R2-1 decision (2026-10-22): position jobs state --stop-speed-window (no default); 100 count/s is a test value.
    WAIT = {"speed": 50000, "position_window": 20, "stable_seconds": 0.05, "timeout": 10, "after": "preserve",
            "stop_speed_window": 100}

    def setUp(self):
        self.clock = Clock()
        for patcher in (patch.object(runtime.time, "perf_counter", self.clock.perf_counter),
                        patch.object(runtime.time, "sleep", self.clock.sleep),
                        patch.object(runtime, "backend", lambda *a, **k: ve.backend())):
            patcher.start()
            self.addCleanup(patcher.stop)

    def make(self, text, sync="free"):
        master = ve.backend().Master()
        master.open(text)
        self.addCleanup(master.close)
        count = master.config_init()
        connection = SimpleNamespace(master=master, count=count, interface=text, api=ve.backend(), simulated=True)
        connection.read = lambda number, refs: Connection.read(connection, number, refs)
        return Runtime(connection, 2.0, sync), master

    def until(self, rt, predicate, seconds=30):
        end = self.clock.now + seconds
        while not predicate() and self.clock.now < end:
            rt.cycle()
        self.assertTrue(predicate(), "Condition was not met within simulated time")

    def run_job(self, rt, job_id, seconds=30):
        self.until(rt, lambda: rt.jobs[job_id]["done"], seconds)
        result = rt.handle({"action": "job-result", "job_id": job_id})
        json.dumps(result, ensure_ascii=False)
        return result

    def test_move_wait_runs_on_two_virtual_slaves(self):
        rt, master = self.make("virtual:2;pos=2:500")
        status = rt.handle({"action": "status", "expect_count": 2})
        self.assertTrue(status["ok"])
        self.assertIsNone(status["bus_fault"])  # the SAFE-OP frames before OP are complete frames
        self.assertEqual({s["identity"]["DeviceName"] for s in status["slaves"]}, {"VIRTUAL eRob (simulated)"})
        self.assertEqual([s["pdo"]["Pos"] for s in status["slaves"]], [0, 500])
        started = rt.handle({"action": "move-wait", "slave": 1, "target": 3000, "relative": False, **self.WAIT})
        self.assertTrue(started["ok"], started)
        result = self.run_job(rt, started["job_id"])
        self.assertTrue(result["ok"], result)
        self.assertLessEqual(abs(result["position"] - 3000), 20)
        self.assertEqual(result["segments"][0]["result"], "ok")
        self.assertEqual(rt.handle({"action": "status", "slave": 2})["pdo"]["Pos"], 500)
        self.assertEqual(rt.frame["wkc"], master.expected_wkc)

    def test_queue_node_loss_is_attributed_then_recovery_stays_passive(self):
        """M07: slave 2 drops out mid-segment, the queue stops, the error names slave 2; after the window the
        slave answers again, and nothing is re-enabled or replayed."""
        rt, master = self.make("virtual:3;lost=2@5-12")
        near = [{"target": 3000, "relative": False, "reference": "q0", "dwell_s": 0.1},
                {"target": 0, "relative": False, "reference": "q0", "dwell_s": 0.1}]
        far = [{"target": 400000, "relative": False, "reference": "q0", "dwell_s": 0},
               {"target": 0, "relative": False, "reference": "q0", "dwell_s": 0}]
        lanes = [{"slave": 1, "points": near}, {"slave": 2, "points": far}, {"slave": 3, "points": near}]
        started = rt.handle({"action": "queue", "lanes": lanes, **self.WAIT})
        self.assertTrue(started["ok"], started)
        result = self.run_job(rt, started["job_id"])
        self.assertFalse(result["ok"])
        self.assertEqual(result["failed_slaves"], [2])
        self.assertIn("suspected faulty slave(s): 2", result["error"])
        self.assertEqual([s["slave"] for s in result["segments"]], [1, 1, 2])
        self.assertTrue(result["halt_sent"])
        self.assertEqual(rt.axes[2].outputs[0x607A], 0)  # slave 3 never got a target
        status = rt.handle({"action": "status"})
        self.assertEqual(status["bus_fault"]["suspects"], [2])
        self.assertEqual([s["bus_error"]["suspect"] for s in status["slaves"]], [False, True, False])
        self.assertFalse(any(axis.enabled for axis in rt.axes))
        # Recovery: the slave answers again in SAFE-OP + ERROR; acknowledge and request OP unless the
        # runtime already did so.
        self.until(rt, lambda: master.elapsed_s() >= 12.2, 30)
        master.read_state()
        device = master.slaves[1]
        if device.state & 0x0F != ve.OP_STATE:
            device.state = ve.SAFEOP_STATE | ve.STATE_ACK
            device.write_state()
            device.state = ve.OP_STATE
            device.write_state()
        self.until(rt, lambda: rt.frame["valid"] == 1, 2)
        rt.cycle()
        self.assertEqual(rt.axes[1].snapshot["ErrorCode"], 0xA000)
        watched = rt.handle({"action": "observe", "seconds": 1.0})
        observed = self.run_job(rt, watched["job_id"], 5)
        self.assertGreater(min(s["valid_samples"] for s in observed["slaves"]), 0)
        self.assertFalse(observed["any_became_enabled"])
        self.assertFalse(observed["any_outputs_changed"])
        self.assertFalse(any(axis.enabled for axis in rt.axes))

    def test_velocity_run_with_halt_and_standstill_check(self):
        rt, _ = self.make("virtual:1")
        started = rt.handle({"action": "velocity-run", "slave": 1, "speed": 3000, "duration": 0.5, "rest": 0.2,
                             "reverse": True, "limit": 100000, "stop_window": 5, "stop_speed_window": 50,
                             "accel": 100000, "decel": 100000, "after": "stop"})
        self.assertTrue(started["ok"], started)
        result = self.run_job(rt, started["job_id"])
        self.assertTrue(result["ok"], result)
        self.assertEqual([run["speed"] for run in result["runs"]], [3000, -3000])
        self.assertTrue(result["stopped"])
        for run in result["runs"]:
            self.assertAlmostEqual(run["mean_speed_count_s"], run["speed"], delta=30)
        self.assertTrue(rt.axes[0].enabled)  # Halt keeps Operation enabled

    def test_dc_sync_mode_runs(self):
        rt, master = self.make("virtual:2", sync="dc")
        self.assertTrue(master._dc)
        self.assertEqual([s._dc for s in master.slaves], [(True, 2_000_000)] * 2)
        started = rt.handle({"action": "move-wait", "slave": 2, "target": -2000, "relative": False, **self.WAIT})
        result = self.run_job(rt, started["job_id"])
        self.assertTrue(result["ok"], result)
        self.assertEqual(sdo_int(master.slaves[1], 0x1C32, 1), 2)  # DC sync type written by Runtime.configure

    def test_describe_marks_the_simulation(self):
        _, master = self.make("virtual:2;lost=2@5-12;trip=1:0x2310@9;ackdelay=2:0.02")
        info = json.loads(json.dumps(master.describe()))
        self.assertTrue(info["simulated"])
        self.assertEqual(info["slave_count"], 2)
        self.assertEqual(info["lost"], {"2": {"at_s": 5.0, "recover_s": 12.0}})
        self.assertEqual(info["trips"], {"1": {"code": "0x2310", "at_s": 9.0}})
        self.assertIn("simulated", info["note"])
        self.assertGreaterEqual(info["elapsed_s"], 0)

    def test_shutdown_leaves_op_without_fault(self):
        rt, master = self.make("virtual:1")
        started = rt.handle({"action": "move-wait", "slave": 1, "target": 1000, "relative": False, **self.WAIT})
        self.run_job(rt, started["job_id"])
        rt.shutdown()
        master.read_state()
        self.assertEqual(master.slaves[0].state, ve.INIT_STATE)
        master.state = ve.PREOP_STATE
        master.write_state()
        self.assertEqual(sdo_int(master.slaves[0], 0x603F), 0)  # disabled before leaving OP: no 0xA000


class CommandLineDirectTests(unittest.TestCase):
    """zeroerr_ethercat direct path (no service) with pysoem replaced by the virtual backend."""

    def main(self, *argv):
        out = io.StringIO()
        with patch.object(cli, "backend", lambda *a, **k: ve.backend(), create=True), \
                contextlib.redirect_stdout(out):
            code = cli.main(list(argv))
        return code, json.loads(out.getvalue().strip().splitlines()[-1])

    def test_discover_lists_simulated_slaves(self):
        code, result = self.main("--interface", "virtual:2", "discover", "--expect-count", "2")
        self.assertEqual(code, 0, result)
        self.assertEqual(result["slave_count"], 2)
        self.assertEqual({s["identity"]["DeviceName"] for s in result["slaves"]}, {"VIRTUAL eRob (simulated)"})
        self.assertEqual({s["vendor_id"] for s in result["slaves"]}, {hex(ESI_VENDOR)})

    def test_empty_bus_reports_no_slave(self):
        code, result = self.main("--interface", "virtual:empty", "discover")
        self.assertEqual(result.get("slave_count", 0), 0)
        self.assertFalse(result.get("slaves"))

    def test_state_read_on_a_simulated_slave(self):
        code, result = self.main("--interface", "virtual:1;pos=1:42", "--slave", "1", "state", "read",
                                 "DeviceName", "Pos")
        self.assertEqual(code, 0, result)
        self.assertEqual([row["value"] for row in result["rows"]], ["VIRTUAL eRob (simulated)", 42])


if __name__ == "__main__":
    unittest.main()
