"""Offline multi-slave tests: a fake clock plus a minimal CiA402 / PP / PV drive model stand in for pysoem.
Every number inside FakeDrive (rated current, identity strings, serials) is a simulated value, not device data."""
import contextlib
import inspect
import io
import json
import math
import queue
import socket
import sys
import tempfile
import threading
import time
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import zeroerr_ethercat as cli
from zeroerr_ethercat import Connection, dictionary, key, parser, parse_points
import ethercat_runtime as runtime
from ethercat_runtime import RX_PDOS, TX_PDOS, Runtime, pdo_layout

SIGNED = ("SINT", "INT", "DINT", "LINT")
RX, TX = pdo_layout(RX_PDOS), pdo_layout(TX_PDOS)
BACKEND = SimpleNamespace(OP_STATE=8, INIT_STATE=1, al_status_code_to_string=lambda code: f"AL {code:#x}")


def alias_of(index, sub):
    obj = dictionary().get(key(index, sub))
    return obj.get("aliases", [obj["name"]])[0] if obj else None


def pack(layout, values):
    parts = []
    for index, sub, size in layout:
        obj = dictionary().get(key(index, sub), {})
        value = values.get(alias_of(index, sub), 0) if index else 0
        parts.append(int(value).to_bytes(size, "little", signed=obj.get("datatype") in SIGNED))
    return b"".join(parts)


def unpack(layout, raw):
    offset, result = 0, {}
    for index, sub, size in layout:
        data = raw[offset:offset + size]
        offset += size
        if index:
            result[index] = int.from_bytes(data, "little", signed=dictionary()[key(index, sub)]["datatype"] in SIGNED)
    return result


class Clock:
    def __init__(self, start=1000.0):
        self.now = start

    def perf_counter(self):
        return self.now

    def sleep(self, seconds):
        self.now += max(seconds, 0)


class RealClock:
    """Wall-clock variant for the loopback HTTP test."""

    @property
    def now(self):
        return time.perf_counter()


class FakeDrive:
    """One slave: CiA402 state follows the controlword; PP moves linearly at 0x6081, PV integrates 0x60FF.
    Halt (bit8) stops at once and keeps Operation Enabled; `creep` adds drift that ignores Halt.
    PP set-point handshake per manual V1.10 §5.6.1: a bit4 rising edge is accepted only while Statusword
    bit12 = 0; acceptance sets bit12, bit4 falling clears it (after `ack_hold` s, a simulated slow drive)."""

    def __init__(self, clock, position=0, rated_ma=3000, serial=1):
        self.clock = clock
        self.position = float(position)
        self.velocity = 0.0
        # Simulated values only: rated current, profile velocity, identity strings and numbers.
        self.coe = {(0x6075, 0): rated_ma, (0x6072, 0): 1000, (0x6081, 0): 0, (0x1010, 1): 2,
                    (0x1008, 0): b"SIM-eRob\0\0", (0x1009, 0): b"SIMH", (0x100A, 0): b"SIMS",
                    (0x2422, 0): 1, (0x1018, 1): 0x5A5A, (0x1018, 2): 0x1001, (0x1018, 4): serial}
        self.fail_reads = set()
        self.on_write = None
        self.creep = 0.0
        self.controlword = 0
        self.mode = 3
        self.target_velocity = 0
        self.latched = None
        self.ack = False             # Statusword bit12 in PP (set-point acknowledge)
        self.ack_hold = 0.0          # simulated: seconds bit12 stays 1 after bit4 falls
        self.ack_clear_at = None
        self.refuse_setpoint = False  # simulated: never accept a new set-point
        self.accepted_edges = 0
        self.ignored_edges = 0       # bit4 rising edges that found bit12 = 1 (manual: not accepted)
        self.history = [(clock.now, 0)]  # (time, controlword) on every change, as it reached the drive
        self.fault = False
        self.persist_fault = False   # simulated: cause still present, 0x80 cannot clear it
        self.error_code = 0
        self.state = 8
        self.al_status = 0
        self.setup_func = None
        self.writes = []
        self.last_time = clock.now
        self._output = b""
        self.input = pack(TX, {})

    def dc_sync(self, active, cycle_ns):
        pass

    def sdo_read(self, index, sub):
        if (index, sub) in self.fail_reads:
            raise RuntimeError("SDO read timeout (simulated)")
        value = round(self.position) if (index, sub) == (0x6064, 0) else self.coe.get((index, sub), 0)
        if isinstance(value, bytes):
            return value
        obj = dictionary()[key(index, sub)]
        return int(value).to_bytes((obj["bits"] + 7) // 8, "little", signed=obj["datatype"] in SIGNED)

    def sdo_write(self, index, sub, data):
        if self.on_write:
            data = self.on_write(index, sub, data)  # may raise (SDO abort) or alter the stored value
        self.writes.append((index, sub, data))
        obj = dictionary().get(key(index, sub))
        if obj and not obj["datatype"].startswith("STRING") and index != 0x1010:
            self.coe[(index, sub)] = int.from_bytes(data, "little", signed=obj["datatype"] in SIGNED)

    @property
    def output(self):
        return self._output

    @output.setter
    def output(self, raw):
        self._output = raw
        values = unpack(RX, raw)
        controlword = values[0x6040]
        self.mode = values[0x6060]
        self.target_velocity = values[0x60FF]
        if controlword != self.controlword:
            self.history.append((self.clock.now, controlword))
        if controlword & 0x0F != 0x0F:
            # Leaving Operation Enabled drops the set-point (CiA402; virtual_drive.to(OE) likewise starts
            # from the actual position on the next enable).
            self.ack, self.ack_clear_at, self.latched = False, None, None
        if self.mode == 1 and controlword & 0x10 and not self.controlword & 0x10:
            # PP latches the target on the rising edge of bit4, only while bit12 = 0
            if self.ack or self.refuse_setpoint:
                self.ignored_edges += 1
            else:
                self.latched = values[0x607A]
                self.ack, self.ack_clear_at = True, None
                self.accepted_edges += 1
        elif self.mode == 1 and self.controlword & 0x10 and not controlword & 0x10 and self.ack:
            self.ack_clear_at = self.clock.now + self.ack_hold
        self.controlword = controlword

    def statusword(self):
        if self.fault:
            return 0x0008
        word = {0x0F: 0x1637, 0x07: 0x1633, 0x06: 0x1631}.get(self.controlword & 0x0F, 0x1640)
        if self.mode == 1 and word & 0x6F == 0x27:
            word = word & ~0x1000 | (0x1000 if self.ack else 0)
        return word

    def step(self, now):
        dt = now - self.last_time
        self.last_time = now
        if self.ack_clear_at is not None and now >= self.ack_clear_at:
            self.ack, self.ack_clear_at = False, None
        if self.fault and self.controlword & 0x80 and not self.persist_fault:
            self.fault = False
            self.error_code = 0
        before = self.position
        self.position += self.creep * dt
        if self.statusword() & 0x6F == 0x27 and not self.controlword & 0x100:
            if self.mode == 1 and self.latched is not None:
                stride = self.coe.get((0x6081, 0), 0) * dt
                delta = self.latched - self.position
                self.position = self.latched if abs(delta) <= stride else self.position + (stride if delta > 0 else -stride)
            elif self.mode == 3:
                self.position += self.target_velocity * dt
        self.velocity = (self.position - before) / dt if dt > 0 else 0.0
        self.input = pack(TX, {"Statusword": self.statusword(), "Pos": round(self.position),
                               "SpdActual": round(self.velocity), "ModeDisplay": self.mode,
                               "ErrorCode": self.error_code, "CurrentActual": 100})


class RampDrive(FakeDrive):
    """Simulated PV drive whose Halt ramps the speed down at `decel` count/s² (FakeDrive stops at once), so a
    standstill check can be judged while the axis is still slowing down (R2-1). Simulated values only."""

    def __init__(self, clock, decel=2000, **kwargs):
        super().__init__(clock, **kwargs)
        self.decel = decel
        self.speed = 0.0

    def step(self, now):
        dt = now - self.last_time
        self.last_time = now
        if self.statusword() & 0x6F == 0x27 and self.mode == 3:
            if self.controlword & 0x100:
                self.speed = math.copysign(max(abs(self.speed) - self.decel * dt, 0.0), self.speed)
            else:
                self.speed = float(self.target_velocity)
        else:
            self.speed = 0.0
        self.position += self.speed * dt
        self.velocity = self.speed
        self.input = pack(TX, {"Statusword": self.statusword(), "Pos": round(self.position),
                               "SpdActual": round(self.speed), "ModeDisplay": self.mode,
                               "ErrorCode": self.error_code, "CurrentActual": 100})


class JitterDrive(FakeDrive):
    """Simulated: once halted the axis vibrates ±amplitude count around where it stopped, one swing per frame,
    so the position spread stays small while SpdActual stays large (R2-1). Simulated values only."""
    amplitude = 5

    def step(self, now):
        dt = now - self.last_time
        super().step(now)
        if self.controlword & 0x100 and dt > 0:
            self.sign = -getattr(self, "sign", 1)
            self.input = pack(TX, {"Statusword": self.statusword(),
                                   "Pos": round(self.position) + self.sign * self.amplitude,
                                   "SpdActual": round(2 * self.amplitude * self.sign / dt), "ModeDisplay": self.mode,
                                   "ErrorCode": self.error_code, "CurrentActual": 100})


class FakeBus:
    def __init__(self, clock, drives):
        self.clock = clock
        self.slaves = drives
        self.expected_wkc = 3 * len(drives)
        self.wkc_ok = True
        self.dc_time = 0
        self.state = 0

    def config_dc(self):
        pass

    def config_map(self):
        return 0

    def write_state(self):
        pass

    def read_state(self):
        pass

    def state_check(self, state, timeout):
        return state

    def send_processdata(self):
        pass

    def receive_processdata(self, timeout):
        for drive in self.slaves:
            drive.step(self.clock.now)
        return self.expected_wkc if self.wkc_ok else 0


class InlineThread:
    def __init__(self, target, daemon=False):
        self.target = target

    def start(self):
        self.target()


class MultiSlaveCase(unittest.TestCase):
    def setUp(self):
        self.clock = Clock()
        for patcher in (patch.object(runtime.time, "perf_counter", self.clock.perf_counter),
                        patch.object(runtime.time, "sleep", self.clock.sleep),
                        patch.object(runtime, "backend", return_value=BACKEND)):
            patcher.start()
            self.addCleanup(patcher.stop)

    def make(self, *positions, slave=None, setup=None, simulated=False, drive=FakeDrive):
        drives = [drive(self.clock, position=p, serial=1000 + i) for i, p in enumerate(positions, 1)]
        if setup:
            setup(drives)
        bus = FakeBus(self.clock, drives)
        connection = SimpleNamespace(master=bus, count=len(drives), interface="en5")
        if simulated:
            connection.simulated = True
        connection.read = lambda number, refs: Connection.read(connection, number, refs)
        return Runtime(connection, 2.0, "free", slave), drives, bus

    def inline_threads(self):
        patcher = patch.object(runtime.threading, "Thread", InlineThread)
        patcher.start()
        self.addCleanup(patcher.stop)

    def until(self, rt, predicate, seconds=30):
        end = self.clock.now + seconds
        while not predicate() and self.clock.now < end:
            rt.cycle()
        self.assertTrue(predicate(), "Condition was not met within virtual time")

    def run_job(self, rt, job_id, seconds=30):
        self.until(rt, lambda: rt.jobs[job_id]["done"], seconds)
        result = rt.handle({"action": "job-result", "job_id": job_id})
        json.dumps(result, ensure_ascii=False)  # results travel over HTTP as JSON
        json.dumps(rt.handle({"action": "status"}), ensure_ascii=False)
        return result

    def velocity(self, rt, slave, speed):
        # R2S3: motion states its end action; preserve without --seconds = start and keep running (old behaviour).
        return rt.handle({"action": "motion", "slave": slave, "mode": "velocity", "speed": speed, "after": "preserve"})

    def observe(self, rt, seconds, **extra):
        started = rt.handle({"action": "observe", "seconds": seconds, **extra})
        self.assertTrue(started["read_only"])
        return self.run_job(rt, started["job_id"], seconds + 5)


# Every motion job states its normal end action explicitly (--after); these tests keep the old behaviour.
# R2-1 decision (2026-10-22): a position job's standstill window defaults to the stable window, and the speed
# threshold has no default, so every position job states --stop-speed-window. 100 count/s is a test value
# (FakeDrive stops at once on Halt: SpdActual 0; creep tests set their own drift).
WAIT = {"speed": 20000, "position_window": 20, "stable_seconds": 0.1, "timeout": 2, "after": "preserve",
        "stop_speed_window": 100}
FAST = {**WAIT, "speed": 50000, "stable_seconds": 0.05}
Q0_POINTS = [{"target": 3000, "relative": False, "reference": "q0", "dwell_s": 0.1},
             {"target": 0, "relative": False, "reference": "q0", "dwell_s": 0.1}]


class RuntimeTests(MultiSlaveCase):
    def test_two_slaves_decode_and_encode_independently(self):
        rt, drives, _ = self.make(111, 222)
        self.assertEqual([axis.number for axis in rt.axes], [1, 2])
        self.assertTrue(all(drive.setup_func == rt.configure for drive in drives))
        self.assertEqual([axis.snapshot["Pos"] for axis in rt.axes], [111, 222])
        self.assertEqual([axis.outputs[0x607A] for axis in rt.axes], [111, 222])
        rt.axes[1].outputs[0x60FF] = 4321
        rt.cycle()
        self.assertEqual(len(drives[0].output), 16)
        self.assertEqual(unpack(RX, drives[0].output)[0x60FF], 0)
        self.assertEqual(unpack(RX, drives[1].output)[0x60FF], 4321)
        self.assertEqual(unpack(RX, drives[0].output)[0x607A], 111)
        self.assertEqual([axis.snapshot["TargetVelocity"] for axis in rt.axes], [0, 4321])
        self.assertEqual(rt.axes[0].snapshot["CurrentActual_mA"], 300.0)

    def test_motion_changes_only_target_slave(self):
        rt, drives, _ = self.make(0, 0)
        before = dict(rt.axes[0].outputs)
        result = self.velocity(rt, 2, 5000)
        self.assertTrue(result["ok"])
        self.assertEqual(result["slave"], 2)
        self.assertEqual(rt.axes[1].outputs[0x60FF], 5000)
        self.assertTrue(rt.axes[1].enabled)
        self.assertEqual(rt.axes[1].motion, "velocity")
        self.assertEqual(rt.axes[0].outputs, before)
        self.assertFalse(rt.axes[0].enabled)
        self.assertEqual(drives[0].controlword, 0)
        rt.pump_for(0.1)
        self.assertEqual(rt.axes[0].snapshot["Pos"], 0)
        self.assertGreater(rt.axes[1].snapshot["Pos"], 0)
        rt.abort_motion(2)
        self.assertEqual(rt.axes[1].outputs[0x6040], 0)
        self.assertEqual(rt.axes[0].outputs, before)

    def test_motion_requires_explicit_slave(self):
        rt, _, _ = self.make(0, 0)
        payloads = ({"action": "motion", "mode": "velocity", "speed": 1}, {"action": "stop"},
                    {"action": "disable"}, {"action": "fault-reset"}, {"action": "save"},
                    {"action": "state", "state_action": "read", "refs": ["Pos"]},
                    {"action": "move-wait", "target": 1, **WAIT},
                    {"action": "sequence", "points": [{"target": 1}], **WAIT})
        for payload in payloads:
            with self.assertRaisesRegex(ValueError, "requires --slave"):
                rt.handle(payload)
        self.assertFalse(any(axis.enabled for axis in rt.axes))
        with self.assertRaisesRegex(ValueError, r"1\.\.2"):
            rt.handle({"action": "status", "slave": 3})
        with self.assertRaisesRegex(ValueError, r"1\.\.2"):
            rt.handle({"action": "motion", "slave": 0, "mode": "velocity", "speed": 1})

    def test_status_lists_all_slaves_or_one(self):
        rt, _, _ = self.make(10, 20)
        everything = rt.handle({"action": "status"})
        self.assertEqual(everything["slave_count"], 2)
        self.assertEqual([s["slave"] for s in everything["slaves"]], [1, 2])
        self.assertEqual([s["pdo"]["Pos"] for s in everything["slaves"]], [10, 20])
        self.assertNotIn("slave", everything)
        self.assertEqual(everything["jobs"], [])
        one = rt.handle({"action": "status", "slave": 2})
        self.assertEqual((one["slave"], one["pdo"]["Pos"]), (2, 20))
        self.assertNotIn("slaves", one)

    def test_stop_all_and_disable_all(self):
        rt, drives, _ = self.make(0, 0)
        for number in (1, 2):
            self.velocity(rt, number, 1000 * number)
        result = rt.handle({"action": "stop-all"})
        self.assertEqual([s["slave"] for s in result["slaves"]], [1, 2])
        for axis, drive in zip(rt.axes, drives):
            self.assertTrue(axis.outputs[0x6040] & 0x100)
            self.assertEqual(axis.outputs[0x60FF], 0)
            self.assertIsNone(axis.motion)
            self.assertTrue(drive.controlword & 0x100)
        result = rt.handle({"action": "disable-all"})
        self.assertEqual(len(result["slaves"]), 2)
        for axis, drive in zip(rt.axes, drives):
            self.assertFalse(axis.enabled)
            self.assertEqual(axis.outputs[0x6040], 0)
            self.assertEqual(drive.statusword() & 0x6F, 0x40)

    def test_fault_on_one_slave_leaves_the_other_running(self):
        rt, drives, _ = self.make(0, 0)
        self.velocity(rt, 1, 1000)
        self.velocity(rt, 2, 2000)
        drives[0].fault = True
        drives[0].error_code = 0x730F
        rt.cycle()
        self.assertFalse(rt.axes[0].enabled)
        self.assertEqual(rt.axes[0].last_error, "CiA402 fault: 0x730F")
        self.assertEqual((rt.axes[0].outputs[0x60FF], rt.axes[0].outputs[0x6040]), (0, 0))
        self.assertTrue(rt.axes[1].enabled)
        self.assertEqual(rt.axes[1].outputs[0x60FF], 2000)
        self.assertIsNone(rt.axes[1].last_error)
        result = rt.handle({"action": "fault-reset", "slave": 1})
        self.assertEqual(result["slave"], 1)
        self.assertFalse(drives[0].fault)
        self.assertTrue(rt.axes[1].enabled)
        self.assertEqual(rt.axes[1].outputs[0x60FF], 2000)

    def test_wkc_loss_clears_every_slave_with_own_bus_error(self):
        rt, drives, bus = self.make(0, 0)
        self.velocity(rt, 1, 1000)
        bus.wkc_ok = False
        drives[1].al_status = 0x1A
        for _ in range(3):
            rt.cycle()
        for axis in rt.axes:
            self.assertEqual(axis.last_error, "Consecutive PDO communication failures")
            self.assertFalse(axis.enabled)
            self.assertEqual(axis.outputs[0x6040], 0)
            self.assertEqual(axis.snapshot["valid"], 0)
        self.assertEqual(rt.axes[0].bus_error["al_status"], 0)
        self.assertEqual(rt.axes[1].bus_error["al_status"], 0x1A)
        self.assertEqual(rt.axes[1].bus_error["description"], "AL 0x1a")

    def test_state_and_save_address_one_slave(self):
        rt, drives, _ = self.make(0, 0)
        written = rt.handle({"action": "state", "slave": 2, "state_action": "write", "items": ["Accel=250000"]})
        self.assertEqual(written["rows"][0]["after"], 250000)
        self.assertEqual(drives[1].coe[(0x6083, 0)], 250000)
        self.assertNotIn((0x6083, 0), drives[0].coe)
        read = rt.handle({"action": "state", "slave": 1, "state_action": "read", "refs": ["RatedCurrent"]})
        self.assertEqual((read["slave"], read["rows"][0]["value"]), (1, 3000))
        saved = rt.handle({"action": "save", "slave": 2})
        self.assertTrue(saved["saved"])
        self.assertIn((0x1010, 1, b"save"), drives[1].writes)
        self.assertNotIn((0x1010, 1, b"save"), drives[0].writes)

    def test_move_wait_reaches_target(self):
        rt, drives, _ = self.make(0)
        started = rt.handle({"action": "move-wait", "slave": 1, "target": 10000, **WAIT})
        self.assertTrue(started["ok"])
        self.assertEqual(started["target"], 10000)
        pending = rt.handle({"action": "job-result", "job_id": started["job_id"]})
        self.assertTrue(pending["pending"])
        self.assertEqual(pending["phase"], "moving")
        result = self.run_job(rt, started["job_id"])
        self.assertTrue(result["ok"])
        self.assertEqual((result["position"], result["distance"], result["completed_segments"]), (10000, 0, 1))
        self.assertAlmostEqual(result["arrival_s"], 0.61, delta=0.05)  # 0.5 s travel + 0.1 s stable + arm
        self.assertEqual(result["segments"][0]["result"], "ok")
        self.assertTrue(rt.axes[0].enabled)
        self.assertFalse(rt.axes[0].outputs[0x6040] & 0x100)
        self.assertEqual(drives[0].coe[(0x6081, 0)], 20000)
        again = rt.handle({"action": "move-wait", "slave": 1, "target": -4000, "relative": True, **WAIT})
        self.assertEqual(again["target"], 6000)
        self.assertEqual(self.run_job(rt, again["job_id"])["position"], 6000)

    def test_move_wait_timeout_halts_only_that_slave(self):
        rt, _, _ = self.make(0, 0)
        self.velocity(rt, 2, 3000)
        started = rt.handle({"action": "move-wait", "slave": 1, "target": 100000, **WAIT, "timeout": 1})
        result = self.run_job(rt, started["job_id"])
        self.assertFalse(result["ok"])
        self.assertIn("did not arrive", result["error"])
        self.assertIn("100000", result["error"])
        self.assertEqual(result["segments"][0]["result"], "timeout")
        self.assertAlmostEqual(result["position"], 20000, delta=300)
        self.assertTrue(rt.axes[0].outputs[0x6040] & 0x100)
        self.assertEqual(rt.axes[0].outputs[0x60FF], 0)
        self.assertTrue(rt.axes[1].enabled)
        self.assertEqual(rt.axes[1].outputs[0x60FF], 3000)
        self.assertFalse(rt.axes[1].outputs[0x6040] & 0x100)
        position = rt.axes[0].snapshot["Pos"]
        rt.pump_for(0.1)
        self.assertEqual(rt.axes[0].snapshot["Pos"], position)

    def test_sequence_records_each_segment(self):
        rt, _, _ = self.make(0)
        points = [{"target": 10000, "relative": False, "dwell_s": 0.2},
                  {"target": -5000, "relative": True, "dwell_s": 0.1}]
        started = rt.handle({"action": "sequence", "slave": 1, "points": points, "rounds": 2, **WAIT,
                             "speed": 50000, "position_window": 10, "stable_seconds": 0.05})
        self.assertEqual(started["total_segments"], 4)
        result = self.run_job(rt, started["job_id"])
        self.assertTrue(result["ok"])
        self.assertEqual(result["completed_segments"], 4)
        segments = result["segments"]
        self.assertEqual([s["target"] for s in segments], [10000, 5000, 10000, 5000])
        self.assertEqual([(s["round"], s["index"]) for s in segments], [(1, 1), (1, 2), (2, 1), (2, 2)])
        self.assertEqual([s["start_position"] for s in segments], [0, 10000, 5000, 10000])
        self.assertEqual([s["result"] for s in segments], ["ok"] * 4)
        self.assertTrue(all(s["position"] == s["target"] for s in segments))
        self.assertAlmostEqual(segments[0]["arrival_s"], 0.26, delta=0.05)
        self.assertAlmostEqual(segments[1]["arrival_s"], 0.16, delta=0.05)
        for segment, dwell in zip(segments, (0.2, 0.1, 0.2, 0.1)):
            self.assertEqual(segment["dwell_s"], dwell)
            self.assertGreaterEqual(segment["dwell_actual_s"], dwell)
            self.assertLess(segment["dwell_actual_s"], dwell + 0.01)
        self.assertEqual(result["position"], 5000)
        self.assertTrue(rt.axes[0].enabled)

    def test_sequence_failure_halts_and_stops_remaining_segments(self):
        rt, drives, _ = self.make(0, 0)
        self.velocity(rt, 2, 1000)
        points = [{"target": 10000, "relative": False, "dwell_s": 0.1},
                  {"target": 20000, "relative": False, "dwell_s": 0.1}]
        started = rt.handle({"action": "sequence", "slave": 1, "points": points, "rounds": 3, **WAIT,
                             "speed": 50000, "stable_seconds": 0.05})
        job = rt.jobs[started["job_id"]]
        self.until(rt, lambda: job["index"] == 1 and job["phase"] == "moving")
        drives[0].fault = True
        drives[0].error_code = 0x7500
        result = self.run_job(rt, started["job_id"])
        self.assertFalse(result["ok"])
        self.assertEqual(result["error"], "CiA402 fault: 0x7500")
        self.assertEqual((result["completed_segments"], len(result["segments"])), (1, 2))
        self.assertEqual([s["result"] for s in result["segments"]], ["ok", "fault"])
        self.assertTrue(rt.axes[0].outputs[0x6040] & 0x100)
        self.assertEqual(rt.axes[0].outputs[0x60FF], 0)
        self.assertTrue(rt.axes[1].enabled)
        self.assertEqual(rt.axes[1].outputs[0x60FF], 1000)
        rt.pump_for(0.5)
        self.assertEqual(len(job["segments"]), 2)

    def test_job_rejects_busy_slave_and_stop_cancels(self):
        rt, _, _ = self.make(0)
        started = rt.handle({"action": "move-wait", "slave": 1, "target": 100000, **WAIT, "speed": 1000, "timeout": 60})
        with self.assertRaisesRegex(RuntimeError, "already has a running job"):
            rt.handle({"action": "move-wait", "slave": 1, "target": 5, **WAIT})
        status = rt.handle({"action": "status"})
        self.assertEqual(status["jobs"][0]["job_id"], started["job_id"])
        self.assertEqual(status["slaves"][0]["job"], started["job_id"])
        stopped = rt.handle({"action": "stop", "slave": 1})
        self.assertEqual(stopped["cancelled_jobs"], [started["job_id"]])
        self.assertTrue(stopped["halt_sent"])
        result = rt.handle({"action": "job-result", "job_id": started["job_id"]})
        self.assertFalse(result["ok"])
        self.assertIn("stop", result["error"])
        self.assertEqual(result["segments"][0]["result"], "cancelled")
        self.assertTrue(result["halt_sent"])
        self.assertTrue(result["stopped"])
        self.assertEqual(rt.handle({"action": "status"})["jobs"], [])
        with self.assertRaisesRegex(ValueError, "Unknown job"):
            rt.handle({"action": "job-result", "job_id": "nope"})
        outputs = dict(rt.axes[0].outputs)
        with self.assertRaisesRegex(ValueError, "timeout must be greater than 0"):
            rt.handle({"action": "move-wait", "slave": 1, "target": 5, **WAIT, "timeout": 0})
        # Halt (0x6040 bit8) stops the movement per 0x605D, default 1 = slow-down ramp; the drive stays in
        # Operation Enabled (manual v1.10 PP/CSV/PV control-word tables, §8.2.73). Only 0x605D=0 would disable.
        # So the axis is still enabled; what must hold is that the rejected request left the Halt and every
        # target untouched.
        self.assertTrue(rt.axes[0].enabled)
        self.assertEqual(rt.axes[0].outputs, outputs)
        self.assertTrue(rt.axes[0].outputs[0x6040] & 0x100)
        self.assertIsNone(rt.axes[0].motion)
        position = rt.axes[0].snapshot["Pos"]
        rt.pump_for(0.2)
        self.assertEqual(rt.axes[0].snapshot["Pos"], position)

    def test_capture_prefixes_columns_per_slave_and_summarises(self):
        rt, _, _ = self.make(0, 0)
        self.inline_threads()
        self.velocity(rt, 1, 10000)
        self.velocity(rt, 2, -4000)
        with tempfile.TemporaryDirectory() as tmp:
            out = Path(tmp) / "multi.csv"
            started = rt.handle({"action": "capture", "seconds": 0.1, "output": str(out), "after": "stop",
                                 "interval_ms": 0, "stop_window": 0, "stop_speed_window": 10})
            self.assertEqual(started["slaves"], [1, 2])
            self.until(rt, lambda: started["capture_id"] in rt.capture_results)
            result = rt.capture_results[started["capture_id"]]
            header = out.read_text(encoding="utf-8-sig").splitlines()[0].split(",")
        self.assertEqual(header[:5], ["sample", "host_time_s", "cycle_interval_s", "wkc", "valid"])
        for name in ("s1_Pos", "s2_Pos", "s1_SpdActual", "s2_Statusword", "s1_TargetVelocity",
                     "s2_Controlword", "s1_CurrentActual_mA", "s2_ErrorCode"):
            self.assertIn(name, header)
        self.assertNotIn("Pos", header)
        self.assertTrue(result["ok"])
        self.assertEqual([s["slave"] for s in result["slaves"]], [1, 2])
        first, second = result["slaves"]
        self.assertEqual((first["samples"], first["valid_samples"]), (result["samples"], result["valid_samples"]))
        self.assertGreater(first["position_delta_count"], 0)
        self.assertLess(second["position_delta_count"], 0)
        self.assertAlmostEqual(first["mean_speed_count_s"], 10000, delta=1)
        self.assertAlmostEqual(second["mean_speed_count_s"], -4000, delta=1)
        self.assertEqual(first["enabled_samples"], first["valid_samples"])
        self.assertEqual(result["completion_action"], "stop")
        self.assertNotIn("mean_speed_count_s", result)
        for axis in rt.axes:
            self.assertTrue(axis.outputs[0x6040] & 0x100)

    def test_capture_selected_slaves_only(self):
        rt, _, _ = self.make(0, 0)
        self.inline_threads()
        with tempfile.TemporaryDirectory() as tmp:
            out = Path(tmp) / "one.csv"
            started = rt.handle({"action": "capture", "seconds": 0.02, "output": str(out), "after": "preserve",
                                 "slaves": [2]})
            self.until(rt, lambda: started["capture_id"] in rt.capture_results)
            header = out.read_text(encoding="utf-8-sig").splitlines()[0].split(",")
        self.assertIn("s2_Pos", header)
        self.assertNotIn("s1_Pos", header)
        result = rt.capture_results[started["capture_id"]]
        self.assertEqual([s["slave"] for s in result["slaves"]], [2])
        self.assertIn("position_delta_count", result)  # one captured slave keeps the flat summary
        with self.assertRaisesRegex(ValueError, r"1\.\.2"):
            rt.handle({"action": "capture", "seconds": 1, "output": str(out), "after": "preserve", "slaves": [3]})

    def test_single_slave_legacy_usage_still_works(self):
        rt, _, _ = self.make(500, slave=1)
        status = rt.handle({"action": "status"})
        self.assertEqual((status["slave"], status["slave_count"], status["pdo"]["Pos"]), (1, 1, 500))
        self.assertFalse(status["enabled"])
        self.assertEqual(status["slaves"][0]["pdo"]["Pos"], 500)
        result = rt.handle({"action": "motion", "slave": 1, "mode": "position", "target": 1000, "relative": True,
                            "speed": 10000, "after": "preserve"})
        self.assertTrue(result["ok"])
        # Manual V1.10 §5.6.1 step 4: after Statusword bit12 = 1 the master releases bit4 (0x3F -> 0x2F).
        self.assertEqual((rt.axes[0].outputs[0x607A], rt.axes[0].outputs[0x6040]), (1500, 0x2F))
        rt.pump_for(0.3)
        self.assertEqual(rt.axes[0].snapshot["Pos"], 1500)
        stopped = rt.handle({"action": "stop", "slave": 1})
        self.assertEqual(stopped["slave"], 1)
        for name in ("enabled", "pdo", "last_error"):
            self.assertIn(name, stopped)
        self.inline_threads()
        with tempfile.TemporaryDirectory() as tmp:
            out = Path(tmp) / "legacy.csv"
            started = rt.handle({"action": "capture", "slave": 1, "seconds": 0.02, "output": str(out),
                                 "after": "preserve", "interval_ms": 0})
            self.until(rt, lambda: started["capture_id"] in rt.capture_results)
            self.assertIn("s1_Pos", out.read_text(encoding="utf-8-sig").splitlines()[0])
        self.assertEqual(rt.capture_results[started["capture_id"]]["position_delta_count"], 0)
        closed = rt.handle({"action": "close"})
        self.assertEqual(len(closed["slaves"]), 1)
        self.assertFalse(rt.running)
        self.assertFalse(rt.axes[0].enabled)
        with self.assertRaisesRegex(ValueError, r"Only 1 slave\(s\) found"):
            self.make(0, slave=2)


class JobSafetyTests(MultiSlaveCase):
    def test_failed_job_reports_halt_sent_and_stopped(self):
        rt, _, _ = self.make(0)
        started = rt.handle({"action": "move-wait", "slave": 1, "target": 100000, **WAIT, "timeout": 0.5})
        result = self.run_job(rt, started["job_id"])
        self.assertFalse(result["ok"])
        self.assertEqual(result["failed_slaves"], [1])
        self.assertTrue(result["halt_sent"])
        self.assertTrue(result["stopped"])
        stop = result["stops"][0]
        self.assertEqual(stop["slave"], 1)
        self.assertLessEqual(stop["spread_count"], WAIT["position_window"])
        self.assertGreaterEqual(stop["confirm_s"], 0.2)
        halt = result["halts"][0]["time"]
        self.assertIsNotNone(halt["host_time_s"])
        self.assertIsNotNone(halt["wall_time_s"])

    def test_stop_confirms_only_when_a_window_is_given(self):
        rt, _, _ = self.make(0)
        self.velocity(rt, 1, 5000)
        plain = rt.handle({"action": "stop", "slave": 1})
        # Halt is always sent, but without --stop-window standstill is unconfirmed, so ok must not be true.
        self.assertFalse(plain["ok"])
        self.assertFalse(plain["confirmed"])
        self.assertIn("--stop-window", plain["error"])
        self.assertTrue(plain["halt_sent"])
        self.assertIsNone(plain["stopped"])
        self.assertIsNotNone(plain["halt_time"]["host_time_s"])
        self.velocity(rt, 1, 5000)
        confirmed = rt.handle({"action": "stop", "slave": 1, "stop_window": 0, "stop_speed_window": 10})
        self.assertTrue(confirmed["ok"])
        self.assertTrue(confirmed["stopped"])
        self.assertEqual(confirmed["stop_check"]["spread_count"], 0)
        self.assertAlmostEqual(confirmed["stop_check"]["confirm_s"], 0.2, delta=0.01)

    def test_unconfirmed_standstill_is_reported(self):
        rt, drives, _ = self.make(0)
        self.velocity(rt, 1, 5000)
        drives[0].creep = 1000  # simulated drift that Halt cannot stop
        # Speed threshold above the 1000 count/s drift: this test is about the position spread (R2-1 decision:
        # a window always comes with --stop-speed-window).
        result = rt.handle({"action": "stop", "slave": 1, "stop_window": 5, "stop_speed_window": 2000,
                            "stop_timeout": 0.5})
        self.assertFalse(result["ok"])
        self.assertTrue(result["halt_sent"])
        self.assertFalse(result["stopped"])
        self.assertIn("did not confirm standstill", result["error"])
        self.assertIn("did not stabilize", result["stop_check"]["reason"])
        with self.assertRaisesRegex(ValueError, "cannot exceed 10"):
            rt.handle({"action": "stop", "slave": 1, "stop_window": 5, "stop_speed_window": 10, "stop_timeout": 11})

    def test_motion_is_rejected_while_a_job_owns_the_slave(self):
        rt, _, _ = self.make(0, 0)
        started = rt.handle({"action": "move-wait", "slave": 1, "target": 100000, **WAIT, "timeout": 30})
        with self.assertRaisesRegex(RuntimeError, "already has a running job"):
            self.velocity(rt, 1, 1000)
        self.assertFalse(rt.jobs[started["job_id"]]["done"])
        self.assertEqual(rt.axes[0].outputs[0x607A], 100000)
        self.assertTrue(self.velocity(rt, 2, 1000)["ok"])  # the other slave stays free

    def test_service_loop_rejection_does_not_touch_the_running_slave(self):
        rt, _, _ = self.make(0)
        started = rt.handle({"action": "move-wait", "slave": 1, "target": 100000, **WAIT, "timeout": 30})
        requests, replies = queue.Queue(), []
        for payload in ({"action": "move-wait", "slave": 1, "target": 5, **WAIT},
                        {"action": "job-result", "job_id": started["job_id"]}, {"action": "close"}):
            result = {}
            requests.put((payload, threading.Event(), result))
            replies.append(result)
        runtime.run_loop(rt, requests)
        busy, progress, closed = (reply["response"] for reply in replies)
        self.assertIn("already has a running job", busy["error"])
        self.assertTrue(progress["pending"])
        self.assertEqual(progress["phase"], "moving")  # before the fix the rejection disabled slave 1
        self.assertTrue(closed["ok"])
        self.assertFalse(rt.running)


class VelocityRunTests(MultiSlaveCase):
    RUN = {"action": "velocity-run", "slave": 1, "speed": 10000, "duration": 2.0, "rest": 1.0, "reverse": True,
           "rounds": 2, "limit": 50000, "stop_window": 0, "stop_speed_window": 10, "after": "stop"}

    def test_profile_timestamps_and_mean_speed(self):
        rt, _, _ = self.make(0, 0)
        started = rt.handle(dict(self.RUN))
        self.assertEqual((started["total_segments"], started["q0"]), (4, 0))
        result = self.run_job(rt, started["job_id"], 30)
        self.assertTrue(result["ok"], result.get("error"))
        runs = result["runs"]
        self.assertEqual([r["speed"] for r in runs], [10000, -10000, 10000, -10000])
        self.assertEqual([(r["round"], r["index"]) for r in runs], [(1, 1), (1, 2), (2, 1), (2, 2)])
        for run in runs:
            self.assertEqual(run["result"], "ok")
            sent, halted = run["command"]["host_time_s"], run["halt"]["host_time_s"]
            self.assertAlmostEqual(halted - sent, 2.0, delta=0.005)  # t0 = frame that carried the speed
            self.assertIsNotNone(run["command"]["wall_time_s"])
            self.assertEqual(run["measure_window_s"], [1.5, 2.0])
            self.assertGreater(run["samples_in_window"], 200)
            self.assertAlmostEqual(run["mean_speed_count_s"], run["speed"], delta=1)
            self.assertAlmostEqual(run["mean_speed_from_position_count_s"], run["speed"], delta=20)
            self.assertTrue(run["stop"]["stopped"])
        for previous, run in zip(runs, runs[1:]):
            confirmed = previous["halt"]["host_time_s"] + previous["stop"]["confirm_s"]
            self.assertGreaterEqual(run["command"]["host_time_s"] - confirmed, 1.0 - 0.005)
            self.assertGreaterEqual(previous["rest_actual_s"], 1.0)
        self.assertIsNone(runs[-1]["rest_actual_s"])
        self.assertAlmostEqual(result["max_excursion_count"], 20000, delta=60)
        self.assertIsNone(result["limit_exceeded"])
        self.assertTrue(result["halt_sent"])
        self.assertTrue(result["stopped"])
        self.assertEqual(result["completed_rounds"], 2)
        self.assertEqual(result["non_target"][0]["max_abs_change_count"], 0)
        self.assertTrue(rt.axes[0].enabled)  # ends halted in Operation Enabled, not disabled
        self.assertTrue(rt.axes[0].outputs[0x6040] & 0x100)

    def test_limit_crossing_halts_immediately(self):
        rt, _, _ = self.make(0)
        started = rt.handle({**self.RUN, "limit": 5000})
        result = self.run_job(rt, started["job_id"], 30)
        self.assertFalse(result["ok"])
        self.assertIn("position limit exceeded", result["error"])
        self.assertEqual(result["failed_slaves"], [1])
        self.assertGreater(abs(result["limit_exceeded"]["excursion_count"]), 5000)
        self.assertLessEqual(result["max_excursion_count"], 5000 + 2 * 20)  # one cycle at 10000 count/s
        self.assertEqual([r["result"] for r in result["runs"]], ["limit"])
        self.assertTrue(result["halt_sent"])
        self.assertTrue(result["stopped"])
        self.assertTrue(rt.axes[0].outputs[0x6040] & 0x100)

    def test_requires_limit_and_stop_window_before_touching_the_drive(self):
        rt, _, _ = self.make(0)
        for missing, message in (("limit", "--limit"), ("stop_window", "--stop-window")):
            with self.assertRaisesRegex(ValueError, message):
                rt.handle({k: v for k, v in self.RUN.items() if k != missing})
        with self.assertRaisesRegex(ValueError, "measurement window"):
            rt.handle({**self.RUN, "measure_start": 1.9, "measure_end": 1.5})
        self.assertFalse(rt.axes[0].enabled)
        self.assertEqual(rt.jobs, {})


class MultiAxisJobTests(MultiSlaveCase):
    def test_single_axis_job_reports_non_target_axes(self):
        rt, _, _ = self.make(100, 200)
        started = rt.handle({"action": "sequence", "slave": 1, "points": Q0_POINTS, "rounds": 2, **FAST,
                             "others_window": 10})
        result = self.run_job(rt, started["job_id"])
        self.assertTrue(result["ok"], result.get("error"))
        self.assertEqual(result["q0"], {1: 100})
        self.assertEqual([s["target"] for s in result["segments"]], [3100, 100, 3100, 100])
        self.assertEqual([s["reference"] for s in result["segments"]], ["q0"] * 4)
        self.assertEqual(result["completed_rounds"], 2)
        self.assertEqual(result["max_position_error_count"], 0)
        self.assertEqual(result["non_target"], [{"slave": 2, "start_position": 200, "max_abs_change_count": 0,
                                                 "outputs_changed": False}])
        self.assertTrue(result["non_target_within_window"])
        self.assertTrue(result["stopped"])
        self.assertFalse(result["halt_sent"])

    def test_non_target_motion_is_flagged(self):
        rt, _, _ = self.make(0, 0)
        started = rt.handle({"action": "sequence", "slave": 1, "points": Q0_POINTS, "rounds": 4, **FAST,
                             "others_window": 10})
        self.velocity(rt, 2, 2000)  # enabling slave 2 alone takes > 0.5 s; the job is still running after it
        result = self.run_job(rt, started["job_id"])
        watch = result["non_target"][0]
        self.assertTrue(watch["outputs_changed"])
        self.assertGreater(watch["max_abs_change_count"], 10)
        self.assertFalse(result["non_target_within_window"])

    def test_queue_moves_one_axis_after_another(self):
        rt, _, _ = self.make(0, 1000, 2000)
        lanes = [{"slave": n, "points": Q0_POINTS} for n in (1, 2, 3)]
        started = rt.handle({"action": "queue", "lanes": lanes, "rounds": 2, **FAST})
        self.assertEqual((started["slaves"], started["total_segments"]), ([1, 2, 3], 12))
        result = self.run_job(rt, started["job_id"], 60)
        self.assertTrue(result["ok"], result.get("error"))
        segments = result["segments"]
        self.assertEqual([s["slave"] for s in segments], [1, 1, 2, 2, 3, 3] * 2)
        self.assertEqual([s["target"] for s in segments], [3000, 0, 4000, 1000, 5000, 2000] * 2)
        for previous, segment in zip(segments, segments[1:]):
            # the next target goes out only after the previous segment arrived, held still and dwelt
            self.assertGreaterEqual(segment["command"]["host_time_s"],
                                    previous["arrived_host_s"] + previous["dwell_s"])
        self.assertEqual(result["completed_rounds"], 2)
        self.assertEqual(result["order"], [1, 2, 3])
        self.assertTrue(result["stopped"])

    def test_queue_failure_halts_every_axis_and_skips_the_rest(self):
        rt, drives, _ = self.make(0, 0, 0)
        lanes = [{"slave": n, "points": Q0_POINTS} for n in (1, 2, 3)]
        started = rt.handle({"action": "queue", "lanes": lanes, **FAST})
        job = rt.jobs[started["job_id"]]
        self.until(rt, lambda: job["segments"][-1]["slave"] == 2 and job["phase"] == "moving")
        drives[1].fault = True
        drives[1].error_code = 0x7500
        result = self.run_job(rt, started["job_id"])
        self.assertFalse(result["ok"])
        self.assertEqual(result["failed_slaves"], [2])
        self.assertEqual([(s["slave"], s["result"]) for s in result["segments"]], [(1, "ok"), (1, "ok"), (2, "fault")])
        self.assertTrue(all(axis.outputs[0x6040] & 0x100 for axis in rt.axes))
        self.assertEqual(rt.axes[2].outputs[0x607A], 0)  # slave 3 never received a target
        self.assertEqual(len(result["stops"]), 3)
        self.assertTrue(result["stopped"])

    def test_multi_move_runs_lanes_concurrently_and_reports_skew(self):
        rt, _, _ = self.make(0, 0)
        lanes = [{"slave": 1, "points": [{"target": 5000, "reference": "q0"}, {"target": 0, "reference": "q0"}]},
                 {"slave": 2, "points": [{"target": 2000, "reference": "q0"}, {"target": 0, "reference": "q0"}]}]
        started = rt.handle({"action": "multi-move", "lanes": lanes, "rounds": 2, "total_timeout": 45, **FAST})
        result = self.run_job(rt, started["job_id"], 60)
        self.assertTrue(result["ok"], result.get("error"))
        self.assertFalse(result["synchronized"])
        self.assertIn("not synchronized", result["note"])
        self.assertEqual(result["completed_rounds"], 2)
        self.assertEqual([lane["slave"] for lane in result["lanes"]], [1, 2])
        timing = result["timing"]
        self.assertEqual(timing["first_command_skew_s"], 0)
        self.assertGreater(timing["max_arrival_skew_s"], 0.03)  # 5000 vs 2000 count at one profile speed
        self.assertEqual(len(timing["segments"]), 4)
        self.assertIsNotNone(timing["finish_skew_s"])
        with self.assertRaisesRegex(ValueError, "--total-timeout"):
            rt.handle({"action": "multi-move", "lanes": lanes, **FAST})

    def test_multi_move_any_failure_halts_all_axes(self):
        rt, drives, _ = self.make(0, 0)
        lanes = [{"slave": n, "points": [{"target": 100000, "reference": "q0"}]} for n in (1, 2)]
        started = rt.handle({"action": "multi-move", "lanes": lanes, "total_timeout": 45, **FAST, "timeout": 30})
        rt.pump_for(0.1)
        drives[0].fault = True
        result = self.run_job(rt, started["job_id"])
        self.assertFalse(result["ok"])
        self.assertEqual(result["failed_slaves"], [1])
        self.assertEqual([s["result"] for s in result["segments"]], ["fault", "aborted"])
        self.assertTrue(all(axis.outputs[0x6040] & 0x100 for axis in rt.axes))
        self.assertTrue(result["stopped"])
        # Slave 2 is halted half-way with its old PP target still set; a new job is refused until it is
        # disabled (stale-target rule, same as CANopen prepare_pp), so disable it first.
        rt.handle({"action": "disable", "slave": 2})
        timed = rt.handle({"action": "multi-move", "lanes": [{"slave": 2, "points": [{"target": 100000,
                                                                                    "reference": "q0"}]}],
                           "total_timeout": 0.3, **FAST, "timeout": 30})
        result = self.run_job(rt, timed["job_id"])
        self.assertIn("total duration exceeded", result["error"])
        self.assertEqual(result["segments"][0]["result"], "timeout")
        self.assertLess(result["elapsed_s"], 0.6)


    def test_stopping_one_slave_cancels_the_whole_multi_axis_job(self):
        rt, _, _ = self.make(0, 0, 0)
        lanes = [{"slave": n, "points": [{"target": 100000, "reference": "q0"}]} for n in (1, 2)]
        started = rt.handle({"action": "multi-move", "lanes": lanes, "total_timeout": 45, **FAST, "timeout": 30})
        pending = rt.handle({"action": "job-result", "job_id": started["job_id"]})
        self.assertTrue(pending["pending"])
        self.assertEqual([lane["slave"] for lane in pending["lanes"]], [1, 2])
        listed = rt.handle({"action": "status"})
        self.assertEqual(listed["jobs"][0]["slaves"], [1, 2])
        self.assertEqual([s["job"] for s in listed["slaves"]], [started["job_id"]] * 2 + [None])
        with self.assertRaisesRegex(RuntimeError, "Slave 2 already has a running job"):
            rt.handle({"action": "move-wait", "slave": 2, "target": 1, **WAIT})
        stopped = rt.handle({"action": "stop", "slave": 1, "stop_window": 20, "stop_speed_window": 10})
        self.assertTrue(stopped["stopped"])
        self.assertEqual(stopped["cancelled_jobs"], [started["job_id"]])
        result = rt.handle({"action": "job-result", "job_id": started["job_id"]})
        self.assertEqual([s["result"] for s in result["segments"]], ["cancelled", "cancelled"])
        self.assertTrue(result["stopped"])
        self.assertTrue(rt.axes[1].outputs[0x6040] & 0x100)  # slave 2 belongs to the cancelled task
        self.assertFalse(rt.axes[2].outputs[0x6040] & 0x100)  # slave 3 was never part of it


class ObservationTests(MultiSlaveCase):
    def test_read_only_window_keeps_start_and_end_snapshots(self):
        rt, _, _ = self.make(10, 20)
        outputs = [dict(a.outputs) for a in rt.axes]
        result = self.observe(rt, 10)
        self.assertTrue(result["read_only"])
        self.assertAlmostEqual(result["elapsed_s"], 10, delta=0.01)
        self.assertEqual([s["slave"] for s in result["slaves"]], [1, 2])
        for entry, position in zip(result["slaves"], (10, 20)):
            for snap in (entry["start"], entry["end"]):
                self.assertEqual(snap["pdo"]["Pos"], position)
                self.assertFalse(snap["enabled"])
                self.assertEqual(snap["identity"]["DeviceName"], "SIM-eRob")
                self.assertIsNotNone(snap["wall_time_s"])
            self.assertEqual(entry["enabled_samples"], 0)
            self.assertFalse(entry["outputs_changed"])
            self.assertEqual(entry["controlwords_sent"], ["0x0000"])
            self.assertEqual(entry["max_abs_change_count"], 0)
            self.assertGreater(entry["valid_samples"], 4000)
        self.assertEqual([dict(a.outputs) for a in rt.axes], outputs)
        self.assertFalse(result["any_became_enabled"])

    def test_stop_disable_close_then_reconnect_stays_passive(self):
        rt, drives, _ = self.make(0)
        rt.handle({"action": "motion", "slave": 1, "mode": "position", "target": 3000, "relative": True,
                   "speed": 1000, "after": "preserve"})
        rt.pump_for(1.0)
        stopped = rt.handle({"action": "stop", "slave": 1, "stop_window": 0, "stop_speed_window": 10})
        self.assertTrue(stopped["stopped"])
        halted_at = rt.axes[0].snapshot["Pos"]
        self.assertLess(halted_at, 3000)
        self.assertTrue(rt.handle({"action": "disable", "slave": 1})["ok"])
        self.assertTrue(rt.handle({"action": "close"})["ok"])
        rt.shutdown()
        again = Runtime(rt.connection, 2.0, "free")  # reconnect
        self.assertFalse(again.axes[0].enabled)
        self.assertEqual(again.axes[0].outputs[0x607A], halted_at)  # current position, not the old target
        self.assertEqual((again.axes[0].outputs[0x60FF], again.axes[0].outputs[0x6040]), (0, 0))
        entry = self.observe(again, 5)["slaves"][0]
        self.assertFalse(entry["became_enabled"])
        self.assertEqual(entry["enabled_samples"], 0)
        self.assertFalse(entry["outputs_changed"])
        self.assertEqual(entry["max_abs_change_count"], 0)
        self.assertEqual(drives[0].controlword, 0)

    def test_reconnect_after_crash_disables_and_does_not_replay(self):
        rt, drives, _ = self.make(0)
        self.velocity(rt, 1, 5000)  # the service dies here without close
        again = Runtime(rt.connection, 2.0, "free")
        self.assertEqual(drives[0].controlword, 0)
        self.assertEqual(drives[0].statusword() & 0x6F, 0x40)
        entry = self.observe(again, 5)["slaves"][0]
        self.assertFalse(entry["became_enabled"])
        self.assertEqual(entry["enabled_samples"], 0)
        self.assertEqual(entry["max_abs_change_count"], 0)
        self.assertEqual(again.axes[0].outputs[0x60FF], 0)

    def test_fault_reset_once_then_passive(self):
        rt, drives, _ = self.make(0)
        self.velocity(rt, 1, 2000)
        drives[0].fault = True
        drives[0].error_code = 0x730F
        rt.cycle()
        status = rt.handle({"action": "status", "slave": 1})
        self.assertEqual((status["pdo"]["ErrorCode"], status["last_error"]), (0x730F, "CiA402 fault: 0x730F"))
        reset = rt.handle({"action": "fault-reset", "slave": 1})
        self.assertTrue(reset["fault_before"])
        self.assertEqual(reset["error_code_before"], "0x730F")
        self.assertTrue(reset["fault_cleared"])
        self.assertFalse(reset["enabled"])
        result = self.observe(rt, 5)
        entry = result["slaves"][0]
        self.assertFalse(entry["became_enabled"])
        self.assertEqual(entry["enabled_samples"], 0)
        self.assertFalse(entry["outputs_changed"])
        self.assertEqual(entry["max_abs_change_count"], 0)
        self.assertFalse(result["any_fault"])


class ParamRoundtripTests(MultiSlaveCase):
    def roundtrip(self, rt, **payload):
        return rt.handle({"action": "param-roundtrip", "slave": 1, "object": "ProfileVelocity", "value": 30000,
                          **payload})

    def test_backup_write_readback_restore_without_saving(self):
        rt, drives, _ = self.make(0, 0)
        drives[0].coe[(0x6081, 0)] = 12345
        result = self.roundtrip(rt)
        self.assertTrue(result["ok"], result.get("error"))
        self.assertEqual((result["object"], result["original"], result["readback"], result["restored"]),
                         ("0x6081:0", 12345, 30000, 12345))
        self.assertTrue(result["restore_ok"])
        self.assertFalse(result["saved"])
        self.assertEqual([s["step"] for s in result["steps"]], ["backup", "write", "readback", "restore", "verify"])
        self.assertEqual(drives[0].coe[(0x6081, 0)], 12345)
        self.assertFalse(any(index == 0x1010 for index, _, _ in drives[0].writes))
        self.assertEqual(drives[1].writes, [])

    def test_refuses_pdo_objects_store_enabled_axis_and_same_value(self):
        rt, drives, _ = self.make(0)
        with self.assertRaisesRegex(ValueError, "cyclic PDO"):
            self.roundtrip(rt, object="TargetPosition", value=5)
        with self.assertRaisesRegex(ValueError, "store/restore"):
            self.roundtrip(rt, object="StoreParameters", value=1)
        with self.assertRaisesRegex(ValueError, "Read-only"):
            self.roundtrip(rt, object="DeviceName", value="x")
        same = self.roundtrip(rt, value=0)
        self.assertFalse(same["ok"])
        self.assertIn("equals the original", same["error"])
        self.velocity(rt, 1, 1000)
        with self.assertRaisesRegex(ValueError, "disable"):
            self.roundtrip(rt)
        self.assertEqual([w for w in drives[0].writes if w[0] == 0x6081], [])

    def test_failed_write_or_mismatch_still_restores(self):
        rt, drives, _ = self.make(0)
        drives[0].coe[(0x6081, 0)] = 12345

        def reject(index, sub, data):
            if (index, sub) == (0x6081, 0) and int.from_bytes(data, "little") == 30000:
                raise RuntimeError("SDO abort 0x06090030 (simulated)")
            return data

        drives[0].on_write = reject
        failed = self.roundtrip(rt)
        self.assertFalse(failed["ok"])
        self.assertIn("SDO abort", failed["error"])
        self.assertTrue(failed["restore_ok"])
        self.assertEqual(drives[0].coe[(0x6081, 0)], 12345)

        def clamp(index, sub, data):
            value = int.from_bytes(data, "little")
            return (20000).to_bytes(4, "little") if (index, value) == (0x6081, 30000) else data

        drives[0].on_write = clamp
        clamped = self.roundtrip(rt)
        self.assertFalse(clamped["ok"])
        self.assertFalse(clamped["readback_matched"])
        self.assertEqual(clamped["readback"], 20000)
        self.assertTrue(clamped["restore_ok"])
        self.assertEqual(drives[0].coe[(0x6081, 0)], 12345)


class DiscoveryAndFaultIsolationTests(MultiSlaveCase):
    def test_status_maps_identity_and_checks_count(self):
        rt, _, _ = self.make(0, 0, 0)
        status = rt.handle({"action": "status", "expect_count": 3})
        self.assertTrue(status["ok"])
        identities = [s["identity"] for s in status["slaves"]]
        self.assertEqual([i["SerialNumber"] for i in identities], [1001, 1002, 1003])
        self.assertEqual({i["ProductCode"] for i in identities}, {"0x1001"})
        self.assertEqual({(i["DeviceName"], i["SoftwareVersion"]) for i in identities}, {("SIM-eRob", "SIMS")})
        wrong = rt.handle({"action": "discover", "expect_count": 4})
        self.assertFalse(wrong["ok"])
        self.assertIn("expected 4", wrong["error"])
        self.assertEqual(wrong["slave_count"], 3)

    def test_identity_read_failure_stays_with_that_slave(self):
        def broken(drives):
            drives[1].fail_reads = {(0x1018, 4), (0x100A, 0)}
        rt, _, _ = self.make(0, 0, setup=broken)
        first, second = rt.handle({"action": "status"})["slaves"]
        self.assertNotIn("identity_errors", first)
        self.assertEqual(set(second["identity_errors"]), {"SerialNumber", "SoftwareVersion"})
        self.assertIsNone(second["identity"]["SerialNumber"])
        self.assertEqual(second["identity"]["DeviceName"], "SIM-eRob")

    def test_state_read_failure_names_the_slave(self):
        rt, drives, _ = self.make(0, 0)
        drives[1].fail_reads = {(0x6064, 0)}
        with self.assertRaisesRegex(RuntimeError, "Failed to read Pos on slave 2"):
            rt.handle({"action": "state", "slave": 2, "state_action": "read", "refs": ["Pos"]})
        read = rt.handle({"action": "state", "slave": 1, "state_action": "read", "refs": ["Pos"]})
        self.assertEqual(read["rows"][0]["value"], 0)

    def test_lost_node_is_attributed_and_queue_stops(self):
        rt, drives, bus = self.make(0, 0, 0)
        lanes = [{"slave": n, "points": Q0_POINTS} for n in (1, 2, 3)]
        started = rt.handle({"action": "queue", "lanes": lanes, **FAST})
        job = rt.jobs[started["job_id"]]
        self.until(rt, lambda: job["segments"][-1]["slave"] == 2 and job["phase"] == "moving")
        bus.wkc_ok = False
        drives[1].state, drives[1].al_status = 2, 0x1B  # simulated: node 2 fell back to PRE-OP
        for _ in range(3):
            rt.cycle()
        self.assertEqual(job["phase"], "halting")
        bus.wkc_ok = True
        drives[1].state, drives[1].al_status = 8, 0
        result = self.run_job(rt, started["job_id"])
        self.assertFalse(result["ok"])
        self.assertEqual(result["failed_slaves"], [2])
        self.assertIn("suspected faulty slave(s): 2", result["error"])
        self.assertEqual([s["slave"] for s in result["segments"]], [1, 1, 2])
        self.assertEqual(rt.axes[2].outputs[0x607A], 0)  # the queue never moved on to slave 3
        self.assertTrue(result["stopped"])
        status = rt.handle({"action": "status"})
        self.assertEqual(status["bus_fault"]["suspects"], [2])
        self.assertEqual([s["bus_error"]["suspect"] for s in status["slaves"]], [False, True, False])
        self.assertFalse(any(axis.enabled for axis in rt.axes))
        watched = self.observe(rt, 5)
        self.assertFalse(watched["any_became_enabled"])
        self.assertFalse(watched["any_outputs_changed"])


class CaptureTimingTests(MultiSlaveCase):
    def test_rate_gap_and_wall_time_with_preserved_motion(self):
        rt, _, _ = self.make(0, 0)
        self.inline_threads()
        self.velocity(rt, 1, 3000)
        with tempfile.TemporaryDirectory() as tmp:
            out = Path(tmp) / "rate.csv"
            started = rt.handle({"action": "capture", "seconds": 2.0, "output": str(out), "after": "preserve",
                                 "interval_ms": 100})
            self.until(rt, lambda: started["capture_id"] in rt.capture_results)
            header = out.read_text(encoding="utf-8-sig").splitlines()[0].split(",")
        for name in ("wall_time_s", "s1_Pos", "s1_SpdActual", "s1_CurrentActual_mA", "s1_Statusword", "s2_Pos"):
            self.assertIn(name, header)
        result = rt.capture_results[started["capture_id"]]
        self.assertAlmostEqual(result["target_rate_hz"], 10)
        self.assertAlmostEqual(result["actual_rate_hz"], 10, delta=0.3)
        self.assertAlmostEqual(result["max_gap_ms"], 100, delta=3)
        self.assertEqual(result["completion_action"], "preserve_motion")
        self.assertFalse(result["halt_sent"])
        self.assertIn("same frame", result["time_basis"])
        self.assertEqual(rt.axes[0].outputs[0x60FF], 3000)  # preserve: the running target is untouched
        self.assertFalse(rt.axes[0].outputs[0x6040] & 0x100)

    def test_capture_stop_cancels_running_job_and_halts(self):
        rt, _, _ = self.make(0)
        self.inline_threads()
        job = rt.handle({"action": "move-wait", "slave": 1, "target": 100000, **WAIT, "timeout": 30})
        with tempfile.TemporaryDirectory() as tmp:
            started = rt.handle({"action": "capture", "seconds": 0.1, "output": str(Path(tmp) / "c.csv"),
                                 "after": "stop", "stop_window": 20, "stop_speed_window": 10})
            self.until(rt, lambda: started["capture_id"] in rt.capture_results)
        result = self.run_job(rt, job["job_id"])
        self.assertIn("capture", result["error"])
        self.assertTrue(result["halt_sent"])
        self.assertTrue(rt.capture_results[started["capture_id"]]["halt_sent"])
        self.assertTrue(rt.axes[0].outputs[0x6040] & 0x100)


class LoopbackClientTests(unittest.TestCase):
    """A customer script drives the real HTTP service on 127.0.0.1 through the public Client (wall clock)."""

    def setUp(self):
        patcher = patch.object(runtime, "backend", return_value=BACKEND)
        patcher.start()
        self.addCleanup(patcher.stop)

    def test_client_connect_move_back_stop_and_log(self):
        clock = RealClock()
        drive = FakeDrive(clock, position=700)
        connection = SimpleNamespace(master=FakeBus(clock, [drive]), count=1, interface="en5")
        connection.read = lambda number, refs: Connection.read(connection, number, refs)
        rt = Runtime(connection, 2.0, "free")
        requests = queue.Queue()
        server = runtime.make_server(0, requests)
        self.addCleanup(server.server_close)
        threading.Thread(target=server.serve_forever, daemon=True).start()
        self.addCleanup(server.shutdown)
        loop = threading.Thread(target=runtime.run_loop, args=(rt, requests), daemon=True)
        loop.start()
        client = runtime.Client(port=server.server_address[1])
        try:
            status = client.status(expect_count=1)
            self.assertTrue(status["ok"], status)
            q0 = status["pdo"]["Pos"]
            wait = {"speed": 20000, "position_window": 20, "stable_seconds": 0.05, "timeout": 5, "after": "preserve",
                    "stop_speed_window": 100}  # R2-1 decision: required for position jobs
            out = client.move_wait(1, 3000, relative=True, **wait)
            self.assertTrue(out["ok"], out)
            self.assertEqual(out["position"], q0 + 3000)
            back = client.move_wait(1, q0, **wait)
            self.assertTrue(back["ok"], back)
            self.assertEqual(back["position"], q0)
            stopped = client.stop(1, stop_window=0, stop_speed_window=10)
            self.assertTrue(stopped["ok"] and stopped["halt_sent"] and stopped["stopped"], stopped)
            with tempfile.TemporaryDirectory() as tmp:
                log = json.loads(Path(client.save_log(Path(tmp) / "j12.json")).read_text(encoding="utf-8"))
            self.assertEqual([entry["request"]["action"] for entry in log],
                             ["status", "move-wait", "job-result", "move-wait", "job-result", "stop"])
            self.assertTrue(all("wall_time_s" in entry for entry in log))
        finally:
            closed = client.call("close")
            loop.join(5)
        self.assertTrue(closed["ok"], closed)
        self.assertFalse(loop.is_alive())
        self.assertEqual(drive.controlword, 0)

    def test_client_without_service_reports_instead_of_raising(self):
        with socket.socket() as probe:
            probe.bind(("127.0.0.1", 0))
            port = probe.getsockname()[1]
        result = runtime.Client(port=port).status()
        self.assertFalse(result["ok"])
        self.assertIn("Persistent communication service unavailable", result["error"])


class CommandLineTests(unittest.TestCase):
    def test_legacy_single_slave_command_lines_parse(self):
        # R2S3: motion names its end action (--after preserve = start and keep running, no --seconds needed).
        args = parser().parse_args(["--interface", "en5", "--slave", "1", "motion", "velocity", "--speed", "10000",
                                    "--after", "preserve"])
        self.assertEqual((args.slave, args.action, args.mode, args.speed, args.after),
                         (1, "motion", "velocity", 10000, "preserve"))
        args = parser().parse_args(["--interface", "en5", "--slave", "1", "capture", "--seconds", "5",
                                    "--output", "o.csv", "--after", "stop"])
        self.assertIsNone(args.slaves)
        self.assertEqual(parser().parse_args(["--interface", "en5", "--slave", "1", "connect"]).slave, 1)
        self.assertIsNone(parser().parse_args(["--interface", "en5", "connect"]).slave)
        self.assertIsNone(parser().parse_args(["--interface", "en5", "serve"]).slave)
        for action in ("stop-all", "disable-all"):
            self.assertEqual(parser().parse_args(["--interface", "en5", action]).action, action)

    def test_serve_needs_only_interface(self):
        with patch.object(runtime, "serve") as serve, contextlib.redirect_stdout(io.StringIO()):
            self.assertEqual(cli.main(["--interface", "en5", "serve"]), 0)
            self.assertEqual(cli.main(["--interface", "en5", "--slave", "2", "serve"]), 0)
        self.assertIsNone(serve.call_args_list[0].args[0].slave)
        self.assertEqual(serve.call_args_list[1].args[0].slave, 2)
        with patch.object(runtime, "serve") as serve, contextlib.redirect_stdout(io.StringIO()) as out:
            self.assertEqual(cli.main(["serve"]), 1)
        serve.assert_not_called()
        self.assertIn("serve requires --interface", json.loads(out.getvalue())["error"])

    def test_connect_without_slave_starts_service_for_whole_chain(self):
        args = SimpleNamespace(interface="en5", slave=None, port=8792, period_ms=2, sync="free", allow_init=True)
        process = Mock(pid=7)
        process.stdout.readline.return_value = '{"ok": true, "status": {"slave_count": 3}}\n'
        with patch.object(runtime, "service_available", return_value=False), \
                patch.object(runtime.subprocess, "Popen", return_value=process) as start:
            result = runtime.connect_service(args)
        command = start.call_args.args[0]
        self.assertNotIn("--slave", command)
        self.assertEqual(command[command.index("--interface") + 1], "en5")
        self.assertIn("serve", command)
        self.assertEqual(result["status"]["slave_count"], 3)
        with patch.object(runtime, "service_available", return_value=True), \
                patch.object(runtime, "request", return_value={"ok": True}) as request:
            runtime.connect_service(args)
        request.assert_called_once_with(8792, {"action": "status", "interface": "en5"})
        with self.assertRaisesRegex(ValueError, "requires --interface"):
            runtime.connect_service(SimpleNamespace(interface=None, slave=None, port=8792))

    def test_points_and_slave_list_parsing(self):
        self.assertEqual(parse_points(["10000:abs:0.5", "-5000:rel:1", "300"]), [
            {"target": 10000, "relative": False, "dwell_s": 0.5},
            {"target": -5000, "relative": True, "dwell_s": 1.0},
            {"target": 300, "relative": False, "dwell_s": 0.0}])
        for bad in (["1:sideways"], ["1:abs:-1"], ["a"], ["1:2:3:4"], []):
            with self.assertRaises(ValueError):
                parse_points(bad)
        args = parser().parse_args(["--interface", "en5", "--slave", "2", "sequence", "--point", "10000:abs:0.5",
                                    "--point=-5000:rel:1", "--rounds", "3", "--speed", "20000",
                                    "--position-window", "20", "--stable-seconds", "0.2", "--timeout", "5",
                                    "--after", "preserve"])
        self.assertEqual((args.point, args.rounds, args.stable_window), (["10000:abs:0.5", "-5000:rel:1"], 3, None))
        args = parser().parse_args(["--interface", "en5", "capture", "--seconds", "1", "--output", "o.csv",
                                    "--after", "preserve", "--slaves", "1,3"])
        self.assertEqual(args.slaves, [1, 3])
        with contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
            parser().parse_args(["capture", "--seconds", "1", "--output", "o.csv", "--after", "preserve",
                                 "--slaves", "1,1"])
        wait = parser().parse_args(["--interface", "en5", "--slave", "1", "move-wait", "--target", "-800",
                                    "--relative", "--speed", "1000", "--position-window", "5",
                                    "--stable-seconds", "0.1", "--timeout", "3", "--after", "stop"])
        self.assertEqual((wait.target, wait.relative, wait.timeout), (-800, True, 3.0))

    def test_move_wait_cli_polls_job_to_completion(self):
        responses = [{"ok": True, "job_id": "j1"}, {"ok": True, "pending": True, "job_id": "j1"},
                     {"ok": True, "job_id": "j1", "position": 10000, "arrival_s": 0.6}]
        with patch.object(runtime, "request", side_effect=responses) as request, \
                patch.object(runtime.time, "sleep"), contextlib.redirect_stdout(io.StringIO()) as out:
            code = cli.main(["--interface", "en5", "--slave", "2", "move-wait", "--target", "10000", "--speed", "20000",
                             "--position-window", "20", "--stable-seconds", "0.1", "--timeout", "2", "--after", "preserve",
                             "--stop-speed-window", "100"])
        self.assertEqual(code, 0)
        first = request.call_args_list[0].args[1]
        self.assertEqual((first["action"], first["slave"], first["target"], first["position_window"],
                          first["stable_seconds"], first["timeout"]), ("move-wait", 2, 10000, 20, 0.1, 2.0))
        self.assertEqual(request.call_args_list[1].args[1], {"action": "job-result", "job_id": "j1"})
        self.assertEqual(json.loads(out.getvalue().strip().splitlines()[-1])["position"], 10000)

    def test_sequence_cli_sends_structured_points_and_saves_output(self):
        responses = [{"ok": True, "job_id": "j2"},
                     {"ok": False, "job_id": "j2", "error": "Slave 1 round 1 segment 2 did not arrive within 2.0 s", "segments": []}]
        with tempfile.TemporaryDirectory() as tmp:
            out_path = Path(tmp) / "seq.json"
            with patch.object(runtime, "request", side_effect=responses) as request, \
                    contextlib.redirect_stdout(io.StringIO()):
                code = cli.main(["--interface", "en5", "--slave", "1", "sequence", "--point", "10000:abs:0.5",
                                 "--point=-5000:rel:1", "--rounds", "2", "--speed", "20000", "--position-window", "20",
                                 "--stable-seconds", "0.2", "--timeout", "2", "--after", "preserve",
                                 "--stop-speed-window", "100", "--output", str(out_path)])
            saved = json.loads(out_path.read_text(encoding="utf-8"))
        self.assertEqual(code, 1)
        payload = request.call_args_list[0].args[1]
        self.assertEqual(payload["points"], [{"target": 10000, "relative": False, "dwell_s": 0.5},
                                             {"target": -5000, "relative": True, "dwell_s": 1.0}])
        self.assertNotIn("point", payload)
        self.assertEqual(payload["rounds"], 2)
        self.assertFalse(saved["ok"])

    def test_stop_all_and_motion_without_slave_go_to_service_as_is(self):
        with patch.object(runtime, "request", return_value={"ok": True, "slaves": []}) as request, \
                contextlib.redirect_stdout(io.StringIO()):
            self.assertEqual(cli.main(["--interface", "en5", "stop-all"]), 0)
        self.assertEqual(request.call_args.args[1]["action"], "stop-all")
        self.assertIsNone(request.call_args.args[1]["slave"])
        rejected = {"ok": False, "error": "ValueError: motion requires --slave (1..2)"}
        with patch.object(runtime, "request", return_value=rejected) as request, \
                contextlib.redirect_stdout(io.StringIO()) as out:
            self.assertEqual(cli.main(["--interface", "en5", "motion", "velocity", "--speed", "1", "--after",
                                       "preserve"]), 1)
        self.assertIsNone(request.call_args.args[1]["slave"])
        self.assertIn("requires --slave", json.loads(out.getvalue())["error"])

    # R2-1 decision: position jobs state --stop-speed-window (no default); kept before --after so [:-2] drops --after.
    WAIT_ARGS = ["--speed", "20000", "--position-window", "20", "--stable-seconds", "0.2", "--timeout", "10",
                 "--stop-speed-window", "100", "--after", "preserve"]

    def test_new_commands_parse(self):
        base = ["--interface", "en5"]
        run = ["--slave", "1", "velocity-run", "--speed", "10000", "--duration", "2", "--rest", "1", "--reverse",
               "--rounds", "2", "--limit", "50000", "--stop-window", "5", "--after", "stop"]
        args = parser().parse_args(base + run)
        self.assertEqual((args.speed, args.duration, args.rest, args.reverse, args.rounds, args.limit,
                          args.stop_window, args.measure_start), (10000, 2.0, 1.0, True, 2, 50000, 5, None))
        for missing in ("--limit", "--stop-window"):
            i = run.index(missing)
            with contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
                parser().parse_args(base + run[:i] + run[i + 2:])
        multi = ["multi-move", "--lane", "1=3000:q0:1,0:q0:1", *self.WAIT_ARGS]
        with contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
            parser().parse_args(base + multi)  # --total-timeout is required
        args = parser().parse_args(base + multi + ["--total-timeout", "45"])
        q0 = {"relative": False, "reference": "q0"}
        self.assertEqual(cli.lanes_from(args), [{"slave": 1, "points": [{"target": 3000, "dwell_s": 1.0, **q0},
                                                                        {"target": 0, "dwell_s": 1.0, **q0}]}])
        self.assertEqual(args.stop_window, None)
        observe = parser().parse_args(base + ["observe", "--seconds", "5", "--slaves", "1,2"])
        self.assertEqual((observe.seconds, observe.slaves), (5.0, [1, 2]))
        trip = parser().parse_args(base + ["--slave", "1", "param-roundtrip", "--object", "ProfileVelocity",
                                           "--value", "30000"])
        self.assertEqual((trip.object, trip.value), ("ProfileVelocity", "30000"))
        stop = parser().parse_args(base + ["--slave", "1", "stop", "--stop-window", "5", "--stop-timeout", "2"])
        self.assertEqual((stop.stop_window, stop.stop_seconds, stop.stop_timeout), (5, None, 2.0))
        self.assertIsNone(parser().parse_args(base + ["--slave", "1", "stop"]).stop_window)
        self.assertEqual(parser().parse_args(base + ["status", "--expect-count", "3"]).expect_count, 3)
        self.assertEqual(parser().parse_args(base + ["discover", "--expect-count", "2"]).expect_count, 2)
        self.assertEqual(parse_points(["0:q0:1"]), [{"target": 0, "relative": False, "dwell_s": 1.0, "reference": "q0"}])

    def test_lane_parsing(self):
        q0 = {"relative": False, "reference": "q0"}
        self.assertEqual(cli.parse_lane("2=-3000:q0:1,0:q0"),
                         {"slave": 2, "points": [{"target": -3000, "dwell_s": 1.0, **q0},
                                                 {"target": 0, "dwell_s": 0.0, **q0}]})
        for bad in ("x=1", "1", "0=1:q0", "2=", "2=1:sideways"):
            with self.assertRaises(ValueError):
                cli.parse_lane(bad)
        shared = parser().parse_args(["queue", "--slaves", "1,2", "--point", "3000:q0", "--point", "0:q0",
                                      *self.WAIT_ARGS])
        self.assertEqual([(lane["slave"], len(lane["points"])) for lane in cli.lanes_from(shared)], [(1, 2), (2, 2)])
        for argv, message in ((["--slaves", "1", "--lane", "2=1"], "not both"),
                              (["--lane", "1=1", "--lane", "1=2"], "Duplicate"), ([], "requires --lane")):
            with self.assertRaisesRegex(ValueError, message):
                cli.lanes_from(parser().parse_args(["queue", *argv, *self.WAIT_ARGS]))

    def test_queue_cli_sends_lanes_and_polls_with_service_budget(self):
        with patch.object(runtime, "request", return_value={"ok": True, "job_id": "q1", "max_duration_s": 40}) as request, \
                patch.object(runtime, "wait_job", return_value={"ok": True, "job_id": "q1"}) as wait, \
                contextlib.redirect_stdout(io.StringIO()):
            code = cli.main(["--interface", "en5", "queue", "--lane", "1=3000:q0:1,0:q0:1", "--lane",
                             "2=3000:q0:1,0:q0:1", "--rounds", "3", *self.WAIT_ARGS])
        self.assertEqual(code, 0)
        payload = request.call_args.args[1]
        self.assertEqual(payload["action"], "queue")
        self.assertEqual([lane["slave"] for lane in payload["lanes"]], [1, 2])
        for name in ("lane", "point", "slaves"):
            self.assertNotIn(name, payload)
        self.assertEqual(payload["rounds"], 3)
        self.assertEqual(wait.call_args.args, (8792, "q1", 40))

    def test_job_commands_save_output(self):
        final = {"ok": True, "job_id": "v1", "runs": []}
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "run.json"
            with patch.object(runtime, "request", return_value={"ok": True, "job_id": "v1", "max_duration_s": 9}), \
                    patch.object(runtime, "wait_job", return_value=dict(final)), \
                    contextlib.redirect_stdout(io.StringIO()):
                code = cli.main(["--interface", "en5", "--slave", "1", "velocity-run", "--speed", "10000",
                                 "--duration", "2", "--limit", "50000", "--stop-window", "5", "--after", "stop",
                                 "--stop-speed-window", "10", "--output", str(path)])
            self.assertEqual(code, 0)
            self.assertEqual(json.loads(path.read_text(encoding="utf-8"))["job_id"], "v1")

    def test_param_roundtrip_direct_without_service(self):
        class FakeConnection:
            values = {"ProfileVelocity": 12345}  # simulated value

            def __init__(self, interface, *, allow_init=False):
                self.interface, self.count = interface, 1

            def __enter__(self):
                return self

            def __exit__(self, *unused):
                pass

            def read(self, slave, refs):
                return [{"ref": ref, "value": self.values[ref]} for ref in refs]

            def write(self, slave, ref, value):
                self.values[ref] = int(value)

        with patch.object(runtime, "service_available", return_value=False), \
                patch.object(cli, "Connection", FakeConnection), contextlib.redirect_stdout(io.StringIO()) as out:
            code = cli.main(["--interface", "en5", "--allow-init", "--slave", "1", "param-roundtrip", "--object", "ProfileVelocity",
                             "--value", "30000"])
        result = json.loads(out.getvalue().strip().splitlines()[-1])
        self.assertEqual(code, 0, result)
        self.assertEqual((result["original"], result["readback"], result["restored"], result["saved"]),
                         (12345, 30000, 12345, False))
        self.assertEqual(FakeConnection.values["ProfileVelocity"], 12345)

    def test_discover_direct_reports_identity_and_expected_count(self):
        node = SimpleNamespace(name="SIM", man=0x5A5A, id=0x1001, rev=1, state=2, al_status=0)  # simulated

        class FakeConnection:
            def __init__(self, interface, *, allow_init=False):
                self.interface, self.count = interface, 2
                self.master = SimpleNamespace(slaves=[node, node], read_state=lambda: None)

            def __enter__(self):
                return self

            def __exit__(self, *unused):
                pass

            def read(self, number, refs):
                if (number, refs[0]) == (2, "SerialNumber"):
                    raise RuntimeError("SDO timeout (simulated)")
                return [{"value": {"SerialNumber": 7, "ProductCode": 0x1001, "VendorId": 0x5A5A}.get(refs[0], "SIM")}]

        with patch.object(runtime, "service_available", return_value=False), \
                patch.object(cli, "Connection", FakeConnection), contextlib.redirect_stdout(io.StringIO()) as out:
            code = cli.main(["--interface", "en5", "--allow-init", "discover", "--expect-count", "3"])
        result = json.loads(out.getvalue().strip().splitlines()[-1])
        self.assertEqual(code, 1)
        self.assertFalse(result["ok"])
        self.assertIn("expected 3", result["error"])
        self.assertEqual(result["slave_count"], 2)
        self.assertEqual(result["slaves"][0]["identity"]["ProductCode"], "0x1001")
        self.assertEqual(result["slaves"][0]["identity"]["SerialNumber"], 7)
        self.assertIn("SerialNumber", result["slaves"][1]["identity_errors"])

    def test_points_accept_q0_plus_minus_notation(self):
        q0 = {"relative": False, "reference": "q0"}
        self.assertEqual(parse_points(["q0+4369", "q0-100::1", "q0", "Q0+5:abs:2", "q0+7:q0"]), [
            {"target": 4369, "dwell_s": 0.0, **q0}, {"target": -100, "dwell_s": 1.0, **q0},
            {"target": 0, "dwell_s": 0.0, **q0}, {"target": 5, "dwell_s": 2.0, **q0},
            {"target": 7, "dwell_s": 0.0, **q0}])
        self.assertEqual(cli.parse_lane("2=q0+3000::1,q0"), {"slave": 2, "points": [
            {"target": 3000, "dwell_s": 1.0, **q0}, {"target": 0, "dwell_s": 0.0, **q0}]})
        for bad, message in (("q0+1:rel", "rel"), ("q0+", "target"), ("abc", "target"), ("1:abs:x", "Dwell"),
                             ("1:abs:inf", "finite"), ("q0+1::nan", "finite")):
            with self.assertRaisesRegex(ValueError, message):
                parse_points([bad])
        try:
            parse_points(["q0*2"])
        except ValueError as exc:
            self.assertNotIn("invalid literal", str(exc))
            self.assertIn("q0±N", str(exc))

    def test_job_commands_require_after(self):
        base = ["--interface", "en5", "--slave", "1"]
        commands = (
            ["move-wait", "--target", "5", *self.WAIT_ARGS[:-2]],
            ["sequence", "--point", "5", *self.WAIT_ARGS[:-2]],
            ["velocity-run", "--speed", "5", "--duration", "1", "--limit", "9", "--stop-window", "1"],
            ["queue", "--slaves", "1,2", "--point", "5", *self.WAIT_ARGS[:-2]],
            ["multi-move", "--lane", "1=5", "--total-timeout", "5", *self.WAIT_ARGS[:-2]],
        )
        for argv in commands:
            with contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
                parser().parse_args(base + argv)
            self.assertEqual(parser().parse_args(base + argv + ["--after", "stop"]).after, "stop")
            with contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
                parser().parse_args(base + argv + ["--after", "later"])

    def test_nan_and_inf_are_refused_by_the_parser(self):
        base = ["--interface", "en5", "--slave", "1"]
        for argv in (["move-wait", "--target", "5", *self.WAIT_ARGS[:6], "--timeout", "nan", "--after", "stop"],
                     ["move-wait", "--target", "5", "--speed", "1", "--position-window", "1", "--stable-seconds",
                      "inf", "--timeout", "1", "--after", "stop"],
                     ["observe", "--seconds", "nan"],
                     ["capture", "--seconds", "inf", "--output", "o.csv", "--after", "preserve"],
                     ["stop", "--stop-timeout", "nan"],
                     ["velocity-run", "--speed", "5", "--duration", "inf", "--limit", "9", "--stop-window", "1",
                      "--after", "stop"]):
            with contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
                parser().parse_args(base + argv)

    def test_existing_output_is_refused_before_the_job_starts(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "j03.json"
            path.write_text("earlier evidence", encoding="utf-8")
            with patch.object(runtime, "request") as request, contextlib.redirect_stdout(io.StringIO()) as out:
                code = cli.main(["--interface", "en5", "--slave", "1", "sequence", "--point", "5", *self.WAIT_ARGS,
                                 "--output", str(path)])
            self.assertEqual(code, 1)
            request.assert_not_called()
            self.assertIn("already exists", json.loads(out.getvalue())["error"])
            self.assertEqual(path.read_text(encoding="utf-8"), "earlier evidence")
            with self.assertRaises(FileExistsError):
                cli.save_json(path, {"ok": True})
            self.assertEqual(path.read_text(encoding="utf-8"), "earlier evidence")

    MOVE = ["--interface", "en5", "--slave", "1", "move-wait", "--target", "5", "--speed", "20000",
            "--position-window", "20", "--stable-seconds", "0.1", "--timeout", "2", "--after", "stop",
            "--stop-speed-window", "100"]

    def test_ctrl_c_while_waiting_cancels_the_job(self):
        calls = []
        cancelled = {"ok": False, "job_id": "j1", "cancelled": True, "halt_sent": True, "stopped": True,
                     "error": "Job cancelled by Ctrl+C"}

        def fake(port, payload):
            calls.append(payload)
            return cancelled if payload["action"] == "job-cancel" else {"ok": True, "job_id": "j1", "max_duration_s": 5}

        for interrupt, reason in ((KeyboardInterrupt, "Ctrl+C"), (TimeoutError("Job result did not return"), "timeout")):
            calls.clear()
            with patch.object(runtime, "request", side_effect=fake), \
                    patch.object(runtime, "wait_job", side_effect=interrupt), \
                    contextlib.redirect_stdout(io.StringIO()) as out:
                code = cli.main(self.MOVE)
            result = json.loads(out.getvalue().strip().splitlines()[-1])
            self.assertEqual(code, 1)
            self.assertEqual([c["action"] for c in calls], ["move-wait", "job-cancel"])
            self.assertEqual(calls[1]["job_id"], "j1")
            self.assertIn(reason, calls[1]["reason"])
            self.assertTrue(result["cancelled"])
            self.assertTrue(result["halt_sent"])
            self.assertTrue(result["stopped"])

    def test_ctrl_c_while_starting_halts_the_named_slaves(self):
        calls = []

        def fake(port, payload):
            calls.append(payload)
            if payload["action"] == "move-wait":
                raise KeyboardInterrupt
            return {"ok": True, "slave": payload["slave"], "halt_sent": True, "stopped": True}

        with patch.object(runtime, "request", side_effect=fake), contextlib.redirect_stdout(io.StringIO()) as out:
            code = cli.main(self.MOVE)
        result = json.loads(out.getvalue().strip().splitlines()[-1])
        self.assertEqual(code, 1)
        self.assertEqual([(c["action"], c.get("slave")) for c in calls], [("move-wait", 1), ("stop", 1)])
        self.assertEqual(calls[1]["stop_window"], 20)  # the job's own standstill criterion
        self.assertEqual(calls[1]["stop_speed_window"], 100)  # R2-1 decision: the window goes with its speed
        self.assertIsNone(result["cancelled"])  # no job id / cancellation acknowledgement
        self.assertTrue(result["halt_sent"])
        self.assertTrue(result["stopped"])

    def test_fault_reset_observe_seconds_runs_read_only_observation(self):
        reset = {"ok": True, "slave": 1, "fault_cleared": True, "fault_before": True}
        for enabled, ok in ((False, True), (True, False)):
            observed = {"ok": True, "type": "observe", "read_only": True, "any_enabled": enabled,
                        "any_became_enabled": enabled, "slaves": [{"slave": 1, "enabled_samples": int(enabled)}]}
            replies = iter([dict(reset), {"ok": True, "job_id": "o1", "max_duration_s": 7}])
            with patch.object(runtime, "request", side_effect=lambda port, payload: next(replies)) as request, \
                    patch.object(runtime, "wait_job", return_value=observed), \
                    contextlib.redirect_stdout(io.StringIO()) as out:
                code = cli.main(["--interface", "en5", "--slave", "1", "fault-reset", "--reset-timeout", "2",
                                 "--observe-seconds", "5"])
            result = json.loads(out.getvalue().strip().splitlines()[-1])
            self.assertEqual(code, 0 if ok else 1)
            self.assertEqual(result["ok"], ok)
            self.assertEqual(result["auto_enable_seen"], enabled)
            self.assertEqual(result["observation"]["type"], "observe")
            first, second = (c.args[1] for c in request.call_args_list)
            self.assertEqual((first["action"], first["reset_timeout"]), ("fault-reset", 2.0))
            self.assertEqual((second["action"], second["slaves"], second["seconds"]), ("observe", [1], 5.0))

    def test_motion_seconds_and_after_go_together(self):
        # R2S3 (Option 1): --after is required; preserve may omit --seconds (start and keep running), stop needs
        # --seconds and --stop-window. The old "neither given" form is gone (the tool used to pick preserve).
        base = ["--interface", "en5", "--slave", "1", "motion", "velocity", "--speed", "100"]
        args = parser().parse_args(base + ["--seconds", "1", "--after", "stop", "--stop-window", "5"])
        self.assertEqual((args.seconds, args.after, args.stop_window), (1.0, "stop", 5))
        self.assertIsNone(parser().parse_args(base + ["--after", "preserve"]).seconds)  # start-and-return
        for extra in ([], ["--seconds", "1"]):
            with contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
                parser().parse_args(base + extra)
        for extra, message in ((["--after", "stop"], "--seconds"),
                               (["--after", "stop", "--stop-window", "5"], "--seconds"),
                               (["--after", "stop", "--seconds", "1"], "--stop-window")):
            with patch.object(runtime, "request") as request, contextlib.redirect_stdout(io.StringIO()) as out:
                self.assertEqual(cli.main(base + extra), 1)
            request.assert_not_called()
            self.assertIn(message, out.getvalue())
        with patch.object(runtime, "request", return_value={"ok": True, "completion_action": "preserve"}) as request, \
                contextlib.redirect_stdout(io.StringIO()):
            self.assertEqual(cli.main(base + ["--after", "preserve"]), 0)
        self.assertEqual(request.call_args.args[1]["after"], "preserve")

    def test_job_record_arguments_parse(self):
        args = parser().parse_args(["queue", "--slaves", "1,2", "--point", "q0+5", *self.WAIT_ARGS,
                                    "--record-sources", "Pos,SpdActual", "--record-interval-ms", "10",
                                    "--record-output", "m04.csv"])
        self.assertEqual((args.record_sources, args.record_interval_ms), (["Pos", "SpdActual"], 10.0))


class ReviewFixTests(MultiSlaveCase):
    """One test per review finding (E*/S*/F* in the review list); each failed before its fix."""

    def peak_of(self, drive):
        box = {"max": drive.position, "min": drive.position}
        original = drive.step

        def step(now):
            original(now)
            box["max"], box["min"] = max(box["max"], drive.position), min(box["min"], drive.position)
        drive.step = step
        return box

    # E1
    def test_invalid_frame_at_segment_boundary_waits_instead_of_crashing(self):
        rt, _, bus = self.make(0, 0)
        started = rt.handle({"action": "sequence", "slave": 1, "points": Q0_POINTS, **FAST})
        lane = rt.jobs[started["job_id"]]["lanes"][0]
        self.until(rt, lambda: lane["phase"] == "dwell")
        self.until(rt, lambda: self.clock.now - lane["arrived_at"] >= lane["segment"]["dwell_s"] - 0.003)
        bus.wkc_ok = False  # the dwell expires on a frame without feedback (WKC mismatch)
        rt.cycle()
        rt.cycle()
        bus.wkc_ok = True
        result = self.run_job(rt, started["job_id"])
        self.assertTrue(result["ok"], result.get("error"))
        self.assertEqual(result["completed_segments"], 2)
        self.assertTrue(rt.running)

    def test_job_step_error_fails_the_job_not_the_service(self):
        rt, _, _ = self.make(0, 0)
        lanes = [{"slave": n, "points": [{"target": 100000, "reference": "q0"}]} for n in (1, 2)]
        started = rt.handle({"action": "multi-move", "lanes": lanes, "total_timeout": 45, **FAST, "timeout": 30})
        rt.pump_for(0.1)
        with patch.object(rt, "step_segment", side_effect=KeyError("Pos")):
            rt.cycle()  # used to escape cycle() and end the service with every drive switched off
        result = self.run_job(rt, started["job_id"])
        self.assertFalse(result["ok"])
        self.assertIn("KeyError", result["error"])
        self.assertTrue(result["halt_sent"])
        self.assertTrue(result["stopped"])
        self.assertTrue(all(axis.enabled and axis.outputs[0x6040] & 0x100 for axis in rt.axes))

    # E2
    def test_cancelling_by_disable_or_fault_reset_reports_the_halt_actually_sent(self):
        for action in ("disable", "fault-reset"):
            rt, drives, _ = self.make(0)
            started = rt.handle(dict(VelocityRunTests.RUN))
            rt.pump_for(0.6)
            mark = len(drives[0].history)
            rt.handle({"action": action, "slave": 1})
            result = rt.handle({"action": "job-result", "job_id": started["job_id"]})
            sent = [word for _, word in drives[0].history[mark:]]
            self.assertTrue(any(word & 0x100 for word in sent), (action, sent))
            self.assertTrue(result["halt_sent"])
            self.assertTrue(result["halts"][0]["time"]["controlword"] & 0x100)
            self.assertEqual(result["cancel_reason"], action)

    # E3 / S8 / F1
    def test_jobs_require_explicit_after(self):
        rt, _, _ = self.make(0, 0)
        base = {k: v for k, v in FAST.items() if k != "after"}
        lanes = [{"slave": n, "points": Q0_POINTS} for n in (1, 2)]
        payloads = ({"action": "move-wait", "slave": 1, "target": 10, **base},
                    {"action": "sequence", "slave": 1, "points": Q0_POINTS, **base},
                    {"action": "queue", "lanes": lanes, **base},
                    {"action": "multi-move", "lanes": lanes, "total_timeout": 5, **base},
                    {k: v for k, v in VelocityRunTests.RUN.items() if k != "after"})
        for payload in payloads:
            for after in (None, "later"):
                with self.assertRaisesRegex(ValueError, "--after"):
                    rt.handle(payload if after is None else {**payload, "after": after})
        self.assertFalse(any(axis.enabled for axis in rt.axes))
        self.assertEqual(rt.jobs, {})
        client = runtime.Client(port=1)
        with self.assertRaises(TypeError):
            client.move_wait(1, 5, speed=1, position_window=1, stable_seconds=0, timeout=1)
        with self.assertRaises(TypeError):
            client.run_job("move-wait", slave=1, target=5)
        with self.assertRaisesRegex(ValueError, "after"):
            client.run_job("move-wait", after="later", slave=1, target=5)
        self.assertEqual(client.log, [])

    def test_position_job_after_stop_halts_and_confirms(self):
        rt, _, _ = self.make(0, 0)
        started = rt.handle({"action": "sequence", "slave": 1, "points": Q0_POINTS, **FAST, "after": "stop"})
        result = self.run_job(rt, started["job_id"])
        self.assertTrue(result["ok"], result.get("error"))
        self.assertEqual(result["completion_action"], "stop")
        self.assertTrue(result["halt_sent"])
        self.assertTrue(result["stopped"])
        self.assertEqual([s["slave"] for s in result["stops"]], [1])
        self.assertTrue(rt.axes[0].enabled and rt.axes[0].outputs[0x6040] & 0x100)
        self.assertFalse(rt.axes[1].outputs[0x6040] & 0x100)  # not part of the job
        kept = rt.handle({"action": "move-wait", "slave": 1, "target": 500, **FAST})
        kept = self.run_job(rt, kept["job_id"])
        self.assertTrue(kept["ok"], kept.get("error"))
        self.assertEqual(kept["completion_action"], "preserve")
        self.assertFalse(kept["halt_sent"])
        self.assertFalse(rt.axes[0].outputs[0x6040] & 0x100)

    def test_after_stop_without_standstill_is_not_ok(self):
        rt, drives, _ = self.make(0)
        started = rt.handle({"action": "move-wait", "slave": 1, "target": 1000, **FAST, "after": "stop",
                             "stop_timeout": 0.5})
        job = rt.jobs[started["job_id"]]
        self.until(rt, lambda: job["state"] == "halting")
        drives[0].creep = 1000  # simulated drift that Halt cannot stop
        result = self.run_job(rt, started["job_id"])
        self.assertFalse(result["ok"])
        self.assertFalse(result["stopped"])
        self.assertIn("did not confirm standstill", result["error"])

    def test_velocity_run_after_preserve_keeps_the_last_run_going(self):
        rt, _, _ = self.make(0)
        started = rt.handle({**VelocityRunTests.RUN, "rounds": 1, "after": "preserve"})
        result = self.run_job(rt, started["job_id"])
        self.assertTrue(result["ok"], result.get("error"))
        first, last = result["runs"]
        self.assertTrue(first["stop"]["stopped"])  # the forward run still ends with Halt + standstill
        self.assertTrue(last["left_running"])
        self.assertIsNone(last["halt"])
        self.assertIsNone(result["stopped"])
        self.assertEqual(result["completion_action"], "preserve")
        self.assertEqual(rt.axes[0].outputs[0x60FF], -10000)
        self.assertFalse(rt.axes[0].outputs[0x6040] & 0x100)

    # E4 / S3 / F2
    def test_job_cancel_halts_every_job_slave_and_confirms(self):
        rt, _, _ = self.make(0, 0, 0)
        lanes = [{"slave": n, "points": Q0_POINTS} for n in (1, 2)]
        started = rt.handle({"action": "queue", "lanes": lanes, **FAST})
        rt.pump_for(0.05)
        result = rt.handle({"action": "job-cancel", "job_id": started["job_id"], "reason": "Ctrl+C"})
        self.assertNotIn("pending", result)
        self.assertFalse(result["ok"])
        self.assertTrue(result["cancelled"])
        self.assertIn("Ctrl+C", result["error"])
        self.assertTrue(result["halt_sent"])
        self.assertTrue(result["stopped"])
        self.assertEqual([s["slave"] for s in result["stops"]], [1, 2])
        self.assertTrue(rt.axes[0].outputs[0x6040] & 0x100 and rt.axes[1].outputs[0x6040] & 0x100)
        self.assertEqual(rt.axes[2].outputs[0x6040], 0)
        again = rt.handle({"action": "job-cancel", "job_id": started["job_id"]})
        self.assertTrue(again["already_done"])
        observe = rt.handle({"action": "observe", "seconds": 30})
        ended = rt.handle({"action": "job-cancel", "job_id": observe["job_id"], "reason": "Ctrl+C"})
        self.assertTrue(ended["read_only"] and ended["cancelled"])
        self.assertTrue(rt.jobs[observe["job_id"]]["done"])
        with self.assertRaisesRegex(ValueError, "Unknown job"):
            rt.handle({"action": "job-cancel", "job_id": "nope"})

    # E5 / S9 / F11
    def test_stop_all_without_window_is_not_ok(self):
        rt, _, _ = self.make(0, 0)
        self.velocity(rt, 1, 1000)
        plain = rt.handle({"action": "stop-all"})
        self.assertFalse(plain["ok"])
        self.assertTrue(all(s["halt_sent"] and s["stopped"] is None for s in plain["slaves"]))
        confirmed = rt.handle({"action": "stop-all", "stop_window": 0, "stop_speed_window": 10})
        self.assertTrue(confirmed["ok"])

    def test_capture_after_stop_needs_a_window_and_reports_standstill(self):
        rt, drives, _ = self.make(0, 0)
        self.inline_threads()
        self.velocity(rt, 1, 10000)
        self.velocity(rt, 2, -4000)
        with tempfile.TemporaryDirectory() as tmp:
            with self.assertRaisesRegex(ValueError, "--stop-window"):
                rt.handle({"action": "capture", "seconds": 0.1, "output": str(Path(tmp) / "a.csv"), "after": "stop"})
            self.assertIsNone(rt.capture)
            started = rt.handle({"action": "capture", "seconds": 0.1, "output": str(Path(tmp) / "b.csv"),
                                 "after": "stop", "stop_window": 0, "stop_speed_window": 10})
            self.until(rt, lambda: started["capture_id"] in rt.capture_results)
            result = rt.capture_results[started["capture_id"]]
            self.assertTrue(result["ok"], result.get("error"))
            self.assertTrue(result["halt_sent"])
            self.assertTrue(result["stopped"])
            self.assertTrue(all(s["stopped"] and s["stop_check"]["stopped"] for s in result["slaves"]))
            self.velocity(rt, 1, 10000)
            drives[0].creep = 1000  # simulated drift that Halt cannot stop
            started = rt.handle({"action": "capture", "seconds": 0.1, "output": str(Path(tmp) / "c.csv"),
                                 "after": "stop", "stop_window": 5, "stop_speed_window": 10, "stop_timeout": 0.5,
                                 "slaves": [1]})
            self.until(rt, lambda: started["capture_id"] in rt.capture_results)
            result = rt.capture_results[started["capture_id"]]
        self.assertFalse(result["ok"])
        self.assertFalse(result["stopped"])
        self.assertIn("did not confirm standstill", result["error"])

    # E6
    def test_pp_handshake_waits_for_bit12_before_a_new_set_point(self):
        rt, drives, _ = self.make(0)
        drives[0].ack_hold = 0.5  # simulated slow drive: bit12 stays set 0.5 s after bit4 falls
        points = [{"target": 100, "reference": "q0", "dwell_s": 0}, {"target": 0, "reference": "q0", "dwell_s": 0}]
        started = rt.handle({"action": "sequence", "slave": 1, "points": points, **FAST, "timeout": 2})
        result = self.run_job(rt, started["job_id"])
        self.assertTrue(result["ok"], result.get("error"))
        self.assertEqual(drives[0].ignored_edges, 0)
        self.assertEqual(drives[0].accepted_edges, 2)
        for segment in result["segments"]:
            self.assertGreaterEqual(segment["setpoint_acknowledged"]["host_time_s"], segment["command"]["host_time_s"])
        self.assertEqual(rt.axes[0].outputs[0x6040] & 0x30, 0x20)  # bit4 released, bit5 kept

    def test_unacknowledged_set_point_fails_and_halts(self):
        rt, drives, _ = self.make(0)
        drives[0].refuse_setpoint = True
        started = rt.handle({"action": "move-wait", "slave": 1, "target": 10000, **FAST, "timeout": 0.5})
        result = self.run_job(rt, started["job_id"])
        self.assertFalse(result["ok"])
        self.assertIn("setpoint", result["error"])
        self.assertEqual(result["segments"][0]["result"], "setpoint")
        self.assertTrue(result["halt_sent"])
        rt.handle({"action": "disable", "slave": 1})  # the refused target 10000 is still in 0x607A
        with self.assertRaisesRegex(TimeoutError, "bit12"):
            rt.handle({"action": "motion", "slave": 1, "mode": "position", "target": 5, "speed": 1000,
                       "after": "preserve"})

    # E7
    def test_arrival_time_counts_from_the_trigger_frame(self):
        rt, _, _ = self.make(0)
        started = rt.handle({"action": "move-wait", "slave": 1, "target": 10000, **WAIT})
        segment = self.run_job(rt, started["job_id"])["segments"][0]
        self.assertAlmostEqual(segment["arrival_s"], segment["arrived_host_s"] - segment["command"]["host_time_s"],
                               places=9)

    # E8 / F7
    def test_nan_and_inf_are_refused_before_anything_moves(self):
        rt, _, _ = self.make(0, 0)
        nan, inf = float("nan"), float("inf")
        lanes = [{"slave": 1, "points": Q0_POINTS}]
        bad = ({"action": "move-wait", "slave": 1, "target": 1, **WAIT, "timeout": nan},
               {"action": "move-wait", "slave": 1, "target": 1, **WAIT, "stable_seconds": nan},
               {"action": "move-wait", "slave": 1, "target": 1, **WAIT, "position_window": inf},
               {"action": "move-wait", "slave": 1, "target": 1, **WAIT, "stop_window": nan},
               {"action": "move-wait", "slave": 1, "target": 1, **WAIT, "stop_timeout": inf},
               {"action": "queue", "lanes": lanes, **WAIT, "total_timeout": nan},
               {"action": "sequence", "slave": 1, "points": [{"target": 1, "dwell_s": inf}], **WAIT},
               {**VelocityRunTests.RUN, "duration": nan}, {**VelocityRunTests.RUN, "rest": inf},
               {**VelocityRunTests.RUN, "limit": inf}, {**VelocityRunTests.RUN, "measure_start": nan},
               {"action": "observe", "seconds": nan},
               {"action": "capture", "seconds": inf, "output": "x.csv", "after": "preserve"},
               {"action": "capture", "seconds": 1, "interval_ms": nan, "output": "x.csv", "after": "preserve"},
               {"action": "stop", "slave": 1, "stop_timeout": nan},
               {"action": "fault-reset", "slave": 1, "reset_timeout": nan})
        for payload in bad:
            with self.assertRaises(ValueError, msg=str(payload)):
                rt.handle(payload)
        self.assertEqual(rt.jobs, {})
        self.assertIsNone(rt.capture)
        self.assertFalse(any(axis.enabled for axis in rt.axes))

    # E9
    def test_re_enable_after_an_abort_waits_the_manual_interval(self):
        rt, drives, _ = self.make(2 ** 31 - 10)
        with self.assertRaises(OverflowError):
            rt.handle({"action": "motion", "slave": 1, "mode": "position", "target": 100, "relative": True,
                       "speed": 1000, "after": "preserve"})
        for number in sorted(rt.touched):  # what run_loop does after a failed motion request
            rt.abort_motion(number)
        rt.handle({"action": "motion", "slave": 1, "mode": "velocity", "speed": 10, "after": "preserve"})
        history = drives[0].history
        on = max(i for i, (_, word) in enumerate(history) if word == 6)
        off = max(t for t, word in history[:on] if word == 0)
        self.assertGreaterEqual(history[on][0] - off, 0.3)  # manual V1.10: servo off/on interval > 300 ms

    # E10
    def test_capture_output_is_checked_when_the_request_is_accepted(self):
        rt, _, _ = self.make(0)
        self.velocity(rt, 1, 3000)
        with tempfile.TemporaryDirectory() as tmp:
            blocker = Path(tmp) / "file"
            blocker.write_text("x", encoding="utf-8")
            with self.assertRaisesRegex(ValueError, "output directory"):
                rt.handle({"action": "capture", "seconds": 0.05, "output": str(blocker / "c.csv"), "after": "preserve"})
            existing = Path(tmp) / "exists.csv"
            existing.write_text("old", encoding="utf-8")
            with self.assertRaisesRegex(ValueError, "already exists"):
                rt.handle({"action": "capture", "seconds": 0.05, "output": str(existing), "after": "preserve"})
            self.assertEqual(existing.read_text(encoding="utf-8"), "old")
        self.assertIsNone(rt.capture)
        rt.pump_for(0.1)
        self.assertTrue(rt.axes[0].enabled)
        self.assertEqual(rt.axes[0].outputs[0x60FF], 3000)

    # F9
    def test_fault_reset_waits_and_reports_an_unclearable_fault(self):
        rt, drives, _ = self.make(0)
        drives[0].fault, drives[0].error_code, drives[0].persist_fault = True, 0x7500, True
        rt.cycle()
        start = self.clock.now
        result = rt.handle({"action": "fault-reset", "slave": 1, "reset_timeout": 1.0})
        self.assertFalse(result["ok"])
        self.assertFalse(result["fault_cleared"])
        self.assertIn("Fault still present", result["error"])
        self.assertGreaterEqual(self.clock.now - start, 1.0 - 1e-6)
        drives[0].persist_fault = False
        result = rt.handle({"action": "fault-reset", "slave": 1, "reset_timeout": 1.0})
        self.assertTrue(result["ok"])
        self.assertTrue(result["fault_cleared"])
        for value in (0, 11):
            with self.assertRaises(ValueError):
                rt.handle({"action": "fault-reset", "slave": 1, "reset_timeout": value})

    # F10
    def test_position_job_records_criteria_and_profile_readback(self):
        rt, drives, _ = self.make(0)
        drives[0].coe[(0x6083, 0)], drives[0].coe[(0x6084, 0)] = 111, 222  # simulated drive values
        started = rt.handle({"action": "move-wait", "slave": 1, "target": 1000, **WAIT, "stable_window": 4,
                             "others_window": 9})
        result = self.run_job(rt, started["job_id"])
        self.assertEqual(result["criteria"], {"position_window": 20, "stable_window": 4, "stable_seconds": 0.1,
                                              "timeout_s": 2, "total_timeout_s": None, "others_window": 9,
                                              "stop": {"window": 4, "seconds": runtime.STOP_SECONDS,
                                                       "timeout": runtime.STOP_TIMEOUT, "speed_window": 100},
                                              "arrival_rule": runtime.ARRIVAL_RULE})
        # Updated expectation (2026-10-22 stop-speed review major finding): arrival stability now includes per-frame speed check; criteria records the rule.
        # R2-1: the stop criterion carries speed_window. Expected value changed None → 100 by the 2026-10-22
        # decision: position jobs must now state --stop-speed-window (WAIT gives 100), there is no unchecked form.
        self.assertEqual(result["requested_profile"], {"speed": 20000, "accel": None, "decel": None})
        self.assertEqual(result["profile"], {1: {"ProfileVelocity": 20000, "Accel": 111, "Decel": 222}})

    # F12
    def test_others_window_exceeded_fails_and_halts_only_the_target(self):
        rt, drives, _ = self.make(0, 0)
        started = rt.handle({"action": "sequence", "slave": 1, "points": Q0_POINTS, "rounds": 4, **FAST,
                             "others_window": 10})
        rt.pump_for(0.05)
        drives[1].position += 50  # simulated disturbance on the non-target slave
        result = self.run_job(rt, started["job_id"])
        self.assertFalse(result["ok"])
        self.assertIn("Non-target slave 2", result["error"])
        self.assertEqual(result["failed_slaves"], [2])
        self.assertFalse(result["non_target_within_window"])
        self.assertTrue(result["halt_sent"])
        self.assertTrue(rt.axes[0].outputs[0x6040] & 0x100)
        self.assertEqual(rt.axes[1].outputs[0x6040], 0)  # nothing is commanded to the non-target slave

    # F13
    def test_timed_motion_ends_with_the_requested_action(self):
        rt, _, _ = self.make(0)
        for payload, message in (({"seconds": 1}, "--after"), ({"after": "stop", "stop_window": 0}, "--seconds"),
                                 ({"seconds": 1, "after": "stop"}, "--stop-window")):
            with self.assertRaisesRegex(ValueError, message):
                rt.handle({"action": "motion", "slave": 1, "mode": "velocity", "speed": 5000, **payload})
        self.assertFalse(rt.axes[0].enabled)
        started = rt.handle({"action": "motion", "slave": 1, "mode": "velocity", "speed": 5000, "seconds": 1.0,
                             "after": "stop", "stop_window": 0, "stop_speed_window": 10})
        result = self.run_job(rt, started["job_id"])
        self.assertTrue(result["ok"], result.get("error"))
        self.assertEqual((result["type"], result["mode"], result["completion_action"]), ("motion", "velocity", "stop"))
        self.assertTrue(result["halt_sent"])
        self.assertTrue(result["stopped"])
        run = result["segments"][0]
        self.assertAlmostEqual(run["run_s"], 1.0, delta=0.005)
        self.assertAlmostEqual(result["position"], 5000, delta=30)
        started = rt.handle({"action": "motion", "slave": 1, "mode": "velocity", "speed": 2000, "seconds": 0.5,
                             "after": "preserve"})
        kept = self.run_job(rt, started["job_id"])
        self.assertTrue(kept["ok"], kept.get("error"))
        self.assertTrue(kept["segments"][0]["left_running"])
        self.assertIsNone(kept["stopped"])
        self.assertEqual(rt.axes[0].outputs[0x60FF], 2000)

    def test_job_records_frames_to_csv(self):
        rt, _, _ = self.make(0, 0)
        self.inline_threads()
        lanes = [{"slave": n, "points": Q0_POINTS} for n in (1, 2)]
        with tempfile.TemporaryDirectory() as tmp:
            out = Path(tmp) / "m04.csv"
            with self.assertRaisesRegex(ValueError, "Bogus"):
                rt.handle({"action": "queue", "lanes": lanes, **FAST, "record_output": str(out),
                           "record_sources": ["Pos", "Bogus"]})
            started = rt.handle({"action": "queue", "lanes": lanes, **FAST, "record_output": str(out),
                                 "record_sources": ["Pos", "SpdActual", "Statusword"], "record_interval_ms": 10})
            result = self.run_job(rt, started["job_id"])
            header = out.read_text(encoding="utf-8-sig").splitlines()[0].split(",")
            with self.assertRaisesRegex(ValueError, "already exists"):
                rt.handle({"action": "queue", "lanes": lanes, **FAST, "record_output": str(out)})
        self.assertTrue(result["ok"], result.get("error"))
        for name in ("host_time_s", "wall_time_s", "s1_Pos", "s2_Pos", "s1_SpdActual", "s2_Statusword"):
            self.assertIn(name, header)
        self.assertNotIn("s1_ErrorCode", header)
        recording = result["recording"]
        self.assertTrue(recording["ok"])
        self.assertGreater(recording["samples"], 10)
        self.assertAlmostEqual(recording["actual_rate_hz"], 100, delta=10)

    # S2
    def test_queue_fails_when_an_already_finished_axis_faults(self):
        rt, drives, _ = self.make(0, 0)
        lanes = [{"slave": n, "points": Q0_POINTS} for n in (1, 2)]
        started = rt.handle({"action": "queue", "lanes": lanes, **FAST})
        job = rt.jobs[started["job_id"]]
        self.until(rt, lambda: job["segments"][-1]["slave"] == 2 and job["lanes"][0]["phase"] == "moving")
        drives[0].fault, drives[0].error_code = True, 0x2310
        result = self.run_job(rt, started["job_id"])
        self.assertFalse(result["ok"])
        self.assertEqual(result["failed_slaves"], [1])
        self.assertIn("0x2310", result["error"])
        self.assertEqual([s["result"] for s in result["segments"]], ["ok", "ok", "aborted"])
        self.assertTrue(rt.axes[1].outputs[0x6040] & 0x100)
        self.assertEqual(len(result["stops"]), 2)

    def test_multi_move_fails_when_a_finished_lane_faults(self):
        rt, drives, _ = self.make(0, 0)
        lanes = [{"slave": 1, "points": [{"target": 100, "reference": "q0"}]},
                 {"slave": 2, "points": [{"target": 100000, "reference": "q0"}]}]
        started = rt.handle({"action": "multi-move", "lanes": lanes, "total_timeout": 45, **FAST, "timeout": 30})
        job = rt.jobs[started["job_id"]]
        self.until(rt, lambda: job["lanes"][0]["done"])
        drives[0].fault = True
        result = self.run_job(rt, started["job_id"])
        self.assertFalse(result["ok"])
        self.assertEqual(result["failed_slaves"], [1])
        self.assertTrue(rt.axes[1].outputs[0x6040] & 0x100)

    # S5
    def test_ctrl_c_during_roundtrip_still_restores(self):
        rt, drives, _ = self.make(0)
        drives[0].coe[(0x6081, 0)] = 10000
        original, reads = drives[0].sdo_read, []

        def read(index, sub):
            if (index, sub) == (0x6081, 0):
                reads.append(index)
                if len(reads) == 2:
                    raise KeyboardInterrupt  # operator presses Ctrl+C during the read-back
            return original(index, sub)

        drives[0].sdo_read = read
        with self.assertRaises(KeyboardInterrupt) as caught:
            rt.handle({"action": "param-roundtrip", "slave": 1, "object": "ProfileVelocity", "value": 1234})
        self.assertEqual(drives[0].coe[(0x6081, 0)], 10000)
        result = caught.exception.result
        self.assertTrue(result["cancelled"])
        self.assertFalse(result["ok"])
        self.assertTrue(result["restore_ok"])
        self.assertEqual([s["step"] for s in result["steps"]], ["backup", "write", "readback", "restore", "verify"])

    def test_ctrl_c_in_the_service_loop_restores_then_stops_the_service(self):
        rt, drives, _ = self.make(0)
        drives[0].coe[(0x6081, 0)] = 10000
        original, reads = drives[0].sdo_read, []

        def read(index, sub):
            if (index, sub) == (0x6081, 0):
                reads.append(index)
                if len(reads) == 2:
                    raise KeyboardInterrupt
            return original(index, sub)

        drives[0].sdo_read = read
        requests, entry = queue.Queue(), {}
        requests.put(({"action": "param-roundtrip", "slave": 1, "object": "ProfileVelocity", "value": 1234},
                      threading.Event(), entry))
        with self.assertRaises(KeyboardInterrupt):
            runtime.run_loop(rt, requests)
        self.assertEqual(drives[0].coe[(0x6081, 0)], 10000)
        self.assertTrue(entry["response"]["cancelled"])
        self.assertTrue(entry["response"]["restore_ok"])

    # S7
    def test_halted_old_target_is_refused_until_disabled(self):
        rt, drives, _ = self.make(0)
        started = rt.handle({"action": "move-wait", "slave": 1, "target": 100000, **WAIT, "timeout": 30})
        self.until(rt, lambda: rt.axes[0].snapshot.get("Pos", 0) > 5000)
        self.assertTrue(rt.handle({"action": "stop", "slave": 1, "stop_window": 5, "stop_speed_window": 10})["stopped"])
        self.assertTrue(rt.jobs[started["job_id"]]["done"])
        halted_at = drives[0].position
        with self.assertRaisesRegex(RuntimeError, "stale target"):
            rt.handle({"action": "move-wait", "slave": 1, "target": 0, **WAIT})
        with self.assertRaisesRegex(RuntimeError, "stale target"):
            rt.handle({"action": "motion", "slave": 1, "mode": "position", "target": 0, "speed": 1000,
                       "after": "preserve"})
        rt.pump_for(0.1)
        self.assertEqual(drives[0].position, halted_at)
        rt.handle({"action": "disable", "slave": 1})
        peak = self.peak_of(drives[0])
        back = rt.handle({"action": "move-wait", "slave": 1, "target": 0, **WAIT, "timeout": 30})
        self.assertTrue(self.run_job(rt, back["job_id"])["ok"])
        self.assertLessEqual(peak["max"], halted_at)  # never moved on towards the cancelled target

    # S10
    def test_abandoned_request_is_not_executed(self):
        rt, drives, _ = self.make(0)
        requests = queue.Queue()
        entry = {"lock": threading.Lock(), "abandoned": True}
        requests.put(({"action": "move-wait", "slave": 1, "target": 1000, **WAIT}, threading.Event(), entry))
        stop_entry = {"lock": threading.Lock(), "abandoned": True}
        requests.put(({"action": "stop", "slave": 1, "stop_window": 0, "stop_speed_window": 10}, threading.Event(),
                      stop_entry))
        requests.put(({"action": "close"}, threading.Event(), {}))
        runtime.run_loop(rt, requests)
        self.assertIn("abandoned", entry["response"]["error"])
        self.assertEqual(rt.jobs, {})
        self.assertTrue(stop_entry["response"]["halt_sent"])  # safety requests still run
        self.assertEqual({word & 0x0F for _, word in drives[0].history}, {0})  # never enabled

    def test_request_abandoned_while_running_is_cancelled(self):
        rt, _, _ = self.make(0)
        entry = {"lock": threading.Lock(), "abandoned": False}
        original = rt.handle

        def slow(payload):
            response = original(payload)
            if payload["action"] == "move-wait":
                entry["abandoned"] = True  # the HTTP side gave up while the request was being handled
            return response

        rt.handle = slow
        requests, progress = queue.Queue(), {}
        requests.put(({"action": "move-wait", "slave": 1, "target": 100000, **WAIT, "timeout": 30},
                      threading.Event(), entry))
        requests.put(({"action": "status"}, threading.Event(), progress))
        requests.put(({"action": "close"}, threading.Event(), {}))
        runtime.run_loop(rt, requests)
        job = next(iter(rt.jobs.values()))
        self.assertEqual(job["fail_tag"], "cancelled")
        self.assertIn("abandoned", job["error"])
        self.assertEqual(progress["response"]["abandoned_requests"][0]["action"], "move-wait")

    # virtual backend marking
    def test_simulated_runtime_marks_every_result(self):
        rt, _, _ = self.make(0, simulated=True)
        status = rt.handle({"action": "status"})
        self.assertTrue(status["simulated"])
        self.assertIn("simulated", status["simulation_note"])
        started = rt.handle({"action": "move-wait", "slave": 1, "target": 100, **FAST})
        self.assertTrue(started["simulated"])
        self.assertTrue(self.run_job(rt, started["job_id"])["simulated"])
        real, _, _ = self.make(0)
        self.assertNotIn("simulated", real.handle({"action": "status"}))


class AbandonedHttpRequestTests(unittest.TestCase):
    def setUp(self):
        patcher = patch.object(runtime, "backend", return_value=BACKEND)
        patcher.start()
        self.addCleanup(patcher.stop)

    def test_handler_timeout_marks_the_request_abandoned(self):
        requests = queue.Queue()
        server = runtime.make_server(0, requests)
        self.addCleanup(server.server_close)
        threading.Thread(target=server.serve_forever, daemon=True).start()
        self.addCleanup(server.shutdown)
        with patch.object(runtime, "REQUEST_WAIT_S", 0.2):
            reply = runtime.Client(port=server.server_address[1]).call("move-wait", slave=1, target=5)
        self.assertFalse(reply["ok"])
        self.assertIn("abandoned", reply["error"])
        payload, done, entry = requests.get(timeout=1)
        self.assertTrue(entry["abandoned"])
        self.assertFalse(done.is_set())


class ClientCancelTests(unittest.TestCase):
    def fake(self, calls, poll):
        def request(port, payload):
            calls.append(payload)
            if payload["action"] == "job-cancel":
                return {"ok": False, "job_id": "j9", "cancelled": True, "halt_sent": True, "stopped": True}
            if payload["action"] == "job-result":
                return poll()
            return {"ok": True, "job_id": "j9", "max_duration_s": 1}
        return request

    def test_run_job_deadline_cancels_the_job(self):
        calls, ticks = [], iter(range(0, 10000, 10))
        with patch.object(runtime, "request", side_effect=self.fake(calls, lambda: {"ok": True, "pending": True})), \
                patch.object(runtime.time, "monotonic", side_effect=lambda: next(ticks)), \
                patch.object(runtime.time, "sleep"):
            client = runtime.Client(port=1)
            # speed 1 -> 1000 (release_wf_last-1): threshold must be below motion speed; speed=1 < 10 would be
            # refused locally before reaching this timeout-cancel path; exact speed value does not matter here.
            result = client.move_wait(1, 5, speed=1000, position_window=1, stable_seconds=0, timeout=1, after="stop",
                                      stop_speed_window=10)
        self.assertTrue(result["cancelled"])
        self.assertFalse(result["ok"])
        self.assertIn("time limit", result["error"])
        self.assertEqual(calls[-1], {"action": "job-cancel", "job_id": "j9", "reason": "client wait timeout"})
        self.assertEqual(client.log[-1]["request"]["action"], "job-cancel")

    def test_ctrl_c_in_run_job_cancels_then_reraises(self):
        calls = []

        def interrupted():
            raise KeyboardInterrupt

        with patch.object(runtime, "request", side_effect=self.fake(calls, interrupted)), \
                patch.object(runtime.time, "sleep"):
            client = runtime.Client(port=1)
            with self.assertRaises(KeyboardInterrupt):
                client.run_job("sequence", after="preserve", slave=1, points=[{"target": 5}], stop_speed_window=10)
        self.assertEqual(calls[-1]["action"], "job-cancel")
        self.assertEqual(calls[-1]["reason"], "Ctrl+C")


class SecondReviewTests(MultiSlaveCase):
    """Second-round review findings (R2-1 / R2-7 / R2S3, EtherCAT side); each failed before its fix.
    RampDrive / JitterDrive numbers (decel 2000 count/s², ±5 count vibration) are simulated values."""
    CRIT = {"stop_window": 291, "stop_speed_window": 10, "stop_timeout": 5}

    # R2-1: standstill needs |SpdActual| ≤ --stop-speed-window, not only a small position spread
    def test_speed_window_waits_until_the_axis_really_stands_still(self):
        rt, _, _ = self.make(0, drive=RampDrive)
        self.velocity(rt, 1, 3000)
        rt.pump_for(0.1)
        result = rt.handle({"action": "stop", "slave": 1, **self.CRIT})
        self.assertTrue(result["ok"], result.get("error"))
        check = result["stop_check"]
        self.assertTrue(check["stopped"])
        self.assertLessEqual(abs(check["speed_count_s"]), 10)  # before the fix: ~1200 count/s, still braking
        self.assertGreaterEqual(check["confirm_s"], 1.6)  # 3000 count/s at 2000 count/s² ≈ 1.5 s, then the hold
        self.assertEqual((check["speed_rule"], check["speed_window_count_s"]), ("stop_speed_window", 10))
        self.assertIn("--stop-speed-window", check["criterion"])

    def test_position_only_check_names_its_rule_and_the_speed_it_saw(self):
        # Expectation changed by the project lead's 2026-10-22 decision (R2-1 residual): the window_over_hold
        # fallback is gone. Review evidence: on a monotonically braking axis the fallback (confirming frame
        # |SpdActual| ≤ window / hold = 1455 count/s) can never refuse — the mean speed over the hold is ≤ spread /
        # hold ≤ window / hold and the last frame is slower still — so it reported stopped:true at ~989 count/s.
        # Old expectation: stopped True with speed_rule window_over_hold. New: a window without --stop-speed-window
        # is refused before anything is sent; with it the braking axis is stopped only once it really stands still.
        rt, _, _ = self.make(0, drive=RampDrive)
        self.velocity(rt, 1, 3000)
        rt.pump_for(0.1)
        with self.assertRaisesRegex(ValueError, r"Standstill confirmation requires both a position window and a speed threshold \(--stop-speed-window\)"):
            rt.handle({"action": "stop", "slave": 1, "stop_window": 291})
        self.assertFalse(rt.axes[0].outputs[0x6040] & 0x100)  # refused: no Halt went out
        check = rt.handle({"action": "stop", "slave": 1, "stop_window": 291, "stop_speed_window": 291})["stop_check"]
        self.assertTrue(check["stopped"])
        self.assertEqual((check["speed_rule"], check["speed_limit_count_s"]), ("stop_speed_window", 291))
        self.assertLessEqual(abs(check["speed_count_s"]), 291)
        # Braking 3000 → 291 count/s at 2000 count/s² takes 1.35 s, then the 0.2 s hold; the fallback said ~1 s.
        self.assertGreaterEqual(check["confirm_s"], (3000 - 291) / 2000 + 0.2 - 0.01)
        self.assertIn("every frame", check["criterion"])

    def test_vibration_inside_the_window_is_not_called_stopped(self):
        rt, _, _ = self.make(0, drive=JitterDrive)
        self.velocity(rt, 1, 3000)
        # Expectation changed by the 2026-10-22 decision: the position-only form (extra = {}, window_over_hold) is
        # no longer a standstill check at all — refused before anything is sent; only the per-frame rule remains.
        with self.assertRaisesRegex(ValueError, "--stop-speed-window"):
            rt.handle({"action": "stop", "slave": 1, "stop_window": 20, "stop_timeout": 1})
        for extra in ({"stop_speed_window": 100},):
            result = rt.handle({"action": "stop", "slave": 1, "stop_window": 20, "stop_timeout": 1, **extra})
            self.assertFalse(result["ok"], extra)
            self.assertTrue(result["halt_sent"])
            self.assertFalse(result["stopped"], extra)  # before the fix: spread 10 ≤ 20 was enough
            self.assertIn("did not confirm standstill", result["error"])
            check = result["stop_check"]
            self.assertIn("SpdActual", check["reason"])
            self.assertGreater(abs(check["speed_count_s"]), 100)

    def test_speed_window_is_validated_before_anything_moves(self):
        rt, _, _ = self.make(0)
        self.velocity(rt, 1, 1000)
        for payload, message in (({"stop_window": 5, "stop_speed_window": -1}, "cannot be negative"),
                                 ({"stop_window": 5, "stop_speed_window": float("nan")}, "finite number"),
                                 ({"stop_speed_window": 5}, "--stop-window")):
            with self.assertRaisesRegex(ValueError, message):
                rt.handle({"action": "stop", "slave": 1, **payload})
        self.assertFalse(rt.axes[0].outputs[0x6040] & 0x100)  # nothing was sent for a refused request

    def test_every_standstill_check_takes_the_speed_window(self):
        rt, _, _ = self.make(0, 0, drive=RampDrive)
        self.inline_threads()
        for number in (1, 2):
            self.velocity(rt, number, 3000)
        rt.pump_for(0.1)
        everyone = rt.handle({"action": "stop-all", **self.CRIT})
        self.assertTrue(everyone["ok"], everyone.get("error"))
        checks = [s["stop_check"] for s in everyone["slaves"]]
        for number in (1, 2):
            self.velocity(rt, number, 3000)
        with tempfile.TemporaryDirectory() as tmp:
            started = rt.handle({"action": "capture", "seconds": 0.1, "output": str(Path(tmp) / "c.csv"),
                                 "after": "stop", **self.CRIT})
            self.until(rt, lambda: started["capture_id"] in rt.capture_results)
        captured = rt.capture_results[started["capture_id"]]
        self.assertTrue(captured["ok"], captured.get("error"))
        self.assertEqual(captured["stop_criteria"]["speed_window"], 10)
        checks += [s["stop_check"] for s in captured["slaves"]]
        run = rt.handle({"action": "velocity-run", "slave": 1, "speed": 3000, "duration": 0.5, "limit": 100000,
                         "after": "stop", **self.CRIT})
        run = self.run_job(rt, run["job_id"])
        self.assertTrue(run["ok"], run.get("error"))
        checks.append(run["runs"][0]["stop"])
        timed = rt.handle({"action": "motion", "slave": 2, "mode": "velocity", "speed": 3000, "seconds": 0.3,
                           "after": "stop", **self.CRIT})
        timed = self.run_job(rt, timed["job_id"])
        self.assertTrue(timed["ok"], timed.get("error"))
        checks.append(timed["segments"][0]["stop"])
        self.assertEqual(len(checks), 6)
        for check in checks:
            self.assertTrue(check["stopped"])
            self.assertLessEqual(abs(check["speed_count_s"]), 10)
            self.assertEqual(check["speed_rule"], "stop_speed_window")
        # Position job (RampDrive does not move in PP: the move-wait times out and the job's Halt is checked).
        failed = rt.handle({"action": "move-wait", "slave": 1, "target": 100000, **WAIT, "timeout": 0.3,
                            "stop_speed_window": 10})
        failed = self.run_job(rt, failed["job_id"])
        self.assertFalse(failed["ok"])
        self.assertEqual(failed["criteria"]["stop"]["speed_window"], 10)
        self.assertEqual(failed["stops"][0]["speed_window_count_s"], 10)
        self.assertTrue(failed["stopped"])

    def test_failed_segment_standstill_is_not_overwritten_by_the_recheck(self):
        rt, drives, _ = self.make(0)
        started = rt.handle({"action": "motion", "slave": 1, "mode": "velocity", "speed": 5000, "seconds": 0.5,
                             "after": "stop", "stop_window": 5, "stop_speed_window": 10, "stop_timeout": 0.5})
        job = rt.jobs[started["job_id"]]
        self.until(rt, lambda: job["lanes"][0]["phase"] == "stopping")
        drives[0].creep = 1000  # simulated drift: the planned Halt is not confirmed within 0.5 s
        self.until(rt, lambda: job["state"] == "halting")
        drives[0].creep = 0  # the drift ends before the job's second Halt is checked
        result = self.run_job(rt, started["job_id"])
        self.assertFalse(result["ok"])
        self.assertIn("did not confirm standstill", result["error"])
        self.assertFalse(result["segments"][0]["stop"]["stopped"])
        self.assertFalse(result["stopped"])  # before the fix the re-check turned this into true
        self.assertFalse(result["stopped_segment"])
        self.assertTrue(result["stopped_job"])
        self.assertEqual([(s["stage"], s["stopped"]) for s in result["stops"]], [("segment", False), ("job", True)])

    # R2-7
    def test_motion_and_velocity_run_list_halts_and_stops_at_the_top(self):
        rt, _, _ = self.make(0)
        started = rt.handle({"action": "motion", "slave": 1, "mode": "velocity", "speed": 5000, "seconds": 0.5,
                             "after": "stop", "stop_window": 0, "stop_speed_window": 10})
        result = self.run_job(rt, started["job_id"])
        self.assertTrue(result["ok"], result.get("error"))
        self.assertEqual([(h["slave"], h["stage"]) for h in result["halts"]], [(1, "segment")])
        self.assertTrue(result["halts"][0]["time"]["controlword"] & 0x100)
        self.assertEqual(result["halts"][0]["time"], result["segments"][0]["halt"])
        self.assertEqual([(s["slave"], s["stage"], s["stopped"]) for s in result["stops"]], [(1, "segment", True)])
        run = rt.handle(dict(VelocityRunTests.RUN))
        run = self.run_job(rt, run["job_id"])
        self.assertTrue(run["ok"], run.get("error"))
        self.assertEqual(len(run["runs"]), 4)
        self.assertEqual([(h["round"], h["index"]) for h in run["halts"]], [(1, 1), (1, 2), (2, 1), (2, 2)])
        self.assertTrue(all(h["time"]["controlword"] & 0x100 for h in run["halts"]))
        self.assertEqual([(s["round"], s["index"], s["stopped"]) for s in run["stops"]],
                         [(1, 1, True), (1, 2, True), (2, 1, True), (2, 2, True)])
        self.assertTrue(run["stopped"])

    # R2S3
    def test_motion_needs_an_explicit_end_action(self):
        rt, _, _ = self.make(0)
        for payload, message in (({}, "--after"), ({"after": "later"}, "--after"),
                                 ({"after": "stop", "stop_window": 5}, "--seconds"),
                                 ({"after": "stop", "seconds": 1}, "--stop-window")):
            with self.assertRaisesRegex(ValueError, message):
                rt.handle({"action": "motion", "slave": 1, "mode": "velocity", "speed": 1000, **payload})
        self.assertFalse(rt.axes[0].enabled)  # refused before the drive was touched
        kept = rt.handle({"action": "motion", "slave": 1, "mode": "velocity", "speed": 1000, "after": "preserve"})
        self.assertTrue(kept["ok"])
        self.assertEqual(kept["completion_action"], "preserve")
        self.assertTrue(kept["left_running"])
        self.assertIn("stop", kept["note"])
        self.assertNotIn("job_id", kept)
        self.assertEqual(rt.jobs, {})
        self.assertEqual(rt.axes[0].outputs[0x60FF], 1000)


class SecondReviewClientTests(unittest.TestCase):
    """R2S2 (Client.run_job when job-cancel itself fails), R2S3 (Client.motion), R2-1 command line."""

    def run_move(self, request, ticks=None):
        patches = [patch.object(runtime, "request", side_effect=request), patch.object(runtime.time, "sleep")]
        if ticks is not None:
            patches.append(patch.object(runtime.time, "monotonic", side_effect=lambda: next(ticks)))
        with contextlib.ExitStack() as stack:
            for item in patches:
                stack.enter_context(item)
            client = runtime.Client(port=1)
            # speed 1 -> 1000 (release_wf_last-1): threshold 10 must be below motion speed, else refused locally before cancel path.
            return client, client.move_wait(1, 5, speed=1000, position_window=1, stable_seconds=0, timeout=1,
                                            after="stop", stop_speed_window=10)

    def assert_unknown_halt(self, result):
        self.assertFalse(result["ok"])
        for name in ("halt_sent", "stopped"):
            self.assertIn(name, result)
            self.assertIsNone(result[name])
        self.assertIsNone(result["cancel_delivered"])
        self.assertIn("cancel request did not receive valid confirmation", result["error"])
        self.assertIn("stop/stop-all", result["error"])
        self.assertIn("status", result["error"])

    def test_polling_and_cancel_both_fail(self):
        calls = []

        def request(port, payload):
            calls.append(payload["action"])
            if payload["action"] == "move-wait":
                return {"ok": True, "job_id": "j9", "max_duration_s": 1}
            raise RuntimeError("Persistent communication service unavailable")

        _, result = self.run_move(request)
        self.assertEqual(calls, ["move-wait", "job-result", "job-cancel"])
        self.assert_unknown_halt(result)
        self.assertIn("polling failed", result["error"])  # the original error is kept
        self.assertNotIn("Halt sent", result["error"])

    def test_deadline_with_an_unanswered_cancel(self):
        def request(port, payload):
            if payload["action"] == "job-cancel":
                raise TimeoutError("timed out")
            if payload["action"] == "job-result":
                return {"ok": True, "pending": True}
            return {"ok": True, "job_id": "j9", "max_duration_s": 1}

        _, result = self.run_move(request, iter(range(0, 10000, 10)))
        self.assert_unknown_halt(result)
        self.assertIn("time limit", result["error"])
        self.assertNotIn("job cancelled", result["error"])

    def test_pending_cancel_is_polled_to_the_final_result(self):
        state = {"cancelled": False}
        final = {"ok": False, "job_id": "j9", "cancelled": True, "halt_sent": True, "stopped": True,
                 "stops": [{"slave": 1, "stopped": True}], "error": "Job cancelled by client wait timeout"}

        def request(port, payload):
            if payload["action"] == "job-cancel":
                state["cancelled"] = True
                return {"ok": False, "pending": True, "job_id": "j9", "cancelled": True, "halt_sent": True,
                        "error": "Halt sent; standstill confirmation still in progress; query with job-result"}
            if payload["action"] == "job-result":
                return dict(final) if state["cancelled"] else {"ok": True, "pending": True}
            return {"ok": True, "job_id": "j9", "max_duration_s": 1}

        client, result = self.run_move(request, iter(range(0, 10000, 10)))
        self.assertNotIn("pending", result)
        self.assertFalse(result["ok"])
        self.assertTrue(result["halt_sent"])
        self.assertTrue(result["stopped"])
        self.assertTrue(result["cancel_delivered"])
        self.assertIn("time limit", result["error"])
        self.assertIn("Halt sent", result["error"])
        self.assertIn("standstill confirmed", result["error"])
        self.assertEqual(result["job_error"], final["error"])  # the service's own error is not overwritten
        self.assertEqual(client.log[-1]["response"]["stops"], final["stops"])

    def test_cancel_without_a_halt_on_the_wire_says_so(self):
        def request(port, payload):
            if payload["action"] == "job-cancel":
                return {"ok": False, "job_id": "j9", "cancelled": True, "halt_sent": False, "stopped": None,
                        "error": "Job cancelled by poll failed"}
            if payload["action"] == "job-result":
                raise RuntimeError("Persistent communication service unavailable")
            return {"ok": True, "job_id": "j9", "max_duration_s": 1}

        _, result = self.run_move(request)
        self.assertFalse(result["halt_sent"])
        self.assertIn("Halt transmission was not confirmed", result["error"])
        self.assertIn("stop/stop-all", result["error"])

    def test_ctrl_c_with_an_undelivered_cancel_still_reraises_with_the_result(self):
        def request(port, payload):
            if payload["action"] == "job-result":
                raise KeyboardInterrupt
            if payload["action"] == "job-cancel":
                raise RuntimeError("Persistent communication service unavailable")
            return {"ok": True, "job_id": "j9", "max_duration_s": 1}

        with patch.object(runtime, "request", side_effect=request), patch.object(runtime.time, "sleep"):
            with self.assertRaises(KeyboardInterrupt) as caught:
                runtime.Client(port=1).run_job("sequence", after="preserve", slave=1, points=[{"target": 5}],
                                               stop_speed_window=10)
        self.assert_unknown_halt(caught.exception.result)
        self.assertIn("Ctrl+C", caught.exception.result["error"])

    # R2S3
    def test_client_motion_states_its_end_action(self):
        after = inspect.signature(runtime.Client.motion).parameters["after"]
        self.assertIs(after.kind, inspect.Parameter.KEYWORD_ONLY)
        self.assertIs(after.default, inspect.Parameter.empty)
        client = runtime.Client(port=1)
        with self.assertRaises(TypeError):
            client.motion(1, "velocity", speed=100)
        with self.assertRaisesRegex(ValueError, "after"):
            client.motion(1, "velocity", speed=100, after="later")
        self.assertEqual(client.log, [])
        calls = []

        def request(port, payload):
            calls.append(payload)
            if payload["action"] == "job-result":
                return {"ok": True, "job_id": "m1", "type": "motion", "halt_sent": True, "stopped": True}
            if payload.get("seconds"):
                return {"ok": True, "job_id": "m1", "max_duration_s": 3}
            return {"ok": True, "completion_action": "preserve", "left_running": True}

        with patch.object(runtime, "request", side_effect=request), patch.object(runtime.time, "sleep"):
            kept = client.motion(1, "velocity", speed=100, after="preserve")
            timed = client.motion(1, "velocity", speed=100, seconds=1, after="stop", stop_window=5,
                                  stop_speed_window=10)
        self.assertTrue(kept["left_running"])
        self.assertTrue(timed["stopped"])
        self.assertEqual([(c["action"], c.get("after")) for c in calls],
                         [("motion", "preserve"), ("motion", "stop"), ("job-result", None)])
        self.assertEqual((calls[1]["mode"], calls[1]["stop_speed_window"]), ("velocity", 10))

    # R2-1 command line
    def test_stop_speed_window_reaches_every_standstill_check(self):
        base = ["--interface", "en5", "--slave", "1"]
        wait = ["--speed", "20000", "--position-window", "20", "--stable-seconds", "0.2", "--timeout", "10",
                "--after", "stop"]
        commands = (["stop", "--stop-window", "5"], ["stop-all", "--stop-window", "5"],
                    ["capture", "--seconds", "1", "--output", "o.csv", "--after", "stop", "--stop-window", "5"],
                    ["velocity-run", "--speed", "5", "--duration", "1", "--limit", "9", "--stop-window", "1",
                     "--after", "stop"],
                    ["motion", "velocity", "--speed", "5", "--seconds", "1", "--after", "stop", "--stop-window", "5"],
                    ["move-wait", "--target", "5", *wait], ["sequence", "--point", "5", *wait],
                    ["queue", "--slaves", "1,2", "--point", "5", *wait],
                    ["multi-move", "--lane", "1=5", "--total-timeout", "5", *wait])
        for argv in commands:
            self.assertEqual(parser().parse_args(base + argv + ["--stop-speed-window", "10"]).stop_speed_window,
                             10.0, argv)
        with patch.object(runtime, "request", return_value={"ok": True, "stopped": True, "halt_sent": True}) as request, \
                contextlib.redirect_stdout(io.StringIO()):
            cli.main(base + ["stop", "--stop-window", "5", "--stop-speed-window", "10"])
        self.assertEqual(request.call_args.args[1]["stop_speed_window"], 10.0)
        calls = []

        def interrupted(port, payload):
            calls.append(payload)
            if payload["action"] == "move-wait":
                raise KeyboardInterrupt
            return {"ok": True, "slave": 1, "halt_sent": True, "stopped": True}

        with patch.object(runtime, "request", side_effect=interrupted), contextlib.redirect_stdout(io.StringIO()):
            cli.main(base + ["move-wait", "--target", "5", *wait, "--stop-speed-window", "10"])
        self.assertEqual((calls[1]["action"], calls[1]["stop_window"], calls[1]["stop_speed_window"]),
                         ("stop", 20, 10.0))


class SimulatedServiceLineTests(unittest.TestCase):
    """R2S4 / R2-8: connect / serve on the offline backend carry simulated + simulation_note at the top level."""

    def test_connect_starting_a_service_marks_a_virtual_interface(self):
        line = '{"ok": true, "service": "zeroerr-ethercat", "port": 8792, "status": {"ok": true}}\n'
        for interface, simulated in (("virtual:1", True), ("en5", False)):
            args = SimpleNamespace(interface=interface, slave=None, port=8792, period_ms=2, sync="free", allow_init=True)
            process = Mock(pid=7)
            process.stdout.readline.return_value = line
            with patch.object(runtime, "service_available", return_value=False), \
                    patch.object(runtime.subprocess, "Popen", return_value=process):
                result = runtime.connect_service(args)
            if simulated:
                self.assertTrue(result["simulated"])
                self.assertIn("simulated", result["simulation_note"])
            else:
                self.assertNotIn("simulated", result)

    def test_serve_line_is_marked_on_the_offline_backend(self):
        class FakeConnection:
            def __init__(self, interface, *, allow_init=False):
                self.interface, self.simulated = interface, cli.is_virtual(interface)

            def __enter__(self):
                return self

            def __exit__(self, *unused):
                pass

        class FakeRuntime:
            def __init__(self, connection, period_ms, sync, slave):
                self.simulated = connection.simulated

            def handle(self, payload):
                return cli.mark_simulated({"ok": True, "slave_count": 1}, self.simulated)

        for interface, simulated in (("virtual:1", True), ("en5", False)):
            args = SimpleNamespace(port=0, interface=interface, period_ms=2.0, sync="free", slave=None, allow_init=True)
            with patch.object(runtime, "Connection", FakeConnection), patch.object(runtime, "Runtime", FakeRuntime), \
                    patch.object(runtime, "make_server"), patch.object(runtime, "run_loop"), \
                    patch.object(runtime, "ctypes", SimpleNamespace()), \
                    contextlib.redirect_stdout(io.StringIO()) as out:
                runtime.serve(args)
            line = json.loads(out.getvalue().strip().splitlines()[0])
            self.assertTrue(line["status"]["ok"])
            if simulated:
                self.assertTrue(line["simulated"])
                self.assertIn("simulated", line["simulation_note"])
            else:
                self.assertNotIn("simulated", line)


class VirtualBackendTests(unittest.TestCase):
    """The offline backend (virtual_ethercat.py, written by a colleague) is replaced by a Mock here."""

    def module(self, slaves=1):
        node = SimpleNamespace(name="VIRT", man=0x5A65726F, id=0x56495254, rev=1, state=8, al_status=0,
                               sdo_read=lambda index, sub: b"\x01\x00\x00\x00")  # simulated values
        master = Mock()
        master.config_init.return_value = slaves
        master.slaves = [node] * slaves
        api = SimpleNamespace(Master=Mock(return_value=master), OP_STATE=8, INIT_STATE=1,
                              al_status_code_to_string=lambda code: "simulated", find_adapters=lambda: [])
        module = SimpleNamespace(is_virtual=lambda name: str(name).startswith("virtual"),
                                 backend=Mock(return_value=api))
        return module, master

    def test_virtual_interface_uses_the_offline_backend_without_pysoem(self):
        module, master = self.module()
        with patch.dict(sys.modules, {"virtual_ethercat": module, "pysoem": None}), \
                patch.object(runtime, "service_available", return_value=False), \
                contextlib.redirect_stdout(io.StringIO()) as out:
            code = cli.main(["--interface", "virtual:1", "discover", "--expect-count", "1"])
            connection = Connection("virtual:3;lost=2@4")
        result = json.loads(out.getvalue().strip().splitlines()[-1])
        self.assertEqual(code, 0, result)
        self.assertTrue(result["simulated"])
        self.assertIn("simulated", result["simulation_note"])
        self.assertEqual(result["interface"], "virtual:1")
        master.open.assert_called_once_with("virtual:1")  # not turned into an NPF device name
        self.assertTrue(connection.simulated)
        self.assertIs(connection.master, master)

    def test_virtual_interface_without_the_module_says_so(self):
        with patch.dict(sys.modules, {"virtual_ethercat": None, "pysoem": None}):
            with self.assertRaisesRegex(RuntimeError, "Offline simulation"):
                Connection("virtual:3")
            with self.assertRaisesRegex(RuntimeError, "pysoem"):
                Connection("en5", allow_init=True)
            self.assertFalse(cli.is_virtual("en5"))


class StopSpeedDecisionTests(MultiSlaveCase):
    """Project lead's decision 2026-10-22 (R2-1 residual): every EtherCAT standstill check needs the position window
    and --stop-speed-window together; a job's default window (= stable window) does not make the speed optional; the
    window_over_hold fallback is gone. A missing speed threshold is refused before any command is sent; stop /
    stop-all without --stop-window keep their Halt-only behaviour. RampDrive numbers are simulated values."""
    REQUIRED = cli.STOP_SPEED_REQUIRED
    HINT = "default the standstill window to the stable window"

    def test_runtime_refuses_a_window_without_speed_before_any_command(self):
        rt, _, _ = self.make(0, 0)
        lanes = [{"slave": n, "points": Q0_POINTS} for n in (1, 2)]
        base = {k: v for k, v in WAIT.items() if k != "stop_speed_window"}
        motion = {"action": "motion", "slave": 1, "mode": "velocity", "speed": 3000, "seconds": 1, "stop_window": 291}
        with tempfile.TemporaryDirectory() as tmp:
            payloads = (
                ({"action": "stop", "slave": 1, "stop_window": 291}, False),
                ({"action": "stop-all", "stop_window": 291}, False),
                ({"action": "capture", "seconds": 0.1, "output": str(Path(tmp) / "c.csv"), "after": "stop",
                  "stop_window": 291}, False),
                ({"action": "velocity-run", "slave": 1, "speed": 3000, "duration": 1, "limit": 100000,
                  "after": "stop", "stop_window": 291}, False),
                ({**motion, "after": "stop"}, False),
                ({**motion, "after": "preserve"}, False),
                ({"action": "move-wait", "slave": 1, "target": 10, **base, "after": "stop", "stop_window": 291}, False),
                ({"action": "move-wait", "slave": 1, "target": 10, **base}, True),
                ({"action": "sequence", "slave": 1, "points": Q0_POINTS, **base}, True),
                ({"action": "queue", "lanes": lanes, **base}, True),
                ({"action": "multi-move", "lanes": lanes, "total_timeout": 5, **base, "after": "stop"}, True),
            )
            for payload, defaulted in payloads:
                with self.subTest(action=payload["action"], after=payload.get("after")):
                    with self.assertRaises(ValueError) as caught:
                        rt.handle(payload)
                    self.assertIn(self.REQUIRED, str(caught.exception))
                    self.assertEqual(self.HINT in str(caught.exception), defaulted)
            self.assertEqual(list(Path(tmp).iterdir()), [])  # the capture wrote nothing
        for axis in rt.axes:
            self.assertFalse(axis.enabled)
            self.assertFalse(axis.outputs[0x6040] & 0x100)  # not even a Halt went out
        self.assertEqual((rt.jobs, rt.capture), ({}, None))

    def test_r2_1_reproduction_braking_axis_is_stopped_only_when_still(self):
        # Review reproduction (virtual:1): motion velocity --speed 3000 --accel 400000 --decel 2000 --seconds 1
        # --after stop --stop-window 291 reported stopped:true at 989 count/s (window_over_hold, still braking).
        rt, _, _ = self.make(0, drive=RampDrive)  # simulated: Halt brakes at 2000 count/s²
        payload = {"action": "motion", "slave": 1, "mode": "velocity", "speed": 3000, "accel": 400000,
                   "decel": 2000, "seconds": 1, "after": "stop", "stop_window": 291}
        with self.assertRaisesRegex(ValueError, "--stop-speed-window"):
            rt.handle(payload)
        self.assertFalse(rt.axes[0].enabled)
        started = rt.handle({**payload, "stop_speed_window": 291})
        result = self.run_job(rt, started["job_id"])
        self.assertTrue(result["ok"], result.get("error"))
        self.assertTrue(result["stopped"])
        stop = result["segments"][0]["stop"]
        self.assertEqual((stop["speed_rule"], stop["speed_window_count_s"]), ("stop_speed_window", 291))
        self.assertLessEqual(abs(stop["speed_count_s"]), 291)
        self.assertGreaterEqual(stop["confirm_s"], (3000 - 291) / 2000 + 0.2 - 0.01)  # braked, then held
        self.assertNotIn("window_over_hold", json.dumps(result))

    def test_timed_preserve_motion_without_window_is_halted_without_a_check(self):
        # motion --after preserve --seconds without --stop-window has no standstill criterion. Cancelling it with
        # a window-less stop used to raise TypeError inside the fallback rule and leave a half-built check that
        # broke every following cycle. Now: Halt only, reported as unchecked (stopped None), never as stopped.
        rt, _, _ = self.make(0)
        started = rt.handle({"action": "motion", "slave": 1, "mode": "velocity", "speed": 3000, "seconds": 2,
                             "after": "preserve"})
        rt.pump_for(0.2)
        stopped = rt.handle({"action": "stop", "slave": 1})
        self.assertFalse(stopped["ok"])
        self.assertTrue(stopped["halt_sent"])
        self.assertIsNone(stopped["stopped"])
        self.assertEqual(stopped["cancelled_jobs"], [started["job_id"]])
        result = self.run_job(rt, started["job_id"])
        self.assertFalse(result["ok"])
        self.assertTrue(result["halt_sent"])
        self.assertIsNone(result["stopped"])
        self.assertIn("standstill not confirmed", result["stops"][0]["reason"])
        rt.pump_for(0.1)  # the cycle owner keeps running

    def test_client_refuses_before_any_request(self):
        client = runtime.Client(port=1)
        calls = (lambda: client.stop(1, stop_window=291),
                 lambda: client.move_wait(1, 5, speed=1, position_window=1, stable_seconds=0, timeout=1, after="stop"),
                 lambda: client.motion(1, "velocity", speed=100, seconds=1, after="stop", stop_window=291),
                 lambda: client.run_job("velocity-run", after="stop", slave=1, speed=5, duration=1, limit=9,
                                        stop_window=291),
                 lambda: client.run_job("queue", after="preserve", lanes=[{"slave": 1, "points": [{"target": 5}]}]))
        with patch.object(runtime, "request") as request:
            for call in calls:
                with self.assertRaisesRegex(ValueError, "--stop-speed-window"):
                    call()
        request.assert_not_called()
        self.assertEqual(client.log, [])
        for method in (runtime.Client.stop, runtime.Client.move_wait, runtime.Client.motion):
            self.assertIn("stop_speed_window", inspect.signature(method).parameters)
        with patch.object(runtime, "request", return_value={"ok": False, "halt_sent": True, "stopped": None}) as request:
            client.stop(1)  # without a window: Halt only, unchanged
        self.assertEqual(request.call_args.args[1], {"action": "stop", "slave": 1})

    def test_client_halt_after_an_interrupted_start_never_blocks_the_halt(self):
        calls = []

        def request(port, payload):
            calls.append(payload)
            if payload["action"] == "move-wait":
                raise KeyboardInterrupt
            return {"ok": True, "slave": 1, "halt_sent": True, "stopped": True}

        client = runtime.Client(port=1)
        with patch.object(runtime, "request", side_effect=request), self.assertRaises(KeyboardInterrupt):
            # speed 1 -> 1000 (release_wf_last-1): threshold 10 must be below motion speed, else refused locally before interrupt path.
            client.move_wait(1, 5, speed=1000, position_window=20, stable_seconds=0, timeout=1, after="stop",
                             stop_speed_window=10)
        self.assertEqual((calls[1]["action"], calls[1]["stop_window"], calls[1]["stop_speed_window"]), ("stop", 20, 10))
        calls.clear()
        with patch.object(runtime, "request", side_effect=request):
            client.halt_slaves({"slave": 1, "position_window": 20}, "Ctrl+C")  # no speed threshold known
        self.assertEqual(calls, [{"action": "stop", "slave": 1}])  # Halt only; a lone window would be refused

    def test_cli_refuses_before_any_request(self):
        base = ["--interface", "en5", "--slave", "1"]
        wait = ["--speed", "20000", "--position-window", "20", "--stable-seconds", "0.2", "--timeout", "10",
                "--after", "stop"]
        with tempfile.TemporaryDirectory() as tmp:
            commands = (
                (["stop", "--stop-window", "291"], False),
                (["stop-all", "--stop-window", "291"], False),
                (["capture", "--seconds", "1", "--output", str(Path(tmp) / "o.csv"), "--after", "stop",
                  "--stop-window", "291"], False),
                (["velocity-run", "--speed", "5", "--duration", "1", "--limit", "9", "--stop-window", "291",
                  "--after", "stop"], False),
                # the R2-1 reproduction command, without the speed threshold
                (["motion", "velocity", "--speed", "3000", "--accel", "400000", "--decel", "2000", "--seconds", "1",
                  "--after", "stop", "--stop-window", "291"], False),
                (["motion", "velocity", "--speed", "5", "--seconds", "1", "--after", "preserve", "--stop-window",
                  "291"], False),
                (["move-wait", "--target", "5", *wait], True),
                (["sequence", "--point", "5", *wait], True),
                (["queue", "--slaves", "1,2", "--point", "5", *wait], True),
                (["multi-move", "--lane", "1=5", "--total-timeout", "5", *wait], True),
            )
            for argv, defaulted in commands:
                with self.subTest(command=argv[0]), patch.object(runtime, "request") as request, \
                        contextlib.redirect_stdout(io.StringIO()) as out:
                    self.assertEqual(cli.main(base + argv), 1)
                request.assert_not_called()
                error = json.loads(out.getvalue().strip().splitlines()[-1])["error"]
                self.assertIn(self.REQUIRED, error)
                self.assertEqual(self.HINT in error, defaulted)
        with patch.object(runtime, "request", return_value={"ok": False, "halt_sent": True, "stopped": None}) as request, \
                contextlib.redirect_stdout(io.StringIO()):
            self.assertEqual(cli.main(base + ["stop"]), 1)  # Halt only, ok=false: unchanged
        self.assertIsNone(request.call_args.args[1]["stop_window"])
        self.assertIsNone(request.call_args.args[1]["stop_speed_window"])


if __name__ == "__main__":
    unittest.main()
