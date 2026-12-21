"""Exercise production methods on memory only; model time never sleeps.

The PP model tests a manual-derived precondition and is not a reconstruction of
the physical drive firmware. Successful acknowledgement does not prove motion.
"""
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import zeroerr_canopen as co
import motion_jobs as jobs
from pdo_restore_contract import classify_pdo_restore, required_refs

IDS = [3, 4, 10, 11]


class Clock:
    def __init__(self):
        self.now = 1000.0
    def monotonic(self):
        return self.now
    perf_counter = monotonic
    def time(self):
        return 1793222400.0 + self.now
    def sleep(self, seconds):
        self.now += seconds
    def tick(self):
        self.now += .001


class MemorySession(co.Session):
    def __init__(self, clock, fault=None):
        # Deliberately skip Session.__init__: no transport can be created here.
        self.clock, self.fault = clock, dict(fault or {})
        self.args = SimpleNamespace(can_id=99, stop_timeout=.5, stop_speed_tolerance=5,
                                    stop_position_tolerance=2, stop_stable_seconds=.04)
        self.nodes = {n: SimpleNamespace(id=n) for n in IDS + [99]}
        self.node = self.nodes[99]
        self.values = {n: {"Controlword": cw, "Statusword": 0x27, "Pos": n * 1000,
                           "SpdActual": 0, "ErrorCode": 0, "ErrorRegister": 0,
                           "ModeDisplay": 1, "TargetPosition": n * 1000, "0x6062:0": n * 1000}
                       for n, cw in zip(IDS + [99], [0x0F, 0x2F, 0x1F, 0x3F, 0x0F])}
        self.observed, self.observed_by_node = {}, {}
        self.stage, self.current_object, self.operation = "idle", None, None
        self.nmt_requested = None
        self.last_download = self.last_halt = None
        self.last_halt_by_node = {}
        self.network = SimpleNamespace(check=lambda: None)
        self.trace = []
    def get_node(self, node_id):
        return self.nodes[node_id]
    def inject(self, op, ref):
        f = self.fault
        if (f.get("node") == self.node.id and f.get("op") == op and f.get("ref") == ref
                and f.get("remaining", 0) > 0):
            f["remaining"] -= 1
            raise f["kind"]("injected offline exception")
    def read(self, ref):
        self.clock.tick()
        self.current_object, self.operation = ref, "memory_read"
        self.inject("read", ref)
        return self.values[self.node.id][ref]
    def write(self, ref, value, verify=True):
        self.clock.tick()
        self.current_object, self.operation = ref, "memory_write"
        self.trace.append((self.node.id, ref, value))
        self.inject("write", ref)
        self.values[self.node.id][ref] = value
        self.last_download = {"can_id": self.node.id, "object": ref, "sent": co.stamp()}
        if verify:
            return self.read(ref)


class PpModel(MemorySession):
    def __init__(self, clock, *, same_frame=False, no_motion=False, never_ack=False, never_clear=False):
        super().__init__(clock)
        self.node = self.nodes[4]
        self.values[4].update({"Controlword": 0x0F, "Pos": 0, "TargetPosition": 0, "0x6062:0": 0})
        self.same_frame, self.no_motion = same_frame, no_motion
        self.never_ack, self.never_clear = never_ack, never_clear
        self.ack = False
        self.ack_at = self.clear_at = None
        self.accepted = []
    def update(self):
        if self.ack_at is not None and self.clock.now >= self.ack_at:
            self.ack, self.ack_at = True, None
        if self.clear_at is not None and self.clock.now >= self.clear_at:
            self.ack, self.clear_at = False, None
        self.values[4]["Statusword"] = 0x27 | (0x1000 if self.ack else 0)
    def read(self, ref):
        self.update()
        return super().read(ref)
    def write(self, ref, value, verify=True):
        self.update()
        previous = self.values[4]["Controlword"]
        result = super().write(ref, value, verify)
        if ref == "Controlword":
            if value & 0x10 and not previous & 0x10:
                ready = bool((value if self.same_frame else previous) & 0x20)
                if ready and not self.ack:
                    target = self.values[4]["TargetPosition"]
                    self.accepted.append(target)
                    self.values[4]["0x6062:0"] = target
                    if not self.no_motion:
                        self.values[4]["Pos"] = target
                    if not self.never_ack:
                        self.ack_at = self.clock.now + .02
            if not value & 0x10 and self.ack and not self.never_clear:
                self.clear_at = self.clock.now + .03
        return result


class StopAndPpTests(unittest.TestCase):
    def setUp(self):
        self.clock = Clock()
        self.clock_patch = patch.object(co, "time", self.clock)
        self.clock_patch.start()
        self.addCleanup(self.clock_patch.stop)
    def test_halt_records_are_per_node_even_after_all_sends(self):
        session = MemorySession(self.clock)
        result = jobs.halt_axes(session, IDS)
        self.assertTrue(result["stopped"])
        self.assertEqual([r["halt_command"]["can_id"] for r in result["axes"]], IDS)
        self.assertEqual([r["halt_command"]["value"] for r in result["axes"]], [0x10F, 0x12F, 0x11F, 0x13F])
        self.assertEqual([n for n, ref, val in session.trace if ref == "Controlword"], IDS)
        self.assertEqual(session.node.id, 99)
    def test_further_interrupt_preserves_failed_send_node_and_halts_remaining(self):
        session = MemorySession(self.clock, dict(node=4, op="write", ref="Controlword",
                                                 kind=KeyboardInterrupt, remaining=2))
        result = jobs.halt_axes(session, IDS)
        self.assertTrue(result["interrupted"])
        self.assertFalse(result["halt_sent"])
        self.assertEqual(result["axes"][1]["halt_error"]["can_id"], 4)
        self.assertEqual([n for n, ref, val in session.trace], [3, 4, 4, 10, 11])
        self.assertNotIn(4, session.last_halt_by_node)
    def test_confirm_interrupt_preserves_node_after_focus_unwinds(self):
        session = MemorySession(self.clock, dict(node=4, op="read", ref="SpdActual",
                                                 kind=KeyboardInterrupt, remaining=1))
        result = jobs.halt_axes(session, IDS)
        self.assertEqual(result["axes"][1]["confirm_error"]["can_id"], 4)
        self.assertEqual(result["axes"][1]["halt_command"]["can_id"], 4)
        self.assertEqual([n for n, ref, val in session.trace], IDS)
        self.assertTrue(result["halt_sent"])
        self.assertFalse(result["stopped"])
    def test_ordinary_send_and_confirm_errors_remain_per_node(self):
        for op, ref, field in (("write", "Controlword", "halt_error"), ("read", "SpdActual", "confirm_error")):
            session = MemorySession(self.clock, dict(node=4, op=op, ref=ref, kind=RuntimeError, remaining=1))
            result = jobs.halt_axes(session, IDS)
            self.assertEqual(result["axes"][1][field]["can_id"], 4)
    def test_confirm_alone_does_not_claim_some_other_nodes_halt(self):
        session = MemorySession(self.clock)
        with session.focus(3):
            session.send_halt()
        with session.focus(4):
            result = session.confirm_stop()
        self.assertIsNone(result["halt_command"])
        self.assertFalse(result["halt_sent"])
    def test_pp_four_targets_on_both_manual_interpretations(self):
        for same_frame in (False, True):
            session = PpModel(self.clock, same_frame=same_frame)
            for target in [4369, 0, 4369, 0]:
                result = session.pp_setpoint(target)
                self.assertFalse(session.ack)
                self.assertFalse(result["arrival_confirmed"])
                self.assertIn("handshake_complete", result)
            self.assertEqual(session.accepted, [4369, 0, 4369, 0])
    def test_pp_ack_is_not_proof_of_movement(self):
        session = PpModel(self.clock, no_motion=True)
        result = session.pp_setpoint(4369)
        self.assertEqual(session.accepted, [4369])
        self.assertEqual(session.read("Pos"), 0)
        self.assertFalse(result["arrival_confirmed"])
    def test_pp_missing_ack_or_missing_release_times_out(self):
        for mode, label in (("never_ack", "not acknowledged"), ("never_clear", "not released")):
            session = PpModel(self.clock, **{mode: True})
            with self.assertRaisesRegex(TimeoutError, label):
                session.pp_setpoint(4369)
    def test_pp_stale_halt_is_rejected_before_any_preparation_write(self):
        session = PpModel(self.clock)
        session.values[4].update(Controlword=0x10f, TargetPosition=500, Pos=0)
        with self.assertRaises(co.StaleTargetError) as caught:
            session.pp_setpoint(10)
        self.assertFalse(session.trace)
        self.assertEqual(caught.exception.details["TargetPosition"], 500)
        self.assertEqual(caught.exception.details["Controlword"], 0x10f)
    def test_pp_halt_inside_window_and_in_motion_redirection_are_allowed(self):
        for control, old_target, position in ((0x10f, 101, 100), (0x0f, 500, 0)):
            session = PpModel(self.clock)
            session.values[4].update(Controlword=control, TargetPosition=old_target, Pos=position)
            result = session.pp_setpoint(200, position_window=2)
            self.assertEqual(session.accepted, [200])
            self.assertFalse(result["preparation"]["Statusword"] & 0x400)
    def test_mover_passes_wide_window_and_rechecks_each_preparation(self):
        for old_target in (4, 20):
            session = PpModel(self.clock)
            session.values[4].update(Controlword=0x10f, TargetPosition=old_target, Pos=0)
            point = {"spec": "100:abs", "kind": "abs", "relative": False, "value": 100, "dwell_s": 0}
            mover = jobs.Mover(session, 4, [point], 1, {"position_window_count": 5}, self.clock.now)
            if old_target == 4:
                mover.start_segment()
                self.assertEqual(session.accepted, [100])
                self.assertEqual(mover.segment["pp_preparation"]["window_count"], 5)
            else:
                with self.assertRaises(co.StaleTargetError):
                    mover.start_segment()
                self.assertFalse(session.trace)
    def test_pp_preparation_read_error_sends_nothing(self):
        session = PpModel(self.clock)
        session.fault = dict(node=4, op="read", ref="TargetPosition", kind=RuntimeError, remaining=1)
        with self.assertRaises(RuntimeError):
            session.pp_setpoint(100)
        self.assertFalse(session.trace)


class PdoRestoreContractTests(unittest.TestCase):
    def snapshot(self):
        values = {ref: 0 for ref in required_refs()}
        for slot in range(4):
            values[f"0x{0x1800 + slot:04X}:1"] = 0x80000183 + slot * 0x100
            values[f"0x{0x1800 + slot:04X}:2"] = 255
        values["0x1A00:0"] = 1
        values["0x1A00:1"] = 0x60640020
        return values
    def test_exact_scope_comparison(self):
        before = self.snapshot()
        result = classify_pdo_restore(before, before.copy())
        self.assertTrue(result["exact_restored"])
        self.assertTrue(result["effective_restored"])
    def test_inactive_residue_is_effective_not_exact(self):
        before = self.snapshot()
        after = dict(before, **{"0x1A00:2": 0x606C0020})
        result = classify_pdo_restore(before, after)
        self.assertFalse(result["exact_restored"])
        self.assertTrue(result["effective_restored"])
        self.assertEqual(result["inactive_residue"][0]["object"], "0x1A00:2")
    def test_active_mapping_count_or_comm_change_fails(self):
        before = self.snapshot()
        for ref, value in (("0x1A00:0", 2), ("0x1A00:1", 0x606C0020), ("0x1800:1", 0x183)):
            result = classify_pdo_restore(before, dict(before, **{ref: value}))
            self.assertFalse(result["effective_restored"])
            self.assertFalse(result["exact_restored"])
    def test_missing_read_or_invalid_count_is_unknown(self):
        before = self.snapshot()
        for after in ({}, dict(before, **{"0x1A00:0": 9}), dict(before, **{"0x1800:1": None})):
            result = classify_pdo_restore(before, after)
            self.assertIsNone(result["effective_restored"])
            self.assertIsNone(result["exact_restored"])


if __name__ == "__main__":
    unittest.main()
