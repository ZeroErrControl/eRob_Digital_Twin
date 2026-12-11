"""Actual temporary-PDO executor tests, entirely on memory; no hardware transport."""
from pathlib import Path
from types import SimpleNamespace
import copy
import json
import sys
import tempfile
import threading
import time
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import zeroerr_canopen as co
import motion_jobs as jobs
import temporary_pdo as tp
from pdo_restore_contract import required_refs
from test_upgrade_regressions import Clock, MemorySession


class PdoSession(MemorySession):
    def __init__(self, clock, nodes=(3, 4), *, empty=False, active=False):
        super().__init__(clock)
        self.args.can_id = nodes[0]
        self._od = co.canopen.import_od(str(co.EDS))
        self.read_only = False
        self.pdo_prepared = False
        self.pdo_events, self.nmt_events = [], []
        self.write_ordinal = 0
        self.fail_apply_at = None
        self.restore_ordinal = 0
        self.fail_restore_at = None
        self.fail_after_write = False
        self.fail_kind = RuntimeError
        self.restore_failures = {}
        self.final_read_fail_node = None
        self.fail_disable_node = None
        for node in nodes:
            values = self.values[node]
            values.update({key: 0 for key in required_refs()})
            values.update({tp.ref(0x1400 + slot, 1): 0x80000200 + slot * 0x100 + node for slot in range(4)})
            values["Statusword"] = 0x40
            for slot in range(4):
                values[tp.ref(0x1800 + slot, 1)] = 0xC00001C1 + slot * 0x100
                values[tp.ref(0x1800 + slot, 2)] = 254
                values[tp.ref(0x1800 + slot, 3)] = 5000
            if not empty:
                values["0x1A00:1"], values["0x1A00:2"] = 0x60640020, 0x606C0020
            if active:
                values.update({"0x1A00:0": 2, "0x1800:1": 0x40000180 + node,
                               "0x1800:2": 255, "0x1800:3": 1000, "0x1800:5": 100})
        self.original = {n: {key: self.values[n][key] for key in required_refs()} for n in nodes}
    @property
    def od(self):
        return self._od
    def set_nmt(self, state):
        self.nmt_events.append((self.node.id, state))
        self.nmt_requested = state
    def read(self, key):
        lease = getattr(self, "_temporary_pdo_owner", None)
        if lease and lease.closed and self.node.id == self.final_read_fail_node and key == "0x1803:5":
            raise RuntimeError("injected final readback loss")
        return super().read(key)
    def write(self, key, value, verify=True):
        node = self.node.id
        if key == "Controlword" and value == 0:
            if node == self.fail_disable_node:
                raise RuntimeError("injected disable failure")
            self.values[node]["Statusword"] = 0x40
        if key in required_refs():
            lease = getattr(self, "_temporary_pdo_owner", None)
            phase = "restore" if lease and lease.closed else "apply"
            self.pdo_events.append((phase, node, key, value))
            if phase == "apply":
                self.write_ordinal += 1
                if self.write_ordinal == self.fail_apply_at:
                    if self.fail_after_write:
                        self.values[node][key] = value
                    raise self.fail_kind("injected write boundary failure")
            elif self.restore_failures.get((node, key), 0):
                self.restore_failures[node, key] -= 1
                raise self.fail_kind("injected restore failure")
            if phase == "restore":
                self.restore_ordinal += 1
                if self.restore_ordinal == self.fail_restore_at:
                    if self.fail_after_write:
                        self.values[node][key] = value
                    raise self.fail_kind("injected restore boundary failure")
            if key.startswith("0x1A") and not key.endswith(":0") and value == 0:
                raise AssertionError("zero map entry must never be written")
        return super().write(key, value, verify)


class FakeCapture:
    fail_node = None
    made = []
    def __init__(self, session, fields, method, path=None, interval_ms=100):
        self.node = session.node.id
        self.initial_settings, self.intervals = {}, {}
        self.start = 0
        self.closed = False
        self.data = SimpleNamespace(finish=lambda metadata, intervals: dict(metadata, capture_complete=True))
        self.made.append(self)
    def subscribe(self):
        if self.node == self.fail_node:
            raise RuntimeError("injected capture subscription failure")
    def begin(self, seconds):
        self.start = co.time.perf_counter()
    def sample(self):
        pass
    def close(self):
        self.closed = True
    def end_window(self):
        pass


class TemporaryPdoTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.root = Path(self.tmp.name)
        self.clock = Clock()
        self.patch = patch.object(co, "time", self.clock)
        self.patch.start()
        self.addCleanup(self.patch.stop)
    def lease(self, session, name="evidence", **kwargs):
        return tp.TemporaryPdo(session, list(session.original), ["Pos", "SpdActual"], 100,
                               self.root / name, exclusive_bus=True, **kwargs)
    def assert_original(self, session, nodes=None):
        for node in nodes or session.original:
            self.assertEqual({key: session.values[node][key] for key in required_refs()}, session.original[node])
    def test_exact_reuses_nonzero_map_and_allocates_unique_active_cobids(self):
        session = PdoSession(self.clock)
        lease = self.lease(session)
        self.assertTrue(lease.prepare(), lease.result)
        self.assertEqual([session.values[n]["0x1800:1"] & 0x7FF for n in (3, 4)], [0x183, 0x184])
        self.assertFalse(any(key.startswith("0x1A") and not key.endswith(":0") for _, _, key, _ in session.pdo_events))
        lease.close()
        self.assertTrue(lease.result["ok"], lease.result)
        self.assert_original(session)
        self.assertEqual(lease.result["touched_nodes"], [3, 4])
        journal = [json.loads(line) for line in (lease.directory / "journal.jsonl").read_text().splitlines()]
        self.assertTrue(all("data_hex" in row for row in journal if "object" in row))
    def test_exact_refuses_original_zero_entries_before_any_write_or_nmt(self):
        session = PdoSession(self.clock, empty=True)
        lease = self.lease(session)
        self.assertFalse(lease.prepare())
        self.assertIn("exact", lease.result["error"])
        self.assertFalse(session.pdo_events or session.nmt_events or session.trace)
        self.assert_original(session)
    def test_effective_contract_is_explicit_and_retains_visible_residue(self):
        session = PdoSession(self.clock, empty=True)
        lease = self.lease(session, restore_contract="effective")
        self.assertTrue(lease.prepare(), lease.result)
        lease.close()
        self.assertTrue(lease.result["ok"], lease.result)
        for row in lease.result["restoration"]:
            self.assertTrue(row["effective_restored"])
            self.assertFalse(row["exact_restored"])
            self.assertEqual(len(row["inactive_residue"]), 2)
    def test_existing_active_matching_configuration_has_no_pdo_writes(self):
        session = PdoSession(self.clock, active=True)
        lease = self.lease(session)
        self.assertTrue(lease.prepare(), lease.result)
        lease.close()
        self.assertTrue(lease.result["ok"])
        self.assertFalse(session.pdo_events)
    def test_active_rpdo_collision_is_rejected_before_any_write(self):
        session = PdoSession(self.clock)
        session.values[4]["0x1400:1"] = 0x183
        lease = self.lease(session)
        self.assertFalse(lease.prepare())
        self.assertFalse(session.pdo_events or session.nmt_events)
    def test_all_apply_boundaries_restore_touched_nodes_including_unknown_send(self):
        baseline = PdoSession(self.clock)
        baseline_lease = self.lease(baseline, "baseline")
        self.assertTrue(baseline_lease.prepare())
        count = baseline.write_ordinal
        baseline_lease.close()
        for boundary in range(1, count + 1):
            for after in (False, True):
                with self.subTest(boundary=boundary, after=after):
                    session = PdoSession(self.clock)
                    session.fail_apply_at, session.fail_after_write = boundary, after
                    session.fail_kind = KeyboardInterrupt if boundary % 2 else RuntimeError
                    lease = self.lease(session, f"failure-{boundary}-{after}")
                    self.assertFalse(lease.prepare())
                    self.assertFalse(lease.result["ok"])
                    self.assertTrue(lease.result["cleanup_ok"], lease.result)
                    self.assertTrue(lease.result["touched_nodes"])
                    self.assert_original(session)
    def test_restore_failure_on_one_axis_does_not_skip_other_axis(self):
        session = PdoSession(self.clock)
        lease = self.lease(session)
        self.assertTrue(lease.prepare())
        session.restore_failures[3, "0x1800:1"] = 2
        session.fail_kind = KeyboardInterrupt
        lease.close()
        self.assertFalse(lease.result["ok"])
        rows = {r["can_id"]: r for r in lease.result["restoration"]}
        self.assertFalse(rows[3]["restore_contract_met"])
        self.assertTrue(rows[4]["restore_contract_met"])
        self.assert_original(session, [4])
    def test_failed_disable_skips_that_axis_and_restores_other(self):
        session = PdoSession(self.clock)
        lease = self.lease(session)
        self.assertTrue(lease.prepare())
        session.fail_disable_node = 3
        lease.close()
        self.assertFalse(lease.result["ok"])
        self.assertEqual(lease.result["restoration"][0]["status"], "not_attempted_unsafe_or_unknown")
        self.assert_original(session, [4])
    def test_missing_final_readback_is_unknown_not_restored(self):
        session = PdoSession(self.clock)
        lease = self.lease(session)
        self.assertTrue(lease.prepare())
        session.final_read_fail_node = 3
        lease.close()
        self.assertIsNone(lease.result["restoration"][0]["exact_restored"])
        self.assertFalse(lease.result["ok"])
    def test_double_close_does_not_repeat_device_writes(self):
        session = PdoSession(self.clock)
        lease = self.lease(session)
        self.assertTrue(lease.prepare())
        lease.close()
        count = len(session.pdo_events)
        lease.close()
        self.assertEqual(len(session.pdo_events), count)
    def test_body_exception_restores_but_remains_failed(self):
        session = PdoSession(self.clock)
        lease = self.lease(session)
        with self.assertRaisesRegex(RuntimeError, "body failure"):
            with lease:
                raise RuntimeError("body failure")
        self.assert_original(session)
        self.assertFalse(lease.result["ok"])
    def test_readonly_or_unconfirmed_bus_has_no_commands(self):
        for readonly, exclusive in ((True, True), (False, False)):
            session = PdoSession(self.clock)
            session.read_only = readonly
            lease = tp.TemporaryPdo(session, [3, 4], ["Pos"], 100, self.root / f"guard-{readonly}", exclusive_bus=exclusive)
            self.assertFalse(lease.prepare())
            self.assertFalse(session.pdo_events or session.nmt_events)
    def test_capture_many_entry_subscription_failure_restores_group(self):
        session = PdoSession(self.clock)
        args = SimpleNamespace(output_directory=str(self.root / "group"), sources="Pos,SpdActual", interval_ms=100,
                               pdo_restore_contract="exact", exclusive_pdo_bus=True, seconds=.01, action="capture-many", can_ids="3,4")
        FakeCapture.made, FakeCapture.fail_node = [], 4
        with patch.object(co, "Capture", FakeCapture):
            result = jobs.run(session, args)
        self.assertFalse(result["ok"])
        self.assertTrue(result["temporary_pdo"]["cleanup_ok"])
        self.assertTrue(all(c.closed for c in FakeCapture.made))
        self.assert_original(session)
    def test_existing_capture_entry_temporary_flag_restores(self):
        session = PdoSession(self.clock, nodes=(3,))
        session.node = session.nodes[3]
        args = co.parser().parse_args(["--can-id", "3", "capture", "--seconds", ".03", "--method", "pdo",
                    "--sources", "Pos,SpdActual", "--after", "stop", "--temporary-pdo", "--exclusive-pdo-bus",
                    "--pdo-evidence", str(self.root / "single"), "--interval-ms", "100"])
        FakeCapture.made, FakeCapture.fail_node = [], None
        with patch.object(co, "Capture", FakeCapture):
            result = co.timed_run(session, args)
        self.assertTrue(result["ok"], result)
        self.assertTrue(result["temporary_pdo"]["ok"])
        self.assert_original(session)
    def test_all_restore_boundaries_fail_honestly_and_continue_other_axis(self):
        baseline = PdoSession(self.clock)
        lease = self.lease(baseline, "restore-baseline")
        self.assertTrue(lease.prepare())
        lease.close()
        boundaries = [event[1] for event in baseline.pdo_events if event[0] == "restore"]
        for ordinal, failed_node in enumerate(boundaries, 1):
            for after in (False, True):
                session = PdoSession(self.clock)
                lease = self.lease(session, f"restore-{ordinal}-{after}")
                self.assertTrue(lease.prepare())
                session.fail_restore_at = ordinal
                session.fail_after_write = after
                session.fail_kind = KeyboardInterrupt if ordinal % 2 else RuntimeError
                lease.close()
                self.assertFalse(lease.result["ok"], (ordinal, after))
                rows = {row["can_id"]: row for row in lease.result["restoration"]}
                self.assertFalse(rows[failed_node]["restore_contract_met"])
                other = 4 if failed_node == 3 else 3
                self.assertTrue(rows[other]["restore_contract_met"])
                self.assert_original(session, [other])
    def test_missing_before_image_refuses_without_commands(self):
        session = PdoSession(self.clock)
        session.values[3].pop("0x1A03:8")
        lease = self.lease(session)
        self.assertFalse(lease.prepare())
        self.assertFalse(session.pdo_events or session.nmt_events or session.trace)
    def test_nested_lease_cannot_clear_or_modify_owner(self):
        session = PdoSession(self.clock)
        lease = self.lease(session)
        self.assertTrue(lease.prepare())
        writes = len(session.pdo_events)
        nested = self.lease(session, "nested")
        self.assertFalse(nested.prepare())
        self.assertIs(session._temporary_pdo_owner, lease)
        self.assertEqual(len(session.pdo_events), writes)
        lease.close()
        self.assert_original(session)
    def test_bad_or_other_default_cobid_uses_own_safe_default(self):
        for value in (0x80, 0x180, 0x580, 0x703, 0x204, 0x284):
            session = PdoSession(self.clock)
            session.values[3]["0x1800:1"] = 0x80000000 | value
            snap = tp.read_pdo_snapshot(session, [3, 4])
            plan = tp.plan_pdo_capture(snap, [0x60640020, 0x606C0020], 100)
            self.assertEqual(plan["nodes"][0]["desired"]["0x1800:1"] & 0x7FF, 0x183)
    def test_cleanup_halt_interrupt_is_not_hidden_by_successful_restoration(self):
        session = PdoSession(self.clock)
        lease = self.lease(session)
        self.assertTrue(lease.prepare())
        with patch.object(jobs, "halt_axes", return_value={"halt_sent": True, "stopped": True, "interrupted": True}):
            lease.close()
        self.assertTrue(lease.result["cleanup_ok"])
        self.assertFalse(lease.result["shutdown_ok"])
        self.assertTrue(lease.result["cancelled"])
        self.assertFalse(lease.result["ok"])
        self.assert_original(session)
    def test_single_capture_close_interrupt_still_restores(self):
        session = PdoSession(self.clock, nodes=(3,))
        session.node = session.nodes[3]
        args = co.parser().parse_args(["--can-id", "3", "capture", "--seconds", ".01", "--method", "pdo",
                    "--sources", "Pos,SpdActual", "--after", "stop", "--temporary-pdo", "--exclusive-pdo-bus",
                    "--pdo-evidence", str(self.root / "interrupted-close"), "--interval-ms", "100"])
        FakeCapture.fail_node = None
        with patch.object(co, "Capture", FakeCapture), patch.object(FakeCapture, "close", side_effect=KeyboardInterrupt):
            result = co.timed_run(session, args)
        self.assertFalse(result["ok"])
        self.assertTrue(result["temporary_pdo"]["cleanup_ok"])
        self.assert_original(session)
    def test_conflicting_original_active_tpdo_refused_without_writes(self):
        session = PdoSession(self.clock, active=True)
        session.values[4]["0x1800:1"] = session.values[3]["0x1800:1"]
        lease = self.lease(session)
        self.assertFalse(lease.prepare())
        self.assertFalse(session.pdo_events or session.nmt_events or session.trace)


class VirtualGroupCaptureTests(unittest.TestCase):
    def test_real_capture_and_sdo_restore_on_two_memory_bus_nodes(self):
        from test_motion_jobs import Bench
        bench = Bench()
        self.addCleanup(bench.close)
        for node in (3, 4):
            drive = bench.add(node, position=node * 100)
            for key in required_refs():
                drive.store(key, 0)
            for slot in range(4):
                drive.store(tp.ref(0x1800 + slot, 1), 0xC00001C1 + slot * 0x100)
                drive.store(tp.ref(0x1800 + slot, 2), 255)
                drive.store(tp.ref(0x1400 + slot, 1), 0x80000200 + slot * 0x100 + node)
            drive.store("0x1A00:1", 0x60640020)
            drive.store("0x1A00:2", 0x606C0020)
        bench.start()
        session = bench.session()
        before = tp.read_pdo_snapshot(session, [3, 4])
        stop, errors = threading.Event(), []
        def emit():
            while not stop.wait(.02):
                try:
                    for node, drive in bench.drives.items():
                        cob = drive.get("0x1800:1")
                        if not cob & 0x80000000 and drive.node.nmt.state == "OPERATIONAL":
                            bench.server.send_message(cob & 0x7FF,
                                (node * 100).to_bytes(4, "little") + bytes(4))
                except Exception as exc:
                    errors.append(str(exc))
        thread = threading.Thread(target=emit, daemon=True)
        thread.start()
        try:
            with tempfile.TemporaryDirectory() as directory:
                args = co.parser().parse_args(["--can-ids", "3,4", "capture-many", "--seconds", ".4",
                    "--interval-ms", "20", "--sources", "Pos,SpdActual", "--after", "stop",
                    "--exclusive-pdo-bus", "--output-directory", str(Path(directory) / "capture")])
                result = jobs.run(session, args)
                self.assertTrue(result["ok"], result)
                self.assertEqual([row["can_id"] for row in result["nodes"]], [3, 4])
                self.assertTrue(all(row["capture_complete"] for row in result["nodes"]))
                after = tp.read_pdo_snapshot(session, [3, 4])
                for a, b in zip(before["nodes"], after["nodes"]):
                    self.assertEqual(a["values"], b["values"])
                self.assertFalse(errors)
        finally:
            stop.set()
            thread.join(2)


if __name__ == "__main__":
    unittest.main()
