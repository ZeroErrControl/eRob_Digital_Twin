"""Cross-command binding tests: fabricated records and memory-only full reads."""
import copy
import json
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from test_multi_identity import MemorySession, FastQueue, identity_nodes, IDS
import identity_binding as ib
import motion_jobs as jobs
import multi_identity as mi
import vendor_identity as vi


class BindingTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.path = Path(self.tmp.name) / "identity.json"
        nodes = identity_nodes()
        for row in nodes:
            row.update(vendor_id=vi.ZEROERR_VENDOR, product_code=5, revision_number=1)
        with patch.object(vi, "Queue", FastQueue), patch.object(vi, "request_identity", return_value=
                b"\x43\x18\x10\x01" + vi.ZEROERR_VENDOR.to_bytes(4, "little")):
            batch = mi.read_full_identities(MemorySession(), nodes, isolated_low_id_bus=True)
        self.record = mi.merge_full_identities({"ok": True, "can_ids": IDS, "nodes": nodes,
                                               "mapping": [{"can_id": n} for n in IDS]}, batch)
        self.path.write_text(json.dumps(self.record), encoding="utf-8")
        self.args = SimpleNamespace(identity_record=str(self.path), isolated_identity_bus=True)
    def test_new_connection_rechecks_and_same_connection_reuses_success_only(self):
        current = copy.deepcopy(self.record)
        current["full_identity"]["acquisition_id"] = "fresh-read"
        with patch.object(jobs, "identity", return_value=current) as read:
            session = MemorySession()
            binding = ib.ensure_identity_binding(session, self.args, [4])
            self.assertTrue(binding["ok"])
            self.assertEqual(binding["current_acquisition_id"], "fresh-read")
            ib.ensure_identity_binding(session, self.args, [3, 11])
            self.assertEqual(read.call_count, 1)
            ib.ensure_identity_binding(MemorySession(), self.args, [4])
            self.assertEqual(read.call_count, 2)
    def test_changed_serial_scale_or_standard_identity_refuses_and_does_not_cache_failure(self):
        for field, value in (("serial_number", "replaced"), ("load_encoder_counts_per_rev", 32), ("product_code", 6)):
            current = copy.deepcopy(self.record)
            current["nodes"][1][field] = value
            session = MemorySession()
            with patch.object(jobs, "identity", return_value=current) as read:
                for _ in range(2):
                    with self.assertRaisesRegex(ValueError, "does not match"):
                        ib.ensure_identity_binding(session, self.args, [4])
                self.assertEqual(read.call_count, 2)
                self.assertFalse(session.identity_binding["ok"])
    def test_source_scope_incomplete_or_tainted_fails_before_fresh_read(self):
        with patch.object(jobs, "identity") as read:
            for mode in ("scope", "taint", "node", "record"):
                args, session = copy.copy(self.args), MemorySession()
                ids = [4]
                if mode == "scope": args.isolated_identity_bus = False
                if mode == "taint": session._vendor_identity_taint = {3: "old-failure"}
                if mode == "node": ids = [20]
                if mode == "record":
                    self.record["nodes"][0]["identity_complete"] = False
                    self.path.write_text(json.dumps(self.record), encoding="utf-8")
                with self.assertRaises(ValueError):
                    ib.ensure_identity_binding(session, args, ids)
            read.assert_not_called()
    def test_raw_count_legacy_has_no_implicit_identity_or_scale_claim(self):
        with patch.object(jobs, "identity") as read:
            self.assertIsNone(ib.ensure_identity_binding(MemorySession(), SimpleNamespace(), [4]))
            read.assert_not_called()
    def test_point_entry_rejects_changed_identity_before_any_motion_preparation(self):
        from test_upgrade_regressions import Clock, PpModel
        session = PpModel(Clock())
        current = copy.deepcopy(self.record)
        current["nodes"][1]["serial_number"] = "replacement"
        with patch.object(jobs, "identity", return_value=current):
            with self.assertRaisesRegex(ValueError, "does not match"):
                jobs.point_job(session, "test", {4: []}, self.args)
        self.assertFalse(session.trace)


if __name__ == "__main__":
    unittest.main()
