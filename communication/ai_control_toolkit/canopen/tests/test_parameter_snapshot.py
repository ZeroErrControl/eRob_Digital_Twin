import struct
import sys
import unittest
from pathlib import Path
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import parameter_snapshot as ps


class ParameterSnapshotTests(unittest.TestCase):
    def test_public_catalog_excludes_dummy_objects(self):
        entries = ps.catalog()
        self.assertEqual(len(entries), 216)
        self.assertTrue(all(v.index >= 0x1000 for v in entries))
        self.assertTrue(all(v.access_type in ps.READ_ACCESS for v in entries))
        self.assertEqual(len(ps.readable_addresses()), 216)

    def test_scalar_is_upload_and_actual_value_not_default(self):
        obj = next(v for v in ps.catalog() if v.index == 0x6041)
        with patch.object(ps, "request_identity", return_value=b"\x4b\x41\x60\0\x40\x02\0\0") as call:
            result = ps.read_scalar(object(), obj)
        self.assertEqual(result["value"], 576)
        self.assertEqual(call.call_args.args[1], b"\x40\x41\x60\0\0\0\0\0")

    def test_wrong_width_keeps_raw_without_fabricated_value(self):
        obj = next(v for v in ps.catalog() if v.index == 0x6041)
        with patch.object(ps, "request_identity", return_value=b"\x43\x41\x60\0\x40\x02\0\0"):
            result = ps.read_scalar(object(), obj)
        self.assertEqual(result["status"], "type_mismatch")
        self.assertNotIn("value", result)

    def test_expedited_without_wire_size_uses_fixed_eds_width(self):
        obj = next(v for v in ps.catalog() if v.index == 0x6041)
        with patch.object(ps, "request_identity", return_value=b"\x42\x41\x60\0\x40\x02\0\0"):
            result = ps.read_scalar(object(), obj)
        self.assertEqual(result["value"], 576)
        self.assertEqual(result["size_source"], "EDS")

    def test_wrong_object_stops(self):
        obj = next(v for v in ps.catalog() if v.index == 0x6041)
        with patch.object(ps, "request_identity", return_value=b"\x4b\x40\x60\0\x40\x02\0\0"):
            with self.assertRaisesRegex(ValueError, "another object"):
                ps.read_scalar(object(), obj)

    def test_nonzero_alarm_blocks_even_without_fault_bit(self):
        rows = [{"index":"0x6041", "subindex":0, "status":"read", "value":576},
                {"index":"0x603F", "subindex":0, "status":"read", "value":0x7314}]
        result = ps.readiness(rows)
        self.assertEqual(result["assessment"], "blocked")
        self.assertFalse(result["operation_enabled"])
        self.assertFalse(result["motion_tested"])

    def test_no_alarm_is_still_not_motion_verified(self):
        rows = [{"index":"0x6041", "subindex":0, "status":"read", "value":576},
                {"index":"0x1001", "subindex":0, "status":"read", "value":0},
                {"index":"0x603F", "subindex":0, "status":"read", "value":0}]
        self.assertEqual(ps.readiness(rows)["assessment"], "not_motion_verified")


if __name__ == "__main__":
    unittest.main()
