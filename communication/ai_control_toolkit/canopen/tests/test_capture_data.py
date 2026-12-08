import csv
import json
from pathlib import Path
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from capture_data import CaptureData


def row(key, stamp, value=1, pdo=0x183):
    return {"host_elapsed_s": stamp, "receive_timestamp_s": 1000 + stamp, "method": "pdo", "pdo": pdo,
            "object": key, "name": key, "value": value, "read_duration_s": ""}


class CaptureDataTests(unittest.TestCase):
    def test_current_units_frame_grouping_and_complete_metadata(self):
        with tempfile.TemporaryDirectory(dir=Path(__file__).parent) as directory:
            keys = {"0x6064:0": "Pos", "0x6078:0": "CurrentActual"}
            data = CaptureData(keys, 10000, Path(directory) / "run.csv", lambda r: None)
            for i in range(100):
                data.output_batch([row("0x6064:0", i / 100, i), row("0x6078:0", i / 100, -25)])
            result = data.finish({"requested_seconds": 1, "acquisition_completed": True,
                                  "final_state": {"SpdActual": 0}}, {k: .01 for k in keys})
            self.assertTrue(result["capture_complete"])
            self.assertAlmostEqual(result["quality"]["channels"]["0x6078:0"]["actual_hz"], 100)
            with Path(result["output"]).open(encoding="utf-8-sig") as handle:
                rows = list(csv.DictReader(handle))
            with Path(result["frames_output"]).open(encoding="utf-8-sig") as handle:
                frames = list(csv.DictReader(handle))
            self.assertEqual(len(rows), 200)
            self.assertEqual(len(frames), 100)
            self.assertEqual(float(rows[1]["current_equivalent_mA"]), -250)
            self.assertEqual(float(frames[0]["0x6078:0_mA"]), -250)
            self.assertEqual(rows[0]["sample_id"], rows[1]["sample_id"])
            self.assertTrue(json.loads(Path(result["metadata_output"]).read_text(encoding="utf-8"))["capture_complete"])

    def test_different_pdos_are_not_filled_or_interpolated(self):
        with tempfile.TemporaryDirectory(dir=Path(__file__).parent) as directory:
            keys = {"0x6064:0": "Pos", "0x6078:0": "CurrentActual"}
            data = CaptureData(keys, 10000, Path(directory) / "run.csv", lambda r: None)
            data.output_batch([row("0x6064:0", 0, 1, 0x183)])
            data.output_batch([row("0x6078:0", .001, 2, 0x283)])
            result = data.finish({"requested_seconds": 1, "acquisition_completed": True}, {k: .01 for k in keys})
            with Path(result["frames_output"]).open(encoding="utf-8-sig") as handle:
                frames = list(csv.DictReader(handle))
            self.assertEqual(frames[0]["0x6078:0"], "")
            self.assertEqual(frames[1]["0x6064:0"], "")

    def test_missing_channel_and_gap_are_reported_without_raising(self):
        keys = {"0x6064:0": "Pos", "0x606C:0": "SpdActual"}
        data = CaptureData(keys, 10000, None, lambda r: None)
        for t in (0, .01, .02, .9, .99):
            data.output_batch([row("0x6064:0", t)])
        result = data.finish({"requested_seconds": 1, "acquisition_completed": True}, {k: .01 for k in keys})
        self.assertFalse(result["capture_complete"])
        self.assertEqual(result["quality"]["channels"]["0x606C:0"]["samples"], 0)
        self.assertGreater(result["quality"]["channels"]["0x6064:0"]["max_internal_gap_s"], .8)

    def test_actual_2khz_fails_100hz_rate_reference(self):
        data = CaptureData({"0x6064:0": "Pos"}, 10000, None, lambda r: None)
        for i in range(2000):
            data.output_batch([row("0x6064:0", i / 2000)])
        result = data.finish({"requested_seconds": 1, "acquisition_completed": True}, {"0x6064:0": .01})
        self.assertAlmostEqual(result["quality"]["channels"]["0x6064:0"]["actual_hz"], 2000)
        self.assertFalse(result["quality"]["rate_within_reference"])

    def test_partial_window_does_not_get_complete_filename(self):
        with tempfile.TemporaryDirectory(dir=Path(__file__).parent) as directory:
            requested = Path(directory) / "test10s.csv"
            data = CaptureData({"0x6064:0": "Pos"}, 10000, requested, lambda r: None)
            for i in range(100):
                data.output_batch([row("0x6064:0", i / 100)])
            result = data.finish({"requested_seconds": 10, "acquisition_completed": False,
                                  "error": "interrupted"}, {"0x6064:0": .01})
            self.assertFalse(requested.exists())
            self.assertTrue(Path(result["output"]).name.endswith(".partial.csv"))
            self.assertFalse(result["capture_complete"])
            self.assertLess(result["quality"]["channels"]["0x6064:0"]["coverage_s"], 1)


if __name__ == "__main__":
    unittest.main()
