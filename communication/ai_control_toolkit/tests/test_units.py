import contextlib
from decimal import Decimal
from fractions import Fraction
import inspect
import io
import json
from pathlib import Path
import sys
import unittest
from unittest.mock import patch

SCRIPTS = Path(__file__).resolve().parents[1] / "scripts"
sys.path.insert(0, str(SCRIPTS))
import units
import zeroerr

# 524288 in these tests is merely the manual's 19-bit example (V3.44 §9.1); the tool has no built-in resolution.
MANUAL_19BIT = 524288


def run_cli(function, argv):
    out = io.StringIO()
    with contextlib.redirect_stdout(out):
        code = function(argv)
    return code, json.loads(out.getvalue().strip().splitlines()[-1])


class PureFunctionTests(unittest.TestCase):
    def test_manual_example_20_degrees(self):
        # V3.44 §9.1: 20 deg corresponds to 20 / 360 * 524288 = 29127.1...
        item = units.deg_to_counts(20, MANUAL_19BIT)
        self.assertEqual(item["counts"], 29127)
        self.assertEqual(item["back_deg"], 29127 * 360 / MANUAL_19BIT)
        self.assertAlmostEqual(item["error_deg"], item["back_deg"] - 20, places=15)

    def test_full_turn_is_exact_for_any_resolution(self):
        for cpr in (1, 360, 1000, MANUAL_19BIT, 1048575):
            item = units.deg_to_counts(360, cpr)
            self.assertEqual(item["counts"], cpr)
            self.assertEqual(item["error_deg"], 0.0)
            self.assertEqual(units.counts_to_deg(cpr, cpr), 360.0)

    def test_ties_round_half_away_from_zero(self):
        # cpr=720: 1 count = 0.5 deg, so 0.25 deg is an exact half-count tie.
        expected = {0.25: 1, -0.25: -1, 0.75: 2, -0.75: -2, 1.25: 3, -1.25: -3}
        for deg, counts in expected.items():
            self.assertEqual(units.deg_to_counts(deg, 720)["counts"], counts, deg)
        self.assertEqual(units.deg_per_s_to_counts_per_s(1.25, 720)["counts_per_s"], 3)
        self.assertEqual(units.deg_per_s2_to_counts_per_s2(1.25, 720)["counts_per_s2"], 3)

    def test_non_tie_rounds_to_nearest(self):
        self.assertEqual(units.deg_to_counts(0.24, 720)["counts"], 0)
        self.assertEqual(units.deg_to_counts(0.26, 720)["counts"], 1)
        self.assertEqual(units.deg_to_counts(-0.26, 720)["counts"], -1)
        self.assertEqual(units.deg_to_counts(-0.24, 720)["counts"], 0)

    def test_decimal_literal_is_exact(self):
        item = units.deg_to_counts(0.1, 3600)
        self.assertEqual(item["counts"], 1)
        self.assertEqual(item["error_deg"], 0.0)
        # 0.025 deg * 7200 / 360 = 0.5: evaluated from the decimal literal as an exact half-count tie.
        self.assertEqual(units.deg_to_counts(0.025, 7200)["counts"], 1)
        self.assertEqual(units.deg_to_counts(Decimal("-0.025"), 7200)["counts"], -1)
        self.assertEqual(units.deg_to_counts(Fraction(1, 2), 720)["counts"], 1)

    def test_back_value_and_error_bound(self):
        for cpr in (7, 360, 4096, MANUAL_19BIT):
            for deg in (0, 0.001, 3, -3, 17.3, -123.456, 1000.5):
                item = units.deg_to_counts(deg, cpr)
                self.assertEqual(units.counts_to_deg(item["counts"], cpr), item["back_deg"])
                self.assertLessEqual(abs(item["error_deg"]), 180 / cpr + 1e-12)

    def test_sign_is_preserved(self):
        for value in (0.3, 2, 45.5, 1000):
            self.assertEqual(units.deg_to_counts(-value, MANUAL_19BIT)["counts"],
                             -units.deg_to_counts(value, MANUAL_19BIT)["counts"])
            self.assertEqual(units.deg_per_s_to_counts_per_s(-value, MANUAL_19BIT)["counts_per_s"],
                             -units.deg_per_s_to_counts_per_s(value, MANUAL_19BIT)["counts_per_s"])
        self.assertEqual(units.counts_per_s_to_deg_per_s(-262144, MANUAL_19BIT), -180.0)

    def test_acceleration_rejects_negative(self):
        with self.assertRaises(ValueError):
            units.deg_per_s2_to_counts_per_s2(-1, 360)
        self.assertEqual(units.deg_per_s2_to_counts_per_s2(0, 360)["counts_per_s2"], 0)

    def test_reverse_conversions(self):
        self.assertEqual(units.counts_to_deg(-MANUAL_19BIT, MANUAL_19BIT), -360.0)
        self.assertEqual(units.counts_per_s_to_deg_per_s(5, 360), 5.0)
        self.assertEqual(units.counts_per_s2_to_deg_per_s2(1, 720), 0.5)
        for bad in (1.5, True, "3", None):
            with self.assertRaises(ValueError):
                units.counts_to_deg(bad, 360)

    def test_counts_per_rev_must_be_positive_integer(self):
        for bad in (None, 0, -1, 1.5, 524288.0, True, "524288", Decimal("2"), Fraction(2)):
            with self.assertRaises(ValueError, msg=repr(bad)):
                units.deg_to_counts(1, bad)
            with self.assertRaises(ValueError, msg=repr(bad)):
                units.counts_to_deg(1, bad)

    def test_counts_per_rev_has_no_default(self):
        functions = (units.deg_to_counts, units.counts_to_deg, units.deg_per_s_to_counts_per_s,
                     units.counts_per_s_to_deg_per_s, units.deg_per_s2_to_counts_per_s2,
                     units.counts_per_s2_to_deg_per_s2, units.convert)
        for function in functions:
            parameter = inspect.signature(function).parameters["counts_per_rev"]
            self.assertIs(parameter.default, inspect.Parameter.empty, function.__name__)
        with self.assertRaises(TypeError):
            units.deg_to_counts(3)

    def test_rejects_non_finite_or_non_numeric(self):
        for bad in (float("nan"), float("inf"), float("-inf"), True, None, "1",
                    Decimal("NaN"), Decimal("Infinity"), Decimal("1e400")):
            with self.assertRaises(ValueError, msg=repr(bad)):
                units.deg_to_counts(bad, 360)
            with self.assertRaises(ValueError, msg=repr(bad)):
                units.deg_per_s_to_counts_per_s(bad, 360)

    def test_module_has_no_builtin_resolution(self):
        text = (SCRIPTS / "units.py").read_text(encoding="utf-8")
        for literal in ("524288", "1048576", "131072", "2 ** 19", "2 ** 20", "2**19", "2**20",
                        "1 << 19", "1 << 20"):
            self.assertNotIn(literal, text)


class ConvertTests(unittest.TestCase):
    def test_requires_at_least_one_quantity(self):
        with self.assertRaises(ValueError):
            units.convert(360)

    def test_only_requested_quantities_are_returned(self):
        result = units.convert(360, deg=1)
        self.assertIn("position", result)
        for key in ("velocity", "acceleration", "window", "position_from_counts"):
            self.assertNotIn(key, result)
        self.assertIn("caller", result["source"])
        self.assertEqual(result["warnings"], [])

    def test_dint_boundaries(self):
        self.assertTrue(all(units.convert(360, deg=2 ** 31 - 1)["position"]["fits"].values()))
        self.assertTrue(all(units.convert(360, deg=-2 ** 31)["position"]["fits"].values()))
        over = units.convert(360, deg=2 ** 31)
        self.assertEqual(over["position"]["fits"], {"0x607A": False, "0x6064": False})
        self.assertTrue(any("0x607A" in w for w in over["warnings"]))
        self.assertFalse(any(units.convert(360, deg=-2 ** 31 - 1)["position"]["fits"].values()))

    def test_negative_velocity_cannot_go_to_unsigned_profile_velocity(self):
        result = units.convert(360, deg_per_s=-5)
        self.assertEqual(result["velocity"]["counts_per_s"], -5)
        self.assertEqual(result["velocity"]["fits"], {"0x60FF": True, "0x606C": True, "0x6081": False})
        self.assertTrue(any("0x6081" in w and "unsigned" in w for w in result["warnings"]))

    def test_udint_boundaries_for_acceleration(self):
        self.assertTrue(all(units.convert(360, deg_per_s2=2 ** 32 - 1)["acceleration"]["fits"].values()))
        over = units.convert(360, deg_per_s2=2 ** 32)
        self.assertFalse(any(over["acceleration"]["fits"].values()))
        self.assertTrue(over["warnings"])

    def test_window(self):
        with self.assertRaises(ValueError):
            units.convert(360, window_deg=-0.5)
        tiny = units.convert(360, window_deg=0.1)
        self.assertEqual(tiny["window"]["counts"], 0)
        self.assertTrue(any("Window" in w for w in tiny["warnings"]))
        # 0x6065/0x6067: manual specifies UDINT while EDS specifies INTEGER32; use their intersection.
        self.assertTrue(all(units.convert(360, window_deg=2 ** 31 - 1)["window"]["fits"].values()))
        self.assertFalse(any(units.convert(360, window_deg=2 ** 31)["window"]["fits"].values()))

    def test_nonzero_rounding_to_zero_is_warned(self):
        result = units.convert(360, deg_per_s=0.4)
        self.assertEqual(result["velocity"]["counts_per_s"], 0)
        self.assertTrue(any("to 0 count" in w for w in result["warnings"]))


class CliTests(unittest.TestCase):
    EXAMPLE = ["--counts-per-rev", str(MANUAL_19BIT), "--deg", "3", "--deg-per-s", "2",
               "--deg-per-s2", "2", "--window-deg", "0.5"]

    def test_example_command(self):
        code, out = run_cli(units.main, self.EXAMPLE)
        self.assertEqual(code, 0)
        self.assertTrue(out["ok"])
        self.assertEqual(out["counts_per_rev"], MANUAL_19BIT)
        self.assertIn("caller", out["source"])
        self.assertEqual(out["position"]["counts"], 4369)
        self.assertEqual(out["velocity"]["counts_per_s"], 2913)
        self.assertEqual(out["acceleration"]["counts_per_s2"], 2913)
        self.assertEqual(out["window"]["counts"], 728)
        half = 180 / MANUAL_19BIT
        for key, unit in (("position", "deg"), ("velocity", "deg_per_s"),
                          ("acceleration", "deg_per_s2"), ("window", "deg")):
            self.assertLessEqual(abs(out[key]["error_" + unit]), half)
            self.assertIn("back_" + unit, out[key])

    def test_dispatcher_runs_units_in_process(self):
        with patch.object(zeroerr.subprocess, "call") as call, \
                patch.object(zeroerr, "detect") as detect:
            code, out = run_cli(zeroerr.main, ["units", *self.EXAMPLE])
        self.assertEqual(code, 0)
        self.assertEqual(out["action"], "units")
        self.assertEqual(out["position"]["counts"], 4369)
        call.assert_not_called()
        detect.assert_not_called()

    def test_dispatcher_error_is_json(self):
        with patch.object(zeroerr.subprocess, "call") as call:
            code, out = run_cli(zeroerr.main, ["units", "--deg", "3"])
        self.assertEqual(code, 1)
        self.assertFalse(out["ok"])
        call.assert_not_called()

    def test_missing_counts_per_rev_is_rejected(self):
        code, out = run_cli(units.main, ["--deg", "3", "--deg-per-s", "2"])
        self.assertEqual(code, 1)
        self.assertFalse(out["ok"])
        self.assertIn("--counts-per-rev", out["error"])
        self.assertNotIn("position", out)

    def test_bad_counts_per_rev_is_rejected(self):
        for text in ("0", "-5", "1.5", "abc", "", "524288.0"):
            code, out = run_cli(units.main, ["--counts-per-rev", text, "--deg", "1"])
            self.assertEqual(code, 1, text)
            self.assertFalse(out["ok"], text)

    def test_bad_numbers_are_rejected(self):
        for option in ("--deg", "--deg-per-s", "--deg-per-s2", "--window-deg"):
            for text in ("nan", "inf", "-inf", "abc", "1e400", ""):
                code, out = run_cli(units.main, ["--counts-per-rev", "360", option, text])
                self.assertEqual(code, 1, (option, text))
                self.assertFalse(out["ok"])

    def test_negative_values(self):
        code, out = run_cli(units.main, ["--counts-per-rev", str(MANUAL_19BIT), "--deg", "-3"])
        self.assertEqual(code, 0)
        self.assertEqual(out["position"]["counts"], -4369)
        for option in ("--deg-per-s2", "--window-deg"):
            code, out = run_cli(units.main, ["--counts-per-rev", "360", option, "-1"])
            self.assertEqual(code, 1, option)

    def test_no_quantity_and_unknown_options(self):
        self.assertEqual(run_cli(units.main, ["--counts-per-rev", "360"])[0], 1)
        # Reject prefix abbreviations so --window is never silently interpreted as --window-deg.
        self.assertEqual(run_cli(units.main, ["--counts-per-rev", "360", "--window", "0.5"])[0], 1)
        self.assertEqual(run_cli(units.main, ["--counts-per-rev", "360", "--bogus", "1"])[0], 1)

    def test_reverse_from_counts(self):
        code, out = run_cli(units.main, ["--counts-per-rev", str(MANUAL_19BIT), "--counts", "-262144",
                                         "--counts-per-s", "2913", "--counts-per-s2", "0"])
        self.assertEqual(code, 0)
        self.assertEqual(out["position_from_counts"], {"counts": -262144, "deg": -180.0})
        self.assertAlmostEqual(out["velocity_from_counts"]["deg_per_s"], 2913 * 360 / MANUAL_19BIT)
        self.assertEqual(out["acceleration_from_counts"]["deg_per_s2"], 0.0)
        self.assertEqual(run_cli(units.main, ["--counts-per-rev", "360", "--counts", "1.5"])[0], 1)


if __name__ == "__main__":
    unittest.main()
