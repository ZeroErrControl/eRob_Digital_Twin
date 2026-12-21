"""Convert between output-shaft angles and drive counts; counts_per_rev must be provided by the caller.

Per references/units.md: 0x607A/0x6064 use counts, 0x60FF/0x606C/0x6081 use counts/s,
and 0x6083/0x6084 use counts/s^2, all referenced to the output (load-side) encoder
without multiplying by the gear reduction ratio.
Rounding: round half away from zero to integer counts, reporting back-converted values and errors.
"""
from __future__ import annotations

import argparse
from decimal import Decimal, InvalidOperation
from fractions import Fraction
import json
import math
import numbers
import sys

SOURCE = "counts_per_rev supplied by caller; no built-in resolution or gear-ratio scaling, referenced to output-side counts"
ROUNDING = "round half away from zero to integer counts; back_* is the back-converted value from integer counts, error_* = back_* - input"

DINT = (-2 ** 31, 2 ** 31 - 1)
UDINT = (0, 2 ** 32 - 1)
# 0x6065/0x6067: manual specifies UDINT while EDS V1.5 specifies INTEGER32; use their intersection.
WINDOW = (0, 2 ** 31 - 1)

POSITION_OBJECTS = {"0x607A": DINT, "0x6064": DINT}
VELOCITY_OBJECTS = {"0x60FF": DINT, "0x606C": DINT, "0x6081": UDINT}
ACCELERATION_OBJECTS = {"0x6083": UDINT, "0x6084": UDINT}
WINDOW_OBJECTS = {"0x6067": WINDOW, "0x6065": WINDOW}


def require_counts_per_rev(counts_per_rev):
    """Counts per output revolution: must be a positive integer provided by the caller."""
    if isinstance(counts_per_rev, bool) or not isinstance(counts_per_rev, numbers.Integral):
        raise ValueError("counts_per_rev must be a positive integer confirmed from the actuator nameplate or documentation")
    if counts_per_rev <= 0:
        raise ValueError("counts_per_rev must be a positive integer")
    return int(counts_per_rev)


def exact(value, name):
    """Convert a finite number to an exact Fraction from its decimal literal to avoid binary float rounding artifacts."""
    if isinstance(value, bool) or value is None:
        raise ValueError(f"{name} must be a finite number")
    if isinstance(value, numbers.Integral):
        return Fraction(int(value))
    if isinstance(value, float):
        if not math.isfinite(value):
            raise ValueError(f"{name} must be a finite number")
        return Fraction(Decimal(repr(value)))
    if isinstance(value, Decimal):
        if not value.is_finite() or not math.isfinite(float(value)):
            raise ValueError(f"{name} must be a finite number")
        return Fraction(value)
    if isinstance(value, Fraction):
        return value
    raise ValueError(f"{name} must be a finite number")


def require_count(value, name):
    if isinstance(value, bool) or not isinstance(value, numbers.Integral):
        raise ValueError(f"{name} must be an integer count")
    return int(value)


def round_half_away(value):
    """Round to nearest integer with ties (.5) rounded away from zero (not banker's rounding)."""
    magnitude = abs(value)
    whole = int(magnitude)
    if magnitude - whole >= Fraction(1, 2):
        whole += 1
    return whole if value >= 0 else -whole


def _to_counts(value, counts_per_rev, name, unit, nonnegative=False):
    cpr = require_counts_per_rev(counts_per_rev)
    given = exact(value, name)
    if nonnegative and given < 0:
        raise ValueError(f"{name} cannot be negative")
    counts = round_half_away(given * cpr / 360)
    back = Fraction(counts * 360, cpr)
    return {unit: float(given), "counts" + unit[3:]: counts,
            "back_" + unit: float(back), "error_" + unit: float(back - given)}


def _from_counts(counts, counts_per_rev, name):
    cpr = require_counts_per_rev(counts_per_rev)
    return float(Fraction(require_count(counts, name) * 360, cpr))


def deg_to_counts(deg, counts_per_rev):
    """Output angle (deg) -> position counts (0x607A/0x6064)."""
    return _to_counts(deg, counts_per_rev, "deg", "deg")


def counts_to_deg(counts, counts_per_rev):
    """Position counts -> output angle (deg)."""
    return _from_counts(counts, counts_per_rev, "counts")


def deg_per_s_to_counts_per_s(deg_per_s, counts_per_rev):
    """Output angular velocity (deg/s) -> counts/s (0x60FF/0x606C/0x6081), preserving sign."""
    return _to_counts(deg_per_s, counts_per_rev, "deg_per_s", "deg_per_s")


def counts_per_s_to_deg_per_s(counts_per_s, counts_per_rev):
    return _from_counts(counts_per_s, counts_per_rev, "counts_per_s")


def deg_per_s2_to_counts_per_s2(deg_per_s2, counts_per_rev):
    """Output angular acceleration (deg/s^2) -> counts/s^2 (0x6083/0x6084 are unsigned; rejects negative values)."""
    return _to_counts(deg_per_s2, counts_per_rev, "deg_per_s2", "deg_per_s2", nonnegative=True)


def counts_per_s2_to_deg_per_s2(counts_per_s2, counts_per_rev):
    return _from_counts(counts_per_s2, counts_per_rev, "counts_per_s2")


def _fits(value, objects):
    return {index: low <= value <= high for index, (low, high) in objects.items()}


def convert(counts_per_rev, *, deg=None, deg_per_s=None, deg_per_s2=None, window_deg=None,
            counts=None, counts_per_s=None, counts_per_s2=None):
    """Convert one or more quantities in a single call; converts only supplied values."""
    cpr = require_counts_per_rev(counts_per_rev)
    if all(value is None for value in (deg, deg_per_s, deg_per_s2, window_deg,
                                       counts, counts_per_s, counts_per_s2)):
        raise ValueError("Provide at least one quantity to convert")
    result = {"ok": True, "counts_per_rev": cpr, "source": SOURCE, "rounding": ROUNDING,
              "deg_per_count": float(Fraction(360, cpr))}
    warnings = []
    jobs = (("position", deg, deg_to_counts, POSITION_OBJECTS, "deg", "Position"),
            ("velocity", deg_per_s, deg_per_s_to_counts_per_s, VELOCITY_OBJECTS, "deg_per_s", "Velocity"),
            ("acceleration", deg_per_s2, deg_per_s2_to_counts_per_s2, ACCELERATION_OBJECTS,
             "deg_per_s2", "Acceleration"))
    for key, value, function, objects, unit, label in jobs:
        if value is None:
            continue
        item = function(value, cpr)
        item["fits"] = _fits(item["counts" + unit[3:]], objects)
        result[key] = item
        bad = [index for index, ok in item["fits"].items() if not ok]
        unsigned = [index for index in bad if item["counts" + unit[3:]] < 0 and objects[index][0] == 0]
        if unsigned:
            warnings.append(f"{label} is negative and cannot be written to unsigned object(s) {'/'.join(unsigned)}")
        if len(bad) > len(unsigned):
            warnings.append(f"{label} converted value exceeds the data type range of {'/'.join(i for i in bad if i not in unsigned)}")
        if item[unit] != 0 and item["counts" + unit[3:]] == 0:
            warnings.append(f"{label} non-zero input rounded to 0 count")
    if window_deg is not None:
        if exact(window_deg, "window_deg") < 0:
            raise ValueError("window_deg cannot be negative")
        item = deg_to_counts(window_deg, cpr)
        item["fits"] = _fits(item["counts"], WINDOW_OBJECTS)
        result["window"] = item
        if not all(item["fits"].values()):
            warnings.append("Window converted value exceeds the data type range of 0x6067/0x6065")
        if item["deg"] != 0 and item["counts"] == 0:
            warnings.append("Window non-zero input rounded to 0 count")
    reverse = (("position_from_counts", counts, counts_to_deg, "counts", "deg"),
               ("velocity_from_counts", counts_per_s, counts_per_s_to_deg_per_s, "counts_per_s", "deg_per_s"),
               ("acceleration_from_counts", counts_per_s2, counts_per_s2_to_deg_per_s2,
                "counts_per_s2", "deg_per_s2"))
    for key, value, function, source_unit, target_unit in reverse:
        if value is not None:
            result[key] = {source_unit: require_count(value, source_unit),
                           target_unit: function(value, cpr)}
    result["warnings"] = warnings
    return result


class UsageError(Exception):
    pass


class _Parser(argparse.ArgumentParser):
    def error(self, message):
        raise UsageError(message)


def _positive_int(text):
    try:
        value = int(text)
    except ValueError:
        raise argparse.ArgumentTypeError("must be a positive integer") from None
    if value <= 0:
        raise argparse.ArgumentTypeError("must be a positive integer")
    return value


def _finite(text):
    try:
        value = Decimal(text)
    except InvalidOperation:
        raise argparse.ArgumentTypeError("must be a finite number") from None
    if not value.is_finite() or not math.isfinite(float(value)):
        raise argparse.ArgumentTypeError("must be a finite number")
    return value


def _count(text):
    try:
        return int(text)
    except ValueError:
        raise argparse.ArgumentTypeError("must be an integer count") from None


def build_parser():
    parser = _Parser(prog="zeroerr.py units", allow_abbrev=False,
                     description="Convert between output-shaft degrees and drive counts; counts_per_rev must be provided by the caller (see references/units.md)")
    parser.add_argument("--counts-per-rev", type=_positive_int,
                        help="Required: output encoder counts per revolution confirmed from nameplate/documentation (no default)")
    parser.add_argument("--deg", type=_finite, help="Position in deg -> 0x607A/0x6064 counts")
    parser.add_argument("--deg-per-s", type=_finite, help="Velocity in deg/s -> 0x60FF/0x606C/0x6081 counts/s")
    parser.add_argument("--deg-per-s2", type=_finite, help="Acceleration/deceleration in deg/s^2 -> 0x6083/0x6084 counts/s^2 (non-negative)")
    parser.add_argument("--window-deg", type=_finite, help="Position window/tolerance in deg -> counts (non-negative)")
    parser.add_argument("--counts", type=_count, help="Position counts -> deg")
    parser.add_argument("--counts-per-s", type=_count, help="Velocity counts/s -> deg/s")
    parser.add_argument("--counts-per-s2", type=_count, help="Acceleration counts/s^2 -> deg/s^2")
    return parser


def emit(value):
    # Pure ASCII JSON: ensures consistent parsing across Windows code page 936 and UTF-8 consoles; --output files stay UTF-8.
    print(json.dumps(value, ensure_ascii=True), flush=True)


def main(argv=None):
    argv = list(sys.argv[1:] if argv is None else argv)
    try:
        args = build_parser().parse_args(argv)
        if args.counts_per_rev is None:
            raise ValueError("Missing --counts-per-rev: no default exists; confirm from actuator nameplate/documentation")
        result = convert(args.counts_per_rev, deg=args.deg, deg_per_s=args.deg_per_s,
                         deg_per_s2=args.deg_per_s2, window_deg=args.window_deg, counts=args.counts,
                         counts_per_s=args.counts_per_s, counts_per_s2=args.counts_per_s2)
    except (UsageError, ValueError) as exc:
        emit({"ok": False, "action": "units", "error": f"Invalid argument: {exc}", "source": SOURCE})
        return 1
    emit({"action": "units", **result})
    return 0


if __name__ == "__main__":
    for stream in (sys.stdout, sys.stderr):
        if hasattr(stream, "reconfigure"):
            stream.reconfigure(encoding="utf-8")
    raise SystemExit(main())
