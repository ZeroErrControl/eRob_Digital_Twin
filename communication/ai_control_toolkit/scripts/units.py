"""输出端角度与驱动 count 的换算；每圈 count 只由调用者给出，本模块不内置任何分辨率。

依据见 references/units.md：0x607A/0x6064 单位 plus（count），0x60FF/0x606C/0x6081
单位 plus/s，0x6083/0x6084 单位 plus/s²，均按输出端（负载端）编码器计数，换算不乘减速比。
取整：四舍五入到整数 count，恰好 .5 时远离零；同时给出整数 count 换算回去的值与误差。
"""
from __future__ import annotations

import argparse
from decimal import Decimal, InvalidOperation
from fractions import Fraction
import json
import math
import numbers
import sys

SOURCE = "counts_per_rev 由调用者提供；工具不内置分辨率，不乘减速比，按输出端（负载端）count 换算"
ROUNDING = "四舍五入到整数 count，恰好 .5 时远离零；back_* 为整数 count 换算回的值，error_* = back_* − 输入"

DINT = (-2 ** 31, 2 ** 31 - 1)
UDINT = (0, 2 ** 32 - 1)
# 0x6065/0x6067：手册为 UDINT，EDS V1.5 为 INTEGER32，取两者交集。
WINDOW = (0, 2 ** 31 - 1)

POSITION_OBJECTS = {"0x607A": DINT, "0x6064": DINT}
VELOCITY_OBJECTS = {"0x60FF": DINT, "0x606C": DINT, "0x6081": UDINT}
ACCELERATION_OBJECTS = {"0x6083": UDINT, "0x6084": UDINT}
WINDOW_OBJECTS = {"0x6067": WINDOW, "0x6065": WINDOW}


def require_counts_per_rev(counts_per_rev):
    """每圈 count：必须是调用者给出的正整数。"""
    if isinstance(counts_per_rev, bool) or not isinstance(counts_per_rev, numbers.Integral):
        raise ValueError("counts_per_rev 必须是正整数，由调用者按铭牌/资料确认后给出")
    if counts_per_rev <= 0:
        raise ValueError("counts_per_rev 必须是正整数")
    return int(counts_per_rev)


def exact(value, name):
    """把有限数按十进制字面值转成精确分数，避免二进制浮点误差影响取整。"""
    if isinstance(value, bool) or value is None:
        raise ValueError(f"{name} 必须是有限数")
    if isinstance(value, numbers.Integral):
        return Fraction(int(value))
    if isinstance(value, float):
        if not math.isfinite(value):
            raise ValueError(f"{name} 必须是有限数")
        return Fraction(Decimal(repr(value)))
    if isinstance(value, Decimal):
        if not value.is_finite() or not math.isfinite(float(value)):
            raise ValueError(f"{name} 必须是有限数")
        return Fraction(value)
    if isinstance(value, Fraction):
        return value
    raise ValueError(f"{name} 必须是有限数")


def require_count(value, name):
    if isinstance(value, bool) or not isinstance(value, numbers.Integral):
        raise ValueError(f"{name} 必须是整数 count")
    return int(value)


def round_half_away(value):
    """四舍五入到整数，恰好 .5 时远离零（不是 Python round 的银行家舍入）。"""
    magnitude = abs(value)
    whole = int(magnitude)
    if magnitude - whole >= Fraction(1, 2):
        whole += 1
    return whole if value >= 0 else -whole


def _to_counts(value, counts_per_rev, name, unit, nonnegative=False):
    cpr = require_counts_per_rev(counts_per_rev)
    given = exact(value, name)
    if nonnegative and given < 0:
        raise ValueError(f"{name} 不能为负")
    counts = round_half_away(given * cpr / 360)
    back = Fraction(counts * 360, cpr)
    return {unit: float(given), "counts" + unit[3:]: counts,
            "back_" + unit: float(back), "error_" + unit: float(back - given)}


def _from_counts(counts, counts_per_rev, name):
    cpr = require_counts_per_rev(counts_per_rev)
    return float(Fraction(require_count(counts, name) * 360, cpr))


def deg_to_counts(deg, counts_per_rev):
    """输出端角度（°）→ 位置 count（0x607A/0x6064）。"""
    return _to_counts(deg, counts_per_rev, "deg", "deg")


def counts_to_deg(counts, counts_per_rev):
    """位置 count → 输出端角度（°）。"""
    return _from_counts(counts, counts_per_rev, "counts")


def deg_per_s_to_counts_per_s(deg_per_s, counts_per_rev):
    """输出端角速度（°/s）→ count/s（0x60FF/0x606C/0x6081），保留符号。"""
    return _to_counts(deg_per_s, counts_per_rev, "deg_per_s", "deg_per_s")


def counts_per_s_to_deg_per_s(counts_per_s, counts_per_rev):
    return _from_counts(counts_per_s, counts_per_rev, "counts_per_s")


def deg_per_s2_to_counts_per_s2(deg_per_s2, counts_per_rev):
    """输出端角加速度（°/s²）→ count/s²（0x6083/0x6084 为无符号，拒绝负值）。"""
    return _to_counts(deg_per_s2, counts_per_rev, "deg_per_s2", "deg_per_s2", nonnegative=True)


def counts_per_s2_to_deg_per_s2(counts_per_s2, counts_per_rev):
    return _from_counts(counts_per_s2, counts_per_rev, "counts_per_s2")


def _fits(value, objects):
    return {index: low <= value <= high for index, (low, high) in objects.items()}


def convert(counts_per_rev, *, deg=None, deg_per_s=None, deg_per_s2=None, window_deg=None,
            counts=None, counts_per_s=None, counts_per_s2=None):
    """一次换算多个量；只换算调用者给出的量。"""
    cpr = require_counts_per_rev(counts_per_rev)
    if all(value is None for value in (deg, deg_per_s, deg_per_s2, window_deg,
                                       counts, counts_per_s, counts_per_s2)):
        raise ValueError("至少给出一个换算量")
    result = {"ok": True, "counts_per_rev": cpr, "source": SOURCE, "rounding": ROUNDING,
              "deg_per_count": float(Fraction(360, cpr))}
    warnings = []
    jobs = (("position", deg, deg_to_counts, POSITION_OBJECTS, "deg", "位置"),
            ("velocity", deg_per_s, deg_per_s_to_counts_per_s, VELOCITY_OBJECTS, "deg_per_s", "速度"),
            ("acceleration", deg_per_s2, deg_per_s2_to_counts_per_s2, ACCELERATION_OBJECTS,
             "deg_per_s2", "加减速度"))
    for key, value, function, objects, unit, label in jobs:
        if value is None:
            continue
        item = function(value, cpr)
        item["fits"] = _fits(item["counts" + unit[3:]], objects)
        result[key] = item
        bad = [index for index, ok in item["fits"].items() if not ok]
        unsigned = [index for index in bad if item["counts" + unit[3:]] < 0 and objects[index][0] == 0]
        if unsigned:
            warnings.append(f"{label}为负，不能写入 {'/'.join(unsigned)}（无符号）")
        if len(bad) > len(unsigned):
            warnings.append(f"{label}换算值超出 {'/'.join(i for i in bad if i not in unsigned)} 的数据类型范围")
        if item[unit] != 0 and item["counts" + unit[3:]] == 0:
            warnings.append(f"{label}非零输入换算后为 0 count")
    if window_deg is not None:
        if exact(window_deg, "window_deg") < 0:
            raise ValueError("window_deg 不能为负")
        item = deg_to_counts(window_deg, cpr)
        item["fits"] = _fits(item["counts"], WINDOW_OBJECTS)
        result["window"] = item
        if not all(item["fits"].values()):
            warnings.append("窗口换算值超出 0x6067/0x6065 的数据类型范围")
        if item["deg"] != 0 and item["counts"] == 0:
            warnings.append("窗口非零输入换算后为 0 count")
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
        for english, chinese in (("unrecognized arguments:", "无法识别的参数："),
                                 ("expected one argument", "缺少取值"), ("argument ", "")):
            message = message.replace(english, chinese)
        raise UsageError(message)


def _positive_int(text):
    try:
        value = int(text)
    except ValueError:
        raise argparse.ArgumentTypeError("须为正整数") from None
    if value <= 0:
        raise argparse.ArgumentTypeError("须为正整数")
    return value


def _finite(text):
    try:
        value = Decimal(text)
    except InvalidOperation:
        raise argparse.ArgumentTypeError("须为有限数") from None
    if not value.is_finite() or not math.isfinite(float(value)):
        raise argparse.ArgumentTypeError("须为有限数")
    return value


def _count(text):
    try:
        return int(text)
    except ValueError:
        raise argparse.ArgumentTypeError("须为整数 count") from None


def build_parser():
    parser = _Parser(prog="zeroerr.py units", allow_abbrev=False,
                     description="输出端角度 ↔ 驱动 count 换算；每圈 count 由调用者给出，详见 references/units.md")
    parser.add_argument("--counts-per-rev", type=_positive_int,
                        help="必填：输出端每圈 count，按铭牌编码器类型与资料确认后给出，无默认值")
    parser.add_argument("--deg", type=_finite, help="位置，° → 0x607A/0x6064 count")
    parser.add_argument("--deg-per-s", type=_finite, help="速度，°/s → 0x60FF/0x606C/0x6081 count/s")
    parser.add_argument("--deg-per-s2", type=_finite, help="加减速度，°/s² → 0x6083/0x6084 count/s²，不能为负")
    parser.add_argument("--window-deg", type=_finite, help="位置窗口/容差，° → count，不能为负")
    parser.add_argument("--counts", type=_count, help="位置 count → °")
    parser.add_argument("--counts-per-s", type=_count, help="速度 count/s → °/s")
    parser.add_argument("--counts-per-s2", type=_count, help="加减速度 count/s² → °/s²")
    return parser


def emit(value):
    # ASCII only (Chinese as \uXXXX): PowerShell 5.1 / a default subprocess on code page 936 and a UTF-8
    # console read the same JSON (2026-10-22 release review); --output files stay UTF-8.
    print(json.dumps(value, ensure_ascii=True), flush=True)


def main(argv=None):
    argv = list(sys.argv[1:] if argv is None else argv)
    try:
        args = build_parser().parse_args(argv)
        if args.counts_per_rev is None:
            raise ValueError("缺少 --counts-per-rev：每圈 count 无默认值，须由调用者按铭牌与资料确认后给出")
        result = convert(args.counts_per_rev, deg=args.deg, deg_per_s=args.deg_per_s,
                         deg_per_s2=args.deg_per_s2, window_deg=args.window_deg, counts=args.counts,
                         counts_per_s=args.counts_per_s, counts_per_s2=args.counts_per_s2)
    except (UsageError, ValueError) as exc:
        emit({"ok": False, "action": "units", "error": f"参数错误：{exc}", "source": SOURCE})
        return 1
    emit({"action": "units", **result})
    return 0


if __name__ == "__main__":
    for stream in (sys.stdout, sys.stderr):
        if hasattr(stream, "reconfigure"):
            stream.reconfigure(encoding="utf-8")
    raise SystemExit(main())
