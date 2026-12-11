"""J12 客户自写程序最小示例（CANopen）：连接 → 读状态 → 相对 +N count → 回 q0 → 停止并确认 → 保存日志。

默认 --dry-run：只打印计划（JSON），不导入通讯库、不打开任何适配器、不写文件。
加 --execute 才连接设备并执行一次；运动前请操作者先看过 dry-run 计划并确认。

全部数值从命令行给出，本程序不内置任何速度、窗口或分辨率。度 → count 用
`python scripts/zeroerr.py units --counts-per-rev <每圈count> --deg 3 ...` 换算，每圈 count 由操作者确认。

调用的公开接口（canopen/scripts/motion_jobs.py）：
  connect(...)            只建立通讯，不使能、不运动
  read_state(s, can_id)   身份与状态快照（只读）；q0 取这里读到的 Pos
  move_to(s, can_id, target, ..., after=...)
                          PP 运动到目标并按到位判据等待；after 无默认值。失败、超时、Ctrl+C 时
                          接口自身对该节点发 Halt 并确认停稳，结果 ok=false
  stop_axes(s, [can_id])  Halt 并确认停稳，halt_sent 与 stopped 分别报告
  save_log(s, path)       保存本会话全部接口调用记录；文件已存在则拒绝
第 3、4 步用 after="preserve"：段与段之间保持使能和目标，由第 5 步统一停止并确认。
--after stop|preserve 是整个程序的结束动作，必须显式给出。

示例（离线模拟，结果带 simulated=true，不能当实机记录）：
  python examples/j12_canopen_client.py --interface virtual --channel 1 --can-id 1 --counts 4369 \
      --speed 2913 --accel 2913 --decel 2913 --position-window 728 --stable-seconds 1 \
      --stable-tolerance 291 --wait-timeout 10 --after stop --log out/j12_canopen_log.json --execute
GCAN-212：--interface gcan212 --channel 169.254.212.10:4001，运动须另加 --gcan-allow-control；
不给 --local-address 时由工具包只读查询并自动选有线网卡。
"""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import sys

SCRIPTS = Path(__file__).resolve().parents[1] / "canopen/scripts"
STOP_OPTIONS = ("stop_timeout", "stop_speed_tolerance", "stop_position_tolerance", "stop_stable_seconds")


def finite(kind, minimum=None, strict=False):
    def convert(text):
        try:
            value = kind(text)
        except ValueError:
            raise argparse.ArgumentTypeError(f"不是有效的{'整数' if kind is int else '数值'}：{text}")
        if not math.isfinite(value):
            raise argparse.ArgumentTypeError(f"不接受 nan/inf：{text}")
        if minimum is not None and (value <= minimum if strict else value < minimum):
            raise argparse.ArgumentTypeError(f"须{'大于' if strict else '不小于'} {minimum}：{text}")
        return value
    return convert


def nonzero_int(text):
    value = finite(int)(text)
    if value == 0:
        raise argparse.ArgumentTypeError("相对位移 --counts 不能为 0")
    return value


def node_id(text):
    value = finite(int)(text)
    if not 1 <= value <= 127:
        raise argparse.ArgumentTypeError("Node ID 须为 1–127")
    return value


def parser():
    p = argparse.ArgumentParser(
        description="J12 最小客户程序（CANopen）：连接→读状态→相对 +N count→回 q0→停止并确认→保存日志。"
                    "默认 --dry-run 只打印计划，不连设备")
    p.add_argument("--interface", required=True, help="ecan / gcan212 / virtual（离线模拟）/ slcan / gs_usb 等")
    p.add_argument("--channel", required=True, help="ecan 通道号；gcan212 为 IP:端口；virtual 为模拟节点，如 1")
    p.add_argument("--can-id", type=node_id, required=True, help="唯一运动节点 Node ID（1–127）")
    p.add_argument("--counts", type=nonzero_int, required=True, help="相对 q0 的位移 count（整数，可为负，用 --counts=-4369）")
    p.add_argument("--speed", type=finite(int, 0, strict=True), required=True, help="0x6081 轮廓速度 count/s")
    p.add_argument("--accel", type=finite(int, 0, strict=True), help="0x6083 count/s²；省略沿用驱动当前值")
    p.add_argument("--decel", type=finite(int, 0, strict=True), help="0x6084 count/s²；省略沿用驱动当前值")
    p.add_argument("--position-window", type=finite(int, 0), required=True, help="到位窗口 count")
    p.add_argument("--stable-seconds", type=finite(float, 0), required=True, help="窗口内连续稳定秒数")
    p.add_argument("--stable-tolerance", type=finite(int, 0), help="稳定阈值 count，默认等于到位窗口")
    p.add_argument("--wait-timeout", type=finite(float, 0, strict=True), required=True, help="单段到位超时 s")
    p.add_argument("--after", choices=("stop", "preserve"), required=True,
                   help="程序结束动作，必须明确：stop=Halt 并确认停稳；preserve=保持使能与 q0 目标")
    p.add_argument("--log", required=True, help="接口调用日志 JSON 路径（已存在则拒绝）")
    p.add_argument("--stop-timeout", type=finite(float, 0, strict=True), help="停稳确认超时 s；省略用工具包默认")
    p.add_argument("--stop-speed-tolerance", type=finite(int, 0, strict=True), help="停稳速度阈值 count/s")
    p.add_argument("--stop-position-tolerance", type=finite(int, 0, strict=True), help="停稳位置极差 count")
    p.add_argument("--stop-stable-seconds", type=finite(float, 0, strict=True), help="停稳需保持的秒数")
    p.add_argument("--timeout", type=finite(float, 0, strict=True), help="SDO 超时 s；省略用工具包默认")
    p.add_argument("--local-address", help="GCAN-212 本机有线 IPv4；省略或 auto 时工具包自动选择")
    p.add_argument("--interface-index", type=int, help="GCAN-212 有线网卡序号")
    p.add_argument("--gateway-channel", type=int, choices=(1, 2), help="GCAN-212 CAN 口")
    p.add_argument("--gcan-allow-control", action="store_true",
                   help="GCAN-212 运动必需：身份与接线核对完成、操作者确认后才加")
    mode = p.add_mutually_exclusive_group()
    mode.add_argument("--dry-run", action="store_true", help="只打印计划（默认）")
    mode.add_argument("--execute", action="store_true", help="连接设备并执行一次")
    return p


def parse(argv):
    p = parser()
    args = p.parse_args(argv)
    if args.interface == "gcan212" and not args.gcan_allow_control:
        p.error("GCAN-212 默认只读：本程序要运动，须在身份与接线核对完成、操作者确认后显式加 --gcan-allow-control")
    if Path(args.log).exists():
        p.error(f"日志文件已存在，不覆盖：{Path(args.log).resolve()}")
    return args


def connect_kwargs(args):
    kwargs = {"interface": args.interface, "channel": args.channel, "can_id": args.can_id}
    for key in ("timeout", "local_address", "interface_index", "gateway_channel") + STOP_OPTIONS:
        if getattr(args, key) is not None:
            kwargs[key] = getattr(args, key)
    if args.gcan_allow_control:
        kwargs["gcan_allow_control"] = True
    return kwargs


def move_kwargs(args, target, relative):
    return {"can_id": args.can_id, "target": target, "relative": relative, "speed": args.speed,
            "accel": args.accel, "decel": args.decel, "position_window": args.position_window,
            "stable_seconds": args.stable_seconds, "stable_tolerance": args.stable_tolerance,
            "wait_timeout": args.wait_timeout, "after": "preserve"}


def plan(args):
    steps = [
        {"call": "connect", "kwargs": connect_kwargs(args), "note": "只建立通讯：不使能、不运动"},
        {"call": "read_state", "kwargs": {"can_id": args.can_id},
         "note": "读身份与状态；q0 = 读到的 Pos。读失败、故障或没有 Pos 时不运动，直接保存日志退出"},
        {"call": "move_to", "kwargs": move_kwargs(args, args.counts, True),
         "note": f"相对 q0 移动 {args.counts:+d} count；中间段 after=preserve"},
        {"call": "move_to", "kwargs": move_kwargs(args, "q0", False),
         "note": "绝对目标回到 q0（运行时填入第 2 步读到的 Pos）"},
    ]
    if args.after == "stop":
        steps.append({"call": "stop_axes", "kwargs": {"can_ids": [args.can_id]},
                      "note": "Halt 并确认停稳；halt_sent 与 stopped 分别报告"})
    steps += [{"call": "save_log", "kwargs": {"path": args.log}, "note": "保存全部接口调用记录"},
              {"call": "close", "kwargs": {}, "note": "断开通讯，不发控制命令"}]
    return {
        "example": "j12_canopen_client", "dry_run": not args.execute, "executed": False,
        "simulated_interface": args.interface == "virtual",
        "steps": steps,
        "end_state": ("停止：Halt 并确认停稳后断开，驱动仍处于使能（Halt 保持）" if args.after == "stop" else
                      "保持：回到 q0 后保持使能与目标，不发停止命令；需要停止时另行 stop 或 disable"),
        "on_error": "任一步失败、超时或 Ctrl+C：已开始运动则对该节点 Halt 并确认停稳，再保存日志；不重试、不续跑",
    }


def load_api():
    sys.path.insert(0, str(SCRIPTS))
    import motion_jobs
    return motion_jobs


def execute(args, steps):
    api = load_api()
    summary = {"example": "j12_canopen_client", "dry_run": False, "executed": True, "ok": False, "results": {}}
    results = summary["results"]
    session = api.connect(**steps[0]["kwargs"])
    moved = stopped = False
    try:
        state = results["read_state"] = api.read_state(session, args.can_id)
        q0 = (state.get("values") or {}).get("Pos")
        if not state.get("ok") or state.get("fault") or q0 is None:
            summary["error"] = "状态读取失败、驱动故障或没有位置值，未运动"
            return summary
        summary["q0"] = q0
        moved = True
        results["move_relative"] = api.move_to(session, **steps[2]["kwargs"])
        if not results["move_relative"].get("ok"):
            summary["error"] = "相对运动未完成；接口已对该节点 Halt，结果见 move_relative"
            return summary
        results["move_back"] = api.move_to(session, **{**steps[3]["kwargs"], "target": q0})
        if not results["move_back"].get("ok"):
            summary["error"] = "回 q0 未完成；接口已对该节点 Halt，结果见 move_back"
            return summary
        if args.after == "stop":
            stop = results["stop"] = api.stop_axes(session, [args.can_id])
            stopped = True
            summary["ok"] = bool(stop.get("halt_sent") and stop.get("stopped"))
            if not summary["ok"]:
                summary["error"] = "Halt 未送达或未确认停稳"
        else:
            summary["ok"] = True
        return summary
    except BaseException as exc:
        summary["error"] = f"{type(exc).__name__}: {exc}"
        summary["cancelled"] = isinstance(exc, KeyboardInterrupt)
        if moved and not stopped:
            try:
                results["stop_on_error"] = api.stop_axes(session, [args.can_id])
            except Exception as stop_exc:
                results["stop_on_error"] = {"ok": False, "error": f"{type(stop_exc).__name__}: {stop_exc}"}
        if not isinstance(exc, Exception):
            raise
        return summary
    finally:
        summary["simulated"] = any(isinstance(r, dict) and r.get("simulated") for r in results.values())
        try:
            summary["log"] = api.save_log(session, args.log)
        finally:
            session.close()
        print(json.dumps(summary, ensure_ascii=True, indent=2, default=str))  # ASCII JSON: any code page parses it


def main(argv=None):
    for stream in (sys.stdout, sys.stderr):  # 与工具包其他入口一致：中文 Windows 管道下也输出 UTF-8
        if hasattr(stream, "reconfigure"):
            stream.reconfigure(encoding="utf-8")
    args = parse(sys.argv[1:] if argv is None else argv)
    steps = plan(args)
    if not args.execute:
        print(json.dumps(steps, ensure_ascii=True, indent=2))  # ASCII JSON: any code page parses it
        return 0
    try:
        summary = execute(args, steps["steps"])
    except KeyboardInterrupt:
        return 130
    return 0 if summary.get("ok") else 1


if __name__ == "__main__":
    sys.exit(main())
