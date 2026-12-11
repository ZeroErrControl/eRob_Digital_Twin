"""J12 客户自写程序最小示例（EtherCAT）：连接服务 → 读状态 → 相对 +N count → 回 q0 → 停止并确认 → 保存日志。

默认 --dry-run：只打印计划（JSON），不导入通讯模块、不连接服务、不写文件。
加 --execute 才执行一次；运动前请操作者先看过 dry-run 计划并确认。

前提：持续通讯服务已由操作者启动（Mac 首次可能需 sudo），例如
  python scripts/zeroerr.py ethercat --interface en5 --allow-init connect
本程序只通过 127.0.0.1 上的服务操作，不打开网卡；服务不在时 status 返回 ok=false，程序不运动直接退出。

全部数值从命令行给出，本程序不内置任何速度、窗口或分辨率。度 → count 用
`python scripts/zeroerr.py units --counts-per-rev <每圈count> --deg 3 ...` 换算，每圈 count 由操作者确认。

调用的公开接口（ethercat/scripts/ethercat_runtime.py 的 Client）：
  status(slave)           从站快照（只读）；q0 取 pdo.Pos
  move_wait(slave, target, ..., after=..., stop_speed_window=...)
                          位置作业并轮询到结束；after 无默认值。作业的停稳窗口默认取稳定阈值，速度阈值
                          stop_speed_window 没有默认值、必须给出。超时、轮询失败、Ctrl+C 时客户端先请求
                          job-cancel（服务对作业从站 Halt 并确认停稳）
  stop(slave, stop_window=..., stop_speed_window=...)
                          Halt 并确认停稳：保持期间位置极差 ≤ stop_window 且每帧 |SpdActual| ≤ stop_speed_window；
                          两者须同时给出（只给窗口在发命令前被拒绝），都不给时只发 Halt、结果 ok=false
  save_log(path)          保存全部调用记录；文件已存在则拒绝
第 2、3 步用 after="preserve"：段与段之间保持使能和目标，由第 4 步统一停止并确认。
--after stop|preserve 是整个程序的结束动作，必须显式给出。

示例（离线模拟：先 `python scripts/zeroerr.py ethercat --interface virtual:1 --port 18890 connect`，
结束后同前缀 close；结果带 simulated=true，不能当实机记录）：
  python examples/j12_ethercat_client.py --interface virtual:1 --port 18890 --slave 1 --counts 4369 \
      --speed 2913 --accel 2913 --decel 2913 --position-window 728 --stable-seconds 1 --stable-window 291 \
      --timeout 10 --stop-window 291 --stop-speed-window 291 --stop-seconds 1 --stop-timeout 5 --after stop \
      --log out/j12_ethercat_log.json --execute
"""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import sys

SCRIPTS = Path(__file__).resolve().parents[1] / "ethercat/scripts"
DEFAULT_PORT = 8792  # 与 zeroerr_ethercat.py --port 的默认值一致


def finite(kind, minimum=None, strict=False, maximum=None):
    def convert(text):
        try:
            value = kind(text)
        except ValueError:
            raise argparse.ArgumentTypeError(f"不是有效的{'整数' if kind is int else '数值'}：{text}")
        if not math.isfinite(value):
            raise argparse.ArgumentTypeError(f"不接受 nan/inf：{text}")
        if minimum is not None and (value <= minimum if strict else value < minimum):
            raise argparse.ArgumentTypeError(f"须{'大于' if strict else '不小于'} {minimum}：{text}")
        if maximum is not None and value > maximum:
            raise argparse.ArgumentTypeError(f"须不大于 {maximum}：{text}")
        return value
    return convert


def nonzero_int(text):
    value = finite(int)(text)
    if value == 0:
        raise argparse.ArgumentTypeError("相对位移 --counts 不能为 0")
    return value


def parser():
    p = argparse.ArgumentParser(
        description="J12 最小客户程序（EtherCAT）：连接服务→读状态→相对 +N count→回 q0→停止并确认→保存日志。"
                    "默认 --dry-run 只打印计划，不连服务")
    p.add_argument("--interface", required=True,
                   help="服务所连网卡（与 connect 时相同）；服务会核对，不同则拒绝。virtual:N 为离线模拟")
    p.add_argument("--port", type=int, default=DEFAULT_PORT, help=f"本机服务端口，默认 {DEFAULT_PORT}")
    p.add_argument("--slave", type=finite(int, 1), required=True, help="唯一运动从站的拓扑序号，从 1 开始")
    p.add_argument("--counts", type=nonzero_int, required=True, help="相对 q0 的位移 count（整数，可为负，用 --counts=-4369）")
    p.add_argument("--speed", type=finite(int, 0, strict=True), required=True, help="0x6081 轮廓速度 count/s")
    p.add_argument("--accel", type=finite(int, 0, strict=True), help="0x6083 count/s²；省略沿用驱动当前值")
    p.add_argument("--decel", type=finite(int, 0, strict=True), help="0x6084 count/s²；省略沿用驱动当前值")
    p.add_argument("--position-window", type=finite(int, 0), required=True, help="到位窗口 count")
    p.add_argument("--stable-seconds", type=finite(float, 0), required=True, help="窗口内连续稳定秒数")
    p.add_argument("--stable-window", type=finite(int, 0), help="稳定阈值 count，默认等于到位窗口")
    p.add_argument("--timeout", type=finite(float, 0, strict=True), required=True, help="单段超时 s")
    p.add_argument("--stop-window", type=finite(int, 0), required=True,
                   help="停稳确认：Halt 后位置极差 ≤ 此值 count（资料没有默认值，由操作者给出）")
    p.add_argument("--stop-speed-window", type=finite(float, 0), required=True,
                   help="停稳确认速度阈值 count/s：保持期间每帧 |SpdActual| ≤ 此值（资料没有默认值，由操作者给出；"
                        "0.2°/s 在每圈 524288 count 时约 291，分辨率须由操作者按型号确认）。同时用于两段位置作业"
                        "出错/取消时的停稳确认")
    p.add_argument("--stop-seconds", type=finite(float, 0, strict=True), help="停稳需保持的秒数；省略用服务默认")
    p.add_argument("--stop-timeout", type=finite(float, 0, strict=True, maximum=10),
                   help="停稳确认超时 s（服务上限 10）；省略用服务默认")
    p.add_argument("--after", choices=("stop", "preserve"), required=True,
                   help="程序结束动作，必须明确：stop=Halt 并确认停稳；preserve=保持使能与 q0 目标")
    p.add_argument("--log", required=True, help="调用日志 JSON 路径（已存在则拒绝）")
    mode = p.add_mutually_exclusive_group()
    mode.add_argument("--dry-run", action="store_true", help="只打印计划（默认）")
    mode.add_argument("--execute", action="store_true", help="连接服务并执行一次")
    return p


def parse(argv):
    p = parser()
    args = p.parse_args(argv)
    if Path(args.log).exists():
        p.error(f"日志文件已存在，不覆盖：{Path(args.log).resolve()}")
    return args


def stop_kwargs(args):
    kwargs = {"slave": args.slave, "stop_window": args.stop_window, "stop_speed_window": args.stop_speed_window}
    for key in ("stop_seconds", "stop_timeout"):
        if getattr(args, key) is not None:
            kwargs[key] = getattr(args, key)
    return kwargs


def move_kwargs(args, target, relative):
    # The job's standstill window defaults to the stable window; its speed threshold has no default (R2-1).
    kwargs = {"slave": args.slave, "target": target, "relative": relative, "speed": args.speed,
              "position_window": args.position_window, "stable_seconds": args.stable_seconds,
              "timeout": args.timeout, "after": "preserve", "stop_speed_window": args.stop_speed_window}
    for key in ("accel", "decel", "stable_window"):
        if getattr(args, key) is not None:
            kwargs[key] = getattr(args, key)
    return kwargs


def plan(args):
    steps = [
        {"call": "status", "kwargs": {"slave": args.slave},
         "note": "经服务读从站快照；服务不在、PDO 无效、故障或没有 Pos 时不运动，直接保存日志退出"},
        {"call": "move_wait", "kwargs": move_kwargs(args, args.counts, True),
         "note": f"相对 q0 移动 {args.counts:+d} count；中间段 after=preserve"},
        {"call": "move_wait", "kwargs": move_kwargs(args, "q0", False),
         "note": "绝对目标回到 q0（运行时填入第 1 步读到的 Pos）"},
    ]
    if args.after == "stop":
        steps.append({"call": "stop", "kwargs": stop_kwargs(args),
                      "note": "Halt 并确认停稳：保持期间位置极差 ≤ stop_window 且每帧 |SpdActual| ≤ "
                              "stop_speed_window；halt_sent 与 stopped 分别报告"})
    steps.append({"call": "save_log", "kwargs": {"path": args.log}, "note": "保存全部调用记录"})
    return {
        "example": "j12_ethercat_client", "dry_run": not args.execute, "executed": False,
        "service": {"port": args.port, "interface": args.interface},
        "simulated_interface": args.interface.startswith("virtual"),
        "precondition": ("真实总线须先取得指定网口整条链初始化授权；服务已由操作者启动（新建服务会改通信/控制状态）："
                         f"python scripts/zeroerr.py ethercat --interface {args.interface} --port {args.port} "
                         f"{'' if args.interface.startswith('virtual') else '--allow-init '}connect；"
                         "本程序不打开网卡、不启动或关闭服务"),
        "steps": steps,
        "end_state": ("停止：Halt 并确认停稳，驱动仍处于使能（Halt 保持），服务继续运行" if args.after == "stop" else
                      "保持：回到 q0 后保持使能与目标，不发停止命令；需要停止时另行 stop 或 disable"),
        "on_error": "任一步失败、超时或 Ctrl+C：已开始运动则对该从站 Halt 并确认停稳，再保存日志；不重试、不续跑",
    }


def load_api():
    sys.path.insert(0, str(SCRIPTS))
    from ethercat_runtime import Client
    return Client


def execute(args, steps):
    client = load_api()(port=args.port, interface=args.interface)
    summary = {"example": "j12_ethercat_client", "dry_run": False, "executed": True, "ok": False, "results": {}}
    results = summary["results"]
    moved = stopped = False
    try:
        state = results["status"] = client.status(slave=args.slave)
        pdo = state.get("pdo") or {}
        q0, statusword = pdo.get("Pos"), pdo.get("Statusword")
        if not state.get("ok") or not pdo.get("valid") or q0 is None or statusword is None or statusword & 0x08:
            summary["error"] = "服务未运行、PDO 无效、驱动故障或没有位置值，未运动"
            return summary
        summary["q0"] = q0
        moved = True
        results["move_relative"] = client.move_wait(**steps[1]["kwargs"])
        if not results["move_relative"].get("ok"):
            summary["error"] = "相对运动未完成；服务已对作业从站 Halt，结果见 move_relative"
            return summary
        results["move_back"] = client.move_wait(**{**steps[2]["kwargs"], "target": q0})
        if not results["move_back"].get("ok"):
            summary["error"] = "回 q0 未完成；服务已对作业从站 Halt，结果见 move_back"
            return summary
        if args.after == "stop":
            stop = results["stop"] = client.stop(**steps[3]["kwargs"])
            stopped = True
            summary["ok"] = bool(stop.get("ok") and stop.get("halt_sent") and stop.get("stopped"))
            if not summary["ok"]:
                summary["error"] = "Halt 未送达或未确认停稳"
        else:
            summary["ok"] = True
        return summary
    except BaseException as exc:
        summary["error"] = f"{type(exc).__name__}: {exc}"
        summary["cancelled"] = isinstance(exc, KeyboardInterrupt)
        if moved and not stopped:
            results["stop_on_error"] = client.stop(**stop_kwargs(args))
        if not isinstance(exc, Exception):
            raise
        return summary
    finally:
        summary["simulated"] = any(isinstance(r, dict) and r.get("simulated") for r in results.values())
        summary["log"] = client.save_log(args.log)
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
