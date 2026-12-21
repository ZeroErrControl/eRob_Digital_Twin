"""Minimal customer client example (CANopen): connect -> read state -> relative +N counts -> return to q0 -> stop & verify -> save log.

Defaults to --dry-run: prints the execution plan as JSON without importing communication libraries,
opening adapters, or writing files. Pass --execute to connect and run once after operator review.

All numerical motion parameters come from CLI flags (no built-in speed, window, or resolution).
Convert degrees to counts with:
  python scripts/zeroerr.py units --counts-per-rev <counts_per_rev> --deg 3 ...

Public API used (canopen/scripts/motion_jobs.py):
  connect(...)            Establish communication only (no enable, no motion)
  read_state(s, can_id)   Read-only identity and state snapshot; q0 is taken from Pos
  move_to(s, can_id, target, ..., after=...)
                          Profile Position move to target and wait for arrival; after has no default.
                          On error, timeout, or Ctrl+C, sends Halt and verifies standstill (ok=false)
  stop_axes(s, [can_id])  Send Halt and verify standstill; reports halt_sent and stopped separately
  save_log(s, path)       Write all API call logs; refuses to overwrite an existing file
Steps 3 and 4 use after="preserve" so the drive stays enabled between segments before step 5 stops it.
--after stop|preserve specifies the final action and must be provided explicitly.

Example (offline simulation; output carries simulated=true and is not hardware evidence):
  python examples/j12_canopen_client.py --interface virtual --channel 1 --can-id 1 --counts 4369 \
      --speed 2913 --accel 2913 --decel 2913 --position-window 728 --stable-seconds 1 \
      --stable-tolerance 291 --wait-timeout 10 --after stop --log out/j12_canopen_log.json --execute
GCAN-212: use --interface gcan212 --channel 169.254.212.10:4001 and add --gcan-allow-control for motion;
if --local-address is omitted, the toolkit auto-selects the wired NIC read-only.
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
            raise argparse.ArgumentTypeError(f"Not a valid {'integer' if kind is int else 'number'}: {text}")
        if not math.isfinite(value):
            raise argparse.ArgumentTypeError(f"NaN/Inf is not allowed: {text}")
        if minimum is not None and (value <= minimum if strict else value < minimum):
            raise argparse.ArgumentTypeError(f"Must be {'>' if strict else '>='} {minimum}: {text}")
        return value
    return convert


def nonzero_int(text):
    value = finite(int)(text)
    if value == 0:
        raise argparse.ArgumentTypeError("Relative displacement --counts cannot be 0")
    return value


def node_id(text):
    value = finite(int)(text)
    if not 1 <= value <= 127:
        raise argparse.ArgumentTypeError("Node ID must be in range 1-127")
    return value


def parser():
    p = argparse.ArgumentParser(
        description="Minimal customer client (CANopen): connect -> read state -> relative +N counts -> return to q0 -> stop & verify -> save log. "
                    "Defaults to --dry-run (prints plan only without connecting)")
    p.add_argument("--interface", required=True, help="ecan / gcan212 / virtual (offline simulation) / slcan / gs_usb, etc.")
    p.add_argument("--channel", required=True, help="ecan channel index; IP:port for gcan212; simulated node for virtual (e.g., 1)")
    p.add_argument("--can-id", type=node_id, required=True, help="Single motion target Node ID (1-127)")
    p.add_argument("--counts", type=nonzero_int, required=True, help="Relative displacement from q0 in counts (signed integer; e.g., --counts=-4369)")
    p.add_argument("--speed", type=finite(int, 0, strict=True), required=True, help="0x6081 profile velocity in counts/s")
    p.add_argument("--accel", type=finite(int, 0, strict=True), help="0x6083 profile acceleration in counts/s^2 (omit to keep current drive value)")
    p.add_argument("--decel", type=finite(int, 0, strict=True), help="0x6084 profile deceleration in counts/s^2 (omit to keep current drive value)")
    p.add_argument("--position-window", type=finite(int, 0), required=True, help="Arrival position window in counts")
    p.add_argument("--stable-seconds", type=finite(float, 0), required=True, help="Continuous settle duration inside window in seconds")
    p.add_argument("--stable-tolerance", type=finite(int, 0), help="Settle span tolerance in counts (defaults to position-window)")
    p.add_argument("--wait-timeout", type=finite(float, 0, strict=True), required=True, help="Per-segment arrival timeout in seconds")
    p.add_argument("--after", choices=("stop", "preserve"), required=True,
                   help="Explicit final action: stop=send Halt and verify standstill; preserve=remain enabled holding target q0")
    p.add_argument("--log", required=True, help="Output JSON path for API call logs (refuses to overwrite existing file)")
    p.add_argument("--stop-timeout", type=finite(float, 0, strict=True), help="Standstill verification timeout in s (omit for toolkit default)")
    p.add_argument("--stop-speed-tolerance", type=finite(int, 0, strict=True), help="Standstill speed threshold in counts/s")
    p.add_argument("--stop-position-tolerance", type=finite(int, 0, strict=True), help="Standstill position span threshold in counts")
    p.add_argument("--stop-stable-seconds", type=finite(float, 0, strict=True), help="Standstill hold duration in seconds")
    p.add_argument("--timeout", type=finite(float, 0, strict=True), help="SDO timeout in s (omit for toolkit default)")
    p.add_argument("--local-address", help="Local wired IPv4 for GCAN-212 (omit or 'auto' for auto-selection)")
    p.add_argument("--interface-index", type=int, help="Wired NIC interface index for GCAN-212")
    p.add_argument("--gateway-channel", type=int, choices=(1, 2), help="GCAN-212 CAN port (1 or 2)")
    p.add_argument("--gcan-allow-control", action="store_true",
                   help="Required for GCAN-212 motion: pass only after verifying identity/wiring and operator approval")
    mode = p.add_mutually_exclusive_group()
    mode.add_argument("--dry-run", action="store_true", help="Print execution plan only (default)")
    mode.add_argument("--execute", action="store_true", help="Connect to device and execute once")
    return p


def parse(argv):
    p = parser()
    args = p.parse_args(argv)
    if args.interface == "gcan212" and not args.gcan_allow_control:
        p.error("GCAN-212 is read-only by default: pass --gcan-allow-control explicitly after identity/wiring check and operator approval")
    if Path(args.log).exists():
        p.error(f"Log file already exists; refusing to overwrite: {Path(args.log).resolve()}")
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
        {"call": "connect", "kwargs": connect_kwargs(args), "note": "Establish communication only: no enable, no motion"},
        {"call": "read_state", "kwargs": {"can_id": args.can_id},
         "note": "Read identity and state; q0 = Pos. On read failure, fault, or missing Pos, skip motion, save log, and exit"},
        {"call": "move_to", "kwargs": move_kwargs(args, args.counts, True),
         "note": f"Move {args.counts:+d} counts relative to q0; intermediate segment uses after=preserve"},
        {"call": "move_to", "kwargs": move_kwargs(args, "q0", False),
         "note": "Return to absolute target q0 (filled at runtime from step 2 Pos)"},
    ]
    if args.after == "stop":
        steps.append({"call": "stop_axes", "kwargs": {"can_ids": [args.can_id]},
                      "note": "Send Halt and verify standstill; reports halt_sent and stopped separately"})
    steps += [{"call": "save_log", "kwargs": {"path": args.log}, "note": "Save complete API call log"},
              {"call": "close", "kwargs": {}, "note": "Close communication without sending control commands"}]
    return {
        "example": "j12_canopen_client", "dry_run": not args.execute, "executed": False,
        "simulated_interface": args.interface == "virtual",
        "steps": steps,
        "end_state": ("stop: send Halt, verify standstill, then disconnect; drive remains enabled (Halt hold)" if args.after == "stop" else
                      "preserve: remain enabled holding target q0 without sending Halt; run stop or disable separately when needed"),
        "on_error": "On any failure, timeout, or Ctrl+C: if motion started, send Halt to the node, verify standstill, save log, and exit without retrying",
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
            summary["error"] = "State read failed, drive fault active, or Pos missing; no motion executed"
            return summary
        summary["q0"] = q0
        moved = True
        results["move_relative"] = api.move_to(session, **steps[2]["kwargs"])
        if not results["move_relative"].get("ok"):
            summary["error"] = "Relative move did not complete; Halt sent to node, see move_relative"
            return summary
        results["move_back"] = api.move_to(session, **{**steps[3]["kwargs"], "target": q0})
        if not results["move_back"].get("ok"):
            summary["error"] = "Return to q0 did not complete; Halt sent to node, see move_back"
            return summary
        if args.after == "stop":
            stop = results["stop"] = api.stop_axes(session, [args.can_id])
            stopped = True
            summary["ok"] = bool(stop.get("halt_sent") and stop.get("stopped"))
            if not summary["ok"]:
                summary["error"] = "Halt was not delivered or standstill was not confirmed"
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
    for stream in (sys.stdout, sys.stderr):  # Consistent with toolkit entries: UTF-8 output under Windows pipes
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
