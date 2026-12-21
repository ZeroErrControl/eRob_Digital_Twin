"""Minimal customer client example (EtherCAT): connect to service -> read state -> relative +N counts -> return to q0 -> stop & verify -> save log.

Defaults to --dry-run: prints the execution plan as JSON without importing communication modules,
connecting to the service, or writing files. Pass --execute to run once after operator review.

Precondition: the persistent EtherCAT service has already been started by the operator (macOS may require sudo), e.g.:
  python scripts/zeroerr.py ethercat --interface en5 --allow-init connect
This client talks only to the localhost 127.0.0.1 service and never opens a NIC directly;
if the service is unavailable, status returns ok=false and the script exits without motion.

All numerical motion parameters come from CLI flags (no built-in speed, window, or resolution).
Convert degrees to counts with:
  python scripts/zeroerr.py units --counts-per-rev <counts_per_rev> --deg 3 ...

Public API used (Client in ethercat/scripts/ethercat_runtime.py):
  status(slave)           Read-only slave snapshot; q0 is taken from pdo.Pos
  move_wait(slave, target, ..., after=..., stop_speed_window=...)
                          Run a position job and poll until completion; after and stop_speed_window have no defaults.
                          On timeout, polling error, or Ctrl+C, sends job-cancel (service sends Halt and verifies standstill)
  stop(slave, stop_window=..., stop_speed_window=...)
                          Send Halt and verify standstill: position span <= stop_window and per-frame |SpdActual| <= stop_speed_window;
                          both must be provided together (window alone is rejected before dispatch; omitting both sends Halt only with ok=false)
  save_log(path)          Write all call logs; refuses to overwrite an existing file
Steps 2 and 3 use after="preserve" so the drive stays enabled between segments before step 4 stops it.
--after stop|preserve specifies the final action and must be provided explicitly.

Example (offline simulation: first run `python scripts/zeroerr.py ethercat --interface virtual:1 --port 18890 connect`,
then close with the same prefix after completion; output carries simulated=true and is not hardware evidence):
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
DEFAULT_PORT = 8792  # Matches zeroerr_ethercat.py --port default


def finite(kind, minimum=None, strict=False, maximum=None):
    def convert(text):
        try:
            value = kind(text)
        except ValueError:
            raise argparse.ArgumentTypeError(f"Not a valid {'integer' if kind is int else 'number'}: {text}")
        if not math.isfinite(value):
            raise argparse.ArgumentTypeError(f"NaN/Inf is not allowed: {text}")
        if minimum is not None and (value <= minimum if strict else value < minimum):
            raise argparse.ArgumentTypeError(f"Must be {'>' if strict else '>='} {minimum}: {text}")
        if maximum is not None and value > maximum:
            raise argparse.ArgumentTypeError(f"Must be <= {maximum}: {text}")
        return value
    return convert


def nonzero_int(text):
    value = finite(int)(text)
    if value == 0:
        raise argparse.ArgumentTypeError("Relative displacement --counts cannot be 0")
    return value


def parser():
    p = argparse.ArgumentParser(
        description="Minimal customer client (EtherCAT): connect to service -> read state -> relative +N counts -> return to q0 -> stop & verify -> save log. "
                    "Defaults to --dry-run (prints plan only without connecting)")
    p.add_argument("--interface", required=True,
                   help="NIC bound by the service (must match connect; mismatched interface is rejected). Use virtual:N for offline simulation")
    p.add_argument("--port", type=int, default=DEFAULT_PORT, help=f"Local service port (default {DEFAULT_PORT})")
    p.add_argument("--slave", type=finite(int, 1), required=True, help="1-based topological slave index for the single motion axis")
    p.add_argument("--counts", type=nonzero_int, required=True, help="Relative displacement from q0 in counts (signed integer; e.g., --counts=-4369)")
    p.add_argument("--speed", type=finite(int, 0, strict=True), required=True, help="0x6081 profile velocity in counts/s")
    p.add_argument("--accel", type=finite(int, 0, strict=True), help="0x6083 profile acceleration in counts/s^2 (omit to keep current drive value)")
    p.add_argument("--decel", type=finite(int, 0, strict=True), help="0x6084 profile deceleration in counts/s^2 (omit to keep current drive value)")
    p.add_argument("--position-window", type=finite(int, 0), required=True, help="Arrival position window in counts")
    p.add_argument("--stable-seconds", type=finite(float, 0), required=True, help="Continuous settle duration inside window in seconds")
    p.add_argument("--stable-window", type=finite(int, 0), help="Settle span tolerance in counts (defaults to position-window)")
    p.add_argument("--timeout", type=finite(float, 0, strict=True), required=True, help="Per-segment timeout in seconds")
    p.add_argument("--stop-window", type=finite(int, 0), required=True,
                   help="Standstill verification position span <= counts after Halt (no default; operator-specified)")
    p.add_argument("--stop-speed-window", type=finite(float, 0), required=True,
                   help="Standstill verification speed threshold in counts/s: per-frame |SpdActual| <= value (no default; "
                        "e.g., ~291 for 0.2 deg/s at 524288 counts/rev, confirm resolution per model). Also used on job error/cancel")
    p.add_argument("--stop-seconds", type=finite(float, 0, strict=True), help="Standstill hold duration in s (omit for service default)")
    p.add_argument("--stop-timeout", type=finite(float, 0, strict=True, maximum=10),
                   help="Standstill verification timeout in s (service max 10; omit for service default)")
    p.add_argument("--after", choices=("stop", "preserve"), required=True,
                   help="Explicit final action: stop=send Halt and verify standstill; preserve=remain enabled holding target q0")
    p.add_argument("--log", required=True, help="Output JSON path for call logs (refuses to overwrite existing file)")
    mode = p.add_mutually_exclusive_group()
    mode.add_argument("--dry-run", action="store_true", help="Print execution plan only (default)")
    mode.add_argument("--execute", action="store_true", help="Connect to service and execute once")
    return p


def parse(argv):
    p = parser()
    args = p.parse_args(argv)
    if Path(args.log).exists():
        p.error(f"Log file already exists; refusing to overwrite: {Path(args.log).resolve()}")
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
         "note": "Read slave snapshot via service; if service unavailable, PDO invalid, fault active, or Pos missing, skip motion, save log, and exit"},
        {"call": "move_wait", "kwargs": move_kwargs(args, args.counts, True),
         "note": f"Move {args.counts:+d} counts relative to q0; intermediate segment uses after=preserve"},
        {"call": "move_wait", "kwargs": move_kwargs(args, "q0", False),
         "note": "Return to absolute target q0 (filled at runtime from step 1 Pos)"},
    ]
    if args.after == "stop":
        steps.append({"call": "stop", "kwargs": stop_kwargs(args),
                      "note": "Send Halt and verify standstill: position span <= stop_window and per-frame |SpdActual| <= "
                              "stop_speed_window; reports halt_sent and stopped separately"})
    steps.append({"call": "save_log", "kwargs": {"path": args.log}, "note": "Save complete call log"})
    return {
        "example": "j12_ethercat_client", "dry_run": not args.execute, "executed": False,
        "service": {"port": args.port, "interface": args.interface},
        "simulated_interface": args.interface.startswith("virtual"),
        "precondition": (
            "Physical bus requires chain initialization approval on the selected NIC; service must already be running "
            "(starting a service modifies communication/control states): "
            f"python scripts/zeroerr.py ethercat --interface {args.interface} --port {args.port} "
            f"{'' if args.interface.startswith('virtual') else '--allow-init '}connect; "
            "this script never opens a NIC or starts/stops the service"
        ),
        "steps": steps,
        "end_state": ("stop: send Halt and verify standstill; drive remains enabled (Halt hold) while service continues running" if args.after == "stop" else
                      "preserve: remain enabled holding target q0 without sending Halt; run stop or disable separately when needed"),
        "on_error": "On any failure, timeout, or Ctrl+C: if motion started, send Halt to the slave, verify standstill, save log, and exit without retrying",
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
            summary["error"] = "Service unavailable, PDO invalid, drive fault active, or Pos missing; no motion executed"
            return summary
        summary["q0"] = q0
        moved = True
        results["move_relative"] = client.move_wait(**steps[1]["kwargs"])
        if not results["move_relative"].get("ok"):
            summary["error"] = "Relative move did not complete; service sent Halt to job slave, see move_relative"
            return summary
        results["move_back"] = client.move_wait(**{**steps[2]["kwargs"], "target": q0})
        if not results["move_back"].get("ok"):
            summary["error"] = "Return to q0 did not complete; service sent Halt to job slave, see move_back"
            return summary
        if args.after == "stop":
            stop = results["stop"] = client.stop(**steps[3]["kwargs"])
            stopped = True
            summary["ok"] = bool(stop.get("ok") and stop.get("halt_sent") and stop.get("stopped"))
            if not summary["ok"]:
                summary["error"] = "Halt was not delivered or standstill was not confirmed"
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
