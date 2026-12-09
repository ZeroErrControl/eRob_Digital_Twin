"""Persistent background simulation worker process for the eRob GUI workbench.

Purpose:
- Isolate Numba JIT compilation and 20 kHz / 40 kHz closed-loop simulation in a dedicated
  child process so the Tkinter GUI main thread has zero GIL contention and zero startup
  import lag, even during first-time cold kernel compilation.

Boundary & Protocol:
- Communicates with the parent GUI over binary stdin/stdout pipes using 4-byte big-endian
  length-prefixed pickle frames (`op`: "ping" | "simulate" | "fetch_channels" | "shutdown").
- Redirects `sys.stdout` to `sys.stderr` immediately at startup so library warnings or prints
  can never corrupt binary framing.
- Exits cleanly on EOF or "shutdown", preventing orphan background processes.

Run:
- Spawned automatically by `joint_workbench.pyw` / `module_gui.py`:
  `python -u _gui_worker.py --root <pkg_root> --runtime-pkg engine.runtime`
"""
from __future__ import annotations

import argparse
import importlib
import os
import pickle
import struct
import sys
import time
import traceback
from typing import Any


def _read_exact(stream: Any, n: int) -> bytes:
    buf = bytearray()
    while len(buf) < n:
        chunk = stream.read(n - len(buf))
        if not chunk:
            return b""
        buf.extend(chunk)
    return bytes(buf)


def _recv_frame(stream: Any) -> Any | None:
    hdr = _read_exact(stream, 4)
    if len(hdr) < 4:
        return None
    (size,) = struct.unpack(">I", hdr)
    if size == 0:
        return None
    payload = _read_exact(stream, size)
    if len(payload) < size:
        return None
    return pickle.loads(payload)


def _send_frame(stream: Any, obj: Any) -> None:
    data = pickle.dumps(obj, protocol=pickle.HIGHEST_PROTOCOL)
    stream.write(struct.pack(">I", len(data)))
    stream.write(data)
    stream.flush()


def main() -> int:
    # Claim raw binary pipes immediately and reroute any stray stdout prints to stderr.
    raw_in = sys.stdin.buffer
    raw_out = sys.stdout.buffer
    sys.stdout = sys.stderr

    parser = argparse.ArgumentParser(add_help=False)
    parser.add_argument("--root", action="append", default=[])
    parser.add_argument("--runtime-pkg", default="engine.runtime")
    args, _ = parser.parse_known_args()

    for root_dir in args.root:
        if root_dir and root_dir not in sys.path:
            sys.path.insert(0, root_dir)

    import numpy as np

    rt = importlib.import_module(args.runtime_pkg)
    DBG_FIELDS = tuple(rt.DBG_FIELDS)
    dbg_field_set = set(DBG_FIELDS)
    run_servo = rt.joint_servo_loop_hms_two_inertia_numba
    calc_eff = rt.compute_efficiency_summary

    while True:
        req = _recv_frame(raw_in)
        if req is None:
            break
        op = req.get("op")
        if op == "shutdown":
            _send_frame(raw_out, {"ok": True})
            break
        if op == "ping":
            _send_frame(raw_out, {"ok": True, "dbg_fields": DBG_FIELDS})
            continue

        try:
            if op == "simulate":
                t0 = time.perf_counter()
                req_fields = req.get("capture_fields", ())
                cap = tuple(f for f in req_fields if f in dbg_field_set)
                res = run_servo(
                    req["ref_1d"],
                    req["t"],
                    req["opti"],
                    req["p"],
                    ctrl_mode=int(req["ctrl_mode"]),
                    rng=np.random.default_rng(0),
                    tau_ext_l=req["tau_ext"],
                    capture_fields=cap,
                )
                wall_ms = (time.perf_counter() - t0) * 1000.0
                dbg = dict(res.histories)
                dbg["isVSat_now"] = np.asarray(res.voltage_saturation_mask, dtype=np.float64)
                eff = calc_eff(
                    req["t"],
                    dbg,
                    req["p"],
                    additional_load_inertia_kg_m2=float(req.get("add_inertia", 0.0)),
                )
                eff_dict = dict(
                    overall_efficiency=eff.overall_efficiency,
                    driving_efficiency=eff.driving_efficiency,
                    mechanical_efficiency=eff.mechanical_efficiency,
                    electrical_input_energy_j=eff.electrical_input_energy_j,
                    mechanical_output_energy_j=eff.mechanical_output_energy_j,
                    copper_loss_energy_j=eff.copper_loss_energy_j,
                    electromagnetic_energy_j=eff.electromagnetic_energy_j,
                    electrical_power_scale=eff.electrical_power_scale,
                )
                _send_frame(
                    raw_out,
                    {
                        "ok": True,
                        "wall_ms": wall_ms,
                        "dbg": dbg,
                        "eff": eff_dict,
                        "dbg_fields": DBG_FIELDS,
                    },
                )
            elif op == "fetch_channels":
                channels = tuple(ch for ch in req.get("channels", ()) if ch in dbg_field_set)
                if not channels:
                    _send_frame(raw_out, {"ok": True, "channels": {}})
                    continue
                res = run_servo(
                    req["ref_1d"],
                    req["t"],
                    req["opti"],
                    req["p"],
                    ctrl_mode=int(req["ctrl_mode"]),
                    rng=np.random.default_rng(0),
                    tau_ext_l=req["tau_ext"],
                    capture_fields=channels,
                )
                out_ch = {ch: res.histories[ch] for ch in channels if ch in res.histories}
                _send_frame(raw_out, {"ok": True, "channels": out_ch})
            else:
                _send_frame(raw_out, {"ok": False, "error": f"Unknown worker op: {op!r}"})
        except Exception:
            _send_frame(raw_out, {"ok": False, "error": traceback.format_exc()})

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
