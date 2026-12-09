"""Engineering Workbench GUI for the eRob Single-Joint Module Digital Twin.

Purpose:
- Serve the production eRob Digital Twin package under the fixed pure-mechanistic 20 kHz / 40 kHz
  closed-loop simulation structure across the three production control modes ONLY:
  1) Position mode (rad), 2) Velocity mode (rad/s), 3) Current mode (A).
- Enable engineers to:
  * Select any runnable catalog model or calibrated installed unit (J1..J6) and import/export JSON parameter sets;
  * Configure target commands (Step, S-curve go-return, Sine, 5-level Staircase, Chirp, Piecewise) and external load/inertia;
  * Tune servo motion-control parameters (PID gains, velocity feedforward, feedback/output filters, current/voltage limits);
  * Edit mechanistic parameter sets grouped with generality/calibration badges;
  * Pin a baseline run for instant A/B waveform overlay and KPI delta comparison across 4 diagnostic views;
  * Switch live UI & plot language between Chinese (default), English, and Japanese via the top-bar `Language` button.

Run:
- Standalone from repository root: `python joint_workbench.pyw`
"""
from __future__ import annotations

import atexit
import copy
import json
import math
import os
import pickle
import queue
import struct
import subprocess
import sys
import threading
import time
import traceback
import weakref
from pathlib import Path
from typing import Any


PKG_ROOT = Path(__file__).resolve().parent


def _configure_caches() -> Path:
    cache_dir = PKG_ROOT / ".cache"
    os.environ.setdefault("NUMBA_CACHE_DIR", str(cache_dir / "armnb"))
    os.environ.setdefault("MPLCONFIGDIR", str(cache_dir / "matplotlib"))
    os.environ.setdefault("MPLBACKEND", "TkAgg")
    return cache_dir


_configure_caches()

import numpy as np
import tkinter as tk
from tkinter import filedialog, messagebox, ttk

import matplotlib
matplotlib.use("TkAgg")
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg, NavigationToolbar2Tk
from matplotlib.figure import Figure

if str(PKG_ROOT) not in sys.path:
    sys.path.insert(0, str(PKG_ROOT))
from parameters import (
    ControllerParameters,
    OperatingCondition,
    _controller_vector_for_runtime,
    available_parameter_sets,
    load_parameter_set,
    make_parameters,
)
from parameters.installed import apply_board_filters, board_controller
from engine.workbench_i18n import (
    FONT_PREFERENCES,
    LANGUAGES,
    MODE_IDS,
    TIER_IDS,
    VIEW_IDS,
    WAVE_IDS,
    tr,
)


def _worker_python_executable() -> str:
    exe = Path(sys.executable)
    if os.name == "nt" and exe.name.lower() == "pythonw.exe":
        py_cli = exe.with_name("python.exe")
        if py_cli.is_file():
            return str(py_cli)
    return str(exe)


def _has_warm_numba_cache() -> bool:
    cache_root = os.environ.get("NUMBA_CACHE_DIR")
    if not cache_root:
        return False
    p = Path(cache_root)
    if not p.is_dir():
        return False
    try:
        return any(p.rglob("fast_core*.nbc"))
    except OSError:
        return False


def _read_exact(stream: Any, n: int) -> bytes:
    buf = bytearray()
    while len(buf) < n:
        chunk = stream.read(n - len(buf))
        if not chunk:
            return b""
        buf.extend(chunk)
    return bytes(buf)


class _SimWorkerClient:
    """Persistent child-process simulation worker isolating Numba JIT & execution from Tk GIL."""

    def __init__(self, worker_script: Path, root_dirs: tuple[Path, ...], runtime_pkg: str) -> None:
        self.worker_script = worker_script
        self.root_dirs = root_dirs
        self.runtime_pkg = runtime_pkg
        self._proc: subprocess.Popen[bytes] | None = None
        self._lock = threading.Lock()
        self._closed = False

    def _spawn_locked(self) -> subprocess.Popen[bytes]:
        if self._proc is not None and self._proc.poll() is None:
            return self._proc
        cmd = [_worker_python_executable(), "-u", str(self.worker_script), "--runtime-pkg", self.runtime_pkg]
        for rd in self.root_dirs:
            cmd.extend(["--root", str(rd)])
        kw: dict[str, Any] = dict(
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            env=os.environ.copy(),
        )
        if os.name == "nt":
            kw["creationflags"] = getattr(subprocess, "CREATE_NO_WINDOW", 0x08000000)
        self._proc = subprocess.Popen(cmd, **kw)
        return self._proc

    def prestart(self) -> None:
        def _boot() -> None:
            with self._lock:
                if not self._closed:
                    try:
                        self._spawn_locked()
                    except Exception:
                        pass
        threading.Thread(target=_boot, daemon=True).start()

    def request(self, payload: dict[str, Any]) -> dict[str, Any]:
        data = pickle.dumps(payload, protocol=pickle.HIGHEST_PROTOCOL)
        header = struct.pack(">I", len(data))
        with self._lock:
            if self._closed:
                raise RuntimeError("Simulation worker already closed")
            last_err: Exception | None = None
            for attempt in range(2):
                proc = self._spawn_locked()
                try:
                    assert proc.stdin is not None and proc.stdout is not None
                    proc.stdin.write(header)
                    proc.stdin.write(data)
                    proc.stdin.flush()
                    rhdr = _read_exact(proc.stdout, 4)
                    if len(rhdr) < 4:
                        raise EOFError("Simulation worker closed pipe unexpectedly")
                    (rlen,) = struct.unpack(">I", rhdr)
                    rbody = _read_exact(proc.stdout, rlen)
                    if len(rbody) < rlen:
                        raise EOFError("Truncated response from simulation worker")
                    return pickle.loads(rbody)
                except Exception as exc:
                    last_err = exc
                    stderr_txt = ""
                    try:
                        if proc.poll() is not None and proc.stderr is not None:
                            stderr_txt = proc.stderr.read().decode("utf-8", errors="replace").strip()
                    except Exception:
                        pass
                    self._terminate_locked()
                    if attempt == 1:
                        if stderr_txt:
                            raise RuntimeError(f"{exc}\n\nWorker stderr:\n{stderr_txt}") from exc
                        raise
            raise RuntimeError(str(last_err))

    def _terminate_locked(self) -> None:
        proc = self._proc
        self._proc = None
        if proc is None:
            return
        for stream in (proc.stdin, proc.stdout, proc.stderr):
            if stream is not None:
                try:
                    stream.close()
                except Exception:
                    pass
        try:
            proc.wait(timeout=0.4)
        except Exception:
            try:
                proc.terminate()
                proc.wait(timeout=0.5)
            except Exception:
                try:
                    proc.kill()
                except Exception:
                    pass

    def close(self) -> None:
        with self._lock:
            self._closed = True
            self._terminate_locked()


def _setup_fonts() -> str:
    matplotlib.rcParams["font.sans-serif"] = [
        "Microsoft YaHei UI", "Microsoft YaHei", "SimHei", "Segoe UI", "DejaVu Sans"
    ]
    matplotlib.rcParams["axes.unicode_minus"] = False
    matplotlib.rcParams["path.simplify"] = True
    matplotlib.rcParams["path.simplify_threshold"] = 0.6
    matplotlib.rcParams["agg.path.chunksize"] = 10000
    return "Microsoft YaHei UI" if os.name == "nt" else "DejaVu Sans"


def _decimate_minmax(t: np.ndarray, y: np.ndarray, max_bins: int = 650) -> tuple[np.ndarray, np.ndarray]:
    """Fast vectorized min-max envelope decimation preserving exact single-tick peaks/troughs."""
    n = t.shape[0]
    if n <= max_bins * 2:
        return t, y
    b = n // max_bins
    m = max_bins * b
    yb = y[:m].reshape(max_bins, b)
    i_min = np.argmin(yb, axis=1)
    i_max = np.argmax(yb, axis=1)
    base = np.arange(max_bins, dtype=np.intp) * b
    lo = base + np.minimum(i_min, i_max)
    hi = base + np.maximum(i_min, i_max)
    idx = np.empty(max_bins * 2 + (1 if m < n else 0), dtype=np.intp)
    idx[0::2][:max_bins] = lo
    idx[1::2][:max_bins] = hi
    if m < n:
        idx[-1] = n - 1
    return t[idx], y[idx]


UI_FONT = _setup_fonts()
MONO_FONT = "Consolas"
RAD_TO_DEG = 180.0 / math.pi
RAD_TO_ARCSEC = 3600.0 * RAD_TO_DEG
COUNT_PER_RAD = 524288.0 / (2.0 * math.pi)

C_BG = "#f1f5f9"
C_CARD = "#ffffff"
C_BORDER = "#cbd5e1"
C_TEXT = "#0f172a"
C_MUTED = "#475569"
C_PRIMARY = "#0284c7"
C_BASE = "#94a3b8"
C_GREEN = "#15803d"
C_MOD_BG = "#fef3c7"
C_RED = "#dc2626"

TIER_STYLE = {
    "common": ("#e0f2fe", "#0369a1"),
    "noload": ("#dcfce7", "#15803d"),
    "loaded": ("#ffedd5", "#c2410c"),
    "candidate": ("#f3e8ff", "#7e22ce"),
}

CAPTURE_SET = (
    "theta_ref", "omega_ref_l", "omega_ref_m", "iq_ref",
    "theta_l", "theta_l_meas", "omega_l", "alpha_l", "theta_m", "theta_m_meas", "omega_m", "omega_fb",
    "e_theta", "e_w", "iq_cmd_preSat", "iq_cmd", "iq_meas", "iq",
    "v_q_unsat", "v_q_sat", "v_q_delay", "v_bemf_true",
    "delta_h", "tau_em", "tau_tr_l", "tau_tb", "tau_th", "tau_f_m", "tau_f_l", "tau_vm", "tau_g_l", "tau_load_l",
)


def _find_installed_axes_file() -> Path | None:
    p_local = PKG_ROOT / "assembly" / "installed_axes.json"
    return p_local if p_local.is_file() else None


def _smoothstep5(u: np.ndarray) -> np.ndarray:
    x = np.clip(u, 0.0, 1.0)
    return x * x * x * (10.0 + x * (-15.0 + 6.0 * x))


def default_joint_overlay(model_id: str) -> dict[str, Any]:
    """Build clean editable parameter overlay initialized from catalog model defaults."""
    p = make_parameters(model_id)
    mesh = getattr(p, "order2_mesh_energy", None)
    rel = getattr(p.trans, "relaxation", None)
    bl_arcsec = float(getattr(p.trans.backlash, "total_gap_rad", 0.0)) * RAD_TO_ARCSEC
    is110 = any(tag in model_id for tag in ("110", "142", "170"))
    n_abs = abs(float(p.phys.Nkin))
    out_knee_def = 0.32 if is110 else 0.65
    in_w_eps = float(getattr(p.fric.m, "low_speed_w_eps", 0.0))
    out_w_eps = float(getattr(p.fric.l, "low_speed_w_eps", 0.0))
    hm_src = getattr(p, "harmonic_mechanics", None)
    hm_en = bool(getattr(hm_src, "enable", False)) if hm_src is not None else False
    mq_src = getattr(hm_src, "mesh_quadrant_loss", None) if hm_src is not None else None
    tc_src = getattr(p, "thermal_compensation_candidate", None)
    return {
        "model_id": model_id,
        "current_to_torque_gain_scale": float(getattr(p.phys, "current_to_torque_gain_scale", 1.0)),
        "rotor_inertia_scale": 1.0,
        "friction_m_scale": 1.0,
        "input_grease_thixotropic_Nm": float(getattr(p.fric.m, "low_speed_boost", 0.0)),
        "input_grease_knee_rad_s": in_w_eps if in_w_eps > 1.0 else round(out_knee_def * n_abs, 4),
        "input_viscous_scale": 1.0,
        "friction_l_scale": 1.0,
        "output_grease_thixotropic_Nm": float(getattr(p.fric.l, "low_speed_boost", 0.0)),
        "output_grease_knee_rad_s": out_w_eps if out_w_eps > 0.05 else out_knee_def,
        "output_viscous_Nms_per_rad": float(getattr(p.phys, "Bl", 0.0)),
        "rest_error_amp_rad": float(getattr(mesh, "rest_error_amp_rad", 0.0)) if mesh else 0.0,
        "rest_error_phase_rad": float(getattr(mesh, "rest_error_phase_rad", 0.0)) if mesh else 0.0,
        "rest_error_o4_sin_rad": float(getattr(mesh, "rest_error_o4_sin_rad", 0.0)) if mesh else 0.0,
        "rest_error_o4_cos_rad": float(getattr(mesh, "rest_error_o4_cos_rad", 0.0)) if mesh else 0.0,
        "k_pos_scale": 1.0,
        "k_neg_scale": 1.0,
        "k_high_pos_scale": 1.0,
        "k_high_neg_scale": 1.0,
        "h1_scale": 1.0,
        "backlash_arcsec": round(bl_arcsec, 4) if bl_arcsec > 0 else 5.0,
        "hms_capacity_scale": 1.0,
        "load_presliding_Nm": 0.0,
        "load_presliding_travel_rad": 0.0005,
        "mesh_damping_Nm_s_per_rad": float(getattr(mesh, "damping_Nm_s_per_rad", 0.0)) if mesh else 0.0,
        "bulk_damping_Nm_s_per_rad": float(getattr(mesh, "bulk_damping_Nm_s_per_rad", 0.0)) if mesh else 0.0,
        "transmission_relaxation": {
            "tau_s": float(getattr(rel, "tau_s", 0.01)) if rel and getattr(rel, "tau_s", 0.0) > 0 else 0.01,
            "stiffness_Nm_per_rad": float(getattr(rel, "stiffness_Nm_per_rad", 0.0)) if rel else 0.0,
        },
        "stiffness_mod_depth": float(getattr(mesh, "stiffness_mod_depth", 0.0)) if mesh else 0.0,
        "stiffness_phase_rad": float(getattr(mesh, "stiffness_phase_rad", 0.0)) if mesh else 0.0,
        "current_sampling_sincos_A": [0.0, 0.0],
        "harmonic_mechanics": {
            "enable": hm_en,
            "relaxation_branches": [
                {"tau_s": 0.015, "stiffness_Nm_per_rad": 0.0},
                {"tau_s": 0.180, "stiffness_Nm_per_rad": 0.0},
            ],
            "compliance_modes": [
                {"freq_hz": 12.0, "zeta": 0.45, "stiffness_Nm_per_rad": 0.0},
                {"freq_hz": 22.0, "zeta": 0.30, "stiffness_Nm_per_rad": 0.0},
            ],
            "mesh_quadrant_loss": {
                "mu_sym": float(getattr(mq_src, "mu_sym", 0.0)) if mq_src else 0.0,
                "mu_quad": float(getattr(mq_src, "mu_quad", 0.0)) if mq_src else 0.0,
                "preload_Nm": float(getattr(mq_src, "preload_Nm", 15.0 if is110 else 4.0)) if mq_src else (15.0 if is110 else 4.0),
                "speed_eps_rad_s": float(getattr(mq_src, "speed_eps_rad_s", 3.0)) if mq_src else 3.0,
                "power_scale_W": float(getattr(mq_src, "power_scale_W", 8.0 if is110 else 2.5)) if mq_src else (8.0 if is110 else 2.5),
            },
        },
        "thermal_compensation_candidate": {
            "status": "candidate",
            "enable": bool(getattr(tc_src, "enable", False)) if tc_src else False,
            "t_ref_C": float(getattr(tc_src, "t_ref_C", 27.0 if is110 else 33.0)) if tc_src else (27.0 if is110 else 33.0),
            "gamma_eta_per_K": float(getattr(tc_src, "gamma_eta_per_K", 0.022 if is110 else 0.020)) if tc_src else (0.022 if is110 else 0.020),
            "alpha_kt_per_K": float(getattr(tc_src, "alpha_kt_per_K", -0.0011)) if tc_src else -0.0011,
        },
    }


def generate_target_waveform(
    kind: str,
    duration_s: float,
    fs_hz: float,
    params: dict[str, Any],
) -> tuple[np.ndarray, np.ndarray]:
    """Generate 20 kHz time grid `t` and reference trajectory `ref` in SI units (`rad`, `rad/s`, or `A`)."""
    dur = max(0.02, min(float(duration_s), 60.0))
    n = int(round(dur * fs_hz)) + 1
    t = np.arange(n, dtype=np.float64) / fs_hz
    amp = float(params.get("amp", 0.1))
    offset = float(params.get("offset", 0.0))

    if kind in ("step",) or kind.startswith("阶跃"):
        t_step = float(params.get("t_step", 0.05))
        ref = np.where(t >= t_step, offset + amp, offset)
    elif kind in ("scurve",) or kind.startswith("S曲线"):
        t_ramp = max(0.01, float(params.get("t_ramp", 0.12)))
        t_hold = max(0.0, float(params.get("t_hold", 0.16)))
        t1 = 0.04
        t2 = t1 + t_ramp
        t3 = t2 + t_hold
        t4 = t3 + t_ramp
        up = _smoothstep5((t - t1) / t_ramp)
        dn = 1.0 - _smoothstep5((t - t3) / t_ramp)
        prof = np.where(t < t3, up, dn)
        prof = np.where(t >= t4, 0.0, prof)
        ref = offset + amp * prof
    elif kind in ("sine",) or kind.startswith("正弦"):
        freq = max(0.05, float(params.get("freq_hz", 2.0)))
        fade = _smoothstep5(t / min(0.08, 0.25 * dur))
        ref = offset + amp * fade * np.sin(2.0 * math.pi * freq * t)
    elif kind in ("staircase",) or kind.startswith("五级"):
        levels = [0.15, 0.35, 0.60, 0.85, 1.00]
        bidir = bool(params.get("bidirectional", True))
        seg_t = dur / len(levels)
        ref = np.full_like(t, offset)
        for idx, lv in enumerate(levels):
            t0 = idx * seg_t
            tm = t0 + 0.5 * seg_t
            t1 = (idx + 1) * seg_t
            r = min(0.04, 0.18 * seg_t)
            if bidir:
                p_up = _smoothstep5((t - t0) / r) * _smoothstep5((tm - t) / r)
                p_dn = _smoothstep5((t - tm) / r) * _smoothstep5((t1 - t) / r)
                m_up = (t >= t0) & (t <= tm)
                m_dn = (t > tm) & (t <= t1)
                ref[m_up] = offset + amp * lv * p_up[m_up]
                ref[m_dn] = offset - amp * lv * p_dn[m_dn]
            else:
                p_s = _smoothstep5((t - t0) / r) * _smoothstep5((t1 - t) / r)
                m_s = (t >= t0) & (t <= t1)
                ref[m_s] = offset + amp * lv * p_s[m_s]
    elif kind in ("chirp",) or kind.startswith("线性扫频"):
        f0 = max(0.1, float(params.get("f0_hz", 0.5)))
        f1 = max(f0 + 0.1, float(params.get("f1_hz", 25.0)))
        k_rate = (f1 - f0) / dur
        env = np.sin(math.pi * t / dur) ** 2
        phase = 2.0 * math.pi * (f0 * t + 0.5 * k_rate * t * t)
        ref = offset + amp * env * np.sin(phase)
    else:
        raw_txt = str(params.get("piecewise", "0:0, 0.05:0.1, 0.25:0.1, 0.35:-0.05, 0.5:0"))
        pts = []
        for tok in raw_txt.replace(";", ",").split(","):
            tok = tok.strip()
            if ":" in tok:
                ts_s, vs_s = tok.split(":", 1)
                pts.append((float(ts_s), float(vs_s)))
        if len(pts) < 2:
            pts = [(0.0, offset), (dur, offset + amp)]
        pts.sort(key=lambda x: x[0])
        xp = np.array([p[0] for p in pts], dtype=np.float64)
        yp = np.array([p[1] for p in pts], dtype=np.float64)
        ref = np.interp(t, xp, yp)
    return t, ref


def compute_engineering_kpis(
    t: np.ndarray,
    ref: np.ndarray,
    dbg: dict[str, np.ndarray],
    ctrl_mode: int,
    wave_kind: str,
    wave_params: dict[str, Any],
    p_active: Any,
    wall_ms: float,
    add_inertia_kg_m2: float = 0.0,
    eff: dict[str, Any] | None = None,
) -> dict[str, Any]:
    """Compute clear, unit-explicit engineering KPIs across Position (1), Velocity (2), or Current (3) modes."""
    if ctrl_mode == 1:
        actual = dbg["theta_l"]
        err = actual - ref
        unit_main = "mrad"
        err_rms_main = float(np.sqrt(np.mean(err ** 2))) * 1e3
        err_pk_main = float(np.max(np.abs(err))) * 1e3
        err_rms_cnt = float(np.sqrt(np.mean(err ** 2))) * COUNT_PER_RAD
        sub_err_kind = "pos"
        sub_err_val = err_rms_cnt
        sub_err_aux = err_rms_main * RAD_TO_ARCSEC * 1e-3
    elif ctrl_mode == 2:
        actual = dbg["omega_l"]
        err = actual - ref
        unit_main = "rad/s"
        err_rms_main = float(np.sqrt(np.mean(err ** 2)))
        err_pk_main = float(np.max(np.abs(err)))
        sub_err_kind = "vel"
        sub_err_val = float(np.max(np.abs(actual)))
        sub_err_aux = 0.0
    else:
        actual = dbg["iq"]
        err = actual - ref
        unit_main = "A"
        err_rms_main = float(np.sqrt(np.mean(err ** 2)))
        err_pk_main = float(np.max(np.abs(err)))
        sub_err_kind = "cur"
        sub_err_val = float(np.sqrt(np.mean(dbg["iq_meas"] ** 2)))
        sub_err_aux = 0.0

    rise_ms = None
    overshoot_pct = None
    settle_ms = None
    tail_pp = float(np.ptp(actual[int(0.85 * len(t)) :]))

    if wave_kind in ("step",) or wave_kind.startswith("阶跃"):
        t_step = float(wave_params.get("t_step", 0.05))
        y0 = float(ref[0])
        step_amp = float(ref[-1] - y0)
        m_act = t >= t_step
        if np.any(m_act) and abs(step_amp) > 1e-9:
            t_a = t[m_act] - t_step
            norm = (actual[m_act] - y0) / step_amp
            i10 = np.flatnonzero(norm >= 0.10)
            i90 = np.flatnonzero(norm >= 0.90)
            if len(i10) and len(i90) and i90[0] >= i10[0]:
                rise_ms = float((t_a[i90[0]] - t_a[i10[0]] ) * 1000.0)
            overshoot_pct = max(0.0, float(np.max(norm) - 1.0) * 100.0)
            outside = np.flatnonzero(np.abs(norm - 1.0) > 0.02)
            if len(outside) == 0:
                settle_ms = 0.0
            elif outside[-1] < len(t_a) - 1:
                settle_ms = float(t_a[outside[-1] + 1] * 1000.0)

    iq = dbg["iq"]
    iq_pre = dbg["iq_cmd_preSat"]
    iq_max_lim = float(p_active.lim.IqMax)
    iq_rms = float(np.sqrt(np.mean(iq ** 2)))
    iq_pk = float(np.max(np.abs(iq)))
    cur_clip_ticks = int(np.sum(np.abs(iq_pre) > iq_max_lim + 1e-6))
    vsat_ticks = int(np.sum(dbg["isVSat_now"] > 0.5))

    tau_tr = dbg["tau_tr_l"]
    tau_pk = float(np.max(np.abs(tau_tr)))
    tau_rms = float(np.sqrt(np.mean(tau_tr ** 2)))

    delta_h = dbg["delta_h"]
    twist_pk_mrad = float(np.max(np.abs(delta_h))) * 1e3
    twist_pk_arcsec = float(np.max(np.abs(delta_h))) * RAD_TO_ARCSEC

    n_kin = abs(float(p_active.phys.Nkin))
    jm_ref = float(p_active.phys.Jm) * (n_kin ** 2)
    jl_tot = float(p_active.phys.Jl) + float(getattr(p_active.trend, "fixture_inertia", 0.0))
    inertia_ratio = jl_tot / max(jm_ref, 1e-9)

    if eff is None:
        from engine.runtime import compute_efficiency_summary

        eff_obj = compute_efficiency_summary(
            t, dbg, p_active, additional_load_inertia_kg_m2=add_inertia_kg_m2
        )
        eff = dict(
            overall_efficiency=eff_obj.overall_efficiency,
            driving_efficiency=eff_obj.driving_efficiency,
            mechanical_efficiency=eff_obj.mechanical_efficiency,
            electrical_input_energy_j=eff_obj.electrical_input_energy_j,
            mechanical_output_energy_j=eff_obj.mechanical_output_energy_j,
            copper_loss_energy_j=eff_obj.copper_loss_energy_j,
        )
    eta_overall_pct = None if eff["overall_efficiency"] is None else 100.0 * eff["overall_efficiency"]
    eta_drive_pct = None if eff["driving_efficiency"] is None else 100.0 * eff["driving_efficiency"]
    eta_mech_pct = None if eff["mechanical_efficiency"] is None else 100.0 * eff["mechanical_efficiency"]

    return dict(
        unit_main=unit_main,
        err_rms_main=err_rms_main,
        err_pk_main=err_pk_main,
        sub_err_kind=sub_err_kind,
        sub_err_val=sub_err_val,
        sub_err_aux=sub_err_aux,
        rise_ms=rise_ms,
        overshoot_pct=overshoot_pct,
        settle_ms=settle_ms,
        tail_pp=tail_pp,
        iq_rms=iq_rms,
        iq_pk=iq_pk,
        iq_max_lim=iq_max_lim,
        tau_pk=tau_pk,
        tau_rms=tau_rms,
        twist_pk_mrad=twist_pk_mrad,
        twist_pk_arcsec=twist_pk_arcsec,
        inertia_ratio=inertia_ratio,
        eta_overall_pct=eta_overall_pct,
        eta_drive_pct=eta_drive_pct,
        eta_mech_pct=eta_mech_pct,
        e_in_elec_j=eff["electrical_input_energy_j"],
        e_out_mech_j=eff["mechanical_output_energy_j"],
        e_cu_loss_j=eff["copper_loss_energy_j"],
        jm_ref=jm_ref,
        cur_clip_ticks=cur_clip_ticks,
        vsat_ticks=vsat_ticks,
        wall_ms=wall_ms,
        n_samples=len(t),
    )


class ModuleTwinWorkbench:
    """Clean, high-efficiency engineering GUI for the single-joint eRob Module Digital Twin."""

    def __init__(self, parent: tk.Misc, *, host_window: tk.Tk | None = None, auto_run: bool = True, lang: str = "zh") -> None:
        self.parent = parent
        self.lang: str = lang if lang in ("zh", "en", "ja") else "zh"
        self.lang_var = tk.StringVar(value=self.lang)
        self._i18n_text: list[tuple[Any, str]] = []
        self._last_jm_info: tuple[float, int] | None = None
        self._last_pid_si: tuple[float, float, float] | None = None

        if isinstance(parent, tk.Tk):
            self.win = parent
            self.win.title(self._t("win_title"))
            self.win.geometry("1460x900")
            self.win.minsize(1200, 740)
            self.win.configure(bg=C_BG)
        else:
            self.win = host_window if host_window is not None else parent.winfo_toplevel()  # type: ignore[assignment]

        self.container = tk.Frame(parent, bg=C_BG)
        self.container.pack(fill="both", expand=True)

        self._configure_ttk_styles()

        self.runnable_models = tuple(available_parameter_sets(runnable_only=True))
        self.installed_doc: dict[str, Any] = {}
        inst_path = _find_installed_axes_file()
        if inst_path is not None:
            try:
                self.installed_doc = json.loads(inst_path.read_text(encoding="utf-8-sig"))
            except Exception:
                self.installed_doc = {}

        # Structured presets: list of (preset_id, kind, model_id, display_or_axis, inst_joint)
        self._preset_entries: list[tuple[str, str, str, str, dict[str, Any] | None]] = []
        for mid in self.runnable_models:
            disp = load_parameter_set(mid).display_name
            self._preset_entries.append((f"catalog:{mid}", "catalog", mid, disp, None))
        for ax_name, j_cfg in self.installed_doc.get("joints", {}).items():
            mid = j_cfg.get("model_id", "")
            if mid in self.runnable_models:
                self._preset_entries.append((f"axis:{ax_name}", "axis", mid, ax_name, copy.deepcopy(j_cfg)))

        self._preset_by_label: dict[str, tuple[str, str, dict[str, Any] | None]] = {}
        self._selected_preset_id: str = next(
            (pid for pid, kind, _m, label, _j in self._preset_entries if kind == "axis" and "J1" in label),
            self._preset_entries[0][0],
        )
        self._selected_mode_id: int = 1
        self._selected_wave_id: str = "step"
        self._selected_view_id: str = "overview"

        self.current_model_id: str = next(m for pid, _k, m, _d, _j in self._preset_entries if pid == self._selected_preset_id)
        self.base_joint_overlay: dict[str, Any] = {}
        self.board_servo_regs: dict[str, Any] | None = None
        self.param_vars: dict[str, tk.StringVar] = {}
        self.param_entries: dict[str, tk.Entry] = {}
        self.param_defaults: dict[str, str] = {}
        self.param_row_widgets: list[tuple[str, tuple[tk.Widget, ...]]] = []
        self._loading_preset: bool = False
        self._nom_spring_k: tuple[float, float, float, float] = (60e3, 60e3, 90e3, 90e3)
        self._last_cursor_ts: float = 0.0
        self._cursor_outside: bool = True
        self._resize_after_id: str | None = None
        self._scroll_after_id: str | None = None
        self._mech_canvas_w: int = 0
        self._plot_schema_key: Any = None
        self._plot_lines: list[list[Any]] = []

        self.current_run: dict[str, Any] | None = None
        self.baseline_run: dict[str, Any] | None = None
        self._worker_q: queue.Queue[tuple[str, Any]] = queue.Queue()
        self._ch_fetch_q: queue.Queue[tuple[str, Any]] = queue.Queue()
        self._running = False
        self._fetching_channels = False
        self._run_t0 = 0.0
        self._kernel_warm = _has_warm_numba_cache()
        self._all_dbg_fields: list[str] = sorted(CAPTURE_SET)
        self.custom_ch_combos: list[ttk.Combobox] = []
        self._sim_worker = _SimWorkerClient(PKG_ROOT / "engine" / "_gui_worker.py", (PKG_ROOT,), "engine.runtime")
        _wref = weakref.ref(self._sim_worker)
        atexit.register(lambda r=_wref: (w := r()) and w.close())

        self._build_top_bar()
        self._build_main_panes()
        self._build_status_bar()

        self.win.bind("<F5>", lambda _e: self.run_simulation())
        self._load_selected_preset(run_after=False)
        self._sim_worker.prestart()
        if auto_run:
            self.win.after(40, self.run_simulation)

    def _t(self, key: str, **kwargs: Any) -> str:
        return tr(self.lang, key, **kwargs)

    def _reg(self, widget: Any, key: str) -> Any:
        self._i18n_text.append((widget, key))
        return widget

    def _preset_label_for(self, pid: str) -> str:
        for entry_id, kind, mid, disp_or_ax, _j in self._preset_entries:
            if entry_id == pid:
                if kind == "catalog":
                    return self._t("preset_catalog", mid=mid, disp=disp_or_ax)
                return self._t("preset_axis", axis=disp_or_ax, mid=mid)
        return pid

    def _rebuild_preset_choices(self) -> tuple[str, ...]:
        self._preset_by_label.clear()
        labels: list[str] = []
        for pid, kind, mid, disp_or_ax, inst_j in self._preset_entries:
            lbl = self._t("preset_catalog", mid=mid, disp=disp_or_ax) if kind == "catalog" else self._t("preset_axis", axis=disp_or_ax, mid=mid)
            self._preset_by_label[lbl] = (pid, mid, inst_j)
            labels.append(lbl)
        return tuple(labels)

    def set_language(self, lang: str) -> None:
        if lang not in ("zh", "en", "ja"):
            return
        self.lang = lang
        self.lang_var.set(lang)
        matplotlib.rcParams["font.sans-serif"] = list(FONT_PREFERENCES[lang])

        if isinstance(self.parent, tk.Tk):
            self.win.title(self._t("win_title"))

        for widget, key in self._i18n_text:
            try:
                widget.configure(text=self._t(key))
            except Exception:
                pass

        # Refresh notebook tabs
        self.nb.tab(0, text=self._t("tab_cmd"))
        self.nb.tab(1, text=self._t("tab_srv"))
        self.nb.tab(2, text=self._t("tab_mech"))

        # Refresh dropdown values while keeping logical selections
        preset_labels = self._rebuild_preset_choices()
        self.preset_cb.configure(values=preset_labels)
        self.preset_var.set(self._preset_label_for(self._selected_preset_id))

        mode_labels = tuple(self._t(f"mode_{m}") for m in MODE_IDS)
        self.ctrl_mode_cb.configure(values=mode_labels)
        self.ctrl_mode_var.set(self._t(f"mode_{self._selected_mode_id}"))

        wave_labels = tuple(self._t(f"wave_{w}") for w in WAVE_IDS)
        self.wave_kind_cb.configure(values=wave_labels)
        self.wave_kind_var.set(self._t(f"wave_{self._selected_wave_id}"))

        view_labels = tuple(self._t(f"view_{v}") for v in VIEW_IDS)
        self.view_cb.configure(values=view_labels)
        self.view_var.set(self._t(f"view_{self._selected_view_id}"))

        # Refresh dynamic fields & banners
        self._refresh_command_unit_hints()
        self._rebuild_wave_param_fields()
        if self._last_jm_info is not None:
            jm_ref, ratio = self._last_jm_info
            self.inertia_hint_var.set(self._t("hint_inertia", jm_ref=jm_ref, ratio=ratio))
        else:
            self.inertia_hint_var.set(self._t("hint_inertia_init"))
        if self._last_pid_si is not None:
            kp_t, kp_w, kp_i = self._last_pid_si
            self.pid_si_hint_var.set(self._t("hint_pid_si", kp_t=kp_t, kp_w=kp_w, kp_i=kp_i))
        self._update_live_stiffness_banner()

        # Refresh KPI default titles & dynamic values
        for i in range(8):
            self.kpi_cards[i][0].set(self._t(f"kpi_{i}"))
        if self.current_run is not None:
            self._update_kpis()
            k = self.current_run["kpis"]
            self.status_var.set(
                self._t("status_done", preset=self._preset_label_for(self._selected_preset_id), n=k["n_samples"], ms=k["wall_ms"])
            )
        else:
            self.status_var.set(self._t("status_ready"))
        if self._cursor_outside:
            self.cursor_var.set(self._t("cursor_idle"))

        # Force Matplotlib redraw with updated fonts and translated titles/labels
        self._plot_schema_key = None
        self._redraw_plots()

    def close(self) -> None:
        if self._resize_after_id is not None:
            try:
                self.win.after_cancel(self._resize_after_id)
            except Exception:
                pass
            self._resize_after_id = None
        if self._scroll_after_id is not None:
            try:
                self.win.after_cancel(self._scroll_after_id)
            except Exception:
                pass
            self._scroll_after_id = None
        self._sim_worker.close()

    # ------------------------------------------------------------------
    # Styling & Layout Construction
    # ------------------------------------------------------------------
    def _configure_ttk_styles(self) -> None:
        style = ttk.Style(self.win)
        try:
            style.theme_use("clam")
        except Exception:
            pass
        style.configure(".", font=(UI_FONT, 9), background=C_BG, foreground=C_TEXT)
        style.configure("TNotebook", background=C_BG, borderwidth=0)
        style.configure("TNotebook.Tab", font=(UI_FONT, 9, "bold"), padding=(12, 6), background="#e2e8f0", foreground=C_MUTED)
        style.map("TNotebook.Tab", background=[("selected", C_CARD)], foreground=[("selected", C_PRIMARY)])
        style.configure("Primary.TButton", font=(UI_FONT, 9, "bold"), background=C_PRIMARY, foreground="#ffffff", padding=(12, 5))
        style.map("Primary.TButton", background=[("active", "#0369a1"), ("disabled", "#94a3b8")])
        style.configure("Tool.TButton", font=(UI_FONT, 9), background="#f8fafc", foreground=C_TEXT, padding=(9, 5))
        style.map("Tool.TButton", background=[("active", "#e2e8f0")])
        style.configure("Section.TLabelframe", background=C_CARD, foreground=C_TEXT, borderwidth=1, relief="solid")
        style.configure("Section.TLabelframe.Label", background=C_CARD, foreground=C_PRIMARY, font=(UI_FONT, 9, "bold"))

    def _build_top_bar(self) -> None:
        bar = tk.Frame(self.container, bg=C_CARD, highlightbackground=C_BORDER, highlightthickness=1, padx=10, pady=8)
        bar.pack(fill="x", side="top")

        self._reg(tk.Label(bar, text=self._t("lbl_preset"), bg=C_CARD, fg=C_TEXT, font=(UI_FONT, 9, "bold")), "lbl_preset").pack(side="left")
        preset_labels = self._rebuild_preset_choices()
        self.preset_var = tk.StringVar(value=self._preset_label_for(self._selected_preset_id))
        self.preset_cb = ttk.Combobox(bar, textvariable=self.preset_var, values=preset_labels, state="readonly", width=31)
        self.preset_cb.pack(side="left", padx=(4, 10))
        self.preset_cb.bind("<<ComboboxSelected>>", lambda _e: self._load_selected_preset(run_after=True))

        self.btn_run = self._reg(ttk.Button(bar, text=self._t("btn_run"), style="Primary.TButton", command=self.run_simulation), "btn_run")
        self.btn_run.pack(side="left", padx=(0, 6))

        self._reg(ttk.Button(bar, text=self._t("btn_pin"), style="Tool.TButton", command=self.pin_baseline), "btn_pin").pack(side="left", padx=2)
        self._reg(ttk.Button(bar, text=self._t("btn_clear_base"), style="Tool.TButton", command=self.clear_baseline), "btn_clear_base").pack(side="left", padx=2)

        ttk.Separator(bar, orient="vertical").pack(side="left", fill="y", padx=6, pady=2)

        self._reg(ttk.Button(bar, text=self._t("btn_reset"), style="Tool.TButton", command=self.reset_to_preset), "btn_reset").pack(side="left", padx=2)
        self._reg(ttk.Button(bar, text=self._t("btn_import"), style="Tool.TButton", command=self.import_json), "btn_import").pack(side="left", padx=2)
        self._reg(ttk.Button(bar, text=self._t("btn_export"), style="Tool.TButton", command=self.export_json), "btn_export").pack(side="left", padx=2)

        # Prominent trilingual Language switcher button (ZH / EN / JA, default ZH)
        self.lang_menu = tk.Menu(bar, tearoff=0)
        for code, disp_name in LANGUAGES:
            self.lang_menu.add_radiobutton(
                label=disp_name,
                variable=self.lang_var,
                value=code,
                command=lambda c=code: self.set_language(c),
            )
        self.btn_lang = ttk.Button(
            bar,
            text=self._t("btn_lang"),
            style="Tool.TButton",
            command=self._show_language_menu,
        )
        self.btn_lang.pack(side="right", padx=(8, 0))

        self.pos_unit_var = tk.StringVar(value="rad")
        unit_cb = ttk.Combobox(bar, textvariable=self.pos_unit_var, values=("rad", "deg"), state="readonly", width=5)
        unit_cb.pack(side="right", padx=(4, 0))
        unit_cb.bind("<<ComboboxSelected>>", lambda _e: self._redraw_plots())
        self._reg(tk.Label(bar, text=self._t("lbl_angle_unit"), bg=C_CARD, fg=C_MUTED, font=(UI_FONT, 9)), "lbl_angle_unit").pack(side="right")

        view_labels = tuple(self._t(f"view_{v}") for v in VIEW_IDS)
        self.view_var = tk.StringVar(value=view_labels[0])
        self.view_cb = ttk.Combobox(bar, textvariable=self.view_var, values=view_labels, state="readonly", width=23)
        self.view_cb.pack(side="right", padx=(4, 10))
        self.view_cb.bind("<<ComboboxSelected>>", lambda _e: self._on_view_mode_changed())
        self._reg(tk.Label(bar, text=self._t("lbl_view"), bg=C_CARD, fg=C_TEXT, font=(UI_FONT, 9, "bold")), "lbl_view").pack(side="right")

    def _show_language_menu(self) -> None:
        x = self.btn_lang.winfo_rootx()
        y = self.btn_lang.winfo_rooty() + self.btn_lang.winfo_height()
        self.lang_menu.tk_popup(x, y)

    def _build_main_panes(self) -> None:
        paned = ttk.PanedWindow(self.container, orient="horizontal")
        paned.pack(fill="both", expand=True, padx=10, pady=(8, 4))

        left_wrap = ttk.Frame(paned, width=445)
        right_wrap = ttk.Frame(paned)
        paned.add(left_wrap, weight=0)
        paned.add(right_wrap, weight=1)

        self.nb = ttk.Notebook(left_wrap)
        self.nb.pack(fill="both", expand=True)

        tab_cmd = tk.Frame(self.nb, bg=C_CARD, padx=10, pady=8)
        tab_srv = tk.Frame(self.nb, bg=C_CARD, padx=10, pady=8)
        tab_mech = tk.Frame(self.nb, bg=C_CARD, padx=6, pady=6)
        self.nb.add(tab_cmd, text=self._t("tab_cmd"))
        self.nb.add(tab_srv, text=self._t("tab_srv"))
        self.nb.add(tab_mech, text=self._t("tab_mech"))

        self._build_command_tab(tab_cmd)
        self._build_servo_tab(tab_srv)
        self._build_mechanistic_tab(tab_mech)
        self._build_right_workspace(right_wrap)

    def _build_status_bar(self) -> None:
        sbar = tk.Frame(self.container, bg="#e2e8f0", padx=12, pady=4)
        sbar.pack(fill="x", side="bottom")
        self.status_var = tk.StringVar(value=self._t("status_ready"))
        self.cursor_var = tk.StringVar(value=self._t("cursor_idle"))
        tk.Label(sbar, textvariable=self.status_var, bg="#e2e8f0", fg=C_TEXT, font=(UI_FONT, 8)).pack(side="left")
        tk.Label(sbar, textvariable=self.cursor_var, bg="#e2e8f0", fg=C_MUTED, font=(MONO_FONT, 8)).pack(side="right")

    # ------------------------------------------------------------------
    # Tab 1: Target Command & Operating Load (Position / Velocity / Current)
    # ------------------------------------------------------------------
    def _build_command_tab(self, parent: tk.Frame) -> None:
        sec_mode = self._reg(ttk.LabelFrame(parent, text=self._t("sec_mode"), style="Section.TLabelframe", padding=8), "sec_mode")
        sec_mode.pack(fill="x", pady=(0, 8))
        sec_mode.columnconfigure(1, weight=1)

        self._reg(tk.Label(sec_mode, text=self._t("lbl_ctrl_mode"), bg=C_CARD, fg=C_TEXT), "lbl_ctrl_mode").grid(row=0, column=0, sticky="w", pady=3)
        mode_labels = tuple(self._t(f"mode_{m}") for m in MODE_IDS)
        self.ctrl_mode_var = tk.StringVar(value=mode_labels[0])
        self.ctrl_mode_cb = ttk.Combobox(sec_mode, textvariable=self.ctrl_mode_var, values=mode_labels, state="readonly")
        self.ctrl_mode_cb.grid(row=0, column=1, sticky="ew", padx=(8, 0), pady=3)
        self.ctrl_mode_cb.bind("<<ComboboxSelected>>", lambda _e: self._on_ctrl_mode_selected())

        self._reg(tk.Label(sec_mode, text=self._t("lbl_wave_kind"), bg=C_CARD, fg=C_TEXT), "lbl_wave_kind").grid(row=1, column=0, sticky="w", pady=3)
        wave_labels = tuple(self._t(f"wave_{w}") for w in WAVE_IDS)
        self.wave_kind_var = tk.StringVar(value=wave_labels[0])
        self.wave_kind_cb = ttk.Combobox(sec_mode, textvariable=self.wave_kind_var, values=wave_labels, state="readonly")
        self.wave_kind_cb.grid(row=1, column=1, sticky="ew", padx=(8, 0), pady=3)
        self.wave_kind_cb.bind("<<ComboboxSelected>>", lambda _e: self._on_wave_kind_selected())

        self.cmd_unit_hint = tk.StringVar(value=self._t("hint_mode_1"))
        tk.Label(sec_mode, textvariable=self.cmd_unit_hint, bg=C_CARD, fg=C_PRIMARY, font=(UI_FONT, 8)).grid(
            row=2, column=0, columnspan=2, sticky="w", pady=(2, 4)
        )

        self.wave_fields_frame = tk.Frame(sec_mode, bg=C_CARD)
        self.wave_fields_frame.grid(row=3, column=0, columnspan=2, sticky="ew")
        self.wave_vars: dict[str, Any] = {
            "duration_s": tk.StringVar(value="0.50"),
            "amp": tk.StringVar(value="0.10"),
            "offset": tk.StringVar(value="0.00"),
            "t_step": tk.StringVar(value="0.05"),
            "t_ramp": tk.StringVar(value="0.12"),
            "t_hold": tk.StringVar(value="0.18"),
            "freq_hz": tk.StringVar(value="2.5"),
            "f0_hz": tk.StringVar(value="1.0"),
            "f1_hz": tk.StringVar(value="25.0"),
            "bidirectional": tk.BooleanVar(value=True),
            "piecewise": tk.StringVar(value="0:0, 0.05:0.1, 0.25:0.1, 0.35:-0.05, 0.5:0"),
        }
        self._rebuild_wave_param_fields()

        q_frame = tk.Frame(sec_mode, bg=C_CARD)
        q_frame.grid(row=4, column=0, columnspan=2, sticky="ew", pady=(6, 0))
        self._reg(tk.Label(q_frame, text=self._t("lbl_quick"), bg=C_CARD, fg=C_MUTED, font=(UI_FONT, 8)), "lbl_quick").pack(side="left")
        for lbl_k, fn in (
            ("quick_step", self._preset_small_step),
            ("quick_scurve", self._preset_scurve_reversal),
            ("quick_stair", self._preset_staircase),
            ("quick_chirp", self._preset_chirp),
        ):
            self._reg(ttk.Button(q_frame, text=self._t(lbl_k), style="Tool.TButton", command=fn), lbl_k).pack(side="left", padx=2)

        sec_load = self._reg(ttk.LabelFrame(parent, text=self._t("sec_load"), style="Section.TLabelframe", padding=8), "sec_load")
        sec_load.pack(fill="x", pady=(0, 8))
        sec_load.columnconfigure(1, weight=1)

        self.load_vars = {
            "tau_ext_nm": tk.StringVar(value="0.0"),
            "gravity_nm": tk.StringVar(value="0.0"),
            "add_inertia": tk.StringVar(value="0.0"),
            "init_deg": tk.StringVar(value="0.0"),
            "temp_c": tk.StringVar(value="27.0"),
            "el_inertia": tk.StringVar(value="0.0"),
            "el_stiff": tk.StringVar(value="0.0"),
            "el_damp": tk.StringVar(value="0.0"),
        }
        load_rows = (
            ("ld_tau_ext", "tau_ext_nm"),
            ("ld_gravity", "gravity_nm"),
            ("ld_add_inertia", "add_inertia"),
            ("ld_init_deg", "init_deg"),
            ("ld_temp_c", "temp_c"),
        )
        for r_i, (lbl_k, k) in enumerate(load_rows):
            self._reg(tk.Label(sec_load, text=self._t(lbl_k), bg=C_CARD, fg=C_TEXT), lbl_k).grid(row=r_i, column=0, sticky="w", pady=3)
            ent = tk.Entry(sec_load, textvariable=self.load_vars[k], font=(MONO_FONT, 9), relief="solid", bd=1, width=14)
            ent.grid(row=r_i, column=1, sticky="e", pady=3)
            ent.bind("<Return>", lambda _e: self.run_simulation())

        self.inertia_hint_var = tk.StringVar(value=self._t("hint_inertia_init"))
        tk.Label(sec_load, textvariable=self.inertia_hint_var, bg=C_CARD, fg=C_MUTED, font=(UI_FONT, 8)).grid(
            row=len(load_rows), column=0, columnspan=2, sticky="w", pady=(4, 0)
        )

        sec_el = self._reg(ttk.LabelFrame(parent, text=self._t("sec_elastic"), style="Section.TLabelframe", padding=8), "sec_elastic")
        sec_el.pack(fill="x")
        sec_el.columnconfigure(1, weight=1)
        for r_i, (lbl_k, k) in enumerate((
            ("ld_el_inertia", "el_inertia"),
            ("ld_el_stiff", "el_stiff"),
            ("ld_el_damp", "el_damp"),
        )):
            self._reg(tk.Label(sec_el, text=self._t(lbl_k), bg=C_CARD, fg=C_TEXT), lbl_k).grid(row=r_i, column=0, sticky="w", pady=2)
            ent = tk.Entry(sec_el, textvariable=self.load_vars[k], font=(MONO_FONT, 9), relief="solid", bd=1, width=14)
            ent.grid(row=r_i, column=1, sticky="e", pady=2)
            ent.bind("<Return>", lambda _e: self.run_simulation())

    def _on_ctrl_mode_selected(self) -> None:
        idx = self.ctrl_mode_cb.current()
        if 0 <= idx < len(MODE_IDS):
            self._selected_mode_id = MODE_IDS[idx]
        self._refresh_command_unit_hints()

    def _on_wave_kind_selected(self) -> None:
        idx = self.wave_kind_cb.current()
        if 0 <= idx < len(WAVE_IDS):
            self._selected_wave_id = WAVE_IDS[idx]
        self._rebuild_wave_param_fields()

    def _rebuild_wave_param_fields(self) -> None:
        for w in self.wave_fields_frame.winfo_children():
            w.destroy()
        self.wave_fields_frame.columnconfigure(1, weight=1)
        kind = self._selected_wave_id

        fields: list[tuple[str, str]] = [("wf_duration", "duration_s")]
        if kind == "step":
            fields += [("wf_step_amp", "amp"), ("wf_offset", "offset"), ("wf_t_step", "t_step")]
        elif kind == "scurve":
            fields += [("wf_scurve_amp", "amp"), ("wf_offset", "offset"), ("wf_t_ramp", "t_ramp"), ("wf_t_hold", "t_hold")]
        elif kind == "sine":
            fields += [("wf_sine_amp", "amp"), ("wf_freq_hz", "freq_hz"), ("wf_mean_offset", "offset")]
        elif kind == "staircase":
            fields += [("wf_stair_amp", "amp"), ("wf_mean_offset", "offset")]
        elif kind == "chirp":
            fields += [("wf_chirp_amp", "amp"), ("wf_f0_hz", "f0_hz"), ("wf_f1_hz", "f1_hz")]
        else:
            fields += [("wf_piecewise", "piecewise")]

        for r_i, (lbl_k, key) in enumerate(fields):
            tk.Label(self.wave_fields_frame, text=self._t(lbl_k), bg=C_CARD, fg=C_TEXT).grid(row=r_i, column=0, sticky="w", pady=2)
            w_width = 24 if key == "piecewise" else 14
            ent = tk.Entry(self.wave_fields_frame, textvariable=self.wave_vars[key], font=(MONO_FONT, 9), relief="solid", bd=1, width=w_width)
            ent.grid(row=r_i, column=1, sticky="e", pady=2)
            ent.bind("<Return>", lambda _e: self.run_simulation())

        if kind == "staircase":
            ttk.Checkbutton(
                self.wave_fields_frame, text=self._t("wf_stair_bidir"), variable=self.wave_vars["bidirectional"]
            ).grid(row=len(fields), column=0, columnspan=2, sticky="w", pady=2)

    def _refresh_command_unit_hints(self) -> None:
        self.cmd_unit_hint.set(self._t(f"hint_mode_{self._selected_mode_id}"))

    def _set_mode_and_wave(self, mode_id: int, wave_id: str) -> None:
        self._selected_mode_id = mode_id
        self._selected_wave_id = wave_id
        self.ctrl_mode_var.set(self._t(f"mode_{mode_id}"))
        self.wave_kind_var.set(self._t(f"wave_{wave_id}"))

    def _preset_small_step(self) -> None:
        self._set_mode_and_wave(1, "step")
        self.wave_vars["duration_s"].set("0.40")
        self.wave_vars["amp"].set("0.05")
        self.wave_vars["offset"].set("0.00")
        self.wave_vars["t_step"].set("0.04")
        self._refresh_command_unit_hints()
        self._rebuild_wave_param_fields()
        self.run_simulation()

    def _preset_scurve_reversal(self) -> None:
        self._set_mode_and_wave(1, "scurve")
        self.wave_vars["duration_s"].set("0.80")
        self.wave_vars["amp"].set("0.15")
        self.wave_vars["offset"].set("0.00")
        self.wave_vars["t_ramp"].set("0.15")
        self.wave_vars["t_hold"].set("0.20")
        self._refresh_command_unit_hints()
        self._rebuild_wave_param_fields()
        self.run_simulation()

    def _preset_staircase(self) -> None:
        self._set_mode_and_wave(1, "staircase")
        self.wave_vars["duration_s"].set("3.00")
        self.wave_vars["amp"].set("0.18")
        self.wave_vars["bidirectional"].set(True)
        self._refresh_command_unit_hints()
        self._rebuild_wave_param_fields()
        self.run_simulation()

    def _preset_chirp(self) -> None:
        self._set_mode_and_wave(1, "chirp")
        self.wave_vars["duration_s"].set("1.60")
        self.wave_vars["amp"].set("0.03")
        self.wave_vars["f0_hz"].set("1.0")
        self.wave_vars["f1_hz"].set("25.0")
        self._refresh_command_unit_hints()
        self._rebuild_wave_param_fields()
        self.run_simulation()

    # ------------------------------------------------------------------
    # Tab 2: Servo Motion Control Parameters
    # ------------------------------------------------------------------
    def _build_servo_tab(self, parent: tk.Frame) -> None:
        sec_pid = self._reg(ttk.LabelFrame(parent, text=self._t("sec_pid"), style="Section.TLabelframe", padding=8), "sec_pid")
        sec_pid.pack(fill="x", pady=(0, 8))
        sec_pid.columnconfigure(1, weight=1)

        self.servo_vars = {
            "position_kp": tk.StringVar(),
            "velocity_kp": tk.StringVar(),
            "velocity_ki": tk.StringVar(),
            "current_kp": tk.StringVar(),
            "current_ki": tk.StringVar(),
            "ff_pct": tk.StringVar(value="100.0"),
            "fc_fb": tk.StringVar(value="800.0"),
            "zeta_fb": tk.StringVar(value="60.0"),
            "fc_out": tk.StringVar(value="600.0"),
            "zeta_out": tk.StringVar(value="80.0"),
            "iq_max": tk.StringVar(value="30.0"),
            "u_imax": tk.StringVar(value="23.28"),
            "use_board_q16": tk.BooleanVar(value=True),
        }

        pid_rows = (
            ("srv_pos_kp", "position_kp"),
            ("srv_vel_kp", "velocity_kp"),
            ("srv_vel_ki", "velocity_ki"),
            ("srv_cur_kp", "current_kp"),
            ("srv_cur_ki", "current_ki"),
        )
        for r_i, (lbl_k, k) in enumerate(pid_rows):
            self._reg(tk.Label(sec_pid, text=self._t(lbl_k), bg=C_CARD, fg=C_TEXT), lbl_k).grid(row=r_i, column=0, sticky="w", pady=3)
            ent = tk.Entry(sec_pid, textvariable=self.servo_vars[k], font=(MONO_FONT, 9), relief="solid", bd=1, width=14)
            ent.grid(row=r_i, column=1, sticky="e", pady=3)
            ent.bind("<Return>", lambda _e: self.run_simulation())

        self.pid_si_hint_var = tk.StringVar(value="")
        tk.Label(sec_pid, textvariable=self.pid_si_hint_var, bg=C_CARD, fg=C_MUTED, font=(MONO_FONT, 8), justify="left").grid(
            row=len(pid_rows), column=0, columnspan=2, sticky="w", pady=(4, 0)
        )

        sec_flt = self._reg(ttk.LabelFrame(parent, text=self._t("sec_flt"), style="Section.TLabelframe", padding=8), "sec_flt")
        sec_flt.pack(fill="x", pady=(0, 8))
        sec_flt.columnconfigure(1, weight=1)

        self.chk_board_q16 = self._reg(
            ttk.Checkbutton(
                sec_flt,
                text=self._t("chk_board_q16"),
                variable=self.servo_vars["use_board_q16"],
            ),
            "chk_board_q16",
        )
        self.chk_board_q16.grid(row=0, column=0, columnspan=2, sticky="w", pady=(0, 6))

        flt_rows = (
            ("flt_ff_pct", "ff_pct"),
            ("flt_fc_fb", "fc_fb"),
            ("flt_zeta_fb", "zeta_fb"),
            ("flt_fc_out", "fc_out"),
            ("flt_zeta_out", "zeta_out"),
            ("flt_iq_max", "iq_max"),
            ("flt_u_imax", "u_imax"),
        )
        for r_i, (lbl_k, k) in enumerate(flt_rows, start=1):
            self._reg(tk.Label(sec_flt, text=self._t(lbl_k), bg=C_CARD, fg=C_TEXT), lbl_k).grid(row=r_i, column=0, sticky="w", pady=2)
            ent = tk.Entry(sec_flt, textvariable=self.servo_vars[k], font=(MONO_FONT, 9), relief="solid", bd=1, width=14)
            ent.grid(row=r_i, column=1, sticky="e", pady=2)
            ent.bind("<Return>", lambda _e: self.run_simulation())

    # ------------------------------------------------------------------
    # Tab 3: Mechanistic Parameter Set (Grouped + 4-Tier Badges)
    # ------------------------------------------------------------------
    def _build_mechanistic_tab(self, parent: tk.Frame) -> None:
        fbar = tk.Frame(parent, bg=C_CARD, pady=4)
        fbar.pack(fill="x")
        self._reg(tk.Label(fbar, text=self._t("lbl_tier_filter"), bg=C_CARD, fg=C_TEXT, font=(UI_FONT, 8, "bold")), "lbl_tier_filter").pack(side="left")
        self.tier_filter_var = tk.StringVar(value="all")
        for tid in TIER_IDS:
            self._reg(
                ttk.Radiobutton(
                    fbar, text=self._t(f"tier_{tid}"), value=tid, variable=self.tier_filter_var, command=self._apply_tier_filter
                ),
                f"tier_{tid}",
            ).pack(side="left", padx=3)

        self.stiffness_live_var = tk.StringVar(value=self._t("hint_stiff_init"))
        tk.Label(
            parent, textvariable=self.stiffness_live_var, bg="#f8fafc", fg=C_PRIMARY,
            font=(MONO_FONT, 8, "bold"), anchor="w", padx=6, pady=3,
        ).pack(fill="x", pady=(0, 4))

        canvas = tk.Canvas(parent, bg=C_CARD, highlightthickness=0)
        vscroll = ttk.Scrollbar(parent, orient="vertical", command=canvas.yview)
        self.mech_inner = tk.Frame(canvas, bg=C_CARD)

        def _sync_scrollregion(_e: Any = None) -> None:
            if self._scroll_after_id is None:
                def _do_sr() -> None:
                    self._scroll_after_id = None
                    canvas.configure(scrollregion=canvas.bbox("all"))
                self._scroll_after_id = self.win.after_idle(_do_sr)

        def _sync_canvas_width(e: tk.Event) -> None:
            if e.width > 10 and abs(e.width - self._mech_canvas_w) >= 2:
                self._mech_canvas_w = e.width
                canvas.itemconfigure(win_id, width=e.width)

        self.mech_inner.bind("<Configure>", _sync_scrollregion)
        win_id = canvas.create_window((0, 0), window=self.mech_inner, anchor="nw")
        canvas.bind("<Configure>", _sync_canvas_width)
        canvas.configure(yscrollcommand=vscroll.set)
        canvas.pack(side="left", fill="both", expand=True)
        vscroll.pack(side="right", fill="y")

        def _on_wheel(event: tk.Event) -> None:
            canvas.yview_scroll(int(-1 * (event.delta / 120)), "units")

        canvas.bind("<Enter>", lambda _e: canvas.bind_all("<MouseWheel>", _on_wheel))
        canvas.bind("<Leave>", lambda _e: canvas.unbind_all("<MouseWheel>"))

        groups = [
            ("grp_A", [
                ("current_to_torque_gain_scale", "-", "common"),
                ("rotor_inertia_scale", "-", "noload"),
            ]),
            ("grp_B", [
                ("friction_m_scale", "-", "noload"),
                ("input_grease_thixotropic_Nm", "N·m", "noload"),
                ("input_grease_knee_rad_s", "rad/s", "common"),
                ("input_viscous_scale", "-", "common"),
                ("friction_l_scale", "-", "noload"),
                ("output_grease_thixotropic_Nm", "N·m", "noload"),
                ("output_grease_knee_rad_s", "rad/s", "common"),
                ("output_viscous_Nms_per_rad", "N·m·s/rad", "noload"),
            ]),
            ("grp_C", [
                ("rest_error_amp_urad", "μrad", "noload"),
                ("rest_error_phase_rad", "rad", "noload"),
                ("rest_error_o4_sin_urad", "μrad", "noload"),
                ("rest_error_o4_cos_urad", "μrad", "noload"),
            ]),
            ("grp_D", [
                ("k_pos_scale", "-", "loaded"),
                ("k_neg_scale", "-", "loaded"),
                ("k_high_pos_scale", "-", "common"),
                ("k_high_neg_scale", "-", "common"),
                ("h1_scale", "-", "loaded"),
                ("backlash_arcsec", "arcsec", "noload"),
            ]),
            ("grp_E", [
                ("hms_scale_ui", "-", "loaded"),
                ("load_presliding_Nm", "N·m", "noload"),
                ("relax_tau_ms", "ms", "common"),
                ("relax_k", "N·m/rad", "loaded"),
                ("mesh_damping_Nm_s_per_rad", "N·m·s/rad", "loaded"),
                ("bulk_damping_Nm_s_per_rad", "N·m·s/rad", "common"),
                ("stiffness_mod_depth", "-", "loaded"),
                ("stiffness_phase_rad", "rad", "loaded"),
            ]),
            ("grp_F", [
                ("hm_enable", "0/1", "loaded"),
                ("hm_mu_sym", "-", "common"),
                ("hm_mu_quad", "-", "loaded"),
                ("hm_preload_Nm", "N·m", "common"),
                ("hm_cmp1_freq_hz", "Hz", "loaded"),
                ("hm_cmp1_k", "N·m/rad", "loaded"),
            ]),
            ("grp_G", [
                ("tc_enable", "0/1", "candidate"),
                ("tc_t_ref_C", "°C", "candidate"),
                ("tc_gamma_eta", "K⁻¹", "candidate"),
                ("tc_alpha_kt", "K⁻¹", "candidate"),
            ]),
        ]

        for g_key, items in groups:
            lf = self._reg(ttk.LabelFrame(self.mech_inner, text=self._t(g_key), style="Section.TLabelframe", padding=6), g_key)
            lf.pack(fill="x", padx=2, pady=(0, 6))
            lf.columnconfigure(1, weight=1)
            for r_i, (key, unit, tier) in enumerate(items):
                bg_tag, fg_tag = TIER_STYLE[tier]
                w_tier = self._reg(tk.Label(lf, text=self._t(f"tier_{tier}"), bg=bg_tag, fg=fg_tag, font=(UI_FONT, 7, "bold"), width=9, padx=2), f"tier_{tier}")
                w_lbl = self._reg(tk.Label(lf, text=self._t(f"p_{key}"), bg=C_CARD, fg=C_TEXT, font=(UI_FONT, 8), anchor="w"), f"p_{key}")
                sv = tk.StringVar(value="0")
                ent = tk.Entry(lf, textvariable=sv, font=(MONO_FONT, 9), width=10, relief="solid", bd=1, justify="right")
                w_unit = tk.Label(lf, text=unit, bg=C_CARD, fg=C_MUTED, font=(MONO_FONT, 8), width=7, anchor="e")
                w_tier.grid(row=r_i, column=0, sticky="w", padx=(0, 5), pady=2)
                w_lbl.grid(row=r_i, column=1, sticky="ew", pady=2)
                ent.grid(row=r_i, column=2, sticky="e", padx=4, pady=2)
                w_unit.grid(row=r_i, column=3, sticky="e", pady=2)
                ent.bind("<Return>", lambda _e: self.run_simulation())
                sv.trace_add("write", lambda *_a, k=key: self._on_param_edited(k))
                self.param_vars[key] = sv
                self.param_entries[key] = ent
                self.param_row_widgets.append((tier, (w_tier, w_lbl, ent, w_unit)))

    def _apply_tier_filter(self) -> None:
        chosen = self.tier_filter_var.get()
        for tier, widgets in self.param_row_widgets:
            show = chosen == "all" or tier == chosen
            for w in widgets:
                if show:
                    w.grid()
                else:
                    w.grid_remove()

    def _on_param_edited(self, key: str) -> None:
        if self._loading_preset:
            return
        ent = self.param_entries.get(key)
        if ent is not None and key in self.param_defaults:
            cur = self.param_vars[key].get().strip()
            want_bg = C_MOD_BG if cur != self.param_defaults[key] else "#ffffff"
            if ent.cget("bg") != want_bg:
                ent.configure(bg=want_bg)
        if key in ("k_pos_scale", "k_neg_scale", "k_high_pos_scale", "k_high_neg_scale"):
            self._update_live_stiffness_banner()

    def _update_live_stiffness_banner(self) -> None:
        try:
            s_k1p, s_k1n, s_k2p, s_k2n = self._nom_spring_k
            kp = float(self.param_vars["k_pos_scale"].get())
            kn = float(self.param_vars["k_neg_scale"].get())
            khp = float(self.param_vars["k_high_pos_scale"].get())
            khn = float(self.param_vars["k_high_neg_scale"].get())
            k1p = s_k1p * kp * 1e-3
            k1n = s_k1n * kn * 1e-3
            k2p = s_k2p * kp * khp * 1e-3
            k2n = s_k2n * kn * khn * 1e-3
            self.stiffness_live_var.set(self._t("hint_stiff", k1p=k1p, k1n=k1n, k2p=k2p, k2n=k2n))
        except Exception:
            pass

    # ------------------------------------------------------------------
    # Right Workspace: 7 KPI Cards + Multi-View Matplotlib Canvas
    # ------------------------------------------------------------------
    def _build_right_workspace(self, parent: ttk.Frame) -> None:
        kpi_bar = tk.Frame(parent, bg=C_BG)
        kpi_bar.pack(fill="x", pady=(0, 6))
        self.kpi_cards: list[tuple[tk.StringVar, tk.StringVar, tk.StringVar, tk.Label]] = []
        for idx in range(8):
            kpi_bar.columnconfigure(idx, weight=1)
            card = tk.Frame(kpi_bar, bg=C_CARD, highlightbackground=C_BORDER, highlightthickness=1, padx=8, pady=6)
            card.grid(row=0, column=idx, sticky="nsew", padx=(0 if idx == 0 else 4, 0))
            t_var = tk.StringVar(value=self._t(f"kpi_{idx}"))
            v_var = tk.StringVar(value="--")
            s_var = tk.StringVar(value="--")
            tk.Label(card, textvariable=t_var, bg=C_CARD, fg=C_MUTED, font=(UI_FONT, 8)).pack(anchor="w")
            v_lbl = tk.Label(card, textvariable=v_var, bg=C_CARD, fg=C_TEXT, font=(MONO_FONT, 11, "bold"))
            v_lbl.pack(anchor="w", pady=(2, 1))
            tk.Label(card, textvariable=s_var, bg=C_CARD, fg=C_MUTED, font=(UI_FONT, 8)).pack(anchor="w")
            self.kpi_cards.append((t_var, v_var, s_var, v_lbl))

        self.custom_bar = tk.Frame(parent, bg=C_CARD, highlightbackground=C_BORDER, highlightthickness=1, padx=8, pady=4)
        self._reg(tk.Label(self.custom_bar, text=self._t("lbl_scope_ch"), bg=C_CARD, fg=C_TEXT, font=(UI_FONT, 8, "bold")), "lbl_scope_ch").pack(side="left")
        all_dbg = list(self._all_dbg_fields)
        defaults_c4 = ("theta_l", "omega_l", "iq", "tau_tr_l")
        self.custom_ch_vars = []
        self.custom_ch_combos = []
        for i, d_ch in enumerate(defaults_c4):
            tk.Label(self.custom_bar, text=f"CH{i+1}:", bg=C_CARD, fg=C_MUTED).pack(side="left", padx=(8, 2))
            sv = tk.StringVar(value=d_ch if d_ch in all_dbg else all_dbg[0])
            cb = ttk.Combobox(self.custom_bar, textvariable=sv, values=all_dbg, state="readonly", width=18)
            cb.pack(side="left")
            cb.bind("<<ComboboxSelected>>", lambda _e: self._redraw_plots())
            self.custom_ch_vars.append(sv)
            self.custom_ch_combos.append(cb)

        plot_card = tk.Frame(parent, bg=C_CARD, highlightbackground=C_BORDER, highlightthickness=1)
        plot_card.pack(fill="both", expand=True)

        self.fig = Figure(figsize=(9.6, 6.4), dpi=100, facecolor=C_CARD)
        self.axes = [self.fig.add_subplot(2, 2, i + 1) for i in range(4)]
        self.fig.subplots_adjust(left=0.092, right=0.98, top=0.93, bottom=0.085, wspace=0.23, hspace=0.31)

        self.canvas = FigureCanvasTkAgg(self.fig, master=plot_card)
        _orig_resize = self.canvas.resize

        def _debounced_resize(event: tk.Event) -> None:
            if self._resize_after_id is not None:
                self.win.after_cancel(self._resize_after_id)
            self._resize_after_id = self.win.after(55, lambda e=event: self._finish_canvas_resize(_orig_resize, e))

        tk_wid = self.canvas.get_tk_widget()
        tk_wid.bind("<Configure>", _debounced_resize)

        toolbar_frame = tk.Frame(plot_card, bg=C_CARD)
        toolbar_frame.pack(fill="x", side="bottom")
        self.toolbar = NavigationToolbar2Tk(self.canvas, toolbar_frame, pack_toolbar=False)
        self.toolbar.set_message = lambda _s: None  # Suppress duplicate toolbar reflow on mouse hover
        self.toolbar.update()
        self.toolbar.pack(side="left", padx=6)
        self._reg(
            ttk.Button(toolbar_frame, text=self._t("btn_export_png"), style="Tool.TButton", command=self.export_figure_png),
            "btn_export_png",
        ).pack(side="right", padx=8, pady=2)

        tk_wid.pack(fill="both", expand=True)
        self.canvas.mpl_connect("motion_notify_event", self._on_mouse_move)

    def _finish_canvas_resize(self, orig_resize: Any, event: tk.Event) -> None:
        self._resize_after_id = None
        orig_resize(event)

    def _on_view_mode_changed(self) -> None:
        idx = self.view_cb.current()
        if 0 <= idx < len(VIEW_IDS):
            self._selected_view_id = VIEW_IDS[idx]
        if self._selected_view_id == "scope":
            self.custom_bar.pack(fill="x", pady=(0, 6), before=self.canvas.get_tk_widget().master)
        else:
            self.custom_bar.pack_forget()
        self._redraw_plots()

    def _on_mouse_move(self, event: Any) -> None:
        now = time.perf_counter()
        if event.inaxes is not None and event.xdata is not None and event.ydata is not None:
            if now - self._last_cursor_ts < 0.033:
                return
            self._last_cursor_ts = now
            self._cursor_outside = False
            self.cursor_var.set(self._t("cursor_xy", x=event.xdata, y=event.ydata))
        elif not self._cursor_outside:
            self._cursor_outside = True
            self.cursor_var.set(self._t("cursor_idle"))

    # ------------------------------------------------------------------
    # Preset Loading, Parameter Packing & JSON Import/Export
    # ------------------------------------------------------------------
    def _load_selected_preset(self, *, run_after: bool = False) -> None:
        key = self.preset_var.get()
        pid, model_id, inst_joint = self._preset_by_label[key]
        self._selected_preset_id = pid
        self._populate_from_model_and_joint(model_id, inst_joint)
        if run_after:
            self.run_simulation()

    def _populate_from_model_and_joint(self, model_id: str, inst_joint: dict[str, Any] | None) -> None:
        self.current_model_id = model_id
        p_nom = make_parameters(model_id)
        sp_nom = p_nom.trans.spring
        self._nom_spring_k = (
            float(sp_nom.k1_positive), float(sp_nom.k1_negative),
            float(sp_nom.k2_positive), float(sp_nom.k2_negative),
        )
        bundle = load_parameter_set(model_id)
        ctrl = bundle.controller

        overlay = default_joint_overlay(model_id)
        self.board_servo_regs = None
        if inst_joint is not None:
            for k, v in inst_joint.items():
                overlay[k] = copy.deepcopy(v)
            if "csp_servo" in inst_joint:
                self.board_servo_regs = copy.deepcopy(inst_joint["csp_servo"])
                ctrl = board_controller(ctrl, self.board_servo_regs)
        self.base_joint_overlay = copy.deepcopy(overlay)

        self.servo_vars["position_kp"].set(f"{ctrl.position_kp:g}")
        self.servo_vars["velocity_kp"].set(f"{ctrl.velocity_kp:g}")
        self.servo_vars["velocity_ki"].set(f"{ctrl.velocity_ki:g}")
        self.servo_vars["current_kp"].set(f"{ctrl.current_kp:g}")
        self.servo_vars["current_ki"].set(f"{ctrl.current_ki:g}")

        if self.board_servo_regs and "Velffwfactor" in self.board_servo_regs:
            ff_default = float(self.board_servo_regs["Velffwfactor"]) * 100.0 / 16384.0
            self.servo_vars["use_board_q16"].set(True)
        else:
            ff_default = float(p_nom.filt.FF_pct)
            self.servo_vars["use_board_q16"].set(False)
        self.servo_vars["ff_pct"].set(f"{ff_default:.2f}")
        self.servo_vars["fc_fb"].set(f"{float(p_nom.filt.fc_fb):g}")
        self.servo_vars["zeta_fb"].set(f"{float(p_nom.filt.zeta_fb_pct):g}")
        self.servo_vars["fc_out"].set(f"{float(p_nom.filt.fc_out):g}")
        self.servo_vars["zeta_out"].set(f"{float(p_nom.filt.zeta_out_pct):g}")
        self.servo_vars["iq_max"].set(f"{float(p_nom.lim.IqMax):g}")
        self.servo_vars["u_imax"].set(f"{float(p_nom.lim.uImax):g}")

        rel = overlay.get("transmission_relaxation") or {"tau_s": 0.01, "stiffness_Nm_per_rad": 0.0}
        hm = overlay.get("harmonic_mechanics") or {}
        hm_mq = hm.get("mesh_quadrant_loss") or {}
        hm_cmp = hm.get("compliance_modes") or [{}]
        cmp0 = hm_cmp[0] if len(hm_cmp) > 0 else {}
        if "freq_hz" in cmp0:
            c1_f = float(cmp0["freq_hz"])
        elif cmp0.get("inertance_kg_m2", 0.0) > 0 and cmp0.get("stiffness_Nm_per_rad", 0.0) > 0:
            c1_f = math.sqrt(float(cmp0["stiffness_Nm_per_rad"]) / float(cmp0["inertance_kg_m2"])) / (2.0 * math.pi)
        else:
            c1_f = 12.0

        n_abs = abs(float(p_nom.phys.Nkin))
        if "grease_thixotropic_out_Nm" in overlay and "input_grease_thixotropic_Nm" not in (inst_joint or {}):
            th_old = float(overlay.pop("grease_thixotropic_out_Nm", 0.0))
            kn_old = float(overlay.pop("grease_knee_out_rad_s", 0.40))
            overlay["input_grease_thixotropic_Nm"] = 0.965 * th_old / n_abs
            overlay["input_grease_knee_rad_s"] = kn_old * n_abs
            overlay["output_grease_thixotropic_Nm"] = 0.035 * th_old
            overlay["output_grease_knee_rad_s"] = kn_old
        if "motor_viscosity_scale" in overlay and "input_viscous_scale" not in (inst_joint or {}):
            overlay["input_viscous_scale"] = float(overlay.pop("motor_viscosity_scale"))

        tc_cfg = overlay.get("thermal_compensation_candidate") or {}
        t_ref_val = float(tc_cfg.get("t_ref_C", 27.0))
        self.load_vars["temp_c"].set(f"{t_ref_val:g}")

        ui_map = {
            "current_to_torque_gain_scale": f"{float(overlay.get('current_to_torque_gain_scale', 1.0)):.5f}",
            "rotor_inertia_scale": f"{float(overlay.get('rotor_inertia_scale', 1.0)):.5f}",
            "friction_m_scale": f"{float(overlay.get('friction_m_scale', 1.0)):.5f}",
            "input_grease_thixotropic_Nm": f"{float(overlay.get('input_grease_thixotropic_Nm', 0.0)):.5f}",
            "input_grease_knee_rad_s": f"{float(overlay.get('input_grease_knee_rad_s', 40.0)):.3f}",
            "input_viscous_scale": f"{float(overlay.get('input_viscous_scale', 1.0)):.5f}",
            "friction_l_scale": f"{float(overlay.get('friction_l_scale', 1.0)):.5f}",
            "output_grease_thixotropic_Nm": f"{float(overlay.get('output_grease_thixotropic_Nm', 0.0)):.5f}",
            "output_grease_knee_rad_s": f"{float(overlay.get('output_grease_knee_rad_s', 0.45)):.4f}",
            "output_viscous_Nms_per_rad": f"{float(overlay.get('output_viscous_Nms_per_rad', 0.1)):.5f}",
            "rest_error_amp_urad": f"{float(overlay.get('rest_error_amp_rad', 0.0)) * 1e6:.2f}",
            "rest_error_phase_rad": f"{float(overlay.get('rest_error_phase_rad', 0.0)):.4f}",
            "rest_error_o4_sin_urad": f"{float(overlay.get('rest_error_o4_sin_rad', 0.0)) * 1e6:.2f}",
            "rest_error_o4_cos_urad": f"{float(overlay.get('rest_error_o4_cos_rad', 0.0)) * 1e6:.2f}",
            "k_pos_scale": f"{float(overlay.get('k_pos_scale', 1.0)):.4f}",
            "k_neg_scale": f"{float(overlay.get('k_neg_scale', 1.0)):.4f}",
            "k_high_pos_scale": f"{float(overlay.get('k_high_pos_scale', 1.0)):.4f}",
            "k_high_neg_scale": f"{float(overlay.get('k_high_neg_scale', 1.0)):.4f}",
            "h1_scale": f"{float(overlay.get('h1_scale', 1.0)):.4f}",
            "backlash_arcsec": f"{float(overlay.get('backlash_arcsec', 5.0)):.3f}",
            "hms_scale_ui": "1.000",
            "load_presliding_Nm": f"{float(overlay.get('load_presliding_Nm', 0.0)):.4f}",
            "relax_tau_ms": f"{float(rel.get('tau_s', 0.01)) * 1000.0:.2f}",
            "relax_k": f"{float(rel.get('stiffness_Nm_per_rad', 0.0)):.1f}",
            "mesh_damping_Nm_s_per_rad": f"{float(overlay.get('mesh_damping_Nm_s_per_rad', 0.0)):.2f}",
            "bulk_damping_Nm_s_per_rad": f"{float(overlay.get('bulk_damping_Nm_s_per_rad', 0.0)):.2f}",
            "stiffness_mod_depth": f"{float(overlay.get('stiffness_mod_depth', 0.0)):.4f}",
            "stiffness_phase_rad": f"{float(overlay.get('stiffness_phase_rad', 0.0)):.4f}",
            "hm_enable": "1" if hm.get("enable", False) else "0",
            "hm_mu_sym": f"{float(hm_mq.get('mu_sym', 0.0)):.5f}",
            "hm_mu_quad": f"{float(hm_mq.get('mu_quad', 0.0)):.5f}",
            "hm_preload_Nm": f"{float(hm_mq.get('preload_Nm', 10.0)):.2f}",
            "hm_cmp1_freq_hz": f"{c1_f:.2f}",
            "hm_cmp1_k": f"{float(cmp0.get('stiffness_Nm_per_rad', 0.0)):.2f}",
            "tc_enable": "1" if tc_cfg.get("enable", False) else "0",
            "tc_t_ref_C": f"{t_ref_val:.1f}",
            "tc_gamma_eta": f"{float(tc_cfg.get('gamma_eta_per_K', 0.020)):.5f}",
            "tc_alpha_kt": f"{float(tc_cfg.get('alpha_kt_per_K', -0.0011)):.5f}",
        }
        self.param_defaults = dict(ui_map)
        self._loading_preset = True
        try:
            for k, val_s in ui_map.items():
                self.param_vars[k].set(val_s)
                if self.param_entries[k].cget("bg") != "#ffffff":
                    self.param_entries[k].configure(bg="#ffffff")
        finally:
            self._loading_preset = False

        jm_ref = float(p_nom.phys.Jm) * float(overlay.get("rotor_inertia_scale", 1.0)) * (abs(float(p_nom.phys.Nkin)) ** 2)
        ratio = int(abs(p_nom.phys.N))
        self._last_jm_info = (jm_ref, ratio)
        self.inertia_hint_var.set(self._t("hint_inertia", jm_ref=jm_ref, ratio=ratio))
        self._update_live_stiffness_banner()

    def _collect_joint_overlay(self) -> dict[str, Any]:
        ov = copy.deepcopy(self.base_joint_overlay)
        ov["model_id"] = self.current_model_id

        for legacy_k in ("gear_loss_speed_ratio", "grease_thixotropic_out_Nm", "grease_knee_out_rad_s", "motor_viscosity_scale", "load_viscous_delta_Nms_per_rad"):
            ov.pop(legacy_k, None)

        direct_floats = (
            "current_to_torque_gain_scale", "rotor_inertia_scale",
            "friction_m_scale", "input_grease_thixotropic_Nm", "input_grease_knee_rad_s",
            "input_viscous_scale", "friction_l_scale",
            "output_grease_thixotropic_Nm", "output_grease_knee_rad_s", "output_viscous_Nms_per_rad",
            "rest_error_phase_rad", "k_pos_scale", "k_neg_scale",
            "k_high_pos_scale", "k_high_neg_scale", "h1_scale",
            "backlash_arcsec", "load_presliding_Nm",
            "mesh_damping_Nm_s_per_rad", "bulk_damping_Nm_s_per_rad",
            "stiffness_mod_depth", "stiffness_phase_rad",
        )
        for k in direct_floats:
            ov[k] = float(self.param_vars[k].get())

        ov["rest_error_amp_rad"] = float(self.param_vars["rest_error_amp_urad"].get()) * 1e-6
        ov["rest_error_o4_sin_rad"] = float(self.param_vars["rest_error_o4_sin_urad"].get()) * 1e-6
        ov["rest_error_o4_cos_rad"] = float(self.param_vars["rest_error_o4_cos_urad"].get()) * 1e-6

        hms_mult = max(0.0, float(self.param_vars["hms_scale_ui"].get()))
        if "hms_multi_W_Nm" in ov:
            ov["hms_multi_W_Nm"] = [float(w) * hms_mult for w in ov["hms_multi_W_Nm"]]
        else:
            ov["hms_capacity_scale"] = float(ov.get("hms_capacity_scale", 1.0)) * hms_mult

        ov["transmission_relaxation"] = {
            "tau_s": max(1e-4, float(self.param_vars["relax_tau_ms"].get()) * 1e-3),
            "stiffness_Nm_per_rad": max(0.0, float(self.param_vars["relax_k"].get())),
        }

        hm = copy.deepcopy(ov.get("harmonic_mechanics") or default_joint_overlay(self.current_model_id)["harmonic_mechanics"])
        hm["enable"] = float(self.param_vars["hm_enable"].get()) >= 0.5
        mu_sym = max(0.0, float(self.param_vars["hm_mu_sym"].get()))
        mu_quad = float(np.clip(float(self.param_vars["hm_mu_quad"].get()), -mu_sym, mu_sym))
        mq = dict(hm.get("mesh_quadrant_loss") or {})
        mq.update(
            mu_sym=mu_sym,
            mu_quad=mu_quad,
            preload_Nm=max(0.0, float(self.param_vars["hm_preload_Nm"].get())),
            speed_eps_rad_s=float(mq.get("speed_eps_rad_s", 3.0)),
            power_scale_W=float(mq.get("power_scale_W", 5.0)),
        )
        hm["mesh_quadrant_loss"] = mq
        cmp_list = list(hm.get("compliance_modes") or [{"freq_hz": 12.0, "zeta": 0.45, "stiffness_Nm_per_rad": 0.0}])
        c0 = dict(cmp_list[0])
        c0.pop("inertance_kg_m2", None)
        c0.pop("damping_Nm_s_per_rad", None)
        c0["freq_hz"] = max(0.5, float(self.param_vars["hm_cmp1_freq_hz"].get()))
        c0["zeta"] = float(c0.get("zeta", 0.40))
        c0["stiffness_Nm_per_rad"] = max(0.0, float(self.param_vars["hm_cmp1_k"].get()))
        cmp_list[0] = c0
        hm["compliance_modes"] = cmp_list
        ov["harmonic_mechanics"] = hm
        ov["thermal_compensation_candidate"] = {
            "status": "candidate",
            "enable": float(self.param_vars["tc_enable"].get()) >= 0.5,
            "t_ref_C": float(self.param_vars["tc_t_ref_C"].get()),
            "gamma_eta_per_K": max(0.0, float(self.param_vars["tc_gamma_eta"].get())),
            "alpha_kt_per_K": float(self.param_vars["tc_alpha_kt"].get()),
        }
        return ov

    def reset_to_preset(self) -> None:
        self._load_selected_preset(run_after=True)

    def import_json(self) -> None:
        fp = filedialog.askopenfilename(
            parent=self.win,
            title=self._t("dlg_import_title"),
            filetypes=[(self._t("dlg_json_filter"), "*.json")],
        )
        if not fp:
            return
        try:
            doc = json.loads(Path(fp).read_text(encoding="utf-8-sig"))
            if "joints" in doc and isinstance(doc["joints"], dict):
                first_ax = next(iter(doc["joints"]))
                doc = doc["joints"][first_ax]
            mid = str(doc.get("model_id", self.current_model_id))
            if mid not in self.runnable_models:
                raise ValueError(self._t("err_model_missing", mid=mid, avail=self.runnable_models))
            self._populate_from_model_and_joint(mid, doc)
            self.status_var.set(self._t("status_imported", name=Path(fp).name, mid=mid))
            self.run_simulation()
        except Exception as exc:
            messagebox.showerror(self._t("dlg_import_err"), str(exc), parent=self.win)

    def export_json(self) -> None:
        fp = filedialog.asksaveasfilename(
            parent=self.win,
            title=self._t("dlg_export_title"),
            defaultextension=".json",
            initialfile=f"{self.current_model_id}_calibrated.json",
            filetypes=[(self._t("dlg_json_filter"), "*.json")],
        )
        if not fp:
            return
        try:
            ov = self._collect_joint_overlay()
            ov["csp_servo_ui"] = {
                "PosGain:1": float(self.servo_vars["position_kp"].get()),
                "VelGain:1": float(self.servo_vars["velocity_kp"].get()),
                "VelKi:1": float(self.servo_vars["velocity_ki"].get()),
                "CurrGain": float(self.servo_vars["current_kp"].get()),
                "CurrKi": float(self.servo_vars["current_ki"].get()),
            }
            Path(fp).write_text(json.dumps(ov, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
            self.status_var.set(self._t("status_exported", path=fp))
        except Exception as exc:
            messagebox.showerror(self._t("dlg_export_err"), str(exc), parent=self.win)

    def export_figure_png(self) -> None:
        fp = filedialog.asksaveasfilename(
            parent=self.win,
            title=self._t("dlg_png_title"),
            defaultextension=".png",
            initialfile=f"{self.current_model_id}_response.png",
            filetypes=[(self._t("dlg_png_filter"), "*.png")],
        )
        if fp:
            self.fig.savefig(fp, dpi=180)
            self.status_var.set(self._t("status_png_saved", path=fp))

    # ------------------------------------------------------------------
    # Baseline Pinning & Simulation Execution
    # ------------------------------------------------------------------
    def pin_baseline(self) -> None:
        if self.current_run is None:
            return
        self.baseline_run = {
            **self.current_run,
            "dbg": dict(self.current_run["dbg"]),
            "kpis": dict(self.current_run["kpis"]),
        }
        self.status_var.set(self._t("status_pinned"))
        self._update_kpis()
        self._redraw_plots()

    def clear_baseline(self) -> None:
        self.baseline_run = None
        self.status_var.set(self._t("status_cleared"))
        self._update_kpis()
        self._redraw_plots()

    def run_simulation(self) -> None:
        if self._running:
            return
        try:
            job = self._prepare_simulation_job()
        except Exception as exc:
            messagebox.showerror(self._t("dlg_input_err"), str(exc), parent=self.win)
            return

        self._running = True
        self._run_t0 = time.perf_counter()
        self.btn_run.state(["disabled"])
        if not self._kernel_warm:
            self.status_var.set(self._t("status_compiling", mid=job["model_id"]))
        else:
            self.status_var.set(self._t("status_running", mid=job["model_id"]))
        threading.Thread(target=self._worker_exec, args=(job,), daemon=True).start()
        self.win.after(40, self._poll_worker)

    def _prepare_simulation_job(self) -> dict[str, Any]:
        ctrl_mode = self._selected_mode_id
        wave_kind = self._selected_wave_id
        dur_s = float(self.wave_vars["duration_s"].get())
        w_params = {
            k: (v.get() if isinstance(v, (tk.BooleanVar, tk.StringVar)) else v)
            for k, v in self.wave_vars.items()
        }

        el_j = max(0.0, float(self.load_vars["el_inertia"].get()))
        el_k = max(0.0, float(self.load_vars["el_stiff"].get()))
        el_c = max(0.0, float(self.load_vars["el_damp"].get()))
        cond = OperatingCondition(
            additional_load_inertia_kg_m2=max(0.0, float(self.load_vars["add_inertia"].get())),
            gravity_torque_amplitude_nm=float(self.load_vars["gravity_nm"].get()),
            initial_load_angle_rad=math.radians(float(self.load_vars["init_deg"].get())),
            elastic_load_inertia_kg_m2=el_j,
            elastic_load_stiffness_nm_per_rad=el_k if el_j <= 0.0 else max(el_k, 1.0),
            elastic_load_damping_nm_s_per_rad=el_c,
            temperature_c=float(self.load_vars["temp_c"].get()),
        )
        tau_ext = float(self.load_vars["tau_ext_nm"].get())
        overlay = self._collect_joint_overlay()

        use_q16 = bool(self.servo_vars["use_board_q16"].get()) and (self.board_servo_regs is not None)
        ov_for_make = copy.deepcopy(overlay)
        if not use_q16:
            ov_for_make.pop("csp_servo", None)

        p = make_parameters(self.current_model_id, condition=cond, installed_joint=ov_for_make)
        if use_q16 and self.board_servo_regs is not None:
            apply_board_filters(p, self.board_servo_regs)
        else:
            p.filt.__dict__.pop("velocity_feedback_q16", None)
            p.filt.__dict__.pop("velocity_pi_output_q16", None)
            p.filt.fc_fb = max(5.0, float(self.servo_vars["fc_fb"].get()))
            p.filt.zeta_fb_pct = max(5.0, float(self.servo_vars["zeta_fb"].get()))
            p.filt.fc_out = max(5.0, float(self.servo_vars["fc_out"].get()))
            p.filt.zeta_out_pct = max(5.0, float(self.servo_vars["zeta_out"].get()))
        p.filt.FF_pct = float(self.servo_vars["ff_pct"].get())
        p.lim.IqMax = max(0.1, float(self.servo_vars["iq_max"].get()))
        p.lim.iWmax = p.lim.IqMax
        p.lim.uImax = max(1.0, float(self.servo_vars["u_imax"].get()))

        ctrl = ControllerParameters(
            position_kp=float(self.servo_vars["position_kp"].get()),
            velocity_kp=float(self.servo_vars["velocity_kp"].get()),
            velocity_ki=float(self.servo_vars["velocity_ki"].get()),
            current_kp=float(self.servo_vars["current_kp"].get()),
            current_ki=float(self.servo_vars["current_ki"].get()),
        )
        opti = _controller_vector_for_runtime(ctrl, p, ctrl_mode)
        si_vals = _controller_vector_for_runtime(ctrl, p, 1)
        self._last_pid_si = (float(si_vals[4]), float(si_vals[2]), float(si_vals[0]))
        self.pid_si_hint_var.set(
            self._t("hint_pid_si", kp_t=si_vals[4], kp_w=si_vals[2], kp_i=si_vals[0])
        )

        fs_hz = float(p.sim.Fs)
        t, ref_1d = generate_target_waveform(wave_kind, dur_s, fs_hz, w_params)

        return dict(
            model_id=self.current_model_id,
            preset_label=self.preset_var.get(),
            ctrl_mode=ctrl_mode,
            wave_kind=wave_kind,
            wave_params=w_params,
            t=t,
            ref_1d=ref_1d,
            opti=opti,
            p=p,
            tau_ext=tau_ext,
            add_inertia=float(cond.additional_load_inertia_kg_m2),
        )

    def _worker_exec(self, job: dict[str, Any]) -> None:
        try:
            resp = self._sim_worker.request(
                dict(
                    op="simulate",
                    ref_1d=job["ref_1d"],
                    t=job["t"],
                    opti=job["opti"],
                    p=job["p"],
                    ctrl_mode=job["ctrl_mode"],
                    tau_ext=job["tau_ext"],
                    add_inertia=float(job.get("add_inertia", 0.0)),
                    capture_fields=CAPTURE_SET,
                )
            )
            if not resp.get("ok"):
                self._worker_q.put(("err", resp.get("error", "仿真子进程未知错误")))
                return
            dbg = resp["dbg"]
            wall_ms = float(resp["wall_ms"])
            kpis = compute_engineering_kpis(
                job["t"], job["ref_1d"], dbg, job["ctrl_mode"],
                job["wave_kind"], job["wave_params"], job["p"], wall_ms,
                add_inertia_kg_m2=float(job.get("add_inertia", 0.0)),
                eff=resp.get("eff"),
            )
            self._worker_q.put(("ok", dict(
                model_id=job["model_id"],
                preset_label=job["preset_label"],
                ctrl_mode=job["ctrl_mode"],
                wave_kind=job["wave_kind"],
                t=job["t"],
                ref=job["ref_1d"],
                dbg=dbg,
                kpis=kpis,
                u_imax=float(job["p"].lim.uImax),
                n_kin=float(job["p"].phys.Nkin),
                dbg_fields=resp.get("dbg_fields"),
                job_spec=dict(
                    ref_1d=job["ref_1d"],
                    t=job["t"],
                    opti=job["opti"],
                    p=job["p"],
                    ctrl_mode=job["ctrl_mode"],
                    tau_ext=job["tau_ext"],
                ),
            )))
        except Exception:
            self._worker_q.put(("err", traceback.format_exc()))

    def _update_dbg_field_choices(self, fields: tuple[str, ...] | None) -> None:
        if not fields:
            return
        merged = sorted(fields)
        if merged == self._all_dbg_fields:
            return
        self._all_dbg_fields = merged
        for cb in self.custom_ch_combos:
            cb.configure(values=merged)

    def _poll_worker(self) -> None:
        try:
            status, payload = self._worker_q.get_nowait()
        except queue.Empty:
            if not self._kernel_warm:
                elapsed = time.perf_counter() - self._run_t0
                if elapsed >= 0.4:
                    self.status_var.set(self._t("status_compiling_el", el=elapsed))
            self.win.after(40, self._poll_worker)
            return

        self._running = False
        self.btn_run.state(["!disabled"])
        if status == "err":
            self.status_var.set(self._t("status_err"))
            messagebox.showerror(self._t("dlg_kernel_err"), payload, parent=self.win)
            return

        was_cold = not self._kernel_warm
        self._kernel_warm = True
        self._update_dbg_field_choices(payload.get("dbg_fields"))
        self.current_run = payload
        k = payload["kpis"]
        preset_lbl = self._preset_label_for(self._selected_preset_id)
        if was_cold and k["wall_ms"] > 2000.0:
            self.status_var.set(self._t("status_done_cold", preset=preset_lbl, n=k["n_samples"], sec=k["wall_ms"] / 1000.0))
        else:
            self.status_var.set(self._t("status_done", preset=preset_lbl, n=k["n_samples"], ms=k["wall_ms"]))
        self._update_kpis()
        self._redraw_plots()

    def _request_missing_channels(self, run_ref: dict[str, Any], channels: tuple[str, ...]) -> None:
        if self._fetching_channels or not channels:
            return
        spec = run_ref.get("job_spec")
        if not spec:
            return
        self._fetching_channels = True
        self.status_var.set(self._t("status_fetching", chs=", ".join(channels)))

        def _fetch() -> None:
            try:
                resp = self._sim_worker.request(
                    dict(
                        op="fetch_channels",
                        ref_1d=spec["ref_1d"],
                        t=spec["t"],
                        opti=spec["opti"],
                        p=spec["p"],
                        ctrl_mode=spec["ctrl_mode"],
                        tau_ext=spec["tau_ext"],
                        channels=channels,
                    )
                )
                if resp.get("ok"):
                    self._ch_fetch_q.put(("ok", (run_ref, resp.get("channels", {}))))
                else:
                    self._ch_fetch_q.put(("err", resp.get("error", "fetch_channels failed")))
            except Exception:
                self._ch_fetch_q.put(("err", traceback.format_exc()))

        threading.Thread(target=_fetch, daemon=True).start()
        self.win.after(40, self._poll_channel_fetch)

    def _poll_channel_fetch(self) -> None:
        try:
            status, payload = self._ch_fetch_q.get_nowait()
        except queue.Empty:
            self.win.after(40, self._poll_channel_fetch)
            return
        self._fetching_channels = False
        if status == "err":
            self.status_var.set(self._t("status_fetch_fail"))
            return
        run_ref, ch_map = payload
        if self.current_run is run_ref and ch_map:
            run_ref["dbg"].update(ch_map)
            self.status_var.set(self._t("status_fetched", chs=", ".join(ch_map.keys())))
            self._redraw_plots()

    # ------------------------------------------------------------------
    # KPI Updating & Multi-View Plotting
    # ------------------------------------------------------------------
    def _fmt_delta(self, cur_v: float, key: str, fmt: str = "+.2f") -> str:
        if self.baseline_run is None or self.baseline_run["ctrl_mode"] != self.current_run["ctrl_mode"]:
            return ""
        b_v = self.baseline_run["kpis"].get(key)
        if b_v is None:
            return ""
        return f" (Δ {cur_v - b_v:{fmt}})"

    def _update_kpis(self) -> None:
        if self.current_run is None:
            return
        k = self.current_run["kpis"]
        u = k["unit_main"]

        self.kpi_cards[0][1].set(f"{k['err_rms_main']:.3f} {u}{self._fmt_delta(k['err_rms_main'], 'err_rms_main', '+.3f')}")
        sk = k["sub_err_kind"]
        if sk == "pos":
            sub0 = f"{k['sub_err_val']:.1f} cnt · {k['sub_err_aux']:.1f}\""
        elif sk == "vel":
            sub0 = self._t("kpi_sub_vel", v=k["sub_err_val"])
        else:
            sub0 = self._t("kpi_sub_cur", v=k["sub_err_val"])
        self.kpi_cards[0][2].set(sub0)

        self.kpi_cards[1][1].set(f"{k['err_pk_main']:.3f} {u}{self._fmt_delta(k['err_pk_main'], 'err_pk_main', '+.3f')}")
        self.kpi_cards[1][2].set(self._t("kpi_sub_peak_err"))

        if k["rise_ms"] is not None or k["overshoot_pct"] is not None:
            r_txt = f"{k['rise_ms']:.2f} ms" if k["rise_ms"] is not None else self._t("kpi_not_90")
            ov_txt = f"{k['overshoot_pct']:.1f}%" if k["overshoot_pct"] is not None else "--"
            self.kpi_cards[2][0].set(self._t("kpi_rise_title"))
            self.kpi_cards[2][1].set(f"{r_txt} / {ov_txt}")
            self.kpi_cards[2][2].set(self._t("kpi_rise_sub"))

            st_txt = f"{k['settle_ms']:.2f} ms" if k["settle_ms"] is not None else self._t("kpi_not_settled")
            self.kpi_cards[3][0].set(self._t("kpi_settle_title"))
            self.kpi_cards[3][1].set(st_txt)
            self.kpi_cards[3][2].set(self._t("kpi_settle_sub", v=k["tail_pp"]))
        else:
            self.kpi_cards[2][0].set(self._t("kpi_tail_title"))
            self.kpi_cards[2][1].set(f"{k['tail_pp']:.4g}")
            self.kpi_cards[2][2].set(self._t("kpi_tail_sub"))

            self.kpi_cards[3][0].set(self._t("kpi_tau_rms_title"))
            self.kpi_cards[3][1].set(f"{k['tau_rms']:.2f} N·m")
            self.kpi_cards[3][2].set(self._t("kpi_tau_rms_sub"))

        iq_pct = 100.0 * k["iq_pk"] / max(k["iq_max_lim"], 1e-6)
        self.kpi_cards[4][1].set(f"{k['iq_rms']:.3f} / {k['iq_pk']:.2f} A")
        self.kpi_cards[4][2].set(self._t("kpi_iq_sub", lim=k["iq_max_lim"], pct=iq_pct))

        self.kpi_cards[5][1].set(f"{k['tau_pk']:.2f} N·m")
        self.kpi_cards[5][2].set(self._t("kpi_twist_sub", mrad=k["twist_pk_mrad"], arcsec=k["twist_pk_arcsec"]))

        sat_total = k["cur_clip_ticks"] + k["vsat_ticks"]
        if sat_total > 0:
            self.kpi_cards[6][1].set(self._t("kpi_sat_val", n=sat_total))
            self.kpi_cards[6][3].configure(fg=C_RED)
            self.kpi_cards[6][2].set(self._t("kpi_sat_sub", c=k["cur_clip_ticks"], v=k["vsat_ticks"]))
        else:
            self.kpi_cards[6][1].set(self._t("kpi_nosat_val", r=k["inertia_ratio"]))
            self.kpi_cards[6][3].configure(fg=C_GREEN)
            self.kpi_cards[6][2].set(self._t("kpi_nosat_sub"))

        eta_v = k.get("eta_overall_pct")
        e_in = float(k.get("e_in_elec_j", 0.0))
        e_out = float(k.get("e_out_mech_j", 0.0))
        e_cu = float(k.get("e_cu_loss_j", 0.0))
        if eta_v is None:
            self.kpi_cards[7][1].set("--")
            self.kpi_cards[7][3].configure(fg=C_MUTED)
            self.kpi_cards[7][2].set(self._t("kpi_eta_no_in"))
        elif e_out <= 1e-6:
            self.kpi_cards[7][1].set(f"0.0%{self._fmt_delta(0.0, 'eta_overall_pct', '+.1f')}")
            self.kpi_cards[7][3].configure(fg=C_MUTED)
            self.kpi_cards[7][2].set(self._t("kpi_eta_noload", e_in=e_in))
        else:
            self.kpi_cards[7][1].set(f"{eta_v:.1f}%{self._fmt_delta(eta_v, 'eta_overall_pct', '+.1f')}")
            self.kpi_cards[7][3].configure(fg=C_PRIMARY)
            self.kpi_cards[7][2].set(self._t("kpi_eta_sub", e_out=e_out, e_in=e_in, e_cu=e_cu))

    def _redraw_plots(self) -> None:
        if self.current_run is None:
            return
        cur = self.current_run
        base = self.baseline_run
        t = cur["t"]
        dbg = cur["dbg"]
        mode = cur["ctrl_mode"]
        vmode = self._selected_view_id

        pos_scale = RAD_TO_DEG if self.pos_unit_var.get() == "deg" else 1.0
        pos_u = "deg" if self.pos_unit_var.get() == "deg" else "rad"

        def _env(tx: np.ndarray, yx: np.ndarray, **kw: Any) -> tuple[np.ndarray, np.ndarray, dict[str, Any]]:
            td, yd = _decimate_minmax(tx, yx, max_bins=650)
            return td, yd, kw

        panels: list[dict[str, Any]] = []

        if vmode == "overview":
            if mode == 1:
                y_cur = dbg["theta_l"] * pos_scale
                r_cur = cur["ref"] * pos_scale
                u_lbl = pos_u
                title0 = self._t("plt_pos_title", u=pos_u)
                err_cur = (dbg["theta_l"] - cur["ref"]) * 1e3
                err_u = "mrad"
            elif mode == 2:
                y_cur = dbg["omega_l"]
                r_cur = cur["ref"]
                u_lbl = "rad/s"
                title0 = self._t("plt_vel_title")
                err_cur = y_cur - r_cur
                err_u = "rad/s"
            else:
                y_cur = dbg["iq"]
                r_cur = cur["ref"]
                u_lbl = "A"
                title0 = self._t("plt_cur_title")
                err_cur = y_cur - r_cur
                err_u = "A"

            tr0 = [_env(t, r_cur, color="#0f172a", ls="--", lw=1.1, label=self._t("plt_ref"))]
            if base is not None and base["ctrl_mode"] == mode:
                yb = (
                    base["dbg"]["theta_l"] * pos_scale if mode == 1
                    else (base["dbg"]["omega_l"] if mode == 2 else base["dbg"]["iq"])
                )
                tr0.append(_env(base["t"], yb, color=C_BASE, ls="-.", lw=1.1, label=self._t("plt_base")))
            tr0.append(_env(t, y_cur, color=C_PRIMARY, lw=1.5, label=self._t("plt_cur")))
            panels.append(dict(title=title0, xlabel="", ylabel=u_lbl, hlines=(), traces=tr0))

            tr1 = []
            if base is not None and base["ctrl_mode"] == mode:
                eb = (
                    (base["dbg"]["theta_l"] - base["ref"]) * 1e3
                    if mode == 1
                    else (base["dbg"]["omega_l" if mode == 2 else "iq"] - base["ref"])
                )
                tr1.append(_env(base["t"], eb, color=C_BASE, ls="-.", lw=1.0, label=self._t("plt_base_err")))
            tr1.append(_env(t, err_cur, color="#e11d48", lw=1.25, label=self._t("plt_cur_err")))
            panels.append(dict(title=self._t("plt_err_title", u=err_u), xlabel="", ylabel=err_u, hlines=((0.0, "#94a3b8", 0.8, "-"),), traces=tr1))

            n_kin = float(cur.get("n_kin", 101.0))
            tr2 = [_env(t, dbg["omega_m"] / max(abs(n_kin), 1.0), color="#64748b", lw=1.0, ls="--", label=self._t("plt_wm"))]
            if base is not None:
                tr2.append(_env(base["t"], base["dbg"]["omega_l"], color=C_BASE, ls="-.", lw=1.0, label=self._t("plt_base_wl")))
            tr2.append(_env(t, dbg["omega_l"], color="#0f766e", lw=1.35, label=self._t("plt_wl")))
            panels.append(dict(title=self._t("plt_speed_title"), xlabel=self._t("plt_time_x"), ylabel="rad/s", hlines=(), traces=tr2))

            tr3 = []
            if base is not None:
                tr3.append(_env(base["t"], base["dbg"]["iq"], color=C_BASE, ls="-.", lw=1.0, label=self._t("plt_base_iq")))
            tr3.append(_env(t, dbg["iq"], color="#16a34a", lw=1.35, label=self._t("plt_iq")))
            tr3.append(_env(t, dbg["tau_tr_l"] * 0.1, color="#7c3aed", lw=1.1, alpha=0.85, label=self._t("plt_tau_01")))
            panels.append(dict(title=self._t("plt_iq_tau_title"), xlabel=self._t("plt_time_x"), ylabel="A  /  0.1 N·m", hlines=(), traces=tr3))

        elif vmode == "hysteresis":
            dh_arcsec = dbg["delta_h"] * RAD_TO_ARCSEC
            tau_tr = dbg["tau_tr_l"]

            tr0 = [_env(t, dh_arcsec, color=C_PRIMARY, lw=1.3, label=self._t("plt_dh_cur"))]
            if base is not None:
                tr0.append(_env(base["t"], base["dbg"]["delta_h"] * RAD_TO_ARCSEC, color=C_BASE, ls="-.", lw=1.0, label=self._t("plt_dh_base")))
            panels.append(dict(title=self._t("plt_dh_title"), xlabel="", ylabel="arcsec", hlines=(), traces=tr0))

            tr1 = []
            if base is not None:
                sb_p = max(1, len(base["t"]) // 2400)
                tr1.append((base["dbg"]["delta_h"][::sb_p] * RAD_TO_ARCSEC, base["dbg"]["tau_tr_l"][::sb_p], dict(color=C_BASE, ls="-.", lw=1.0, label=self._t("plt_hys_base"))))
            sp_p = max(1, len(t) // 2400)
            tr1.append((dh_arcsec[::sp_p], tau_tr[::sp_p], dict(color="#7c3aed", lw=1.25, label=self._t("plt_hys_cur"))))
            panels.append(dict(title=self._t("plt_hys_title"), xlabel=self._t("plt_hys_x"), ylabel=self._t("plt_hys_y"), hlines=(), traces=tr1))

            tr2 = [
                _env(t, dbg["tau_tb"], color="#0284c7", lw=1.25, label=self._t("plt_tau_tb")),
                _env(t, dbg["tau_th"], color="#ea580c", lw=1.25, label=self._t("plt_tau_th")),
            ]
            panels.append(dict(title=self._t("plt_tb_th_title"), xlabel=self._t("plt_time_x"), ylabel="N·m", hlines=(), traces=tr2))

            tr3 = [
                _env(t, dbg["tau_f_m"], color="#0f766e", lw=1.25, label=self._t("plt_tfm")),
                _env(t, dbg["tau_f_l"], color="#b45309", lw=1.15, label=self._t("plt_tfl")),
            ]
            panels.append(dict(title=self._t("plt_fric_title"), xlabel=self._t("plt_time_x"), ylabel="N·m", hlines=(), traces=tr3))

        elif vmode == "servo":
            panels.append(dict(
                title=self._t("plt_etheta_title"), xlabel="", ylabel="count", hlines=(),
                traces=[_env(t, dbg["e_theta"] * COUNT_PER_RAD, color="#e11d48", lw=1.25, label=self._t("plt_etheta_lbl"))],
            ))
            panels.append(dict(
                title=self._t("plt_vloop_title"), xlabel="", ylabel="rad/s", hlines=(),
                traces=[
                    _env(t, dbg["omega_ref_m"], color="#0f172a", ls="--", lw=1.0, label=self._t("plt_wref_m")),
                    _env(t, dbg["omega_fb"], color=C_PRIMARY, lw=1.25, label=self._t("plt_wfb")),
                ],
            ))
            panels.append(dict(
                title=self._t("plt_iloop_title"), xlabel=self._t("plt_time_x"), ylabel="A", hlines=(),
                traces=[
                    _env(t, dbg["iq_cmd_preSat"], color="#f59e0b", lw=1.15, ls="--", label=self._t("plt_ipre")),
                    _env(t, dbg["iq_meas"], color="#16a34a", lw=1.25, label=self._t("plt_imeas")),
                ],
            ))
            u_lim = cur["u_imax"]
            panels.append(dict(
                title=self._t("plt_volt_title", lim=u_lim), xlabel=self._t("plt_time_x"), ylabel="V",
                hlines=((u_lim, "#ef4444", 0.8, "--"), (-u_lim, "#ef4444", 0.8, "--")),
                traces=[
                    _env(t, dbg["v_q_unsat"], color="#94a3b8", lw=0.9, ls=":", label=self._t("plt_vunsat")),
                    _env(t, dbg["v_q_sat"], color="#2563eb", lw=1.25, label=self._t("plt_vsat")),
                    _env(t, dbg["v_bemf_true"], color="#dc2626", lw=1.1, label=self._t("plt_vbemf")),
                ],
            ))

        else:
            missing_chs = tuple(dict.fromkeys(sv.get() for sv in self.custom_ch_vars if sv.get() not in dbg))
            if missing_chs:
                self._request_missing_channels(cur, missing_chs)
            for i, sv in enumerate(self.custom_ch_vars):
                ch = sv.get()
                tr_c = []
                if base is not None and ch in base["dbg"]:
                    tr_c.append(_env(base["t"], base["dbg"][ch], color=C_BASE, ls="-.", lw=1.0, label=self._t("plt_scope_base")))
                if ch in dbg:
                    tr_c.append(_env(t, dbg[ch], color=C_PRIMARY, lw=1.35, label=ch))
                    title_c = f"CH{i+1} · {ch}"
                else:
                    tr_c.append((t[:2], np.zeros(2), dict(color=C_PRIMARY, lw=1.0, ls=":", label=self._t("plt_loading"))))
                    title_c = self._t("plt_loading_title", i=i + 1, ch=ch)
                panels.append(dict(title=title_c, xlabel=self._t("plt_time_x") if i >= 2 else "", ylabel="", hlines=(), traces=tr_c))

        schema_key = tuple(
            (p["title"], p["xlabel"], p["ylabel"], p["hlines"], tuple(tr[2]["label"] for tr in p["traces"]))
            for p in panels
        )

        if schema_key == self._plot_schema_key and len(self._plot_lines) == 4:
            for ax, lines, p in zip(self.axes, self._plot_lines, panels):
                for ln, (xd, yd, _) in zip(lines, p["traces"]):
                    ln.set_data(xd, yd)
                ax.relim()
                ax.autoscale_view()
        else:
            leg_kw = dict(loc="upper right", fontsize=8, framealpha=0.84)
            new_lines: list[list[Any]] = []
            for ax, p in zip(self.axes, panels):
                ax.clear()
                ax.set_facecolor("#ffffff")
                ax.spines["top"].set_visible(False)
                ax.spines["right"].set_visible(False)
                ax.tick_params(labelsize=8.5, labelfontfamily="DejaVu Sans")
                ax.grid(True, linestyle="--", alpha=0.28)
                ax.format_coord = lambda _x, _y: ""
                ax_lns = []
                for xd, yd, kw in p["traces"]:
                    (ln,) = ax.plot(xd, yd, **kw)
                    ax_lns.append(ln)
                for y_h, c_h, lw_h, ls_h in p["hlines"]:
                    ax.axhline(y_h, color=c_h, lw=lw_h, ls=ls_h)
                ax.set_title(p["title"], fontsize=10, fontweight="bold")
                if p["xlabel"]:
                    ax.set_xlabel(p["xlabel"])
                if p["ylabel"]:
                    ax.set_ylabel(p["ylabel"])
                ax.legend(**leg_kw)
                new_lines.append(ax_lns)
            self._plot_lines = new_lines
            self._plot_schema_key = schema_key

        self.canvas.draw_idle()


def main() -> None:
    root = tk.Tk()
    wb = ModuleTwinWorkbench(root)

    def _on_close() -> None:
        wb.close()
        root.destroy()

    root.protocol("WM_DELETE_WINDOW", _on_close)
    root.mainloop()
    wb.close()


if __name__ == "__main__":
    main()
