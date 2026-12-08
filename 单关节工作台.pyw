"""Engineering Workbench GUI for the eRob Single-Joint Module Digital Twin (Product Package).

Purpose:
- Serve the production eRob Digital Twin package under the fixed pure-mechanistic 20 kHz / 40 kHz
  closed-loop simulation structure across the three production control modes ONLY:
  1) Position mode (rad), 2) Velocity mode (rad/s), 3) Current mode (A).
- Enable engineers to:
  * Select any runnable catalog model or calibrated installed unit (J1..J6) and import/export JSON parameter sets;
  * Configure target commands (Step, S-curve go-return, Sine, 5-level Staircase, Chirp, Piecewise) and external load/inertia;
  * Tune servo motion-control parameters (PID gains, velocity feedforward, feedback/output filters, current/voltage limits);
  * Edit mechanistic parameter sets grouped with generality/calibration badges (`通用` / `空载标定` / `带载标定`);
  * Pin a baseline run (`锁为对比基线`) for instant A/B waveform overlay and KPI delta comparison across 4 diagnostic views.

Run:
- Standalone from product package: `python 单关节工作台.pyw`
- Embedded inside `打开产品.pyw` Tab 1 (`ModuleTwinWorkbench(parent_frame, host_window=root)`).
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
    "通用": ("#e0f2fe", "#0369a1"),
    "空载标定": ("#dcfce7", "#15803d"),
    "带载标定": ("#ffedd5", "#c2410c"),
    "候选": ("#f3e8ff", "#7e22ce"),
}

# Strictly production control modes ONLY (Position, Velocity, Current)
CONTROL_MODES = {
    "1 · 位置模式 (Position · rad)": 1,
    "2 · 速度模式 (Velocity · rad/s)": 2,
    "3 · 电流模式 (Current · A)": 3,
}

WAVEFORM_KINDS = (
    "阶跃响应 (Step)",
    "S曲线平滑往返 (S-Curve)",
    "正弦跟踪 (Sine)",
    "五级双向阶梯 (Staircase)",
    "线性扫频 (Chirp)",
    "自定义折线 (Piecewise)",
)

VIEW_MODES = (
    "1 · 标准四通道响应总览",
    "2 · 传动弹性与滞回相图",
    "3 · 伺服三环与电压饱和诊断",
    "4 · 自由四通道示波器",
)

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

    if kind.startswith("阶跃"):
        t_step = float(params.get("t_step", 0.05))
        ref = np.where(t >= t_step, offset + amp, offset)
    elif kind.startswith("S曲线"):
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
    elif kind.startswith("正弦"):
        freq = max(0.05, float(params.get("freq_hz", 2.0)))
        fade = _smoothstep5(t / min(0.08, 0.25 * dur))
        ref = offset + amp * fade * np.sin(2.0 * math.pi * freq * t)
    elif kind.startswith("五级"):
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
    elif kind.startswith("线性扫频"):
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
        sub_err = f"{err_rms_cnt:.1f} cnt · {err_rms_main * RAD_TO_ARCSEC * 1e-3:.1f}\""
    elif ctrl_mode == 2:
        actual = dbg["omega_l"]
        err = actual - ref
        unit_main = "rad/s"
        err_rms_main = float(np.sqrt(np.mean(err ** 2)))
        err_pk_main = float(np.max(np.abs(err)))
        sub_err = f"峰值速度 {float(np.max(np.abs(actual))):.3f} rad/s"
    else:
        actual = dbg["iq"]
        err = actual - ref
        unit_main = "A"
        err_rms_main = float(np.sqrt(np.mean(err ** 2)))
        err_pk_main = float(np.max(np.abs(err)))
        sub_err = f"反馈 RMS {float(np.sqrt(np.mean(dbg['iq_meas'] ** 2))):.3f} A"

    rise_ms = None
    overshoot_pct = None
    settle_ms = None
    tail_pp = float(np.ptp(actual[int(0.85 * len(t)) :]))

    if wave_kind.startswith("阶跃"):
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
        sub_err=sub_err,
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

    def __init__(self, parent: tk.Misc, *, host_window: tk.Tk | None = None, auto_run: bool = True) -> None:
        self.parent = parent
        if isinstance(parent, tk.Tk):
            self.win = parent
            self.win.title("eRob 关节模组数字孪生工程台 · 位置 / 速度 / 电流三模式闭环")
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

        self.presets: dict[str, tuple[str, dict[str, Any] | None]] = {}
        for mid in self.runnable_models:
            disp = load_parameter_set(mid).display_name
            self.presets[f"标准型号 · {mid} ({disp})"] = (mid, None)
        for ax_name, j_cfg in self.installed_doc.get("joints", {}).items():
            mid = j_cfg.get("model_id", "")
            if mid in self.runnable_models:
                self.presets[f"实机标定轴 · {ax_name} ({mid})"] = (mid, copy.deepcopy(j_cfg))

        default_preset = next(
            (k for k in self.presets if "J1 " in k or "J1" in k),
            next(iter(self.presets)),
        )

        self.current_model_id: str = self.presets[default_preset][0]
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

        self._build_top_bar(default_preset)
        self._build_main_panes()
        self._build_status_bar()

        self.win.bind("<F5>", lambda _e: self.run_simulation())
        self._load_selected_preset(run_after=False)
        self._sim_worker.prestart()
        if auto_run:
            self.win.after(40, self.run_simulation)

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

    def _build_top_bar(self, default_preset: str) -> None:
        bar = tk.Frame(self.container, bg=C_CARD, highlightbackground=C_BORDER, highlightthickness=1, padx=12, pady=8)
        bar.pack(fill="x", side="top")

        tk.Label(bar, text="预设型号 / 标定轴：", bg=C_CARD, fg=C_TEXT, font=(UI_FONT, 9, "bold")).pack(side="left")
        self.preset_var = tk.StringVar(value=default_preset)
        cb = ttk.Combobox(bar, textvariable=self.preset_var, values=tuple(self.presets), state="readonly", width=34)
        cb.pack(side="left", padx=(4, 12))
        cb.bind("<<ComboboxSelected>>", lambda _e: self._load_selected_preset(run_after=True))

        self.btn_run = ttk.Button(bar, text="▶ 运行仿真 (F5)", style="Primary.TButton", command=self.run_simulation)
        self.btn_run.pack(side="left", padx=(0, 8))

        ttk.Button(bar, text="📌 锁为对比基线", style="Tool.TButton", command=self.pin_baseline).pack(side="left", padx=3)
        ttk.Button(bar, text="✕ 清除基线", style="Tool.TButton", command=self.clear_baseline).pack(side="left", padx=3)

        ttk.Separator(bar, orient="vertical").pack(side="left", fill="y", padx=8, pady=2)

        ttk.Button(bar, text="↺ 恢复初值", style="Tool.TButton", command=self.reset_to_preset).pack(side="left", padx=3)
        ttk.Button(bar, text="📂 导入参数JSON", style="Tool.TButton", command=self.import_json).pack(side="left", padx=3)
        ttk.Button(bar, text="💾 导出参数JSON", style="Tool.TButton", command=self.export_json).pack(side="left", padx=3)

        self.pos_unit_var = tk.StringVar(value="rad")
        unit_cb = ttk.Combobox(bar, textvariable=self.pos_unit_var, values=("rad", "deg"), state="readonly", width=6)
        unit_cb.pack(side="right", padx=(4, 0))
        unit_cb.bind("<<ComboboxSelected>>", lambda _e: self._redraw_plots())
        tk.Label(bar, text="角度显示：", bg=C_CARD, fg=C_MUTED, font=(UI_FONT, 9)).pack(side="right")

        self.view_var = tk.StringVar(value=VIEW_MODES[0])
        view_cb = ttk.Combobox(bar, textvariable=self.view_var, values=VIEW_MODES, state="readonly", width=25)
        view_cb.pack(side="right", padx=(4, 12))
        view_cb.bind("<<ComboboxSelected>>", lambda _e: self._on_view_mode_changed())
        tk.Label(bar, text="图表视图：", bg=C_CARD, fg=C_TEXT, font=(UI_FONT, 9, "bold")).pack(side="right")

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
        self.nb.add(tab_cmd, text=" 1. 目标指令与负载 ")
        self.nb.add(tab_srv, text=" 2. 伺服运动控制 ")
        self.nb.add(tab_mech, text=" 3. 机理参数集 ")

        self._build_command_tab(tab_cmd)
        self._build_servo_tab(tab_srv)
        self._build_mechanistic_tab(tab_mech)
        self._build_right_workspace(right_wrap)

    def _build_status_bar(self) -> None:
        sbar = tk.Frame(self.container, bg="#e2e8f0", padx=12, pady=4)
        sbar.pack(fill="x", side="bottom")
        self.status_var = tk.StringVar(value="就绪 · 量产三模式（位置 / 速度 / 电流）纯物理机理 20 kHz 伺服 / 40 kHz 传动闭环")
        self.cursor_var = tk.StringVar(value="游标: --")
        tk.Label(sbar, textvariable=self.status_var, bg="#e2e8f0", fg=C_TEXT, font=(UI_FONT, 8)).pack(side="left")
        tk.Label(sbar, textvariable=self.cursor_var, bg="#e2e8f0", fg=C_MUTED, font=(MONO_FONT, 8)).pack(side="right")

    # ------------------------------------------------------------------
    # Tab 1: Target Command & Operating Load (Position / Velocity / Current)
    # ------------------------------------------------------------------
    def _build_command_tab(self, parent: tk.Frame) -> None:
        sec_mode = ttk.LabelFrame(parent, text="控制模式与目标指令（量产位置 / 速度 / 电流三模式）", style="Section.TLabelframe", padding=8)
        sec_mode.pack(fill="x", pady=(0, 8))
        sec_mode.columnconfigure(1, weight=1)

        tk.Label(sec_mode, text="控制模式", bg=C_CARD, fg=C_TEXT).grid(row=0, column=0, sticky="w", pady=3)
        self.ctrl_mode_var = tk.StringVar(value=next(iter(CONTROL_MODES)))
        cb_m = ttk.Combobox(sec_mode, textvariable=self.ctrl_mode_var, values=tuple(CONTROL_MODES), state="readonly")
        cb_m.grid(row=0, column=1, sticky="ew", padx=(8, 0), pady=3)
        cb_m.bind("<<ComboboxSelected>>", lambda _e: self._refresh_command_unit_hints())

        tk.Label(sec_mode, text="指令波形", bg=C_CARD, fg=C_TEXT).grid(row=1, column=0, sticky="w", pady=3)
        self.wave_kind_var = tk.StringVar(value=WAVEFORM_KINDS[0])
        cb_w = ttk.Combobox(sec_mode, textvariable=self.wave_kind_var, values=WAVEFORM_KINDS, state="readonly")
        cb_w.grid(row=1, column=1, sticky="ew", padx=(8, 0), pady=3)
        cb_w.bind("<<ComboboxSelected>>", lambda _e: self._rebuild_wave_param_fields())

        self.cmd_unit_hint = tk.StringVar(value="当前目标单位：输出轴位置 rad（例：0.10 rad ≈ 5.73° ≈ 8,344 count）")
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
        tk.Label(q_frame, text="典型工况：", bg=C_CARD, fg=C_MUTED, font=(UI_FONT, 8)).pack(side="left")
        for lbl, fn in (
            ("小阶跃测PID", self._preset_small_step),
            ("正反S往返看换向", self._preset_scurve_reversal),
            ("五级阶梯看流变", self._preset_staircase),
            ("1~25Hz扫频看谐振", self._preset_chirp),
        ):
            ttk.Button(q_frame, text=lbl, style="Tool.TButton", command=fn).pack(side="left", padx=2)

        sec_load = ttk.LabelFrame(parent, text="外部负载与运行工况（Operating Condition）", style="Section.TLabelframe", padding=8)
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
            ("恒定外载阻力矩 τ_ext (N·m)", "tau_ext_nm"),
            ("重力摆幅力矩 τ_grav·sin(θ) (N·m)", "gravity_nm"),
            ("附加刚性负载惯量 J_add (kg·m²)", "add_inertia"),
            ("初始输出轴角度 θ_l0 (deg)", "init_deg"),
            ("模组运行温度 PwrTemp (°C)", "temp_c"),
        )
        for r_i, (lbl, k) in enumerate(load_rows):
            tk.Label(sec_load, text=lbl, bg=C_CARD, fg=C_TEXT).grid(row=r_i, column=0, sticky="w", pady=3)
            ent = tk.Entry(sec_load, textvariable=self.load_vars[k], font=(MONO_FONT, 9), relief="solid", bd=1, width=14)
            ent.grid(row=r_i, column=1, sticky="e", pady=3)
            ent.bind("<Return>", lambda _e: self.run_simulation())

        self.inertia_hint_var = tk.StringVar(value="转子折算惯量 Jm·Nkin²: -- kg·m²")
        tk.Label(sec_load, textvariable=self.inertia_hint_var, bg=C_CARD, fg=C_MUTED, font=(UI_FONT, 8)).grid(
            row=len(load_rows), column=0, columnspan=2, sticky="w", pady=(4, 0)
        )

        sec_el = ttk.LabelFrame(parent, text="可选弹性连接外载（J_fix = 0 时不启用）", style="Section.TLabelframe", padding=8)
        sec_el.pack(fill="x")
        sec_el.columnconfigure(1, weight=1)
        for r_i, (lbl, k) in enumerate((
            ("弹性连接负载惯量 J_fix (kg·m²)", "el_inertia"),
            ("弹性连接刚度 K_fix (N·m/rad)", "el_stiff"),
            ("弹性连接阻尼 C_fix (N·m·s/rad)", "el_damp"),
        )):
            tk.Label(sec_el, text=lbl, bg=C_CARD, fg=C_TEXT).grid(row=r_i, column=0, sticky="w", pady=2)
            ent = tk.Entry(sec_el, textvariable=self.load_vars[k], font=(MONO_FONT, 9), relief="solid", bd=1, width=14)
            ent.grid(row=r_i, column=1, sticky="e", pady=2)
            ent.bind("<Return>", lambda _e: self.run_simulation())

    def _rebuild_wave_param_fields(self) -> None:
        for w in self.wave_fields_frame.winfo_children():
            w.destroy()
        self.wave_fields_frame.columnconfigure(1, weight=1)
        kind = self.wave_kind_var.get()

        fields: list[tuple[str, str]] = [("仿真总时长 T (s)", "duration_s")]
        if kind.startswith("阶跃"):
            fields += [("目标阶跃幅值", "amp"), ("起始偏置", "offset"), ("阶跃触发时刻 t_step (s)", "t_step")]
        elif kind.startswith("S曲线"):
            fields += [("往返行程幅值", "amp"), ("起始偏置", "offset"), ("加减速时间 t_ramp (s)", "t_ramp"), ("峰值保持时间 t_hold (s)", "t_hold")]
        elif kind.startswith("正弦"):
            fields += [("正弦幅值", "amp"), ("频率 f (Hz)", "freq_hz"), ("均值偏置", "offset")]
        elif kind.startswith("五级"):
            fields += [("最高档幅值", "amp"), ("均值偏置", "offset")]
        elif kind.startswith("线性扫频"):
            fields += [("扫频幅值", "amp"), ("起始频率 f0 (Hz)", "f0_hz"), ("终止频率 f1 (Hz)", "f1_hz")]
        else:
            fields += [("折线节点 (t:val, ...)", "piecewise")]

        for r_i, (lbl, key) in enumerate(fields):
            tk.Label(self.wave_fields_frame, text=lbl, bg=C_CARD, fg=C_TEXT).grid(row=r_i, column=0, sticky="w", pady=2)
            w_width = 24 if key == "piecewise" else 14
            ent = tk.Entry(self.wave_fields_frame, textvariable=self.wave_vars[key], font=(MONO_FONT, 9), relief="solid", bd=1, width=w_width)
            ent.grid(row=r_i, column=1, sticky="e", pady=2)
            ent.bind("<Return>", lambda _e: self.run_simulation())

        if kind.startswith("五级"):
            ttk.Checkbutton(
                self.wave_fields_frame, text="每档执行正反双向对称往返", variable=self.wave_vars["bidirectional"]
            ).grid(row=len(fields), column=0, columnspan=2, sticky="w", pady=2)

    def _refresh_command_unit_hints(self) -> None:
        m = CONTROL_MODES[self.ctrl_mode_var.get()]
        hints = {
            1: "当前目标单位：输出轴位置 rad（例：0.10 rad ≈ 5.73° ≈ 8,344 count）",
            2: "当前目标单位：输出轴角速度 rad/s（例：1.0 rad/s ≈ 9.55 rpm）",
            3: "当前目标单位：电机 q 轴电流 (A)",
        }
        self.cmd_unit_hint.set(hints[m])

    def _preset_small_step(self) -> None:
        self.ctrl_mode_var.set(next(iter(CONTROL_MODES)))
        self.wave_kind_var.set(WAVEFORM_KINDS[0])
        self.wave_vars["duration_s"].set("0.40")
        self.wave_vars["amp"].set("0.05")
        self.wave_vars["offset"].set("0.00")
        self.wave_vars["t_step"].set("0.04")
        self._refresh_command_unit_hints()
        self._rebuild_wave_param_fields()
        self.run_simulation()

    def _preset_scurve_reversal(self) -> None:
        self.ctrl_mode_var.set(next(iter(CONTROL_MODES)))
        self.wave_kind_var.set(WAVEFORM_KINDS[1])
        self.wave_vars["duration_s"].set("0.80")
        self.wave_vars["amp"].set("0.15")
        self.wave_vars["offset"].set("0.00")
        self.wave_vars["t_ramp"].set("0.15")
        self.wave_vars["t_hold"].set("0.20")
        self._refresh_command_unit_hints()
        self._rebuild_wave_param_fields()
        self.run_simulation()

    def _preset_staircase(self) -> None:
        self.ctrl_mode_var.set(next(iter(CONTROL_MODES)))
        self.wave_kind_var.set(WAVEFORM_KINDS[3])
        self.wave_vars["duration_s"].set("3.00")
        self.wave_vars["amp"].set("0.18")
        self.wave_vars["bidirectional"].set(True)
        self._refresh_command_unit_hints()
        self._rebuild_wave_param_fields()
        self.run_simulation()

    def _preset_chirp(self) -> None:
        self.ctrl_mode_var.set(next(iter(CONTROL_MODES)))
        self.wave_kind_var.set(WAVEFORM_KINDS[4])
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
        sec_pid = ttk.LabelFrame(parent, text="三环 PID 控制器增益（上位机/寄存器原生单位）", style="Section.TLabelframe", padding=8)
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
            ("位置环比例 PosGain (Kp_pos)", "position_kp"),
            ("速度环比例 VelGain (Kp_vel)", "velocity_kp"),
            ("速度环积分 VelKi (Ki_vel)", "velocity_ki"),
            ("电流环比例 CurrGain (Kp_cur)", "current_kp"),
            ("电流环积分 CurrKi (Ki_cur)", "current_ki"),
        )
        for r_i, (lbl, k) in enumerate(pid_rows):
            tk.Label(sec_pid, text=lbl, bg=C_CARD, fg=C_TEXT).grid(row=r_i, column=0, sticky="w", pady=3)
            ent = tk.Entry(sec_pid, textvariable=self.servo_vars[k], font=(MONO_FONT, 9), relief="solid", bd=1, width=14)
            ent.grid(row=r_i, column=1, sticky="e", pady=3)
            ent.bind("<Return>", lambda _e: self.run_simulation())

        self.pid_si_hint_var = tk.StringVar(value="")
        tk.Label(sec_pid, textvariable=self.pid_si_hint_var, bg=C_CARD, fg=C_MUTED, font=(MONO_FONT, 8), justify="left").grid(
            row=len(pid_rows), column=0, columnspan=2, sticky="w", pady=(4, 0)
        )

        sec_flt = ttk.LabelFrame(parent, text="前馈、二阶低通滤波与电气限幅", style="Section.TLabelframe", padding=8)
        sec_flt.pack(fill="x", pady=(0, 8))
        sec_flt.columnconfigure(1, weight=1)

        self.chk_board_q16 = ttk.Checkbutton(
            sec_flt,
            text="使用装机实读板端 Q16 二阶滤波器（取消勾选则按下方频率参数重算）",
            variable=self.servo_vars["use_board_q16"],
        )
        self.chk_board_q16.grid(row=0, column=0, columnspan=2, sticky="w", pady=(0, 6))

        flt_rows = (
            ("速度前馈比例 FF_pct (%)", "ff_pct"),
            ("速度反馈低通截止频率 fc_fb (Hz)", "fc_fb"),
            ("速度反馈低通阻尼比 ζ_fb (%)", "zeta_fb"),
            ("速度PI输出低通频率 fc_out (Hz)", "fc_out"),
            ("速度PI输出低通阻尼比 ζ_out (%)", "zeta_out"),
            ("q 轴电流限幅 IqMax (A)", "iq_max"),
            ("电压矢量限幅 uImax (V)", "u_imax"),
        )
        for r_i, (lbl, k) in enumerate(flt_rows, start=1):
            tk.Label(sec_flt, text=lbl, bg=C_CARD, fg=C_TEXT).grid(row=r_i, column=0, sticky="w", pady=2)
            ent = tk.Entry(sec_flt, textvariable=self.servo_vars[k], font=(MONO_FONT, 9), relief="solid", bd=1, width=14)
            ent.grid(row=r_i, column=1, sticky="e", pady=2)
            ent.bind("<Return>", lambda _e: self.run_simulation())

    # ------------------------------------------------------------------
    # Tab 3: Mechanistic Parameter Set (Grouped + 4-Tier Badges)
    # ------------------------------------------------------------------
    def _build_mechanistic_tab(self, parent: tk.Frame) -> None:
        fbar = tk.Frame(parent, bg=C_CARD, pady=4)
        fbar.pack(fill="x")
        tk.Label(fbar, text="参数筛选：", bg=C_CARD, fg=C_TEXT, font=(UI_FONT, 8, "bold")).pack(side="left")
        self.tier_filter_var = tk.StringVar(value="全部")
        for opt in ("全部", "通用", "空载标定", "带载标定", "候选"):
            ttk.Radiobutton(
                fbar, text=opt, value=opt, variable=self.tier_filter_var, command=self._apply_tier_filter
            ).pack(side="left", padx=3)

        self.stiffness_live_var = tk.StringVar(value="等效主刚度: -- kN·m/rad")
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
            ("A. 电磁转矩与转子惯量", [
                ("current_to_torque_gain_scale", "有效转矩常数倍率 Kt_scale", "-", "通用"),
                ("rotor_inertia_scale", "转子惯量倍率 Jm_scale", "-", "空载标定"),
            ]),
            ("B. 双端摩擦与谐波脂流变（高速输入端 + 低速输出端）", [
                ("friction_m_scale", "高速输入端库仑干摩擦倍率", "-", "空载标定"),
                ("input_grease_thixotropic_Nm", "高速输入端油脂触变阻力", "N·m", "空载标定"),
                ("input_grease_knee_rad_s", "高速输入端剪切稀化拐点", "rad/s", "通用"),
                ("input_viscous_scale", "高速输入端基础油黏性倍率 Bm", "-", "通用"),
                ("friction_l_scale", "低速输出端库仑干摩擦倍率", "-", "空载标定"),
                ("output_grease_thixotropic_Nm", "低速输出端油脂触变阻力", "N·m", "空载标定"),
                ("output_grease_knee_rad_s", "低速输出端剪切稀化拐点", "rad/s", "通用"),
                ("output_viscous_Nms_per_rad", "低速输出端黏性阻尼 Bl", "N·m·s/rad", "空载标定"),
            ]),
            ("C. 波发生器 O2/O4 运动学传递误差（空载慢速可测）", [
                ("rest_error_amp_urad", "O2 二倍频传递误差幅值", "μrad", "空载标定"),
                ("rest_error_phase_rad", "O2 二倍频传递误差相位", "rad", "空载标定"),
                ("rest_error_o4_sin_urad", "O4 四倍频正弦分量", "μrad", "空载标定"),
                ("rest_error_o4_cos_urad", "O4 四倍频余弦分量", "μrad", "空载标定"),
            ]),
            ("D. 分层传动扭转刚度与齿隙（主刚度通用 / 起始刚度带载特异）", [
                ("k_pos_scale", "正向起始刚度倍率 k_pos", "-", "带载标定"),
                ("k_neg_scale", "负向起始刚度倍率 k_neg", "-", "带载标定"),
                ("k_high_pos_scale", "正向中高载主刚度倍率", "-", "通用"),
                ("k_high_neg_scale", "负向中高载主刚度倍率", "-", "通用"),
                ("h1_scale", "软啮合转折点倍率 h1", "-", "带载标定"),
                ("backlash_arcsec", "输出端等效总齿隙", "arcsec", "空载标定"),
            ]),
            ("E. 预滑移滞回、黏弹松弛与高频阻尼", [
                ("hms_scale_ui", "多尺度 HMS 滞回整体倍率", "-", "带载标定"),
                ("load_presliding_Nm", "输出端微幅预滑移容量", "N·m", "空载标定"),
                ("relax_tau_ms", "主黏弹松弛时间常数 τ0", "ms", "通用"),
                ("relax_k", "主黏弹松弛支路刚度 K0", "N·m/rad", "带载标定"),
                ("mesh_damping_Nm_s_per_rad", "受载齿面啮合阻尼", "N·m·s/rad", "带载标定"),
                ("bulk_damping_Nm_s_per_rad", "柔轮体黏性阻尼", "N·m·s/rad", "通用"),
                ("stiffness_mod_depth", "啮合刚度二倍频调制深度", "-", "带载标定"),
                ("stiffness_phase_rad", "啮合刚度调制相位", "rad", "带载标定"),
            ]),
            ("F. 扩展谐波本构（唯一受载齿面摩擦 & 内部动态柔度）", [
                ("hm_enable", "启用扩展本构 (1=开, 0=关)", "0/1", "带载标定"),
                ("hm_mu_sym", "四象限对称啮合摩擦系数", "-", "通用"),
                ("hm_mu_quad", "驱动/制动四象限非对称系数", "-", "带载标定"),
                ("hm_preload_Nm", "齿面等效法向预紧力矩", "N·m", "通用"),
                ("hm_cmp1_freq_hz", "内部动态柔度模态1频率", "Hz", "带载标定"),
                ("hm_cmp1_k", "内部动态柔度模态1刚度", "N·m/rad", "带载标定"),
            ]),
            ("G. 温度流变修正（候选 · 单机独立不强制同型号共用）", [
                ("tc_enable", "启用温度修正候选 (1=开, 0=关)", "0/1", "候选"),
                ("tc_t_ref_C", "单机标定参考温度 T_ref", "°C", "候选"),
                ("tc_gamma_eta", "单机油脂黏温指数 γ_η", "K⁻¹", "候选"),
                ("tc_alpha_kt", "永磁转矩温漂系数 α_Kt", "K⁻¹", "候选"),
            ]),
        ]

        for g_title, items in groups:
            lf = ttk.LabelFrame(self.mech_inner, text=g_title, style="Section.TLabelframe", padding=6)
            lf.pack(fill="x", padx=2, pady=(0, 6))
            lf.columnconfigure(1, weight=1)
            for r_i, (key, label, unit, tier) in enumerate(items):
                bg_tag, fg_tag = TIER_STYLE[tier]
                w_tier = tk.Label(lf, text=tier, bg=bg_tag, fg=fg_tag, font=(UI_FONT, 7, "bold"), width=7, padx=2)
                w_lbl = tk.Label(lf, text=label, bg=C_CARD, fg=C_TEXT, font=(UI_FONT, 8), anchor="w")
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
            show = chosen == "全部" or tier == chosen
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
            self.stiffness_live_var.set(
                f"当前刚度: 起始 K1(+/-)={k1p:.1f}/{k1n:.1f} · 主刚度 K2(+/-)={k2p:.1f}/{k2n:.1f} kN·m/rad"
            )
        except Exception:
            pass

    # ------------------------------------------------------------------
    # Right Workspace: 7 KPI Cards + Multi-View Matplotlib Canvas
    # ------------------------------------------------------------------
    def _build_right_workspace(self, parent: ttk.Frame) -> None:
        kpi_bar = tk.Frame(parent, bg=C_BG)
        kpi_bar.pack(fill="x", pady=(0, 6))
        self.kpi_cards: list[tuple[tk.StringVar, tk.StringVar, tk.StringVar, tk.Label]] = []
        titles = (
            "跟踪误差 RMS",
            "最大跟踪误差 Peak",
            "动态响应 (上升 / 超调)",
            "调节时间 / 末段 P-P",
            "q 轴电流 RMS / 峰值",
            "传动扭矩峰值 / 扭转角",
            "惯量比 & 饱和诊断",
            "机电效率 η (电→机)",
        )
        for idx, title in enumerate(titles):
            kpi_bar.columnconfigure(idx, weight=1)
            card = tk.Frame(kpi_bar, bg=C_CARD, highlightbackground=C_BORDER, highlightthickness=1, padx=8, pady=6)
            card.grid(row=0, column=idx, sticky="nsew", padx=(0 if idx == 0 else 4, 0))
            t_var = tk.StringVar(value=title)
            v_var = tk.StringVar(value="--")
            s_var = tk.StringVar(value="--")
            tk.Label(card, textvariable=t_var, bg=C_CARD, fg=C_MUTED, font=(UI_FONT, 8)).pack(anchor="w")
            v_lbl = tk.Label(card, textvariable=v_var, bg=C_CARD, fg=C_TEXT, font=(MONO_FONT, 11, "bold"))
            v_lbl.pack(anchor="w", pady=(2, 1))
            tk.Label(card, textvariable=s_var, bg=C_CARD, fg=C_MUTED, font=(UI_FONT, 8)).pack(anchor="w")
            self.kpi_cards.append((t_var, v_var, s_var, v_lbl))

        self.custom_bar = tk.Frame(parent, bg=C_CARD, highlightbackground=C_BORDER, highlightthickness=1, padx=8, pady=4)
        tk.Label(self.custom_bar, text="自由示波通道：", bg=C_CARD, fg=C_TEXT, font=(UI_FONT, 8, "bold")).pack(side="left")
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
        ttk.Button(toolbar_frame, text="📷 导出当前曲线 PNG", style="Tool.TButton", command=self.export_figure_png).pack(
            side="right", padx=8, pady=2
        )

        tk_wid.pack(fill="both", expand=True)
        self.canvas.mpl_connect("motion_notify_event", self._on_mouse_move)

    def _finish_canvas_resize(self, orig_resize: Any, event: tk.Event) -> None:
        self._resize_after_id = None
        orig_resize(event)

    def _on_view_mode_changed(self) -> None:
        if self.view_var.get().startswith("4"):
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
            self.cursor_var.set(f"游标: x = {event.xdata:.4f}   y = {event.ydata:.5g}")
        elif not self._cursor_outside:
            self._cursor_outside = True
            self.cursor_var.set("游标: --")

    # ------------------------------------------------------------------
    # Preset Loading, Parameter Packing & JSON Import/Export
    # ------------------------------------------------------------------
    def _load_selected_preset(self, *, run_after: bool = False) -> None:
        key = self.preset_var.get()
        model_id, inst_joint = self.presets[key]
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
        self.inertia_hint_var.set(f"当前转子输出等效惯量 Jm·Nkin² = {jm_ref:.4f} kg·m²（速比 {int(abs(p_nom.phys.N))}）")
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
            title="选择单关节参数 JSON（或装机六轴 installed_axes.json）",
            filetypes=[("JSON 参数文件", "*.json")],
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
                raise ValueError(f"型号 {mid!r} 缺少基础仿真参数，当前可运行型号: {self.runnable_models}")
            self._populate_from_model_and_joint(mid, doc)
            self.status_var.set(f"已导入参数集：{Path(fp).name} ({mid})")
            self.run_simulation()
        except Exception as exc:
            messagebox.showerror("导入失败", str(exc), parent=self.win)

    def export_json(self) -> None:
        fp = filedialog.asksaveasfilename(
            parent=self.win,
            title="保存当前单关节参数集 JSON",
            defaultextension=".json",
            initialfile=f"{self.current_model_id}_calibrated.json",
            filetypes=[("JSON 参数文件", "*.json")],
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
            self.status_var.set(f"参数集已保存至：{fp}")
        except Exception as exc:
            messagebox.showerror("导出失败", str(exc), parent=self.win)

    def export_figure_png(self) -> None:
        fp = filedialog.asksaveasfilename(
            parent=self.win,
            title="导出当前仿真响应图 PNG",
            defaultextension=".png",
            initialfile=f"{self.current_model_id}_response.png",
            filetypes=[("PNG 图片", "*.png")],
        )
        if fp:
            self.fig.savefig(fp, dpi=180)
            self.status_var.set(f"图表已导出：{fp}")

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
        self.status_var.set("已将当前仿真结果锁为灰色虚线对比基线；修改任意参数后再次运行即可对比前后变化。")
        self._update_kpis()
        self._redraw_plots()

    def clear_baseline(self) -> None:
        self.baseline_run = None
        self.status_var.set("已清除对比基线。")
        self._update_kpis()
        self._redraw_plots()

    def run_simulation(self) -> None:
        if self._running:
            return
        try:
            job = self._prepare_simulation_job()
        except Exception as exc:
            messagebox.showerror("输入参数错误", str(exc), parent=self.win)
            return

        self._running = True
        self._run_t0 = time.perf_counter()
        self.btn_run.state(["disabled"])
        if not self._kernel_warm:
            self.status_var.set(f"首次运行正在编译并缓存仿真内核 ({job['model_id']}，仅首次需要，界面可正常操作)…")
        else:
            self.status_var.set(f"正在推进 20 kHz / 40 kHz 闭环仿真 ({job['model_id']}) …")
        threading.Thread(target=self._worker_exec, args=(job,), daemon=True).start()
        self.win.after(40, self._poll_worker)

    def _prepare_simulation_job(self) -> dict[str, Any]:
        ctrl_mode = CONTROL_MODES[self.ctrl_mode_var.get()]
        wave_kind = self.wave_kind_var.get()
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
        self.pid_si_hint_var.set(
            f"折算物理增益: Kp_θ={si_vals[4]:.2f} 1/s · Kp_ω={si_vals[2]:.3f} A·s/rad · Kp_i={si_vals[0]:.3f} V/A"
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
                    self.status_var.set(
                        f"首次运行正在编译并缓存仿真内核（已用 {elapsed:.1f} s，仅首次需要，界面可正常操作）…"
                    )
            self.win.after(40, self._poll_worker)
            return

        self._running = False
        self.btn_run.state(["!disabled"])
        if status == "err":
            self.status_var.set("仿真出错")
            messagebox.showerror("仿真内核异常", payload, parent=self.win)
            return

        was_cold = not self._kernel_warm
        self._kernel_warm = True
        self._update_dbg_field_choices(payload.get("dbg_fields"))
        self.current_run = payload
        k = payload["kpis"]
        if was_cold and k["wall_ms"] > 2000.0:
            self.status_var.set(
                f"完成（内核已编译并缓存，后续求解 < 0.1 s）· {payload['preset_label']} · 20 kHz 共 {k['n_samples']:,} 拍 · 首次耗时 {k['wall_ms']/1000.0:.2f} s"
            )
        else:
            self.status_var.set(
                f"完成 · {payload['preset_label']} · 20 kHz 共 {k['n_samples']:,} 拍 · 求解耗时 {k['wall_ms']:.1f} ms"
            )
        self._update_kpis()
        self._redraw_plots()

    def _request_missing_channels(self, run_ref: dict[str, Any], channels: tuple[str, ...]) -> None:
        if self._fetching_channels or not channels:
            return
        spec = run_ref.get("job_spec")
        if not spec:
            return
        self._fetching_channels = True
        self.status_var.set(f"正在后台读取示波通道 ({', '.join(channels)}) …")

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
                    self._ch_fetch_q.put(("err", resp.get("error", "通道读取失败")))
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
            self.status_var.set("示波通道读取失败")
            return
        run_ref, ch_map = payload
        if self.current_run is run_ref and ch_map:
            run_ref["dbg"].update(ch_map)
            self.status_var.set(f"已补充读取示波通道：{', '.join(ch_map.keys())}")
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
        self.kpi_cards[0][2].set(k["sub_err"])

        self.kpi_cards[1][1].set(f"{k['err_pk_main']:.3f} {u}{self._fmt_delta(k['err_pk_main'], 'err_pk_main', '+.3f')}")
        self.kpi_cards[1][2].set("全时段最大绝对误差")

        if k["rise_ms"] is not None or k["overshoot_pct"] is not None:
            r_txt = f"{k['rise_ms']:.2f} ms" if k["rise_ms"] is not None else "未达90%"
            ov_txt = f"{k['overshoot_pct']:.1f}%" if k["overshoot_pct"] is not None else "--"
            self.kpi_cards[2][0].set("10%~90% 上升 / 超调")
            self.kpi_cards[2][1].set(f"{r_txt} / {ov_txt}")
            self.kpi_cards[2][2].set("阶跃瞬态响应")

            st_txt = f"{k['settle_ms']:.2f} ms" if k["settle_ms"] is not None else "未收敛"
            self.kpi_cards[3][0].set("±2% 调节时间")
            self.kpi_cards[3][1].set(st_txt)
            self.kpi_cards[3][2].set(f"末段 P-P: {k['tail_pp']:.4g}")
        else:
            self.kpi_cards[2][0].set("末段波动 P-P")
            self.kpi_cards[2][1].set(f"{k['tail_pp']:.4g}")
            self.kpi_cards[2][2].set("末 15% 窗口峰峰值")

            self.kpi_cards[3][0].set("输出传动扭矩 RMS")
            self.kpi_cards[3][1].set(f"{k['tau_rms']:.2f} N·m")
            self.kpi_cards[3][2].set("连续运动有效负载")

        iq_pct = 100.0 * k["iq_pk"] / max(k["iq_max_lim"], 1e-6)
        self.kpi_cards[4][1].set(f"{k['iq_rms']:.3f} / {k['iq_pk']:.2f} A")
        self.kpi_cards[4][2].set(f"占限流 {k['iq_max_lim']:g}A 的 {iq_pct:.1f}%")

        self.kpi_cards[5][1].set(f"{k['tau_pk']:.2f} N·m")
        self.kpi_cards[5][2].set(f"最大扭转 {k['twist_pk_mrad']:.3f} mrad ({k['twist_pk_arcsec']:.0f}\")")

        sat_total = k["cur_clip_ticks"] + k["vsat_ticks"]
        if sat_total > 0:
            self.kpi_cards[6][1].set(f"限幅 {sat_total} 拍!")
            self.kpi_cards[6][3].configure(fg=C_RED)
            self.kpi_cards[6][2].set(f"流限 {k['cur_clip_ticks']} · 压限 {k['vsat_ticks']}")
        else:
            self.kpi_cards[6][1].set(f"惯量比 {k['inertia_ratio']:.2f}x")
            self.kpi_cards[6][3].configure(fg=C_GREEN)
            self.kpi_cards[6][2].set("全程零电流/电压饱和")

        eta_v = k.get("eta_overall_pct")
        e_in = float(k.get("e_in_elec_j", 0.0))
        e_out = float(k.get("e_out_mech_j", 0.0))
        e_cu = float(k.get("e_cu_loss_j", 0.0))
        if eta_v is None:
            self.kpi_cards[7][1].set("--")
            self.kpi_cards[7][3].configure(fg=C_MUTED)
            self.kpi_cards[7][2].set("无电功率输入")
        elif e_out <= 1e-6:
            self.kpi_cards[7][1].set(f"0.0%{self._fmt_delta(0.0, 'eta_overall_pct', '+.1f')}")
            self.kpi_cards[7][3].configure(fg=C_MUTED)
            self.kpi_cards[7][2].set(f"空载无对外功 · 耗电 {e_in:.2f} J")
        else:
            self.kpi_cards[7][1].set(f"{eta_v:.1f}%{self._fmt_delta(eta_v, 'eta_overall_pct', '+.1f')}")
            self.kpi_cards[7][3].configure(fg=C_PRIMARY)
            self.kpi_cards[7][2].set(f"功 {e_out:.2f}/{e_in:.2f} J · 铜损 {e_cu:.2f} J")

    def _redraw_plots(self) -> None:
        if self.current_run is None:
            return
        cur = self.current_run
        base = self.baseline_run
        t = cur["t"]
        dbg = cur["dbg"]
        mode = cur["ctrl_mode"]
        vmode = self.view_var.get()

        pos_scale = RAD_TO_DEG if self.pos_unit_var.get() == "deg" else 1.0
        pos_u = "deg" if self.pos_unit_var.get() == "deg" else "rad"

        def _env(tx: np.ndarray, yx: np.ndarray, **kw: Any) -> tuple[np.ndarray, np.ndarray, dict[str, Any]]:
            td, yd = _decimate_minmax(tx, yx, max_bins=650)
            return td, yd, kw

        panels: list[dict[str, Any]] = []

        if vmode.startswith("1"):
            if mode == 1:
                y_cur = dbg["theta_l"] * pos_scale
                r_cur = cur["ref"] * pos_scale
                u_lbl = pos_u
                title0 = f"输出轴位置跟踪 ({pos_u})"
                err_cur = (dbg["theta_l"] - cur["ref"]) * 1e3
                err_u = "mrad"
            elif mode == 2:
                y_cur = dbg["omega_l"]
                r_cur = cur["ref"]
                u_lbl = "rad/s"
                title0 = "输出轴角速度跟踪 (rad/s)"
                err_cur = y_cur - r_cur
                err_u = "rad/s"
            else:
                y_cur = dbg["iq"]
                r_cur = cur["ref"]
                u_lbl = "A"
                title0 = "q 轴电流跟踪 (A)"
                err_cur = y_cur - r_cur
                err_u = "A"

            tr0 = [_env(t, r_cur, color="#0f172a", ls="--", lw=1.1, label="目标参考")]
            if base is not None and base["ctrl_mode"] == mode:
                yb = (
                    base["dbg"]["theta_l"] * pos_scale if mode == 1
                    else (base["dbg"]["omega_l"] if mode == 2 else base["dbg"]["iq"])
                )
                tr0.append(_env(base["t"], yb, color=C_BASE, ls="-.", lw=1.1, label="对比基线"))
            tr0.append(_env(t, y_cur, color=C_PRIMARY, lw=1.5, label="当前响应"))
            panels.append(dict(title=title0, xlabel="", ylabel=u_lbl, hlines=(), traces=tr0))

            tr1 = []
            if base is not None and base["ctrl_mode"] == mode:
                eb = (
                    (base["dbg"]["theta_l"] - base["ref"]) * 1e3
                    if mode == 1
                    else (base["dbg"]["omega_l" if mode == 2 else "iq"] - base["ref"])
                )
                tr1.append(_env(base["t"], eb, color=C_BASE, ls="-.", lw=1.0, label="基线误差"))
            tr1.append(_env(t, err_cur, color="#e11d48", lw=1.25, label="当前误差"))
            panels.append(dict(title=f"实时跟踪误差 ({err_u})", xlabel="", ylabel=err_u, hlines=((0.0, "#94a3b8", 0.8, "-"),), traces=tr1))

            n_kin = float(cur.get("n_kin", 101.0))
            tr2 = [_env(t, dbg["omega_m"] / max(abs(n_kin), 1.0), color="#64748b", lw=1.0, ls="--", label="电机折算速度 ω_m/Nkin")]
            if base is not None:
                tr2.append(_env(base["t"], base["dbg"]["omega_l"], color=C_BASE, ls="-.", lw=1.0, label="基线 ω_l"))
            tr2.append(_env(t, dbg["omega_l"], color="#0f766e", lw=1.35, label="负载输出速度 ω_l"))
            panels.append(dict(title="电机端折算速度 vs 负载轴速度 (rad/s)", xlabel="Time (s)", ylabel="rad/s", hlines=(), traces=tr2))

            tr3 = []
            if base is not None:
                tr3.append(_env(base["t"], base["dbg"]["iq"], color=C_BASE, ls="-.", lw=1.0, label="基线 iq (A)"))
            tr3.append(_env(t, dbg["iq"], color="#16a34a", lw=1.35, label="q 轴电流 iq (A)"))
            tr3.append(_env(t, dbg["tau_tr_l"] * 0.1, color="#7c3aed", lw=1.1, alpha=0.85, label="传动扭矩 ×0.1 (N·m)"))
            panels.append(dict(title="电机 q 轴电流 (A) 与 传动扭矩×0.1 (N·m)", xlabel="Time (s)", ylabel="A  /  0.1 N·m", hlines=(), traces=tr3))

        elif vmode.startswith("2"):
            dh_arcsec = dbg["delta_h"] * RAD_TO_ARCSEC
            tau_tr = dbg["tau_tr_l"]

            tr0 = [_env(t, dh_arcsec, color=C_PRIMARY, lw=1.3, label="当前扭转角 δ_h")]
            if base is not None:
                tr0.append(_env(base["t"], base["dbg"]["delta_h"] * RAD_TO_ARCSEC, color=C_BASE, ls="-.", lw=1.0, label="基线 δ_h"))
            panels.append(dict(title="双编物理扭转变形 δ_h = θ_m/Nkin - θ_l (arcsec)", xlabel="", ylabel="arcsec", hlines=(), traces=tr0))

            tr1 = []
            if base is not None:
                sb_p = max(1, len(base["t"]) // 2400)
                tr1.append((base["dbg"]["delta_h"][::sb_p] * RAD_TO_ARCSEC, base["dbg"]["tau_tr_l"][::sb_p], dict(color=C_BASE, ls="-.", lw=1.0, label="基线滞回环")))
            sp_p = max(1, len(t) // 2400)
            tr1.append((dh_arcsec[::sp_p], tau_tr[::sp_p], dict(color="#7c3aed", lw=1.25, label="当前扭矩-扭转滞回环")))
            panels.append(dict(title="传动刚度与滞回相平面图 τ_tr vs δ_h", xlabel="扭转角 δ_h (arcsec)", ylabel="传递扭矩 τ_tr (N·m)", hlines=(), traces=tr1))

            tr2 = [
                _env(t, dbg["tau_tb"], color="#0284c7", lw=1.25, label="主分段弹簧 τ_tb"),
                _env(t, dbg["tau_th"], color="#ea580c", lw=1.25, label="HMS 预滑移滞回 τ_th"),
            ]
            panels.append(dict(title="传动弹性主弹簧 vs HMS 滞回扭矩分解 (N·m)", xlabel="Time (s)", ylabel="N·m", hlines=(), traces=tr2))

            tr3 = [
                _env(t, dbg["tau_f_m"], color="#0f766e", lw=1.25, label="电机侧总摩擦/流变 τ_f_m (电机端 N·m)"),
                _env(t, dbg["tau_f_l"], color="#b45309", lw=1.15, label="负载侧总摩擦 τ_f_l (输出端 N·m)"),
            ]
            panels.append(dict(title="电机侧与负载侧摩擦阻尼损耗分解 (N·m)", xlabel="Time (s)", ylabel="N·m", hlines=(), traces=tr3))

        elif vmode.startswith("3"):
            panels.append(dict(
                title="板端位置环误差 e_theta (count, 19-bit)", xlabel="", ylabel="count", hlines=(),
                traces=[_env(t, dbg["e_theta"] * COUNT_PER_RAD, color="#e11d48", lw=1.25, label="位置环误差 e_theta (count)")],
            ))
            panels.append(dict(
                title="速度环给定 vs 滤波反馈 (电机侧 rad/s)", xlabel="", ylabel="rad/s", hlines=(),
                traces=[
                    _env(t, dbg["omega_ref_m"], color="#0f172a", ls="--", lw=1.0, label="电机速度给定 ω_ref_m"),
                    _env(t, dbg["omega_fb"], color=C_PRIMARY, lw=1.25, label="滤波后电机速度反馈 ω_fb"),
                ],
            ))
            panels.append(dict(
                title="电流环限幅前需求 vs 实际采样电流 (A)", xlabel="Time (s)", ylabel="A", hlines=(),
                traces=[
                    _env(t, dbg["iq_cmd_preSat"], color="#f59e0b", lw=1.15, ls="--", label="限幅前电流需求 iq_preSat"),
                    _env(t, dbg["iq_meas"], color="#16a34a", lw=1.25, label="板端采样电流 iq_meas"),
                ],
            ))
            u_lim = cur["u_imax"]
            panels.append(dict(
                title=f"q 轴电压与反电动势诊断 (限幅 ±{u_lim:g} V)", xlabel="Time (s)", ylabel="V",
                hlines=((u_lim, "#ef4444", 0.8, "--"), (-u_lim, "#ef4444", 0.8, "--")),
                traces=[
                    _env(t, dbg["v_q_unsat"], color="#94a3b8", lw=0.9, ls=":", label="未限幅电压 v_q_unsat"),
                    _env(t, dbg["v_q_sat"], color="#2563eb", lw=1.25, label="实际输出电压 v_q_sat"),
                    _env(t, dbg["v_bemf_true"], color="#dc2626", lw=1.1, label="反电动势 v_bemf"),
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
                    tr_c.append(_env(base["t"], base["dbg"][ch], color=C_BASE, ls="-.", lw=1.0, label="基线"))
                if ch in dbg:
                    tr_c.append(_env(t, dbg[ch], color=C_PRIMARY, lw=1.35, label=ch))
                    title_c = f"CH{i+1} · {ch}"
                else:
                    tr_c.append((t[:2], np.zeros(2), dict(color=C_PRIMARY, lw=1.0, ls=":", label="加载中")))
                    title_c = f"CH{i+1} · {ch} (加载中…)"
                panels.append(dict(title=title_c, xlabel="Time (s)" if i >= 2 else "", ylabel="", hlines=(), traces=tr_c))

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
