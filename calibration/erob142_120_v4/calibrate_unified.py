"""Stage B: Unified 20 kHz / 40 kHz pure-mechanistic loaded + no-load calibration & 39-case
blind holdout verification for ZeroErr eRob142-120 V4 (12 loaded @ 133.023 N*m + 27 no-load).

Usage (from repository root):
    python calibration/erob142_120_v4/calibrate_unified.py                 # Full Stage L1-L5 fitting + 39-case check
    python calibration/erob142_120_v4/calibrate_unified.py --verify-only   # Fast 39-case verification from saved v13 JSON

Physical Gravity Reference (CAD cross-checked dual-rod pendulum):
    - Total mass M = 29.639 kg, CoM radius R_com = 0.45766 m (5x 4 kg disks on outer rod r = 0.547817 m)
    - Peak gravity torque TauG = 133.023 N*m (83.1% of 160 N*m rated), J_ext = 7.135767 kg*m^2
    - Closed-loop inductance phys.L = 0.21667 mH kept invariant from Stage A.
    - Stiffness policy: seed initial asym_pwl3 from board TPPosPWL/TPNegPWL (4->2 average),
      lock high-torque slope k3 to board baseline, revise low-torque (k1, k2, h1, h2) on train +-10k.

Frozen Train / Holdout Split:
    - Loaded TRAIN (7): train_p/n10000, train_p/n40000, train_p/n80000, dyn_stopgo_pos_train (+133 N*m)
    - Loaded FROZEN BLIND HOLDOUT (5): holdout_p/n25000, holdout_p/n60000, dyn_stopgo_neg_ho (-133 N*m)
    - No-Load Regression Check (27): all 27 cases from data/noload (incl. L/Jm steps & dyn_rev_h1)
"""
from __future__ import annotations

import argparse
import copy
import csv
import json
import math
import sys
import time
from pathlib import Path
from types import SimpleNamespace
from typing import Any

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from scipy.interpolate import CubicSpline
from scipy.optimize import least_squares

plt.rcParams.update({
    "font.sans-serif": ["DejaVu Sans", "Arial", "Helvetica"],
    "axes.unicode_minus": False,
    "font.size": 10.2,
})

EXAMPLE_DIR = Path(__file__).resolve().parent
REPO_ROOT = EXAMPLE_DIR.parents[1]
for p_str in (str(REPO_ROOT), str(EXAMPLE_DIR)):
    if p_str not in sys.path:
        sys.path.insert(0, p_str)

from parameters.registry import _parameter_set_from_document
from parameters.schema import _controller_vector_for_runtime
from engine.runtime import joint_servo_loop_hms_two_inertia_numba
from engine.runtime.angle_torque import AngleTorqueSource
from engine.runtime.harmonic_mechanics import harmonic_mechanics_namespace_from_dict
from engine.runtime.two_inertia import _asymmetric_three_segment_spring_nb
import calibrate_noload as nl_cal  # noqa: E402

DATA_DIR = EXAMPLE_DIR / "data"
LOADED_DATA_DIR = DATA_DIR / "loaded_133nm"
RESULTS_DIR = EXAMPLE_DIR / "results"
FIGURES_DIR = RESULTS_DIR / "figures"
RESULTS_DIR.mkdir(parents=True, exist_ok=True)
FIGURES_DIR.mkdir(parents=True, exist_ok=True)

TWO_PI = 2.0 * math.pi
NKIN = 121.0
MCPR = 131072.0
LCPR = 524288.0
MOTOR_MPC = 64
LOAD_MPC = 32
FS = 20000.0
KT_NOM = 0.22
TAUG = 133.023
J_EXT = 7.135767
# Single-amplitude load (0 vs 133 N*m) cannot independently separate (mu_sym, preload_Nm)
# (collinearity r ~ 0.975). Fix preload_Nm to a 25%-rated prior (40.0 N*m) by default so Stage L3
# converges reproducibly across NumPy/SciPy versions; pass --free-preload for multi-load datasets.
PRELOAD_NM_PRIOR = 40.0
PRELOAD_NM_REG_SIGMA = 15.0

TP_K_DIV = (TWO_PI / LCPR) * 1000.0 * 65536.0
TP_H_MUL = (TWO_PI / LCPR) / 256.0

BOARD = json.loads((DATA_DIR / "board_snapshot.json").read_text(encoding="utf-8-sig"))
LOADED_MANIFEST = json.loads((LOADED_DATA_DIR / "manifest.json").read_text(encoding="utf-8-sig"))
V12_DOC = json.loads((RESULTS_DIR / "erob142_120_v4_noload_v12.json").read_text(encoding="utf-8-sig"))

DELTA_ZERO_1K = float(V12_DOC["identification_noload_20261208"]["delta_zero_assembly_bias_rad"])
VBUS_LIVE = float(LOADED_MANIFEST["initial_snapshot"]["VBus"]) / 1000.0
VEL_FB_Q16 = list(BOARD["servo_gains_and_filters"]["VelFilt_fb_Q16"])
VEL_OUT_Q16 = list(BOARD["servo_gains_and_filters"]["VelFilt_out_Q16"])


def rcsv(path: str | Path) -> dict[str, np.ndarray]:
    with open(path, encoding="utf-8-sig", newline="") as f:
        rows = list(csv.DictReader(f))
    return {k: np.asarray([float(r[k]) for r in rows], float) for k in rows[0]}


def compute_noload_fullrev_delta_zero() -> float:
    """Compute full-revolution assembly bias strictly from no-load full-rev TRAIN pairs (45k/60k/120k)."""
    npairs: dict[str, dict[int, np.ndarray]] = {}
    for c in nl_cal.MANIFEST["cases"]:
        if c.get("pair_id") in ("train_45000_r1", "train_60000_r1", "train_120000_r1"):
            d = rcsv(nl_cal.NOLOAD_DATA_DIR / c["normalized"])
            thm = np.unwrap(d["MotorEncPos"] * TWO_PI / MCPR)
            thl = np.unwrap(d["LoadEncPos"] * TWO_PI / LCPR)
            rd = thm / NKIN - thl
            k2 = round((float(np.median(rd)) - DELTA_ZERO_1K) / TWO_PI)
            npairs.setdefault(c["pair_id"], {})[int(c["direction"])] = rd - k2 * TWO_PI
    vals = [0.5 * (float(np.mean(npairs[p][1])) + float(np.mean(npairs[p][-1]))) for p in npairs]
    return float(np.mean(vals))


DELTA_ZERO_TRUE = compute_noload_fullrev_delta_zero()


def build_board_4to2_spring_prior() -> dict[str, Any]:
    """Read board TPPosPWL/TPNegPWL (4 quadrant curves) and average to 2 asymmetric PWL3 flanks."""
    tp_p = BOARD["board_torque_model"]["TPPosPWL"]
    tp_n = BOARD["board_torque_model"]["TPNegPWL"]
    kp = [0.5 * (tp_p[i] + tp_p[i + 6]) / TP_K_DIV for i in range(3)]
    hp = [0.5 * (tp_p[3] + tp_p[9]) * TP_H_MUL, 0.5 * (tp_p[4] + tp_p[10]) * TP_H_MUL]
    kn = [0.5 * (tp_n[i] + tp_n[i + 6]) / TP_K_DIV for i in range(3)]
    hn = [0.5 * (tp_n[3] + tp_n[9]) * TP_H_MUL, 0.5 * (tp_n[4] + tp_n[10]) * TP_H_MUL]
    return {"kp": kp, "hp": hp, "kn": kn, "hn": hn}


def attach_board_runtime(params: Any, *, j_ext: float = 0.0, use_live_vbus: bool = True) -> Any:
    p = copy.deepcopy(params)
    if use_live_vbus:
        p.phys.Vdc = VBUS_LIVE
    p.phys.TauG = 0.0
    p.phys.Jl = float(p.phys.Jl) + float(j_ext)
    p.filt.velocity_feedback_q16 = list(VEL_FB_Q16)
    p.filt.velocity_pi_output_q16 = list(VEL_OUT_Q16)
    p.enc.encoder_filter = SimpleNamespace(motor_filt=5, load_filt=5, motor_mpc=MOTOR_MPC, load_mpc=LOAD_MPC)
    return p


def load_loaded_cases() -> tuple[dict[str, dict[str, Any]], list[str], dict[str, dict[int, dict[str, Any]]]]:
    all_c: dict[str, dict[str, Any]] = {}
    pair_order: list[str] = []
    pairs: dict[str, dict[int, dict[str, Any]]] = {}
    for c in LOADED_MANIFEST["cases"]:
        d = rcsv(LOADED_DATA_DIR / c["normalized"])
        t = d["time_s"]
        thm = np.unwrap(d["MotorEncPos"] * TWO_PI / MCPR)
        thl = np.unwrap(d["LoadEncPos"] * TWO_PI / LCPR)
        raw_d = thm / NKIN - thl
        k2pi = round((float(np.median(raw_d)) - DELTA_ZERO_TRUE) / TWO_PI)
        delta = raw_d - k2pi * TWO_PI - DELTA_ZERO_TRUE
        thl_sim = thl + k2pi * TWO_PI + DELTA_ZERO_TRUE
        item: dict[str, Any] = {
            "meta": c, "d": d, "label": c["label"], "role": c["role"], "batch": c["batch"],
            "t": t, "thm": thm, "thl": thl, "thl_sim": thl_sim, "delta": delta,
            "iq": d["MotorCurr_A"], "rec_gap": int(c["rec_gap"]),
        }
        if c["batch"] == "loaded_steady_fullrev":
            tc = t - t.mean()
            item["wl"] = float(np.dot(tc, thl - thl.mean()) / np.dot(tc, tc))
            item["spd"] = d["SpdActual"]
            pid = c["pair_id"]
            if pid not in pairs:
                pair_order.append(pid)
                pairs[pid] = {}
            pairs[pid][int(c["direction"])] = item
        else:
            qref = np.unwrap(d["PosRef"] * TWO_PI / LCPR)
            kref = round((qref[0] - thl[0]) / TWO_PI)
            item["qref_sim"] = qref - kref * TWO_PI + k2pi * TWO_PI + DELTA_ZERO_TRUE
        all_c[c["label"]] = item
    return all_c, pair_order, pairs


def bin_on_angle(thl_arr: np.ndarray, val_arr: np.ndarray, n_grid: int = 360) -> np.ndarray:
    q_grid = np.linspace(0.0, TWO_PI, n_grid, endpoint=False)
    ph = np.mod(thl_arr, TWO_PI)
    idx = np.floor(ph / TWO_PI * n_grid).astype(int) % n_grid
    out = np.zeros(n_grid)
    for k in range(n_grid):
        m = idx == k
        out[k] = float(np.median(val_arr[m])) if np.any(m) else np.nan
    good = np.isfinite(out)
    if not np.all(good):
        out = np.interp(q_grid, q_grid[good], out[good])
    return out


def sim_loaded_steady_20khz(
    params_noload: Any,
    ctrl: Any,
    item: dict[str, Any],
    theta_g0: float,
    *,
    warmup_s: float = 0.35,
) -> dict[str, Any]:
    p = attach_board_runtime(params_noload, j_ext=J_EXT, use_live_vbus=True)
    wl = float(item["wl"])
    t_real = item["t"]
    rec_gap = int(item["rec_gap"])
    n_keep = t_real.size

    ramp_s = 0.12
    settle_s = warmup_s - ramp_s
    n_ramp = int(round(ramp_s * FS))
    n_settle = int(round(settle_s * FS))
    n_warm = n_ramp + n_settle
    n_rec_20k = (n_keep - 1) * rec_gap + 1
    n_tot = n_warm + n_rec_20k

    q_rec_start = float(item["thl_sim"][0])
    q0 = q_rec_start - wl * (0.5 * ramp_s + settle_s)
    p.phys.theta_l0 = q0

    u = np.linspace(0.0, 1.0, n_ramp, endpoint=False)
    v_ramp = wl * (3.0 * u * u - 2.0 * u * u * u)
    v_all = np.concatenate([v_ramp, np.full(n_tot - n_ramp, wl, dtype=np.float64)])
    q_ref = q0 + np.cumsum(v_all) / FS - v_all[0] / FS
    t_20k = np.arange(n_tot, dtype=np.float64) / FS

    tau_src = AngleTorqueSource(bias_nm=0.0, amplitude_nm=TAUG, phase_rad=-(theta_g0 + DELTA_ZERO_TRUE))
    opti = _controller_vector_for_runtime(ctrl, p, 1)
    res = joint_servo_loop_hms_two_inertia_numba(
        q_ref, t_20k, opti, p, ctrl_mode=1,
        rng=np.random.default_rng(20261208),
        tau_ext_l=tau_src,
        capture_fields=("theta_m_meas", "theta_l_meas", "iq_meas"),
        noise_pair=np.zeros((n_tot, 2), dtype=np.float64),
    )
    h = res.histories
    idx = n_warm + np.arange(n_keep) * rec_gap
    iq_s = np.asarray(h["iq_meas"], dtype=np.float64)[idx]
    thm_s = np.asarray(h["theta_m_meas"], dtype=np.float64)[idx]
    thl_s = np.asarray(h["theta_l_meas"], dtype=np.float64)[idx]
    delta_s = thm_s / NKIN - thl_s
    return {"t": t_real, "iq_s": iq_s, "thm_s": thm_s, "thl_s": thl_s, "delta_s": delta_s}


def sim_loaded_dynamic_20khz(
    params_noload: Any,
    ctrl: Any,
    item: dict[str, Any],
    theta_g0: float,
    *,
    warmup_s: float = 1.20,
) -> dict[str, Any]:
    p = attach_board_runtime(params_noload, j_ext=J_EXT, use_live_vbus=True)
    t_real = item["t"]
    qref_500 = item["qref_sim"]
    rec_gap = int(item["rec_gap"])
    n_keep = t_real.size
    n_warm = int(round(warmup_s * FS))
    n_rec_20k = (n_keep - 1) * rec_gap + 1
    n_tot = n_warm + n_rec_20k

    cs = CubicSpline(t_real, qref_500, bc_type="clamped")
    t_rec_20k = np.arange(n_rec_20k, dtype=np.float64) / FS
    q_rec_20k = cs(t_rec_20k)
    q0 = float(qref_500[0])
    q_ref = np.concatenate([np.full(n_warm, q0, dtype=np.float64), q_rec_20k])
    t_20k = np.arange(n_tot, dtype=np.float64) / FS
    p.phys.theta_l0 = q0

    tau_src = AngleTorqueSource(bias_nm=0.0, amplitude_nm=TAUG, phase_rad=-(theta_g0 + DELTA_ZERO_TRUE))
    opti = _controller_vector_for_runtime(ctrl, p, 1)
    res = joint_servo_loop_hms_two_inertia_numba(
        q_ref, t_20k, opti, p, ctrl_mode=1,
        rng=np.random.default_rng(20261208),
        tau_ext_l=tau_src,
        capture_fields=("theta_m_meas", "theta_l_meas", "iq_meas"),
        noise_pair=np.zeros((n_tot, 2), dtype=np.float64),
    )
    h = res.histories
    idx = n_warm + np.arange(n_keep) * rec_gap
    iq_s = np.asarray(h["iq_meas"], dtype=np.float64)[idx]
    thm_s = np.asarray(h["theta_m_meas"], dtype=np.float64)[idx]
    thl_s = np.asarray(h["theta_l_meas"], dtype=np.float64)[idx]
    delta_s = thm_s / NKIN - thl_s
    return {"t": t_real, "iq_s": iq_s, "thm_s": thm_s, "thl_s": thl_s, "delta_s": delta_s}


def set_hms_branches(p: Any, w_list: list[float], r_arcsec_list: list[float]) -> None:
    w_arr = np.asarray([max(0.0, float(v)) for v in w_list], dtype=np.float64)
    r_rad = np.deg2rad(np.asarray(r_arcsec_list, dtype=np.float64) / 3600.0)
    keep = w_arr > 1e-6
    if np.any(keep):
        p.trans.hms.enable = True
        p.trans.hms.W = w_arr[keep]
        p.trans.hms.r = r_rad[keep]
        p.trans.hms.j = w_arr[keep] / r_rad[keep]
    else:
        p.trans.hms.enable = False


def rescale_noload_for_kt_and_mesh(p_v12: Any, s_kt: float, mu_sym: float, preload_nm: float) -> Any:
    """Keep all 27 no-load currents, L-steps & Jm-steps invariant under true s_Kt and mesh preload."""
    p = copy.deepcopy(p_v12)
    p.phys.current_to_torque_gain_scale = float(s_kt)
    p.phys.Jm = float(p_v12.phys.Jm) * float(s_kt)
    p.phys.Jl = 3.0 * p.phys.Jm
    p.phys.Bm = float(p_v12.phys.Bm) * float(s_kt)
    p.phys.Bl = float(p_v12.phys.Bl) * float(s_kt)
    p.fric.m.low_speed_boost = float(p_v12.fric.m.low_speed_boost) * float(s_kt)
    p.fric.l.low_speed_boost = float(p_v12.fric.l.low_speed_boost) * float(s_kt)
    tot_coul_out_target = float(s_kt) * (NKIN * float(p_v12.fric.m.Tc) + float(p_v12.fric.l.Tc))
    tc_l = float(p.fric.l.Tc)
    tc_m_new = max(0.01, (tot_coul_out_target - tc_l - float(preload_nm) * float(mu_sym)) / NKIN)
    p.fric.m.Tc = tc_m_new
    p.fric.m.Ts = 1.2 * tc_m_new
    return p


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="eRob142-120 V4 Stage B (39-case unified) calibration & verification")
    parser.add_argument(
        "--verify-only",
        action="store_true",
        help="Skip optimization and verify saved results/erob142_120_v4_unified_v13.json across all 39 cases.",
    )
    parser.add_argument(
        "--free-preload",
        action="store_true",
        help=(
            "Optimize mesh_quadrant_loss.preload_Nm jointly with a light prior around "
            f"{PRELOAD_NM_PRIOR:.1f} N*m (for multi-load datasets). Default locks preload_Nm "
            "at the prior to remove single-load (mu_sym, preload_Nm) collinearity."
        ),
    )
    args = parser.parse_args(argv)

    t0 = time.perf_counter()
    print("=== Loading 12 Loaded (133.023 Nm / 7.136 kg*m^2) + 27 No-Load Cases for eRob142-120 V4 ===")
    loaded_cases, pair_order, pairs = load_loaded_cases()
    train_pids = [pid for pid in pair_order if pairs[pid][1]["role"] == "train"]

    prior_doc = nl_cal.make_runnable_prior_doc()
    b11 = _parameter_set_from_document(prior_doc)
    b12 = _parameter_set_from_document(V12_DOC)
    ctrl = copy.deepcopy(b12.controller)
    p_v11 = copy.deepcopy(b11.parameters)
    p_v12 = copy.deepcopy(b12.parameters)

    # Stage L1 angle-binned even-part statistics (fast algebraic extraction, always computed for plots)
    N_GRID = 360
    q_grid = np.linspace(0.0, TWO_PI, N_GRID, endpoint=False)
    grid_by_pid: dict[str, dict[str, Any]] = {}
    s_kt_list, q_pos_list = [], []
    for pid in pair_order:
        p_it, n_it = pairs[pid][1], pairs[pid][-1]
        ip_g = bin_on_angle(p_it["thl"], p_it["iq"], N_GRID)
        in_g = bin_on_angle(n_it["thl"], n_it["iq"], N_GRID)
        dp_g = bin_on_angle(p_it["thl"], p_it["delta"], N_GRID)
        dn_g = bin_on_angle(n_it["thl"], n_it["delta"], N_GRID)
        i_even = 0.5 * (ip_g + in_g)
        d_even = 0.5 * (dp_g + dn_g)
        X = np.column_stack([np.sin(q_grid), np.cos(q_grid), np.ones(N_GRID)])
        ci, *_ = np.linalg.lstsq(X, i_even, rcond=None)
        cd, *_ = np.linalg.lstsq(X, d_even, rcond=None)
        i_amp = math.hypot(ci[0], ci[1])
        q_pos = math.atan2(ci[0], ci[1]) % TWO_PI
        s_kt = TAUG / (i_amp * NKIN * KT_NOM)
        d_amp = math.hypot(cd[0], cd[1])
        grid_by_pid[pid] = {
            "ip": ip_g, "in": in_g, "dp": dp_g, "dn": dn_g,
            "i_even": i_even, "d_even": d_even, "d_zero": float(cd[2]),
            "i_amp": i_amp, "s_kt": s_kt, "q_pos": q_pos, "d_amp": d_amp,
            "wl": 0.5 * (abs(p_it["wl"]) + abs(n_it["wl"])),
        }
        if pid in train_pids:
            s_kt_list.append(s_kt)
            q_pos_list.append(q_pos)

    s_kt_init = float(np.mean(s_kt_list))
    q_pos_opt = float(math.atan2(np.mean(np.sin(q_pos_list)), np.mean(np.cos(q_pos_list))) % TWO_PI)
    theta_g0 = (q_pos_opt - math.pi / 2.0) % TWO_PI
    board_4to2 = build_board_4to2_spring_prior()
    tau_g_grid = TAUG * np.sin(q_grid - theta_g0)
    d_ev10 = grid_by_pid["train_10000"]["d_even"] - grid_by_pid["train_10000"]["d_zero"]
    d10_amp = grid_by_pid["train_10000"]["d_amp"]

    cand13_path = RESULTS_DIR / "erob142_120_v4_unified_v13.json"
    HMS_R_ARCSEC = [4.0, 18.0, 80.0, 320.0]
    HMS_W_BASE = [0.40, 1.20, 0.90, 0.50]

    if args.verify_only:
        print(f"=== VERIFY-ONLY MODE: loading saved {cand13_path.name} ===")
        v13_doc = json.loads(cand13_path.read_text(encoding="utf-8-sig"))
        b13 = _parameter_set_from_document(v13_doc)
        p_v13 = copy.deepcopy(b13.parameters)
        def _get(obj: Any, key: str) -> Any:
            return obj[key] if isinstance(obj, dict) else getattr(obj, key)

        v13_hm = v13_doc["parameters"]["harmonic_mechanics"]
        v13_mql = v13_hm["mesh_quadrant_loss"]
        s_kt_opt = float(p_v13.phys.current_to_torque_gain_scale)
        mu_sym_opt = float(v13_mql["mu_sym"])
        mu_quad_opt = float(v13_mql["mu_quad"])
        preload_opt = float(v13_mql["preload_Nm"])
        sg_speeds = [float(v) for v in p_v13.trans.spring.speed_gain.speed_count_s]
        sg_gains = [float(v) for v in p_v13.trans.spring.speed_gain.gain]
        s_abs_opt = float(p_v13.order2_mesh_energy.rest_error_abs_sin_rad_per_Nm)
        c_abs_opt = float(p_v13.order2_mesh_energy.rest_error_abs_cos_rad_per_Nm)
        k_depth_opt = float(p_v13.order2_mesh_energy.stiffness_mod_depth)
        k_phase_opt = float(p_v13.order2_mesh_energy.stiffness_phase_rad)
        b_d = float(p_v13.order2_mesh_energy.bulk_damping_Nm_s_per_rad)
        m_d = float(p_v13.order2_mesh_energy.damping_Nm_s_per_rad)
        hms_w_tot = float(np.sum(p_v13.trans.hms.W)) if p_v13.trans.hms.enable else 0.0
        k_rf = float(_get(v13_hm["relaxation_branches"][0], "stiffness_Nm_per_rad"))
        k_rs = float(_get(v13_hm["relaxation_branches"][1], "stiffness_Nm_per_rad"))
        k_cmp = float(_get(v13_hm["compliance_modes"][0], "stiffness_Nm_per_rad"))
        z_cmp = float(_get(v13_hm["compliance_modes"][0], "zeta"))
        s_k = 1.0
        mp_stiff: dict[str, Any] = {}
        mn_stiff: dict[str, Any] = {}
    else:
        print(f"\n=== STAGE L1: s_Kt_init = {s_kt_init:.5f}, theta_g0 = {theta_g0:.6f} rad ({math.degrees(q_pos_opt):.2f} deg peak) ===")
        print("\n=== STAGE L2: Board 4->2 Stiffness Verification, Low-Torque Revision & Speed-Gain ===")
        half_gap = 0.5 * float(p_v12.trans.backlash.total_gap_rad)
        d_el10 = np.sign(d_ev10) * np.maximum(0.0, np.abs(d_ev10) - half_gap)

        def eval_pwl_abs(x_abs: np.ndarray, k1: float, k2: float, k3: float, h1: float, h2: float) -> np.ndarray:
            return np.where(
                x_abs <= h1, k1 * x_abs,
                np.where(x_abs <= h2, k1 * h1 + k2 * (x_abs - h1), k1 * h1 + k2 * (h2 - h1) + k3 * (x_abs - h2)),
            )

        def revise_low_torque_keeping_board_k3(
            d_el: np.ndarray, t_arr: np.ndarray, sign: int, k_board: list[float], h_board: list[float]
        ) -> tuple[np.ndarray, dict[str, float]]:
            m_all = (t_arr * sign) > 2.0
            m_lo = (t_arr * sign > 2.0) & (t_arr * sign <= 35.0)
            m_hi = (t_arr * sign) > 35.0
            x_all, y_all = np.abs(d_el[m_all]), np.abs(t_arr[m_all])
            x_lo, y_lo = np.abs(d_el[m_lo]), np.abs(t_arr[m_lo])
            x_hi, y_hi = np.abs(d_el[m_hi]), np.abs(t_arr[m_hi])
            y_b_all = eval_pwl_abs(x_all, k_board[0], k_board[1], k_board[2], h_board[0], h_board[1])
            y_b_lo = eval_pwl_abs(x_lo, k_board[0], k_board[1], k_board[2], h_board[0], h_board[1])
            y_b_hi = eval_pwl_abs(x_hi, k_board[0], k_board[1], k_board[2], h_board[0], h_board[1])
            k3_lock = float(k_board[2])

            def res_fn(v: np.ndarray) -> np.ndarray:
                k1, k2, h1, dh = [float(z) for z in v]
                return eval_pwl_abs(x_all, k1, k2, k3_lock, h1, h1 + dh) - y_all

            r = least_squares(
                res_fn,
                [145000.0, k_board[1], 0.00014, 0.00038],
                bounds=([95000.0, 95000.0, 0.00006, 0.00015], [210000.0, 145000.0, 0.00035, 0.00065]),
            )
            k1, k2, h1, dh = [float(z) for z in r.x]
            h2 = h1 + dh
            y_r_lo = eval_pwl_abs(x_lo, k1, k2, k3_lock, h1, h2)
            y_r_hi = eval_pwl_abs(x_hi, k1, k2, k3_lock, h1, h2)
            metrics = {
                "board_all_rmse_Nm": float(np.sqrt(np.mean((y_b_all - y_all) ** 2))),
                "board_low_rmse_Nm": float(np.sqrt(np.mean((y_b_lo - y_lo) ** 2))),
                "board_hi_rmse_Nm": float(np.sqrt(np.mean((y_b_hi - y_hi) ** 2))),
                "revised_all_rmse_Nm": float(np.sqrt(np.mean(r.fun ** 2))),
                "revised_low_rmse_Nm": float(np.sqrt(np.mean((y_r_lo - y_lo) ** 2))),
                "revised_hi_rmse_Nm": float(np.sqrt(np.mean((y_r_hi - y_hi) ** 2))),
            }
            return np.array([k1, k2, k3_lock, h1, h2], dtype=np.float64), metrics

        kp, mp_stiff = revise_low_torque_keeping_board_k3(d_el10, tau_g_grid, +1, board_4to2["kp"], board_4to2["hp"])
        kn, mn_stiff = revise_low_torque_keeping_board_k3(d_el10, tau_g_grid, -1, board_4to2["kn"], board_4to2["hn"])

        g40 = d10_amp / grid_by_pid["train_40000"]["d_amp"]
        g80 = d10_amp / grid_by_pid["train_80000"]["d_amp"]
        slope_hi = (g80 - g40) / 40000.0
        g120 = min(1.19, g80 + 0.45 * slope_hi * 40000.0)
        g170 = min(1.20, g120 + 0.15 * slope_hi * 50000.0)
        sg_speeds = [10000.0, 40000.0, 80000.0, 120000.0, 170000.0]
        sg_gains = [1.0, round(g40, 5), round(g80, 5), round(g120, 5), round(g170, 5)]

        preload_init = PRELOAD_NM_PRIOR
        mu_sym_init = 0.095
        mu_quad_init = 0.0
        p_v13 = rescale_noload_for_kt_and_mesh(p_v12, s_kt_init, mu_sym_init, preload_init)
        sp = p_v13.trans.spring
        sp.k1_positive, sp.k2_positive, sp.k3_positive, sp.h1_positive, sp.h2_positive = [float(v) for v in kp]
        sp.k1_negative, sp.k2_negative, sp.k3_negative, sp.h1_negative, sp.h2_negative = [float(v) for v in kn]
        sp.k1 = 0.5 * (sp.k1_positive + sp.k1_negative)
        sp.k0 = 0.5 * (sp.k3_positive + sp.k3_negative)
        sp.h1 = 0.5 * (sp.h1_positive + sp.h1_negative)
        sp.h2 = 0.5 * (sp.h2_positive + sp.h2_negative)
        sp.h0 = sp.h2
        sp.speed_gain = SimpleNamespace(
            enable=True, encoder_counts_per_rev=524288,
            speed_count_s=np.asarray(sg_speeds, dtype=np.float64),
            gain=np.asarray(sg_gains, dtype=np.float64),
            source="erob142_120_v4_loaded133Nm_train_10k_40k_80k",
        )

        # STAGE L2B: Load-dependent O2 & 2x stiffness modulation init
        print("\n=== STAGE L2B: Load-Dependent O2 Rest Error & 2x Stiffness Modulation ===")
        s_nl_o2 = float(p_v12.order2_mesh_energy.rest_error_amp_rad) * math.cos(float(p_v12.order2_mesh_energy.rest_error_phase_rad))
        c_nl_o2 = float(p_v12.order2_mesh_energy.rest_error_amp_rad) * math.sin(float(p_v12.order2_mesh_energy.rest_error_phase_rad))
        o2_Xs, o2_ys = [], []
        for lbl_10 in ("train_p10000", "train_n10000"):
            it10 = loaded_cases[lbl_10]
            tg10 = TAUG * np.sin(it10["thl"] - theta_g0)
            q10 = it10["thl"]
            B10 = np.column_stack([
                np.ones_like(q10), np.sin(q10), np.cos(q10),
                np.sin(2.0 * q10), np.cos(2.0 * q10),
                np.sin(3.0 * q10), np.cos(3.0 * q10),
            ])
            cb10, *_ = np.linalg.lstsq(B10, it10["delta"], rcond=None)
            ph2_10 = 2.0 * (it10["thm"] - it10["thl_sim"])
            s2_10, c2_10 = np.sin(ph2_10), np.cos(ph2_10)
            d_extra = (it10["delta"] - B10 @ cb10) - (s_nl_o2 * s2_10 + c_nl_o2 * c2_10)
            o2_Xs.append(np.column_stack([np.abs(tg10) * s2_10, np.abs(tg10) * c2_10, tg10 * s2_10, tg10 * c2_10]))
            o2_ys.append(d_extra)
        co_o2, *_ = np.linalg.lstsq(np.vstack(o2_Xs), np.concatenate(o2_ys), rcond=None)
        s_abs_0, c_abs_0, s_sgn_0, c_sgn_0 = [float(v) for v in co_o2]
        k_mean_sec = 0.5 * (float(kp[2]) + float(kn[2]))
        k_depth_0 = min(0.068, math.hypot(s_sgn_0, c_sgn_0) * k_mean_sec)
        k_phase_0 = math.atan2(-c_sgn_0, -s_sgn_0)

        p_v13.order2_mesh_energy.rest_error_gravity_weight = 1.0
        p_v13.order2_mesh_energy.rest_error_abs_sin_rad_per_Nm = s_abs_0
        p_v13.order2_mesh_energy.rest_error_abs_cos_rad_per_Nm = c_abs_0
        p_v13.order2_mesh_energy.stiffness_mod_depth = k_depth_0
        p_v13.order2_mesh_energy.stiffness_phase_rad = k_phase_0
        p_v13.order2_mesh_energy.damping_Nm_s_per_rad = 0.0
        p_v13.order2_mesh_energy.bulk_damping_Nm_s_per_rad = 450.0
        set_hms_branches(p_v13, HMS_W_BASE, HMS_R_ARCSEC)
        p_v13.harmonic_mechanics = harmonic_mechanics_namespace_from_dict({
            "enable": True,
            "relaxation_branches": [
                {"tau_s": 0.04, "stiffness_Nm_per_rad": 1000.0},
                {"tau_s": 0.40, "stiffness_Nm_per_rad": 600.0},
            ],
            "compliance_modes": [{"freq_hz": 11.5, "zeta": 0.25, "stiffness_Nm_per_rad": 3000.0}],
            "mesh_quadrant_loss": {
                "mu_sym": mu_sym_init, "mu_quad": mu_quad_init, "preload_Nm": preload_init,
                "speed_eps_rad_s": 0.3, "power_scale_W": 15.0,
            },
        })

        # STAGE L3: Full 20 kHz closed-loop refinement of s_Kt & 4Q mesh loss
        print("\n=== STAGE L3: Full 20 kHz Closed-Loop Refinement of s_Kt & 4Q Mesh Loss (ALL 6 TRAIN) ===")
        l3_cases = [
            pairs["train_10000"][1], pairs["train_10000"][-1],
            pairs["train_40000"][1], pairs["train_40000"][-1],
            pairs["train_80000"][1], pairs["train_80000"][-1],
        ]
        l3_basis, l3_real_env = [], []
        for it in l3_cases:
            q = it["thl"]
            B = np.column_stack([np.ones_like(q), np.sin(q), np.cos(q), np.sin(2*q), np.cos(2*q), np.sin(3*q), np.cos(3*q)])
            cr, *_ = np.linalg.lstsq(B, it["iq"], rcond=None)
            l3_basis.append(B)
            l3_real_env.append(B @ cr)

        def apply_l3(p_base: Any, x: np.ndarray) -> Any:
            s_kt_v, mu_s, mu_q, prel = [float(v) for v in x]
            mu_q = max(-0.95 * mu_s, min(0.95 * mu_s, mu_q))
            p2 = rescale_noload_for_kt_and_mesh(p_v12, s_kt_v, mu_s, prel)
            p2.trans = copy.deepcopy(p_base.trans)
            p2.order2_mesh_energy = copy.deepcopy(p_base.order2_mesh_energy)
            p2.harmonic_mechanics = copy.deepcopy(p_base.harmonic_mechanics)
            p2.harmonic_mechanics.mesh_quadrant_loss.mu_sym = mu_s
            p2.harmonic_mechanics.mesh_quadrant_loss.mu_quad = mu_q
            p2.harmonic_mechanics.mesh_quadrant_loss.preload_Nm = prel
            return p2

        l3_lo = np.array([0.65, 0.03, -0.04, 15.0], dtype=np.float64)
        l3_hi = np.array([0.85, 0.20, 0.04, 85.0], dtype=np.float64)
        l3_span = l3_hi - l3_lo

        def res_l3_data(x: np.ndarray) -> np.ndarray:
            p_try = apply_l3(p_v13, x)
            chunks = []
            for it, B, env_r in zip(l3_cases, l3_basis, l3_real_env):
                sim = sim_loaded_steady_20khz(p_try, ctrl, it, theta_g0, warmup_s=0.30)
                cs, *_ = np.linalg.lstsq(B, sim["iq_s"], rcond=None)
                env_s = B @ cs
                chunks.append((env_s[::10] - env_r[::10]) / math.sqrt(200.0))
            return np.concatenate(chunks)

        if args.free_preload:
            def res_l3_u(u: np.ndarray) -> np.ndarray:
                x = l3_lo + u * l3_span
                reg = np.array([(x[3] - PRELOAD_NM_PRIOR) / PRELOAD_NM_REG_SIGMA * 0.15], dtype=np.float64)
                return np.concatenate([res_l3_data(x), reg])

            x0_l3 = np.array([s_kt_init, mu_sym_init, 0.002, preload_init], dtype=np.float64)
            u0_l3 = (x0_l3 - l3_lo) / l3_span
            lsq_l3 = least_squares(
                res_l3_u, u0_l3, bounds=(np.zeros(4), np.ones(4)),
                diff_step=0.02, max_nfev=20, xtol=1e-4, ftol=1e-5, tr_solver="exact",
            )
            x_l3_opt = l3_lo + lsq_l3.x * l3_span
            preload_policy = f"lightly_regularized_around_{PRELOAD_NM_PRIOR:.1f}Nm"
        else:
            l3_lo3, l3_hi3 = l3_lo[:3], l3_hi[:3]
            l3_span3 = l3_hi3 - l3_lo3

            def res_l3_u3(u3: np.ndarray) -> np.ndarray:
                x = np.append(l3_lo3 + u3 * l3_span3, PRELOAD_NM_PRIOR)
                return res_l3_data(x)

            x0_l3 = np.array([s_kt_init, mu_sym_init, 0.002], dtype=np.float64)
            u0_l3 = (x0_l3 - l3_lo3) / l3_span3
            lsq_l3 = least_squares(
                res_l3_u3, u0_l3, bounds=(np.zeros(3), np.ones(3)),
                diff_step=0.02, max_nfev=16, xtol=1e-4, ftol=1e-5, tr_solver="exact",
            )
            x_l3_opt = np.append(l3_lo3 + lsq_l3.x * l3_span3, PRELOAD_NM_PRIOR)
            preload_policy = f"single_load_fixed_prior_{PRELOAD_NM_PRIOR:.1f}Nm"

        s_kt_opt, mu_sym_opt, mu_quad_opt, preload_opt = [float(v) for v in x_l3_opt]
        p_v13 = apply_l3(p_v13, x_l3_opt)
        print(
            f"  Stage L3 (status={lsq_l3.status}, nfev={lsq_l3.nfev}, {preload_policy}): "
            f"s_Kt={s_kt_opt:.5f}, mu_sym={mu_sym_opt:.5f}, mu_quad={mu_quad_opt:+.5f}, preload={preload_opt:.2f} Nm"
        )

        # STAGE L4A: Loaded O2 refinement
        print("\n=== STAGE L4A: Loaded O2 & 2x Stiffness Modulation (TRAIN) ===")
        dyn_tr = loaded_cases["dyn_stopgo_pos_train"]
        st40_p = pairs["train_40000"][1]
        st40_n = pairs["train_40000"][-1]
        dyn_act_mask = dyn_tr["t"] >= 0.20

        def apply_l4a(p_base: Any, x: np.ndarray) -> Any:
            p2 = copy.deepcopy(p_base)
            sa, ca, kd, kph = [float(v) for v in x]
            p2.order2_mesh_energy.rest_error_abs_sin_rad_per_Nm = sa
            p2.order2_mesh_energy.rest_error_abs_cos_rad_per_Nm = ca
            p2.order2_mesh_energy.stiffness_mod_depth = kd
            p2.order2_mesh_energy.stiffness_phase_rad = kph
            return p2

        l4a_lo = np.array([-1.2e-6, -1.2e-6, 0.0, k_phase_0 - 0.70], dtype=np.float64)
        l4a_hi = np.array([1.2e-6, 1.2e-6, 0.075, k_phase_0 + 0.70], dtype=np.float64)
        l4a_span = l4a_hi - l4a_lo

        def res_l4a_u(u: np.ndarray) -> np.ndarray:
            x = l4a_lo + u * l4a_span
            p_try = apply_l4a(p_v13, x)
            sdyn = sim_loaded_dynamic_20khz(p_try, ctrl, dyn_tr, theta_g0, warmup_s=1.20)
            s40p = sim_loaded_steady_20khz(p_try, ctrl, st40_p, theta_g0, warmup_s=0.30)
            s40n = sim_loaded_steady_20khz(p_try, ctrl, st40_n, theta_g0, warmup_s=0.30)
            e_dyn_d = (sdyn["delta_s"][dyn_act_mask] - dyn_tr["delta"][dyn_act_mask]) / (5e-5 * math.sqrt(int(np.sum(dyn_act_mask))))
            e_dyn_i = (sdyn["iq_s"][dyn_act_mask] - dyn_tr["iq"][dyn_act_mask]) / (0.40 * math.sqrt(int(np.sum(dyn_act_mask))))
            e_40p_d = ((s40p["delta_s"] - np.mean(s40p["delta_s"])) - (st40_p["delta"] - np.mean(st40_p["delta"])))[::4] / (5e-5 * math.sqrt(500.0))
            e_40n_d = ((s40n["delta_s"] - np.mean(s40n["delta_s"])) - (st40_n["delta"] - np.mean(st40_n["delta"])))[::4] / (5e-5 * math.sqrt(500.0))
            e_40p_i = (s40p["iq_s"] - st40_p["iq"])[::4] / (0.40 * math.sqrt(500.0))
            e_40n_i = (s40n["iq_s"] - st40_n["iq"])[::4] / (0.40 * math.sqrt(500.0))
            e_prior = np.array([
                (x[0] - s_abs_0) / 0.4e-6, (x[1] - c_abs_0) / 0.4e-6,
                (x[2] - k_depth_0) / 0.015, (x[3] - k_phase_0) / 0.60,
            ], dtype=np.float64) * 0.35
            return np.concatenate([e_dyn_d, e_dyn_i, e_40p_d, e_40n_d, e_40p_i, e_40n_i, e_prior])

        x0_l4a = np.array([s_abs_0, c_abs_0, k_depth_0, k_phase_0], dtype=np.float64)
        u0_l4a = np.clip((x0_l4a - l4a_lo) / l4a_span, 0.01, 0.99)
        lsq_l4a = least_squares(
            res_l4a_u, u0_l4a, bounds=(np.zeros(4), np.ones(4)),
            diff_step=0.04, max_nfev=4, xtol=1e-3, ftol=1e-4, tr_solver="exact",
        )
        x_l4a_opt = l4a_lo + lsq_l4a.x * l4a_span
        s_abs_opt, c_abs_opt, k_depth_opt, k_phase_opt = [float(v) for v in x_l4a_opt]
        p_v13 = apply_l4a(p_v13, x_l4a_opt)

        # STAGE L4B: 8-parameter dynamic refinement
        print("\n=== STAGE L4B: Bulk/Mesh Damping, HMS, Relaxation & Compliance (TRAIN) ===")

        def apply_l4(p_base: Any, x: np.ndarray) -> Any:
            p2 = copy.deepcopy(p_base)
            b_damp, m_damp, hms_w, k_rf_, k_rs_, k_cmp_, z_cmp_, s_k_ = [float(v) for v in x]
            p2.order2_mesh_energy.bulk_damping_Nm_s_per_rad = b_damp
            p2.order2_mesh_energy.damping_Nm_s_per_rad = m_damp
            set_hms_branches(p2, [w0 * hms_w for w0 in HMS_W_BASE], HMS_R_ARCSEC)
            p2.harmonic_mechanics = harmonic_mechanics_namespace_from_dict({
                "enable": True,
                "relaxation_branches": [
                    {"tau_s": 0.04, "stiffness_Nm_per_rad": k_rf_},
                    {"tau_s": 0.40, "stiffness_Nm_per_rad": k_rs_},
                ],
                "compliance_modes": [{"freq_hz": 11.5, "zeta": z_cmp_, "stiffness_Nm_per_rad": k_cmp_}],
                "mesh_quadrant_loss": {
                    "mu_sym": mu_sym_opt, "mu_quad": mu_quad_opt, "preload_Nm": preload_opt,
                    "speed_eps_rad_s": 0.3, "power_scale_W": 15.0,
                },
            })
            p2.trans.spring.k1_positive = float(kp[0]) * s_k_
            p2.trans.spring.k2_positive = float(kp[1]) * s_k_
            p2.trans.spring.k3_positive = float(kp[2]) * s_k_
            p2.trans.spring.k1_negative = float(kn[0]) * s_k_
            p2.trans.spring.k2_negative = float(kn[1]) * s_k_
            p2.trans.spring.k3_negative = float(kn[2]) * s_k_
            p2.trans.spring.k1 = 0.5 * (p2.trans.spring.k1_positive + p2.trans.spring.k1_negative)
            p2.trans.spring.k0 = 0.5 * (p2.trans.spring.k3_positive + p2.trans.spring.k3_negative)
            return p2

        l4_lo = np.array([60.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.08, 0.97], dtype=np.float64)
        l4_hi = np.array([950.0, 100.0, 2.8, 12000.0, 12000.0, 20000.0, 1.0, 1.03], dtype=np.float64)
        l4_span = l4_hi - l4_lo

        def res_l4_u(u: np.ndarray) -> np.ndarray:
            x = l4_lo + u * l4_span
            p_try = apply_l4(p_v13, x)
            sdyn = sim_loaded_dynamic_20khz(p_try, ctrl, dyn_tr, theta_g0, warmup_s=1.20)
            e_dyn_d = (sdyn["delta_s"][dyn_act_mask] - dyn_tr["delta"][dyn_act_mask]) / (5e-5 * math.sqrt(int(np.sum(dyn_act_mask))))
            e_dyn_i = (sdyn["iq_s"][dyn_act_mask] - dyn_tr["iq"][dyn_act_mask]) / (0.40 * math.sqrt(int(np.sum(dyn_act_mask))))
            s40p = sim_loaded_steady_20khz(p_try, ctrl, st40_p, theta_g0, warmup_s=0.30)
            s40n = sim_loaded_steady_20khz(p_try, ctrl, st40_n, theta_g0, warmup_s=0.30)
            e_40p_d = ((s40p["delta_s"] - np.mean(s40p["delta_s"])) - (st40_p["delta"] - np.mean(st40_p["delta"])))[::4] / (5e-5 * math.sqrt(500.0))
            e_40n_d = ((s40n["delta_s"] - np.mean(s40n["delta_s"])) - (st40_n["delta"] - np.mean(st40_n["delta"])))[::4] / (5e-5 * math.sqrt(500.0))
            e_40p_i = (s40p["iq_s"] - st40_p["iq"])[::4] / (0.40 * math.sqrt(500.0))
            e_40n_i = (s40n["iq_s"] - st40_n["iq"])[::4] / (0.40 * math.sqrt(500.0))
            return np.concatenate([e_dyn_d, e_dyn_i, e_40p_d, e_40n_d, e_40p_i, e_40n_i])

        x0_l4 = np.array([480.0, 10.0, 1.6, 2000.0, 400.0, 6000.0, 0.25, 1.0], dtype=np.float64)
        u0_l4 = (x0_l4 - l4_lo) / l4_span
        lsq_l4 = least_squares(
            res_l4_u, u0_l4, bounds=(np.zeros(8), np.ones(8)),
            diff_step=0.04, max_nfev=4, xtol=1e-3, ftol=1e-4, tr_solver="exact",
        )
        x_l4_opt = l4_lo + lsq_l4.x * l4_span
        p_v13 = apply_l4(p_v13, x_l4_opt)
        b_d, m_d, hms_w, k_rf, k_rs, k_cmp, z_cmp, s_k = [float(v) for v in x_l4_opt]
        hms_w_tot = hms_w * sum(HMS_W_BASE)
        print(f"  Stage L4B: bulk_damp={b_d:.1f}, mesh_damp={m_d:.1f}, HMS W_tot={hms_w_tot:.2f} Nm")

        # Save unified v13 JSON
        cand13 = copy.deepcopy(V12_DOC)
        cand13["parameter_set_version"] = 13
        cand13["parameters"]["phys"]["current_to_torque_gain_scale"] = round(s_kt_opt, 6)
        cand13["parameters"]["phys"]["Jm"] = round(float(p_v13.phys.Jm), 10)
        cand13["parameters"]["phys"]["Jl"] = round(float(p_v13.phys.Jl), 10)
        cand13["parameters"]["phys"]["Bm"] = round(float(p_v13.phys.Bm), 10)
        cand13["parameters"]["phys"]["Bl"] = round(float(p_v13.phys.Bl), 8)
        cand13["parameters"]["fric"]["m"]["Tc"] = round(float(p_v13.fric.m.Tc), 8)
        cand13["parameters"]["fric"]["m"]["Ts"] = round(float(p_v13.fric.m.Ts), 8)
        cand13["parameters"]["fric"]["m"]["low_speed_boost"] = round(float(p_v13.fric.m.low_speed_boost), 8)
        cand13["parameters"]["fric"]["l"]["low_speed_boost"] = round(float(p_v13.fric.l.low_speed_boost), 8)
        cand13["parameters"]["trans"]["spring"].update({
            "k1_positive": round(float(p_v13.trans.spring.k1_positive), 4),
            "k1_negative": round(float(p_v13.trans.spring.k1_negative), 4),
            "k2_positive": round(float(p_v13.trans.spring.k2_positive), 4),
            "k2_negative": round(float(p_v13.trans.spring.k2_negative), 4),
            "k3_positive": round(float(p_v13.trans.spring.k3_positive), 4),
            "k3_negative": round(float(p_v13.trans.spring.k3_negative), 4),
            "h1_positive": round(float(p_v13.trans.spring.h1_positive), 8),
            "h2_positive": round(float(p_v13.trans.spring.h2_positive), 8),
            "h1_negative": round(float(p_v13.trans.spring.h1_negative), 8),
            "h2_negative": round(float(p_v13.trans.spring.h2_negative), 8),
            "h1": round(float(p_v13.trans.spring.h1), 8),
            "h2": round(float(p_v13.trans.spring.h2), 8),
            "h0": round(float(p_v13.trans.spring.h0), 8),
            "k1": round(float(p_v13.trans.spring.k1), 4),
            "k0": round(float(p_v13.trans.spring.k0), 4),
            "speed_gain": {
                "enable": True,
                "encoder_counts_per_rev": 524288,
                "speed_count_s": sg_speeds,
                "gain": sg_gains,
                "source": "erob142_120_v4_loaded133Nm_train_10k_40k_80k",
            },
        })
        cand13["parameters"]["trans"]["hms"] = {
            "enable": bool(p_v13.trans.hms.enable),
            "j": [round(float(v), 4) for v in p_v13.trans.hms.j],
            "W": [round(float(v), 6) for v in p_v13.trans.hms.W],
            "r": [round(float(v), 10) for v in p_v13.trans.hms.r],
        }
        cand13["parameters"]["order2_mesh_energy"]["damping_Nm_s_per_rad"] = round(m_d, 4)
        cand13["parameters"]["order2_mesh_energy"]["bulk_damping_Nm_s_per_rad"] = round(b_d, 4)
        cand13["parameters"]["order2_mesh_energy"]["rest_error_gravity_weight"] = 1.0
        cand13["parameters"]["order2_mesh_energy"]["rest_error_abs_sin_rad_per_Nm"] = round(s_abs_opt, 10)
        cand13["parameters"]["order2_mesh_energy"]["rest_error_abs_cos_rad_per_Nm"] = round(c_abs_opt, 10)
        cand13["parameters"]["order2_mesh_energy"]["stiffness_mod_depth"] = round(k_depth_opt, 6)
        cand13["parameters"]["order2_mesh_energy"]["stiffness_phase_rad"] = round(k_phase_opt, 6)
        cand13["parameters"]["harmonic_mechanics"] = {
            "enable": True,
            "relaxation_branches": [
                {"tau_s": 0.04, "stiffness_Nm_per_rad": round(k_rf, 4)},
                {"tau_s": 0.40, "stiffness_Nm_per_rad": round(k_rs, 4)},
            ],
            "compliance_modes": [
                {"freq_hz": 11.5, "zeta": round(z_cmp, 5), "stiffness_Nm_per_rad": round(k_cmp, 4)},
            ],
            "mesh_quadrant_loss": {
                "mu_sym": round(mu_sym_opt, 6),
                "mu_quad": round(mu_quad_opt, 6),
                "preload_Nm": round(preload_opt, 4),
                "speed_eps_rad_s": 0.3,
                "power_scale_W": 15.0,
            },
        }
        cand13["identification_loaded_20261208"] = {
            "date": "2026-12-08",
            "status": "unified_noload_plus_loaded_verified",
            "load_reference_cad": {
                "TauG_Nm": TAUG, "J_ext_kg_m2": J_EXT,
                "mass_kg": 29.639, "com_radius_m": 0.45766, "outer_rod_radius_m": 0.547817,
            },
            "delta_zero_fullrev_noload_rad": round(DELTA_ZERO_TRUE, 8),
            "gravity_phase_theta_g0_rad": round(theta_g0, 6),
            "gravity_pos_peak_deg": round(math.degrees(q_pos_opt), 3),
            "stiffness_policy": "board_TP_4to2_prior_high_torque_k3_locked_low_torque_revised",
            "preload_policy": preload_policy,
            "run_dir": "calibration/erob142_120_v4/data/loaded_133nm",
        }
        cand13_path.write_text(json.dumps(cand13, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")

    # =========================================================================
    # STAGE L5A: COMPLETE 12-CASE LOADED VERIFICATION (v11 vs v12 vs v13)
    # =========================================================================
    print("\n=== STAGE L5A: Full 20 kHz / 40 kHz Verification on ALL 12 LOADED CASES ===")
    models_loaded = {"v11_prior": p_v11, "v12_noload": p_v12, "v13_unified": p_v13}
    loaded_steady_sim: dict[str, dict[str, Any]] = {m: {} for m in models_loaded}
    loaded_steady_rows: dict[str, list[dict[str, Any]]] = {m: [] for m in models_loaded}
    loaded_dyn_sim: dict[str, dict[str, Any]] = {m: {} for m in models_loaded}
    loaded_dyn_metrics: dict[str, dict[str, Any]] = {m: {} for m in models_loaded}

    for mname, mp in models_loaded.items():
        for pid in pair_order:
            for dsign in (1, -1):
                it = pairs[pid][dsign]
                sim = sim_loaded_steady_20khz(mp, ctrl, it, theta_g0, warmup_s=0.35)
                loaded_steady_sim[mname][it["label"]] = sim
                iq_err = sim["iq_s"] - it["iq"]
                q_e = it["thl"]
                B_e = np.column_stack([np.ones_like(q_e), np.sin(q_e), np.cos(q_e), np.sin(2*q_e), np.cos(2*q_e), np.sin(3*q_e), np.cos(3*q_e)])
                cr_e, *_ = np.linalg.lstsq(B_e, it["iq"], rcond=None)
                cs_e, *_ = np.linalg.lstsq(B_e, sim["iq_s"], rcond=None)
                iq_env_rmse = float(np.sqrt(np.mean((B_e @ (cs_e - cr_e)) ** 2)))
                d_err = sim["delta_s"] - it["delta"]
                d_ac_err = (sim["delta_s"] - np.mean(sim["delta_s"])) - (it["delta"] - np.mean(it["delta"]))
                loaded_steady_rows[mname].append({
                    "label": it["label"], "pair_id": pid, "role": it["role"], "wl": abs(it["wl"]),
                    "iq_rmse_A": float(np.sqrt(np.mean(iq_err ** 2))),
                    "iq_env_rmse_A": iq_env_rmse,
                    "iq_max_A": float(np.max(np.abs(iq_err))),
                    "delta_rmse_urad": float(np.sqrt(np.mean(d_err ** 2)) * 1e6),
                    "delta_ac_rmse_urad": float(np.sqrt(np.mean(d_ac_err ** 2)) * 1e6),
                    "delta_mean_err_urad": float(np.mean(d_err) * 1e6),
                })
        for dlbl in ("dyn_stopgo_pos_train", "dyn_stopgo_neg_ho"):
            it = loaded_cases[dlbl]
            sim = sim_loaded_dynamic_20khz(mp, ctrl, it, theta_g0, warmup_s=1.20)
            loaded_dyn_sim[mname][dlbl] = sim
            iq_err = sim["iq_s"] - it["iq"]
            d_err = sim["delta_s"] - it["delta"]
            thl_err = sim["thl_s"] - it["thl_sim"]
            am = it["t"] >= 0.20
            loaded_dyn_metrics[mname][dlbl] = {
                "role": it["role"],
                "iq_rmse_A": float(np.sqrt(np.mean(iq_err ** 2))),
                "iq_rmse_active_A": float(np.sqrt(np.mean(iq_err[am] ** 2))),
                "iq_max_A": float(np.max(np.abs(iq_err))),
                "delta_rmse_urad": float(np.sqrt(np.mean(d_err ** 2)) * 1e6),
                "delta_rmse_active_urad": float(np.sqrt(np.mean(d_err[am] ** 2)) * 1e6),
                "delta_max_urad": float(np.max(np.abs(d_err)) * 1e6),
                "thl_rmse_mrad": float(np.sqrt(np.mean(thl_err ** 2)) * 1e3),
                "thl_rmse_active_mrad": float(np.sqrt(np.mean(thl_err[am] ** 2)) * 1e3),
            }

    loaded_summary: dict[str, Any] = {}
    for mname in models_loaded:
        loaded_summary[mname] = {}
        for role in ("train", "holdout"):
            sub = [r for r in loaded_steady_rows[mname] if r["role"] == role]
            loaded_summary[mname][f"steady_{role}"] = {
                "cases": len(sub),
                "iq_rmse_A": float(np.sqrt(np.mean([r["iq_rmse_A"] ** 2 for r in sub]))),
                "iq_env_rmse_A": float(np.sqrt(np.mean([r["iq_env_rmse_A"] ** 2 for r in sub]))),
                "delta_rmse_urad": float(np.sqrt(np.mean([r["delta_rmse_urad"] ** 2 for r in sub]))),
                "delta_ac_rmse_urad": float(np.sqrt(np.mean([r["delta_ac_rmse_urad"] ** 2 for r in sub]))),
            }
        for dlbl in ("dyn_stopgo_pos_train", "dyn_stopgo_neg_ho"):
            loaded_summary[mname][dlbl] = loaded_dyn_metrics[mname][dlbl]
        sh = loaded_summary[mname]["steady_holdout"]
        sg = loaded_summary[mname]["dyn_stopgo_neg_ho"]
        print(
            f"  [{mname:11s}] HOLDOUT steady: Iq={sh['iq_rmse_A']:.3f} A (env {sh['iq_env_rmse_A']:.3f} A), delta={sh['delta_rmse_urad']:.1f} urad | "
            f"stopgo(-133Nm): Iq={sg['iq_rmse_A']:.3f} A, delta={sg['delta_rmse_urad']:.1f} urad, thl={sg['thl_rmse_mrad']:.3f} mrad"
        )

    # =========================================================================
    # STAGE L5B: RE-VERIFY ALL 27 NO-LOAD CASES WITH UNIFIED v13
    # =========================================================================
    print("\n=== STAGE L5B: No-Load 27-Case Regression Verification with Unified v13 ===")
    nl_cases, _ = nl_cal.load_all_cases()
    p_v13_nl = nl_cal.attach_live_board_runtime(p_v13, use_live_vbus=True)
    nl_pair_order: list[str] = []
    nl_pairs: dict[str, dict[int, dict[str, Any]]] = {}
    for c in nl_cal.MANIFEST["cases"]:
        if c["batch"] == "friction_steady":
            pid = c["pair_id"]
            if pid not in nl_pairs:
                nl_pair_order.append(pid)
                nl_pairs[pid] = {}
            nl_pairs[pid][int(c["direction"])] = nl_cases[c["label"]]

    nl_tr_ierr, nl_ho_ierr, nl_ho_ex_ierr = [], [], []
    nl_tr_dac, nl_ho_dac, nl_tr_iac, nl_ho_iac = [], [], [], []
    for pid in nl_pair_order:
        p_it, n_it = nl_pairs[pid][1], nl_pairs[pid][-1]
        sp_s = nl_cal.simulate_steady_velocity_20khz(p_v13_nl, ctrl, p_it, warmup_s=0.20)
        sn_s = nl_cal.simulate_steady_velocity_20khz(p_v13_nl, ctrl, n_it, warmup_s=0.20)
        ie = 0.5 * (sp_s["iq_mean"] - sn_s["iq_mean"]) - 0.5 * (float(np.mean(sp_s["iq_real"])) - float(np.mean(sn_s["iq_real"])))
        dp_ac = float(np.sqrt(np.mean(((sp_s["delta_sim"] - np.mean(sp_s["delta_sim"])) - (sp_s["delta_real"] - np.mean(sp_s["delta_real"]))) ** 2)) * 1e6)
        dn_ac = float(np.sqrt(np.mean(((sn_s["delta_sim"] - np.mean(sn_s["delta_sim"])) - (sn_s["delta_real"] - np.mean(sn_s["delta_real"]))) ** 2)) * 1e6)
        ip_ac = float(np.sqrt(np.mean(((sp_s["iq_sim"] - np.mean(sp_s["iq_sim"])) - (sp_s["iq_real"] - np.mean(sp_s["iq_real"]))) ** 2)))
        in_ac = float(np.sqrt(np.mean(((sn_s["iq_sim"] - np.mean(sn_s["iq_sim"])) - (sn_s["iq_real"] - np.mean(sn_s["iq_real"]))) ** 2)))
        if p_it["role"] == "train":
            nl_tr_ierr.append(ie); nl_tr_dac.append(0.5 * (dp_ac + dn_ac)); nl_tr_iac.append(0.5 * (ip_ac + in_ac))
        else:
            nl_ho_ierr.append(ie); nl_ho_dac.append(0.5 * (dp_ac + dn_ac)); nl_ho_iac.append(0.5 * (ip_ac + in_ac))
            if "r2" not in pid:
                nl_ho_ex_ierr.append(ie)

    nl_step_metrics = {}
    for lbl in ("js_t4000", "js_t6000", "js_t8000", "js_v10000"):
        it = nl_cases[lbl]
        sim = nl_cal.simulate_current_case_20khz(p_v13_nl, ctrl, it, rec_gap=1)
        sa = nl_cal.fit_step_acc(it["d"]["time_s"], sim["thm_sim"], it["segs"])
        ra = it["real_acc"]
        m_edge = nl_cal.edge_window_mask(it["d"]["time_s"].size, it["segs"])
        nl_step_metrics[lbl] = {
            "acc_rmse": float(np.sqrt(np.mean((sa - ra) ** 2))),
            "gain_err_pct": abs(float(np.mean(np.abs(sa))) - float(np.mean(np.abs(ra)))) / float(np.mean(np.abs(ra))) * 100.0,
            "iq_edge_rmse_A": float(np.sqrt(np.mean((sim["iq_sim"][m_edge] - it["d"]["MotorCurr_A"][m_edge]) ** 2))),
            "iq_rmse_A": float(np.sqrt(np.mean((sim["iq_sim"] - it["d"]["MotorCurr_A"]) ** 2))),
        }

    d_dyn_nl = nl_cases["dyn_rev_h1"]["d"]
    t_dyn_nl = d_dyn_nl["time_s"]
    thm_r_nl = np.unwrap(d_dyn_nl["motor_angle_rad"]) - d_dyn_nl["motor_angle_rad"][0]
    thl_r_nl = np.unwrap(d_dyn_nl["load_angle_rad"]) - d_dyn_nl["load_angle_rad"][0]
    wm_r_nl = np.gradient(thm_r_nl, t_dyn_nl)
    sim_dyn_nl = nl_cal.simulate_current_case_20khz(p_v13_nl, ctrl, nl_cases["dyn_rev_h1"], rec_gap=10)
    thm_s_nl = np.unwrap(sim_dyn_nl["thm_sim"]) - sim_dyn_nl["thm_sim"][0]
    thl_s_nl = np.unwrap(sim_dyn_nl["thl_sim"]) - sim_dyn_nl["thl_sim"][0]
    wm_s_nl = np.gradient(thm_s_nl, t_dyn_nl)
    pm_nl = t_dyn_nl >= 0.165
    noload_v13_check = {
        "train_i_odd_rmse_A": float(np.sqrt(np.mean(np.square(nl_tr_ierr)))),
        "holdout_excl_r2_i_odd_rmse_A": float(np.sqrt(np.mean(np.square(nl_ho_ex_ierr)))),
        "holdout_all_i_odd_rmse_A": float(np.sqrt(np.mean(np.square(nl_ho_ierr)))),
        "train_delta_ac_rmse_urad": float(np.mean(nl_tr_dac)),
        "holdout_delta_ac_rmse_urad": float(np.mean(nl_ho_dac)),
        "train_iq_ac_rmse_A": float(np.mean(nl_tr_iac)),
        "holdout_iq_ac_rmse_A": float(np.mean(nl_ho_iac)),
        "steps": nl_step_metrics,
        "dyn_rev_h1_wm_rmse_rad_s": float(np.sqrt(np.mean((wm_s_nl - wm_r_nl) ** 2))),
        "dyn_rev_h1_wm_post_bk_rad_s": float(np.sqrt(np.mean((wm_s_nl[pm_nl] - wm_r_nl[pm_nl]) ** 2))),
        "dyn_rev_h1_thl_rmse_mrad": float(np.sqrt(np.mean((thl_s_nl - thl_r_nl) ** 2)) * 1e3),
        "dyn_rev_h1_thl_post_bk_mrad": float(np.sqrt(np.mean((thl_s_nl[pm_nl] - thl_r_nl[pm_nl]) ** 2)) * 1e3),
        "dyn_rev_h1_iq_rmse_A": float(np.sqrt(np.mean((sim_dyn_nl["iq_sim"] - d_dyn_nl["MotorCurr_A"]) ** 2))),
    }
    print(
        f"  [v13_unified] NO-LOAD 27-CASE CHECK: I_odd HO(3)={noload_v13_check['holdout_excl_r2_i_odd_rmse_A']:.4f} A | "
        f"dAC={noload_v13_check['holdout_delta_ac_rmse_urad']:.1f} urad | "
        f"dyn_rev_h1 wm={noload_v13_check['dyn_rev_h1_wm_rmse_rad_s']:.2f} rad/s"
    )

    results = {
        "mode": "verify_only" if args.verify_only else "full_calibration",
        "elapsed_s": round(time.perf_counter() - t0, 2),
        "delta_zero_1k_rad": DELTA_ZERO_1K,
        "delta_zero_fullrev_rad": DELTA_ZERO_TRUE,
        "s_kt": s_kt_opt, "kt_eff_Nm_per_A": KT_NOM * s_kt_opt,
        "theta_g0_rad": theta_g0, "q_pos_peak_deg": math.degrees(q_pos_opt),
        "mu_sym": mu_sym_opt, "mu_quad": mu_quad_opt, "preload_Nm": preload_opt,
        "stiffness_board_vs_revised": {
            "board_4to2": board_4to2,
            "pos_metrics": mp_stiff,
            "neg_metrics": mn_stiff,
            "kp_final": [float(p_v13.trans.spring.k1_positive), float(p_v13.trans.spring.k2_positive), float(p_v13.trans.spring.k3_positive), float(p_v13.trans.spring.h1_positive), float(p_v13.trans.spring.h2_positive)],
            "kn_final": [float(p_v13.trans.spring.k1_negative), float(p_v13.trans.spring.k2_negative), float(p_v13.trans.spring.k3_negative), float(p_v13.trans.spring.h1_negative), float(p_v13.trans.spring.h2_negative)],
        },
        "o2_loaded": {
            "rest_error_abs_sin_rad_per_Nm": s_abs_opt,
            "rest_error_abs_cos_rad_per_Nm": c_abs_opt,
            "stiffness_mod_depth": k_depth_opt,
            "stiffness_phase_rad": k_phase_opt,
        },
        "speed_gain": {"speeds": sg_speeds, "gains": sg_gains},
        "l4_params": {
            "bulk_damp": b_d, "mesh_damp": m_d, "hms_W_tot_Nm": hms_w_tot,
            "k_rel_fast": k_rf, "k_rel_slow": k_rs, "k_cmp": k_cmp, "zeta_cmp": z_cmp, "s_k_sym": s_k,
        },
        "loaded_summary": loaded_summary,
        "loaded_steady_rows": loaded_steady_rows,
        "noload_27case_v13_check": noload_v13_check,
    }
    (RESULTS_DIR / "loaded_results.json").write_text(json.dumps(results, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")

    # =========================================================================
    # FIGURE 5: 4-Quadrant Loaded Full-Revolution Current Alignment
    # =========================================================================
    fig, axes = plt.subplots(2, 2, figsize=(13.2, 8.2))
    plot_specs = [
        ("train_p10000", "Train +10,000 cnt/s (0.120 rad/s)"),
        ("holdout_p25000", "Blind Holdout +25,000 cnt/s (0.300 rad/s)"),
        ("holdout_n60000", "Blind Holdout -60,000 cnt/s (-0.719 rad/s)"),
        ("train_p80000", "Train +80,000 cnt/s (0.959 rad/s)"),
    ]
    for ax, (lbl, ttl) in zip(axes.flat, plot_specs):
        it = loaded_cases[lbl]
        so = loaded_steady_sim["v11_prior"][lbl]
        s12 = loaded_steady_sim["v12_noload"][lbl]
        sn = loaded_steady_sim["v13_unified"][lbl]
        q_deg = np.rad2deg(np.mod(it["thl"] - theta_g0, TWO_PI))
        order = np.argsort(q_deg)
        r_o = float(np.sqrt(np.mean((so["iq_s"] - it["iq"]) ** 2)))
        r_12 = float(np.sqrt(np.mean((s12["iq_s"] - it["iq"]) ** 2)))
        r_n = float(np.sqrt(np.mean((sn["iq_s"] - it["iq"]) ** 2)))
        ax.plot(q_deg[order], it["iq"][order], color="#1f77b4", lw=1.6, label="Measured MotorCurr")
        ax.plot(q_deg[order], so["iq_s"][order], "--", color="#9aa0a6", lw=1.2, label=f"Prior v11 (RMSE={r_o:.3f} A)")
        ax.plot(q_deg[order], s12["iq_s"][order], ":", color="#4292c6", lw=1.2, label=f"No-Load v12 (RMSE={r_12:.3f} A)")
        ax.plot(q_deg[order], sn["iq_s"][order], color="#d95f02", lw=1.6, label=f"Unified v13 (RMSE={r_n:.3f} A)")
        ax.axhline(0.0, color="0.4", lw=0.7)
        ax.axvline(90.0, color="0.7", ls=":", lw=0.9)
        ax.axvline(270.0, color="0.7", ls=":", lw=0.9)
        ax.set_title(ttl)
        ax.set_xlabel("Angle Relative to Gravity Zero θ_l − θ_g0 (deg)")
        ax.set_ylabel("Phase Current iq (A)")
        ax.grid(True, alpha=0.25)
        ax.legend(loc="best", fontsize=8.0)
    fig.suptitle(
        f"eRob142-120 V4 Loaded 133.02 N·m Four-Quadrant Current (20 kHz Closed-Loop: s_Kt={s_kt_opt:.4f}, μ_sym={mu_sym_opt:.4f}, μ_quad={mu_quad_opt:+.4f}, preload={preload_opt:.1f} N·m)\n"
        f"Train RMSE: {loaded_summary['v11_prior']['steady_train']['iq_rmse_A']:.3f} → {loaded_summary['v13_unified']['steady_train']['iq_rmse_A']:.3f} A  |  "
        f"Blind Holdout (±25k/±60k) RMSE: {loaded_summary['v11_prior']['steady_holdout']['iq_rmse_A']:.3f} → {loaded_summary['v13_unified']['steady_holdout']['iq_rmse_A']:.3f} A "
        f"(Envelope {loaded_summary['v13_unified']['steady_holdout']['iq_env_rmse_A']:.3f} A)",
        fontsize=10.8,
    )
    fig.tight_layout()
    fig.savefig(FIGURES_DIR / "05_loaded_four_quadrant_current.png", dpi=170)
    plt.close(fig)

    # =========================================================================
    # FIGURE 6: Board 4->2 Stiffness vs Revised Stiffness & speed_gain
    # =========================================================================
    fig, axes = plt.subplots(1, 2, figsize=(13.2, 5.4))
    d_grid_mrad = np.linspace(-1.25, 1.25, 501)

    def eval_spring_curve_params(p_obj, d_rad_arr):
        sp_o = p_obj.trans.spring
        hg = 0.5 * float(p_obj.trans.backlash.total_gap_rad)
        out = []
        for x in d_rad_arr:
            xe = math.copysign(max(0.0, abs(x) - hg), x)
            out.append(float(_asymmetric_three_segment_spring_nb(
                xe, sp_o.k1_positive, sp_o.k1_negative, sp_o.k2_positive, sp_o.k2_negative,
                sp_o.k3_positive, sp_o.k3_negative, sp_o.h1_positive, sp_o.h2_positive,
                sp_o.h1_negative, sp_o.h2_negative,
            )))
        return np.asarray(out)

    p_board42 = copy.deepcopy(p_v12)
    p_board42.trans.spring.k1_positive, p_board42.trans.spring.k2_positive, p_board42.trans.spring.k3_positive = board_4to2["kp"]
    p_board42.trans.spring.h1_positive, p_board42.trans.spring.h2_positive = board_4to2["hp"]
    p_board42.trans.spring.k1_negative, p_board42.trans.spring.k2_negative, p_board42.trans.spring.k3_negative = board_4to2["kn"]
    p_board42.trans.spring.h1_negative, p_board42.trans.spring.h2_negative = board_4to2["hn"]

    t_b42 = eval_spring_curve_params(p_board42, d_grid_mrad * 1e-3)
    t_v13 = eval_spring_curve_params(p_v13, d_grid_mrad * 1e-3)
    axes[0].scatter(d_ev10 * 1e3, tau_g_grid, s=10, alpha=0.55, color="#1f77b4", label="Measured ±10k Even-Part Twist")
    axes[0].plot(d_grid_mrad, t_b42, "--", color="#666666", lw=1.7, label="Board Pre-Stored Stiffness (TP 4→2 Prior)")
    axes[0].plot(d_grid_mrad, t_v13, "-", color="#d95f02", lw=2.1, label="Unified v13 (High-Torque k3 Locked + Low-Torque Revised)")
    axes[0].set_title("±133.0 N·m Board Stiffness Prior vs. Revised 3-Segment Curve")
    axes[0].set_xlabel("Output Torsion Angle δ_even (mrad)")
    axes[0].set_ylabel("Gravity Load Torque τ_g (N·m)")
    axes[0].grid(True, alpha=0.25)
    axes[0].legend(loc="upper left", fontsize=8.3)

    v_plot = np.linspace(10000, 100000, 100)
    g_v11_line = np.interp(v_plot, V12_DOC["parameters"]["trans"]["spring"]["speed_gain"]["speed_count_s"],
                           V12_DOC["parameters"]["trans"]["spring"]["speed_gain"]["gain"])
    g_v13_line = np.interp(v_plot, sg_speeds, sg_gains)
    tp_v = np.array(BOARD["board_torque_model"]["TPVelNode"], float)
    tp_g = np.array(BOARD["board_torque_model"]["TPKGainQ16"], float)
    pm = tp_v > 0
    tp_g_norm = tp_g[pm] / np.interp(10000.0, tp_v[pm], tp_g[pm])
    axes[1].plot(v_plot / 1000.0, g_v11_line, "--", color="#9aa0a6", lw=1.5, label="Prior speed_gain (Transferred from eRob110)")
    axes[1].plot(v_plot / 1000.0, g_v13_line, "-", color="#d95f02", lw=2.1, label="Unified v13 speed_gain (Fitted on Train)")
    axes[1].plot(tp_v[pm] / 1000.0, tp_g_norm, ":", color="#555555", lw=1.6, label="Board TPKGainQ16 (Normalized to 10k)")
    tr_spds = [10, 40, 80]
    tr_rats = [d10_amp / grid_by_pid[p]["d_amp"] for p in ("train_10000", "train_40000", "train_80000")]
    ho_spds = [25, 60]
    ho_rats = [d10_amp / grid_by_pid[p]["d_amp"] for p in ("holdout_25000", "holdout_60000")]
    axes[1].scatter(tr_spds, tr_rats, s=68, color="#1f77b4", zorder=5, label="Measured Train (10k / 40k / 80k)")
    axes[1].scatter(ho_spds, ho_rats, s=80, marker="D", color="#2ca02c", edgecolor="k", lw=0.8, zorder=6, label="Measured Blind Holdout (25k / 60k)")
    axes[1].set_xlim(5, 100)
    axes[1].set_ylim(0.99, 1.18)
    axes[1].set_title("Speed-Dependent Stiffness Gain Cross-Speed Validation (+14.0% @ 80k)")
    axes[1].set_xlabel("Output Speed |v| (k count/s)")
    axes[1].set_ylabel("Effective Stiffness Ratio Relative to 10k cnt/s")
    axes[1].grid(True, alpha=0.25)
    axes[1].legend(loc="upper left", fontsize=8.1)
    fig.tight_layout()
    fig.savefig(FIGURES_DIR / "06_loaded_stiffness_and_speed_gain.png", dpi=170)
    plt.close(fig)

    # =========================================================================
    # FIGURE 7: 500 Hz Dynamic Stop-Go + Dwell Ringing (Train +133 vs Blind -133 Nm)
    # =========================================================================
    fig, axes = plt.subplots(3, 2, figsize=(13.6, 9.6), sharex="col")
    for col, (dlbl, title_tag) in enumerate([
        ("dyn_stopgo_pos_train", "Train: +133 N·m Stop-Go & Reversal (dyn_stopgo_pos_train)"),
        ("dyn_stopgo_neg_ho", "Blind Holdout: -133 N·m Opposite Cantilever (dyn_stopgo_neg_ho)"),
    ]):
        it = loaded_cases[dlbl]
        t_s = it["t"]
        so = loaded_dyn_sim["v11_prior"][dlbl]
        sn = loaded_dyn_sim["v13_unified"][dlbl]
        dmo = loaded_dyn_metrics["v11_prior"][dlbl]
        dmn = loaded_dyn_metrics["v13_unified"][dlbl]

        axes[0, col].plot(t_s, it["iq"], color="#1f77b4", lw=1.4, label="Measured MotorCurr")
        axes[0, col].plot(t_s, so["iq_s"], "--", color="#9aa0a6", lw=1.2, label=f"Prior v11 (RMSE={dmo['iq_rmse_A']:.3f} A)")
        axes[0, col].plot(t_s, sn["iq_s"], color="#d95f02", lw=1.4, label=f"Unified v13 (RMSE={dmn['iq_rmse_A']:.3f} A)")
        axes[0, col].set_title(title_tag)
        axes[0, col].set_ylabel("Phase Current iq (A)")
        axes[0, col].grid(True, alpha=0.25)
        axes[0, col].legend(loc="best", fontsize=8.2)

        axes[1, col].plot(t_s, it["delta"] * 1e3, color="#1f77b4", lw=1.5, label="Measured Dual-Encoder Twist δ")
        axes[1, col].plot(t_s, so["delta_s"] * 1e3, "--", color="#9aa0a6", lw=1.2, label=f"Prior v11 (RMSE={dmo['delta_rmse_urad']:.1f} μrad)")
        axes[1, col].plot(t_s, sn["delta_s"] * 1e3, color="#d95f02", lw=1.5, label=f"Unified v13 (RMSE={dmn['delta_rmse_urad']:.1f} μrad)")
        axes[1, col].set_ylabel("Dual-Encoder Twist δ (mrad)")
        axes[1, col].grid(True, alpha=0.25)
        axes[1, col].legend(loc="best", fontsize=8.2)

        e_r = (it["thl_sim"] - it["qref_sim"]) * 1e3
        e_o = (so["thl_s"] - it["qref_sim"]) * 1e3
        e_n = (sn["thl_s"] - it["qref_sim"]) * 1e3
        axes[2, col].plot(t_s, e_r, color="#1f77b4", lw=1.4, label="Measured Tracking Error (θ_l − PosRef)")
        axes[2, col].plot(t_s, e_o, "--", color="#9aa0a6", lw=1.2, label=f"Prior v11 (θ_l RMSE={dmo['thl_rmse_mrad']:.3f} mrad)")
        axes[2, col].plot(t_s, e_n, color="#d95f02", lw=1.4, label=f"Unified v13 (θ_l RMSE={dmn['thl_rmse_mrad']:.3f} mrad)")
        axes[2, col].set_xlabel("Time (s)")
        axes[2, col].set_ylabel("Output Tracking Error (mrad)")
        axes[2, col].grid(True, alpha=0.25)
        axes[2, col].legend(loc="best", fontsize=8.2)
    fig.suptitle("eRob142-120 V4 High-Gravity Stop-Go Ringing, Dwell Relaxation & Reversal (20 kHz Closed-Loop Driven by PosRef)", fontsize=12.0)
    fig.tight_layout()
    fig.savefig(FIGURES_DIR / "07_loaded_dynamic_stopgo_train_and_blind.png", dpi=170)
    plt.close(fig)

    # =========================================================================
    # FIGURE 8: Unified 39-Case Blind Holdout Scoreboard (v11 vs v12 vs v13)
    # =========================================================================
    fig, axes = plt.subplots(1, 2, figsize=(13.2, 5.4))
    nl_res = json.loads((RESULTS_DIR / "noload_results.json").read_text(encoding="utf-8-sig"))
    cats = ["No-Load Steady\nBlind I_odd (A)", "Loaded Steady\nBlind ±25k/±60k (A)", "Loaded Stop-Go\nBlind -133 Nm Iq (A)"]
    v11_vals = [
        nl_res["steady_summary"]["v11_prior"]["holdout_excl_r2"]["i_odd_rmse_A"],
        loaded_summary["v11_prior"]["steady_holdout"]["iq_rmse_A"],
        loaded_summary["v11_prior"]["dyn_stopgo_neg_ho"]["iq_rmse_A"],
    ]
    v12_vals = [
        nl_res["steady_summary"]["v12_candidate"]["holdout_excl_r2"]["i_odd_rmse_A"],
        loaded_summary["v12_noload"]["steady_holdout"]["iq_rmse_A"],
        loaded_summary["v12_noload"]["dyn_stopgo_neg_ho"]["iq_rmse_A"],
    ]
    v13_vals = [
        noload_v13_check["holdout_excl_r2_i_odd_rmse_A"],
        loaded_summary["v13_unified"]["steady_holdout"]["iq_rmse_A"],
        loaded_summary["v13_unified"]["dyn_stopgo_neg_ho"]["iq_rmse_A"],
    ]
    x = np.arange(len(cats))
    w = 0.25
    b1 = axes[0].bar(x - w, v11_vals, w, color="#9aa0a6", label="Uncalibrated Prior v11")
    b2 = axes[0].bar(x, v12_vals, w, color="#6baed6", label="No-Load Calibrated v12")
    b3 = axes[0].bar(x + w, v13_vals, w, color="#d95f02", label="Unified No-Load + Loaded v13")
    for bars in (b1, b2, b3):
        for bar in bars:
            h = bar.get_height()
            axes[0].text(bar.get_x() + bar.get_width() / 2, h + 0.05, f"{h:.3f}", ha="center", va="bottom", fontsize=8.2)
    axes[0].set_xticks(x); axes[0].set_xticklabels(cats)
    axes[0].set_ylim(0.0, max(v11_vals + v12_vals + v13_vals) * 1.22)
    axes[0].set_ylabel("Blind Holdout Current RMSE (A)")
    axes[0].set_title("Blind Holdout Current Comparison (Lower Is Better)")
    axes[0].grid(True, axis="y", alpha=0.25)
    axes[0].legend(loc="upper left", fontsize=8.4)

    cats2 = ["No-Load Twist AC\nBlind (μrad)", "Loaded Steady Twist\nBlind ±25k/±60k (μrad)", "Loaded Stop-Go Twist\nBlind -133 Nm (μrad)"]
    v11_d = [
        nl_res["steady_summary"]["v11_prior"]["holdout"]["delta_ac_rmse_urad"],
        loaded_summary["v11_prior"]["steady_holdout"]["delta_rmse_urad"],
        loaded_summary["v11_prior"]["dyn_stopgo_neg_ho"]["delta_rmse_urad"],
    ]
    v12_d = [
        nl_res["steady_summary"]["v12_candidate"]["holdout"]["delta_ac_rmse_urad"],
        loaded_summary["v12_noload"]["steady_holdout"]["delta_rmse_urad"],
        loaded_summary["v12_noload"]["dyn_stopgo_neg_ho"]["delta_rmse_urad"],
    ]
    v13_d = [
        noload_v13_check["holdout_delta_ac_rmse_urad"],
        loaded_summary["v13_unified"]["steady_holdout"]["delta_rmse_urad"],
        loaded_summary["v13_unified"]["dyn_stopgo_neg_ho"]["delta_rmse_urad"],
    ]
    x2 = np.arange(len(cats2))
    b1 = axes[1].bar(x2 - w, v11_d, w, color="#9aa0a6", label="Uncalibrated Prior v11")
    b2 = axes[1].bar(x2, v12_d, w, color="#6baed6", label="No-Load Calibrated v12")
    b3 = axes[1].bar(x2 + w, v13_d, w, color="#d95f02", label="Unified No-Load + Loaded v13")
    for bars in (b1, b2, b3):
        for bar in bars:
            h = bar.get_height()
            axes[1].text(bar.get_x() + bar.get_width() / 2, h + 3.0, f"{h:.1f}", ha="center", va="bottom", fontsize=8.2)
    axes[1].set_xticks(x2); axes[1].set_xticklabels(cats2)
    axes[1].set_ylim(0.0, max(v11_d + v12_d + v13_d) * 1.24)
    axes[1].set_ylabel("Blind Holdout Dual-Encoder Twist RMSE (μrad)")
    axes[1].set_title("Blind Holdout Torsion Angle Comparison (Lower Is Better)")
    axes[1].grid(True, axis="y", alpha=0.25)
    axes[1].legend(loc="upper left", fontsize=8.4)
    fig.suptitle("eRob142-120 V4 Unified Pure-Physics Parameter Set v13: 39-Case Frozen Blind Holdout Scoreboard", fontsize=12.0)
    fig.tight_layout()
    fig.savefig(FIGURES_DIR / "08_unified_39case_blind_scoreboard.png", dpi=170)
    plt.close(fig)

    print(f"\n=== STAGE B UNIFIED 39-CASE COMPLETE in {time.perf_counter() - t0:.2f} s ===")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
