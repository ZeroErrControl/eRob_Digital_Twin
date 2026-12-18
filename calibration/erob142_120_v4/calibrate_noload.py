"""Stage A: 20 kHz / 40 kHz pure-mechanistic closed-loop no-load calibration & blind holdout
verification for ZeroErr eRob142-120 V4 (27 cases: 17 train + 10 frozen blind holdout).

Usage (from repository root):
    python calibration/erob142_120_v4/calibrate_noload.py                 # Full Stage 0-4 fitting + verification
    python calibration/erob142_120_v4/calibrate_noload.py --verify-only   # Fast 27-case verification from saved v12 JSON

Scope & Frozen Split:
    - Fixed motor electrical datasheet parameters: R = 0.059 Ohm, nominal Kt = 0.22 N*m/A,
      current_to_torque_gain_scale = 1.0 (not observable under no-load; resolved in Stage B),
      pole_pairs = 5, psi_f = 0.021051813633309255 V*s/rad, N = 120, Nkin = 121.
    - Closed-loop equivalent inductance phys.L: identified from 20 kHz current steps
      (TRAIN: js_t4000, js_t6000, js_t8000; FROZEN BLIND HOLDOUT: js_v10000).
    - Live board servo gains (Pos=550, Vel=4000, VelKi=25, Curr=25, CurrKi=20),
      exact Q16 velocity filters, and iC-MU FILT5 encoder delay (motor_mpc=64, load_mpc=32).
    - Board TPPosPWL / TPNegPWL converted to initial asym_pwl3 spring prior (~120 kNm/rad).
    - TRAIN (17): js_t4000/t6000/t8000; steady pairs +-1k, +-3k, +-10k_r1, +-20k, +-45k, +-60k, +-120k cnt/s.
    - FROZEN BLIND HOLDOUT (10): js_v10000 (+-10 A), dyn_rev_h1 (+-4.5 A 4-reversal + coast-down),
      steady pairs +-5k, +-30k, +-80k, +-10k_r2 cnt/s.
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
from scipy.optimize import least_squares, minimize

plt.rcParams.update({
    "font.sans-serif": ["DejaVu Sans", "Arial", "Helvetica"],
    "axes.unicode_minus": False,
    "font.size": 10.2,
})

EXAMPLE_DIR = Path(__file__).resolve().parent
REPO_ROOT = EXAMPLE_DIR.parents[1]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from parameters.registry import _parameter_set_from_document
from parameters.schema import _controller_vector_for_runtime
from engine.runtime import joint_servo_loop_hms_two_inertia_numba
from engine.runtime.ic_mu_filter import filt5_phase_latency_s
from engine.runtime.two_inertia import _asymmetric_three_segment_spring_nb

DATA_DIR = EXAMPLE_DIR / "data"
NOLOAD_DATA_DIR = DATA_DIR / "noload"
RESULTS_DIR = EXAMPLE_DIR / "results"
FIGURES_DIR = RESULTS_DIR / "figures"
RESULTS_DIR.mkdir(parents=True, exist_ok=True)
FIGURES_DIR.mkdir(parents=True, exist_ok=True)

MANIFEST = json.loads((NOLOAD_DATA_DIR / "manifest.json").read_text(encoding="utf-8-sig"))
BOARD = json.loads((DATA_DIR / "board_snapshot.json").read_text(encoding="utf-8-sig"))
V11_DOC = json.loads((DATA_DIR / "prior_v11.json").read_text(encoding="utf-8-sig"))

TWO_PI = 2.0 * math.pi
NKIN = 121.0
MCPR = 131072.0
LCPR = 524288.0
MOTOR_MPC = 64
LOAD_MPC = 32
POLE_PAIRS = 5
FS = 20000.0
KT_NOM = float(V11_DOC["parameters"]["phys"]["Kt"])  # 0.22 N*m/A
VBUS_LIVE = float(BOARD["state_before"]["VBus_mV"]) / 1000.0
VEL_FB_Q16 = list(BOARD["servo_gains_and_filters"]["VelFilt_fb_Q16"])
VEL_OUT_Q16 = list(BOARD["servo_gains_and_filters"]["VelFilt_out_Q16"])

# Exact board TPPosPWL / TPNegPWL conversion:
#   k [Nm/rad] = raw_k / (2*pi / 524288 * 1000 * 65536) = raw_k / 785.3981633974483
#   h [rad]    = raw_h / 256 * (2*pi / 524288)
TP_K_DIV = (TWO_PI / LCPR) * 1000.0 * 65536.0
TP_H_MUL = (TWO_PI / LCPR) / 256.0


def read_csv(path: Path) -> dict[str, np.ndarray]:
    with path.open("r", encoding="utf-8-sig", newline="") as f:
        rows = list(csv.DictReader(f))
    return {k: np.asarray([float(r[k]) for r in rows], dtype=np.float64) for k in rows[0]}


def active_segments(ref_a: np.ndarray, amp_a: float) -> list[tuple[int, int]]:
    active = np.abs(ref_a) >= 0.80 * amp_a
    starts = np.flatnonzero(active & ~np.r_[False, active[:-1]])
    stops = np.flatnonzero(~active & np.r_[False, active[:-1]])
    if active[-1]:
        stops = np.r_[stops, active.size]
    return [(int(a), int(b)) for a, b in zip(starts, stops)]


def fit_step_acc(
    time_s: np.ndarray,
    angle_rad: np.ndarray,
    segs: list[tuple[int, int]],
    delay_s: float = 0.0010,
    end_s: float = 0.0048,
    margin_s: float = 0.0005,
) -> np.ndarray:
    dt = float(np.median(np.diff(time_s)))
    ang = np.unwrap(angle_rad)
    accs = []
    for a, b in segs:
        l = a + int(round(delay_s / dt))
        r = min(a + int(round(end_s / dt)), b - int(round(margin_s / dt)))
        x = time_s[l:r] - float(np.mean(time_s[l:r]))
        coef, *_ = np.linalg.lstsq(np.column_stack([x * x, x, np.ones_like(x)]), ang[l:r], rcond=None)
        accs.append(float(2.0 * coef[0]))
    return np.asarray(accs, dtype=np.float64)


def spring_torque(params: Any, delta_rad: float) -> float:
    sp = params.trans.spring
    return float(_asymmetric_three_segment_spring_nb(
        delta_rad, sp.k1_positive, sp.k1_negative,
        sp.k2_positive, sp.k2_negative, sp.k3_positive, sp.k3_negative,
        sp.h1_positive, sp.h2_positive, sp.h1_negative, sp.h2_negative,
    ))


def build_board_spring_prior() -> dict[str, float]:
    tp_p = BOARD["board_torque_model"]["TPPosPWL"]
    tp_n = BOARD["board_torque_model"]["TPNegPWL"]
    k1p, k2p, k3p = tp_p[0] / TP_K_DIV, tp_p[1] / TP_K_DIV, tp_p[2] / TP_K_DIV
    h1p, h2p = tp_p[3] * TP_H_MUL, tp_p[4] * TP_H_MUL
    k1n, k2n, k3n = tp_n[0] / TP_K_DIV, tp_n[1] / TP_K_DIV, tp_n[2] / TP_K_DIV
    h1n, h2n = tp_n[3] * TP_H_MUL, tp_n[4] * TP_H_MUL
    return {
        "k1_positive": k1p, "k2_positive": k2p, "k3_positive": k3p,
        "h1_positive": h1p, "h2_positive": h2p,
        "k1_negative": k1n, "k2_negative": k2n, "k3_negative": k3n,
        "h1_negative": h1n, "h2_negative": h2n,
        "k1": 0.5 * (k1p + k1n), "k0": 0.5 * (k3p + k3n),
        "h1": 0.5 * (h1p + h1n), "h2": 0.5 * (h2p + h2n), "h0": 0.5 * (h2p + h2n),
    }


def make_runnable_prior_doc() -> dict[str, Any]:
    """Populate uninitialized fields in prior_v11.json with clean neutral/board priors for simulation."""
    doc = copy.deepcopy(V11_DOC)
    sp_prior = build_board_spring_prior()
    doc["parameters"]["phys"]["L"] = 0.0005  # neutral electrical prior before Stage 0
    doc["parameters"]["phys"]["Bm"] = 0.0005
    doc["parameters"]["phys"]["Bl"] = 0.0
    doc["parameters"]["fric"]["m"].update({
        "Tc": 0.15, "Ts": 0.18, "low_speed_boost": 0.0,
        "low_speed_ws": 1e12, "low_speed_p": 1.0, "low_speed_w_eps": 40.0,
    })
    doc["parameters"]["fric"]["l"].update({
        "Tc": 1.5, "Ts": 1.8, "low_speed_boost": 0.0,
        "low_speed_ws": 1e12, "low_speed_p": 1.0, "low_speed_w_eps": 0.4,
    })
    doc["parameters"]["trans"]["spring"].update(sp_prior)
    doc["parameters"]["filt"]["velocity_feedback_q16"] = list(VEL_FB_Q16)
    doc["parameters"]["filt"]["velocity_pi_output_q16"] = list(VEL_OUT_Q16)
    doc["parameters"]["enc"]["encoder_filter"] = {
        "motor_filt": 5, "load_filt": 5, "motor_mpc": MOTOR_MPC, "load_mpc": LOAD_MPC,
    }
    doc["parameters"]["obs"].update({
        "current_sampling": {"enable": False, "error_sin_A": 0.0, "error_cos_A": 0.0, "electrical_zero_rad": 0.0},
        "menc_o2_enable": False, "menc_o2_sin_rad": 0.0, "menc_o2_cos_rad": 0.0,
        "load_o1_sin_rad": 0.0, "load_o1_cos_rad": 0.0,
    })
    doc["parameters"]["order2_mesh_energy"].update({
        "enable": False,
        "rest_error_amp_rad": 0.0,
        "rest_error_phase_rad": 0.0,
        "rest_error_abs_sin_rad_per_Nm": 0.0,
        "rest_error_abs_cos_rad_per_Nm": 0.0,
        "stiffness_mod_depth": 0.0,
        "stiffness_phase_rad": 0.0,
        "damping_Nm_s_per_rad": 0.0,
        "backbone_rest_error_enable": True,
        "relative_mesh_phase": True,
        "rest_error_o4_sin_rad": 0.0,
        "rest_error_o4_cos_rad": 0.0,
    })
    return doc


def attach_live_board_runtime(params: Any, *, use_live_vbus: bool = True) -> Any:
    p = copy.deepcopy(params)
    if use_live_vbus:
        p.phys.Vdc = VBUS_LIVE
    p.filt.velocity_feedback_q16 = list(VEL_FB_Q16)
    p.filt.velocity_pi_output_q16 = list(VEL_OUT_Q16)
    p.enc.encoder_filter = SimpleNamespace(motor_filt=5, load_filt=5, motor_mpc=MOTOR_MPC, load_mpc=LOAD_MPC)
    return p


def load_all_cases() -> tuple[dict[str, dict[str, Any]], float]:
    raw_cases: dict[str, dict[str, Any]] = {}
    vel_list = []
    for c in MANIFEST["cases"]:
        d = read_csv(NOLOAD_DATA_DIR / c["normalized"])
        item = {"meta": c, "d": d, "label": c["label"], "role": c["role"], "batch": c["batch"]}
        if c["batch"] == "friction_steady":
            t = d["time_s"]
            thm = np.unwrap(d["MotorEncPos"] * (TWO_PI / MCPR))
            thl = np.unwrap(d["LoadEncPos"] * (TWO_PI / LCPR))
            tc = t - t.mean()
            wm = float(np.dot(tc, thm - thm.mean()) / np.dot(tc, tc))
            wl = float(np.dot(tc, thl - thl.mean()) / np.dot(tc, tc))
            item.update(
                t=t, thm=thm, thl=thl, wm=wm, wl=wl, raw_delta=thm / NKIN - thl,
                iq=d["MotorCurr_A"], spd=d["SpdActual"],
                rec_gap=int(c["rec_gap"]), pair_id=c["pair_id"], direction=int(c["direction"]),
                T_avg=0.5 * (float(c["temperature_start_c"]) + float(c["temperature_end_c"])),
            )
            vel_list.append(item)
        elif c["batch"] == "Jm_current_step_excitation":
            amp = float(c["current_step"]["amplitude_mA"]) / 1000.0
            segs = active_segments(d["CurrRef_A"], amp)
            real_acc = fit_step_acc(d["time_s"], d["motor_angle_rad"], segs)
            item.update(amp=amp, segs=segs, real_acc=real_acc)
        raw_cases[c["label"]] = item

    p1 = raw_cases["train_p01000_r1"]
    n1 = raw_cases["train_n01000_r1"]
    delta_zero = 0.5 * (float(np.median(p1["raw_delta"])) + float(np.median(n1["raw_delta"])))
    for item in vel_list:
        med = float(np.median(item["raw_delta"]))
        k2pi = round((med - delta_zero) / TWO_PI)
        item["delta_aligned"] = item["raw_delta"] - k2pi * TWO_PI - delta_zero
        item["thl_sim"] = item["thl"] + k2pi * TWO_PI + delta_zero
    return raw_cases, delta_zero


def simulate_steady_velocity_20khz(
    params: Any,
    ctrl: Any,
    item: dict[str, Any],
    *,
    warmup_s: float = 0.20,
    max_record_s: float | None = None,
) -> dict[str, Any]:
    p = copy.deepcopy(params)
    wl = float(item["wl"])
    t_real = item["t"]
    rec_gap = int(item["rec_gap"])
    if max_record_s is not None and t_real[-1] > max_record_s:
        n_keep = int(np.searchsorted(t_real, max_record_s, side="right"))
        n_keep = max(20, min(n_keep, t_real.size))
    else:
        n_keep = t_real.size

    ramp_s = min(0.08, 0.4 * warmup_s)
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

    opti = _controller_vector_for_runtime(ctrl, p, 1)
    res = joint_servo_loop_hms_two_inertia_numba(
        q_ref, t_20k, opti, p, ctrl_mode=1,
        rng=np.random.default_rng(20261208),
        capture_fields=("theta_m_meas", "theta_l_meas", "omega_l", "iq_meas"),
        noise_pair=np.zeros((n_tot, 2), dtype=np.float64),
    )
    h = res.histories
    idx = n_warm + np.arange(n_keep) * rec_gap
    iq_sim = np.asarray(h["iq_meas"], dtype=np.float64)[idx]
    thm_sim = np.asarray(h["theta_m_meas"], dtype=np.float64)[idx]
    thl_sim = np.asarray(h["theta_l_meas"], dtype=np.float64)[idx]
    delta_sim = thm_sim / NKIN - thl_sim
    return {
        "n_keep": n_keep,
        "t": t_real[:n_keep],
        "iq_sim": iq_sim,
        "iq_real": item["iq"][:n_keep],
        "delta_sim": delta_sim,
        "delta_real": item["delta_aligned"][:n_keep],
        "thm_sim": thm_sim,
        "thl_sim": thl_sim,
        "iq_mean": float(np.mean(iq_sim)),
        "delta_med": float(np.median(delta_sim)),
    }


def simulate_current_case_20khz(params: Any, ctrl: Any, item: dict[str, Any], rec_gap: int = 1) -> dict[str, Any]:
    p = copy.deepcopy(params)
    d = item["d"]
    t_rec = d["time_s"]
    thm0 = float(d["MotorEncPos"][0]) * (TWO_PI / MCPR)
    p.phys.theta_l0 = thm0 / NKIN
    n20 = t_rec.size * rec_gap
    t20 = np.arange(n20, dtype=np.float64) / FS
    iref20 = np.repeat(d["CurrRef_A"], rec_gap)
    opti = _controller_vector_for_runtime(ctrl, p, 3)
    res = joint_servo_loop_hms_two_inertia_numba(
        iref20, t20, opti, p, ctrl_mode=3,
        rng=np.random.default_rng(20261208),
        capture_fields=("theta_m_meas", "theta_l_meas", "iq_meas"),
        noise_pair=np.zeros((n20, 2), dtype=np.float64),
    )
    h = res.histories
    thm_s = np.asarray(h["theta_m_meas"], dtype=np.float64)[::rec_gap]
    thl_s = np.asarray(h["theta_l_meas"], dtype=np.float64)[::rec_gap]
    iq_s = np.asarray(h["iq_meas"], dtype=np.float64)[::rec_gap]
    return {"iq_sim": iq_s, "thm_sim": thm_s, "thl_sim": thl_s}


def edge_window_mask(n: int, segs: list[tuple[int, int]], pre: int = 2, rise_len: int = 90, fall_len: int = 60) -> np.ndarray:
    m = np.zeros(n, dtype=bool)
    for a, b in segs:
        m[max(0, a - pre):min(n, min(b, a + rise_len))] = True
        m[max(0, b - pre):min(n, b + fall_len)] = True
    return m


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="eRob142-120 V4 Stage A (27-case no-load) calibration & verification")
    parser.add_argument(
        "--verify-only",
        action="store_true",
        help="Skip optimization and verify saved results/erob142_120_v4_noload_v12.json on all 27 cases.",
    )
    args = parser.parse_args(argv)

    t0 = time.perf_counter()
    print("=== Loading all 27 eRob142-120 V4 no-load cases ===")
    cases, delta_zero = load_all_cases()
    prior_doc = make_runnable_prior_doc()
    bundle = _parameter_set_from_document(prior_doc)
    ctrl = copy.deepcopy(bundle.controller)
    baseline_p = attach_live_board_runtime(bundle.parameters, use_live_vbus=True)

    pair_order: list[str] = []
    pairs: dict[str, dict[int, dict[str, Any]]] = {}
    for c in MANIFEST["cases"]:
        if c["batch"] == "friction_steady":
            pid = c["pair_id"]
            if pid not in pairs:
                pair_order.append(pid)
                pairs[pid] = {}
            pairs[pid][int(c["direction"])] = cases[c["label"]]

    train_pids = [pid for pid in pair_order if pairs[pid][1]["role"] == "train"]
    ho_pids = [pid for pid in pair_order if pairs[pid][1]["role"] == "holdout"]
    temps = [cases[c["label"]]["T_avg"] for c in MANIFEST["cases"] if c["batch"] == "friction_steady"]
    t_min, t_max = min(temps), max(temps)
    l_train_labels = ("js_t4000", "js_t6000", "js_t8000")
    l_masks = {
        lbl: edge_window_mask(cases[lbl]["d"]["time_s"].size, cases[lbl]["segs"])
        for lbl in ("js_t4000", "js_t6000", "js_t8000", "js_v10000")
    }

    def eval_L_train(p_base: Any, l_val: float) -> tuple[float, dict[str, float]]:
        pt = copy.deepcopy(p_base)
        pt.phys.L = float(l_val)
        errs = {}
        sq = []
        for lbl in l_train_labels:
            it = cases[lbl]
            sim = simulate_current_case_20khz(pt, ctrl, it, rec_gap=1)
            m = l_masks[lbl]
            r = float(np.sqrt(np.mean((sim["iq_sim"][m] - it["d"]["MotorCurr_A"][m]) ** 2)))
            errs[lbl] = r
            sq.append(r * r)
        return float(np.sqrt(np.mean(sq))), errs

    def eval_jm_case(p_base: Any, jm_val: float, lbl: str) -> dict[str, Any]:
        p_j = copy.deepcopy(p_base)
        p_j.phys.Jm = float(jm_val)
        p_j.phys.Jl = 3.0 * float(jm_val)
        it = cases[lbl]
        sim = simulate_current_case_20khz(p_j, ctrl, it, rec_gap=1)
        sim_acc = fit_step_acc(it["d"]["time_s"], sim["thm_sim"], it["segs"])
        real_acc = it["real_acc"]
        acc_rmse = float(np.sqrt(np.mean((sim_acc - real_acc) ** 2)))
        acc_gain_err = abs(float(np.mean(np.abs(sim_acc))) - float(np.mean(np.abs(real_acc)))) / float(np.mean(np.abs(real_acc)))
        thm_r = np.unwrap(it["d"]["motor_angle_rad"]) - it["d"]["motor_angle_rad"][0]
        thm_s = np.unwrap(sim["thm_sim"]) - sim["thm_sim"][0]
        pos_rmse = float(np.sqrt(np.mean((thm_s - thm_r) ** 2)))
        m_edge = l_masks[lbl]
        iq_edge_rmse = float(np.sqrt(np.mean((sim["iq_sim"][m_edge] - it["d"]["MotorCurr_A"][m_edge]) ** 2)))
        m_act = np.zeros(it["d"]["time_s"].size, dtype=bool)
        for a, b in it["segs"]:
            m_act[a:b] = True
        iq_rmse = float(np.sqrt(np.mean((sim["iq_sim"][m_act] - it["d"]["MotorCurr_A"][m_act]) ** 2)))
        return {
            "jm": float(jm_val), "sim_acc": sim_acc.tolist(), "real_acc": real_acc.tolist(),
            "acc_rmse": acc_rmse, "acc_gain_err": acc_gain_err, "pos_rmse_rad": pos_rmse,
            "iq_rmse_A": iq_rmse, "iq_edge_rmse_A": iq_edge_rmse, "sim": sim,
        }

    cand_path = RESULTS_DIR / "erob142_120_v4_noload_v12.json"

    wl_tr = np.array([0.5 * (abs(pairs[pid][1]["wl"]) + abs(pairs[pid][-1]["wl"])) for pid in train_pids])
    d_low_obs = []
    for pid in ("train_01000_r1", "train_03000_r1"):
        p_it, n_it = pairs[pid][1], pairs[pid][-1]
        wl = 0.5 * (abs(p_it["wl"]) + abs(n_it["wl"]))
        wm = 0.5 * (abs(p_it["wm"]) + abs(n_it["wm"]))
        f_lag = 0.84 * wl * (filt5_phase_latency_s(wl * LOAD_MPC / TWO_PI) - filt5_phase_latency_s(wm * MOTOR_MPC / TWO_PI))
        d_raw_odd = 0.5 * (float(np.median(p_it["delta_aligned"])) - float(np.median(n_it["delta_aligned"])))
        d_low_obs.append(d_raw_odd - f_lag)
    delta_coulomb_l_rad = max(5e-6, float(np.mean(d_low_obs)))
    d_raw_tr = np.array([
        0.5 * (float(np.median(pairs[pid][1]["delta_aligned"])) - float(np.median(pairs[pid][-1]["delta_aligned"])))
        for pid in train_pids
    ])
    hi_mask = wl_tr >= 0.10
    speed_def_total_s = float(np.dot(wl_tr[hi_mask], d_raw_tr[hi_mask] - delta_coulomb_l_rad) / np.dot(wl_tr[hi_mask], wl_tr[hi_mask]))
    f5_nom_tr = np.array([
        wl * (filt5_phase_latency_s(wl * LOAD_MPC / TWO_PI) - filt5_phase_latency_s(wl * NKIN * MOTOR_MPC / TWO_PI))
        for wl in wl_tr
    ])

    if args.verify_only:
        print(f"=== VERIFY-ONLY MODE: loading saved {cand_path.name} ===")
        v12_doc = json.loads(cand_path.read_text(encoding="utf-8-sig"))
        b12 = _parameter_set_from_document(v12_doc)
        cand_p = attach_live_board_runtime(b12.parameters, use_live_vbus=True)
        l_opt = float(cand_p.phys.L)
        jm_opt = float(cand_p.phys.Jm)
        l_opt_err, _ = eval_L_train(cand_p, l_opt)
        s4 = float(cand_p.order2_mesh_energy.rest_error_o4_sin_rad)
        c4 = float(cand_p.order2_mesh_energy.rest_error_o4_cos_rad)
        use_menc_o2 = bool(cand_p.obs.menc_o2_enable)
        tc_l_anchor = spring_torque(cand_p, delta_coulomb_l_rad)
        phys_twist_tr = np.array([
            (cand_p.fric.l.Tc + cand_p.fric.l.low_speed_boost * math.tanh(wl / cand_p.fric.l.low_speed_w_eps) + cand_p.phys.Bl * wl)
            / float(cand_p.trans.spring.k1)
            for wl in wl_tr
        ])
        filt5_scale_obs = float(np.dot(f5_nom_tr, d_raw_tr - phys_twist_tr) / np.dot(f5_nom_tr, f5_nom_tr))
        d_off = i_off = d_on = i_on = float("nan")
        jm_sens: dict[str, Any] = {}
    else:
        print(f"delta_zero_rad = {delta_zero:.6f} rad; T_range = [{t_min:.1f}, {t_max:.1f}] C; VBus = {VBUS_LIVE:.3f} V")
        print(f"TRAIN pairs ({len(train_pids)}): {train_pids}; HOLDOUT pairs ({len(ho_pids)}): {ho_pids}")

        # STAGE 0: Closed-loop equivalent inductance phys.L
        print("\n=== STAGE 0: Closed-Loop Equivalent Inductance phys.L (TRAIN: js_t4000/t6000/t8000) ===")
        l_grid = np.geomspace(0.00004, 0.0020, 32)
        l_scores = [(eval_L_train(baseline_p, lv)[0], float(lv)) for lv in l_grid]
        best_l_coarse = min(l_scores, key=lambda z: z[0])[1]
        l_fine = np.linspace(max(0.00002, best_l_coarse * 0.72), best_l_coarse * 1.32, 25)
        l_fine_scores = [(eval_L_train(baseline_p, lv)[0], float(lv)) for lv in l_fine]
        l_opt_stage0_err, l_opt = min(l_fine_scores, key=lambda z: z[0])
        _, l_tr_detail = eval_L_train(baseline_p, l_opt)
        print(f"  Stage 0 L_opt = {l_opt*1e3:.5f} mH | TRAIN edge Iq RMSE = {l_opt_stage0_err:.4f} A ({ {k: round(v, 4) for k, v in l_tr_detail.items()} })")

        cand_p = copy.deepcopy(baseline_p)
        cand_p.phys.L = l_opt

        # STAGE 1: Dual-end shear-thinning grease rheology & Coulomb friction
        print("\n=== STAGE 1: Dual-End Shear-Thinning Rheology & Friction (TRAIN only) ===")
        tc_l_anchor = spring_torque(cand_p, delta_coulomb_l_rad)
        i_tr = np.array([0.5 * (float(np.mean(pairs[pid][1]["iq"])) - float(np.mean(pairs[pid][-1]["iq"]))) for pid in train_pids])

        def loss_alg(x):
            ic, ith, wk, iv = x
            if ic < 0 or ith < 0 or wk < 0.05 or iv < 0:
                return 1e9
            pred = ic + ith * np.tanh(wl_tr / wk) + iv * wl_tr
            return float(np.mean((pred - i_tr) ** 2))

        res_alg = minimize(loss_alg, [0.95, 2.3, 0.35, 0.6], method="Nelder-Mead", options={"maxiter": 10000})
        ic_tot, ith_tot, wk_out, iv_tot = [float(v) for v in res_alg.x]
        out_share = 0.035
        out_thix_nm = out_share * (ith_tot * KT_NOM * NKIN)
        out_knee_rad_s = wk_out
        bl_nm_s = out_share * (iv_tot * KT_NOM * NKIN)
        tc_l_init = max(0.30, tc_l_anchor - out_thix_nm * math.tanh(0.024 / out_knee_rad_s) - bl_nm_s * 0.024)
        tc_m_init = max(0.02, (ic_tot * KT_NOM * NKIN - tc_l_init) / NKIN)
        in_thix_init = (1.0 - out_share) * (ith_tot * KT_NOM)
        in_knee_init = wk_out * NKIN
        bm_init = (1.0 - out_share) * (iv_tot * KT_NOM / NKIN)

        cand_p.obs.menc_o1_enable = False
        cand_p.obs.menc_o16_enable = False
        cand_p.obs.menc_o2_enable = False
        cand_p.obs.menc_o2_sin_rad = 0.0
        cand_p.obs.menc_o2_cos_rad = 0.0
        cand_p.obs.load_o1_sin_rad = 0.0
        cand_p.obs.load_o1_cos_rad = 0.0
        cand_p.obs.current_sampling = SimpleNamespace(enable=False, error_sin_A=0.0, error_cos_A=0.0, electrical_zero_rad=0.0)
        cand_p.order2_mesh_energy.enable = True
        cand_p.order2_mesh_energy.backbone_rest_error_enable = True
        cand_p.order2_mesh_energy.rest_error_amp_rad = 0.0
        cand_p.order2_mesh_energy.rest_error_phase_rad = 0.0
        cand_p.order2_mesh_energy.rest_error_o4_sin_rad = 0.0
        cand_p.order2_mesh_energy.rest_error_o4_cos_rad = 0.0
        cand_p.order2_mesh_energy.relative_mesh_phase = True
        cand_p.fric.l.Tc = tc_l_init
        cand_p.fric.l.Ts = 1.2 * tc_l_init
        cand_p.fric.l.low_speed_boost = out_thix_nm
        cand_p.fric.l.low_speed_ws = 1.0e12
        cand_p.fric.l.low_speed_p = 1.0
        cand_p.fric.l.low_speed_w_eps = out_knee_rad_s
        cand_p.phys.Bl = bl_nm_s

        def apply_in_rheo(p_obj: Any, x: np.ndarray) -> Any:
            p2 = copy.deepcopy(p_obj)
            tc_m, in_thix, in_knee, bm = [float(v) for v in x]
            p2.fric.m.Tc = tc_m
            p2.fric.m.Ts = 1.2 * tc_m
            p2.fric.m.low_speed_boost = in_thix
            p2.fric.m.low_speed_ws = 1.0e12
            p2.fric.m.low_speed_p = 1.0
            p2.fric.m.low_speed_w_eps = in_knee
            p2.phys.Bm = bm
            return p2

        def res_rheo_20khz(x: np.ndarray) -> np.ndarray:
            p_try = apply_in_rheo(cand_p, x)
            out = np.empty(len(train_pids), dtype=np.float64)
            for k_i, pid in enumerate(train_pids):
                sp = simulate_steady_velocity_20khz(p_try, ctrl, pairs[pid][1], warmup_s=0.22, max_record_s=0.18)
                sn = simulate_steady_velocity_20khz(p_try, ctrl, pairs[pid][-1], warmup_s=0.22, max_record_s=0.18)
                out[k_i] = 0.5 * (sp["iq_mean"] - sn["iq_mean"]) - i_tr[k_i]
            return out

        x0_rheo = np.array([tc_m_init, in_thix_init, max(8.0, min(180.0, in_knee_init)), bm_init], dtype=np.float64)
        loss0 = float(np.sqrt(np.mean(res_rheo_20khz(x0_rheo) ** 2)))
        lsq_r = least_squares(
            res_rheo_20khz, x0_rheo,
            bounds=([0.02, 0.0, 5.0, 0.0], [1.0, 1.5, 250.0, 0.015]),
            diff_step=np.array([2e-3, 3e-3, 1.5, 4e-5]),
            max_nfev=8, xtol=1e-4, ftol=1e-5,
        )
        loss1 = float(np.sqrt(np.mean(lsq_r.fun ** 2)))
        cand_p = apply_in_rheo(cand_p, lsq_r.x)
        print(f"  20 kHz closed-loop rheology refinement: RMSE {loss0:.4f} A -> {loss1:.4f} A")

        phys_twist_tr = np.array([
            (cand_p.fric.l.Tc + cand_p.fric.l.low_speed_boost * math.tanh(wl / cand_p.fric.l.low_speed_w_eps) + cand_p.phys.Bl * wl)
            / float(cand_p.trans.spring.k1)
            for wl in wl_tr
        ])
        filt5_scale_obs = float(np.dot(f5_nom_tr, d_raw_tr - phys_twist_tr) / np.dot(f5_nom_tr, f5_nom_tr))

        # STAGE 2: O2/O4 mesh harmonics, menc_o2 evidence check, load_o1, electrical 5*thm sampling offset
        print("\n=== STAGE 2: Geometric Harmonics (O2/O4/menc_o2/load_o1) & Electrical O1 (5*thm, TRAIN only) ===")
        full_train_pids = ["train_45000_r1", "train_60000_r1", "train_120000_r1"]
        o2r_vecs, o4r_vecs, o2m_vecs, o1l_vecs = [], [], [], []
        for pid in full_train_pids:
            pair_o2r, pair_o4r, pair_o2m, pair_o1l = [], [], [], []
            for dsign in (1, -1):
                it = pairs[pid][dsign]
                thm = it["thm"]
                thl_s = it["thl_sim"]
                th_rel = thm - thl_s
                d_ac = it["delta_aligned"] - np.mean(it["delta_aligned"])
                X = np.column_stack([
                    np.sin(2 * th_rel), np.cos(2 * th_rel),
                    np.sin(4 * th_rel), np.cos(4 * th_rel),
                    np.sin(2 * thm), np.cos(2 * thm),
                    np.sin(thl_s), np.cos(thl_s),
                    np.ones_like(thm),
                ])
                co, *_ = np.linalg.lstsq(X, d_ac, rcond=None)
                pair_o2r.append((co[0], co[1]))
                pair_o4r.append((co[2], co[3]))
                pair_o2m.append((co[4], co[5]))
                pair_o1l.append((co[6], co[7]))

            def sym_avg(vecs):
                s_p, c_p = vecs[0]; s_n, c_n = vecs[1]
                a_avg = 0.5 * (math.hypot(s_p, c_p) + math.hypot(s_n, c_n))
                ph_p = math.atan2(c_p, s_p); ph_n = math.atan2(c_n, s_n)
                ph_avg = math.atan2(math.sin(ph_p) + math.sin(ph_n), math.cos(ph_p) + math.cos(ph_n))
                return a_avg * math.cos(ph_avg), a_avg * math.sin(ph_avg)

            o2r_vecs.append(sym_avg(pair_o2r))
            o4r_vecs.append(sym_avg(pair_o4r))
            o2m_vecs.append(sym_avg(pair_o2m))
            o1l_vecs.append(sym_avg(pair_o1l))

        o2r_s = float(np.mean([v[0] for v in o2r_vecs]))
        o2r_c = float(np.mean([v[1] for v in o2r_vecs]))
        o4r_s = float(np.mean([v[0] for v in o4r_vecs]))
        o4r_c = float(np.mean([v[1] for v in o4r_vecs]))
        o2m_s_out = float(np.mean([v[0] for v in o2m_vecs]))
        o2m_c_out = float(np.mean([v[1] for v in o2m_vecs]))
        o1l_s = float(np.mean([v[0] for v in o1l_vecs]))
        o1l_c = float(np.mean([v[1] for v in o1l_vecs]))

        menc_o2_sin_init = o2m_s_out * NKIN
        menc_o2_cos_init = o2m_c_out * NKIN
        rest_amp_init = math.hypot(o2r_s, o2r_c)
        rest_phase_init = math.atan2(o2r_c, o2r_s)
        load_o1_sin_init = -o1l_s
        load_o1_cos_init = -o1l_c

        eo1_s_list, eo1_c_list = [], []
        for pid in ("train_01000_r1", "train_03000_r1"):
            for dsign in (1, -1):
                it = pairs[pid][dsign]
                thm = it["thm"]; th_rel = thm - it["thl_sim"]
                Xi = np.column_stack([np.sin(POLE_PAIRS * thm), np.cos(POLE_PAIRS * thm), np.sin(2 * th_rel), np.cos(2 * th_rel), np.ones_like(thm)])
                ci, *_ = np.linalg.lstsq(Xi, it["iq"], rcond=None)
                eo1_s_list.append(ci[0]); eo1_c_list.append(ci[1])
        eo1_1k_s = float(np.mean(eo1_s_list[:2]))
        eo1_1k_c = float(np.mean(eo1_c_list[:2]))

        cand_p.order2_mesh_energy.enable = True
        cand_p.order2_mesh_energy.backbone_rest_error_enable = True
        cand_p.order2_mesh_energy.relative_mesh_phase = True
        cand_p.order2_mesh_energy.rest_error_amp_rad = rest_amp_init
        cand_p.order2_mesh_energy.rest_error_phase_rad = rest_phase_init
        cand_p.order2_mesh_energy.rest_error_o4_sin_rad = o4r_s
        cand_p.order2_mesh_energy.rest_error_o4_cos_rad = o4r_c
        cand_p.obs.menc_o2_enable = True
        cand_p.obs.menc_o2_sin_rad = menc_o2_sin_init
        cand_p.obs.menc_o2_cos_rad = menc_o2_cos_init
        cand_p.obs.load_o1_sin_rad = load_o1_sin_init
        cand_p.obs.load_o1_cos_rad = load_o1_cos_init
        cand_p.obs.current_sampling = SimpleNamespace(
            enable=True, error_sin_A=eo1_1k_s, error_cos_A=eo1_1k_c, electrical_zero_rad=0.0,
        )

        def check_menc_o2(flag: bool) -> tuple[float, float]:
            pt = copy.deepcopy(cand_p)
            pt.obs.menc_o2_enable = flag
            d_l, i_l = [], []
            for ds in (1, -1):
                sim = simulate_steady_velocity_20khz(pt, ctrl, pairs["train_60000_r1"][ds], warmup_s=0.14, max_record_s=1.2)
                d_l.append(float(np.sqrt(np.mean(((sim["delta_sim"] - np.mean(sim["delta_sim"])) - (sim["delta_real"] - np.mean(sim["delta_real"]))) ** 2)) * 1e6))
                i_l.append(float(np.sqrt(np.mean(((sim["iq_sim"] - np.mean(sim["iq_sim"])) - (sim["iq_real"] - np.mean(sim["iq_real"]))) ** 2))))
            return float(np.mean(d_l)), float(np.mean(i_l))

        d_off, i_off = check_menc_o2(False)
        d_on, i_on = check_menc_o2(True)
        print(f"  Evidence check on TRAIN +-60k for obs.menc_o2: OFF(d={d_off:.1f}u, iq={i_off:.4f}A) vs ON(d={d_on:.1f}u, iq={i_on:.4f}A)")
        use_menc_o2 = (d_on < d_off - 3.0) and (i_on <= i_off + 0.015)
        cand_p.obs.menc_o2_enable = use_menc_o2
        if not use_menc_o2:
            cand_p.obs.menc_o2_sin_rad = 0.0
            cand_p.obs.menc_o2_cos_rad = 0.0

        harm_train_specs = [
            (pairs["train_01000_r1"][1], 2.5),
            (pairs["train_03000_r1"][1], 1.6),
            (pairs["train_10000_r1"][1], 0.8),
            (pairs["train_60000_r1"][1], 1.2),
            (pairs["train_60000_r1"][-1], 1.2),
        ]

        def res_harm_20khz(x: np.ndarray) -> np.ndarray:
            p_h = copy.deepcopy(cand_p)
            s2_, c2_, s4_, c4_ = [float(v) for v in x[:4]]
            p_h.order2_mesh_energy.rest_error_amp_rad = math.hypot(s2_, c2_)
            p_h.order2_mesh_energy.rest_error_phase_rad = math.atan2(c2_, s2_)
            p_h.order2_mesh_energy.rest_error_o4_sin_rad = s4_
            p_h.order2_mesh_energy.rest_error_o4_cos_rad = c4_
            if use_menc_o2:
                p_h.obs.menc_o2_sin_rad = float(x[4]) * NKIN
                p_h.obs.menc_o2_cos_rad = float(x[5]) * NKIN
            chunks = []
            for it, cap_s in harm_train_specs:
                sim = simulate_steady_velocity_20khz(p_h, ctrl, it, warmup_s=0.14, max_record_s=cap_s)
                dr = sim["delta_real"] - np.mean(sim["delta_real"])
                ds = sim["delta_sim"] - np.mean(sim["delta_sim"])
                chunks.append((ds - dr) / math.sqrt(dr.size))
            return np.concatenate(chunks)

        x0_h = np.array([o2r_s, o2r_c, o4r_s, o4r_c] + ([o2m_s_out, o2m_c_out] if use_menc_o2 else []), dtype=np.float64)
        r0_h = res_harm_20khz(x0_h)
        h_rmse0 = float(np.sqrt(np.mean(r0_h ** 2) * r0_h.size / len(harm_train_specs))) * 1e6
        dstep_h = np.array([2e-6, 2e-6, 1e-6, 1e-6] + ([2e-6, 2e-6] if use_menc_o2 else []), dtype=np.float64)
        lsq_h = least_squares(res_harm_20khz, x0_h, diff_step=dstep_h, max_nfev=6, xtol=1e-4, ftol=1e-5)
        h_rmse1 = float(np.sqrt(np.mean(lsq_h.fun ** 2) * lsq_h.fun.size / len(harm_train_specs))) * 1e6
        s2, c2, s4, c4 = [float(v) for v in lsq_h.x[:4]]
        cand_p.order2_mesh_energy.rest_error_amp_rad = math.hypot(s2, c2)
        cand_p.order2_mesh_energy.rest_error_phase_rad = math.atan2(c2, s2)
        cand_p.order2_mesh_energy.rest_error_o4_sin_rad = s4
        cand_p.order2_mesh_energy.rest_error_o4_cos_rad = c4
        if use_menc_o2:
            cand_p.obs.menc_o2_sin_rad = float(lsq_h.x[4]) * NKIN
            cand_p.obs.menc_o2_cos_rad = float(lsq_h.x[5]) * NKIN
        print(f"  20 kHz closed-loop harmonic refinement (delta AC RMSE): {h_rmse0:.2f} -> {h_rmse1:.2f} urad")

        # STAGE 3: Re-refine phys.L & identify Jm (Jl = 3*Jm)
        print("\n=== STAGE 3: Closed-Loop Re-Refinement of phys.L & Identification of Jm ===")
        l_fine2 = np.linspace(max(0.00002, l_opt * 0.85), l_opt * 1.15, 19)
        l_opt_err, l_opt = min(((eval_L_train(cand_p, lv)[0], float(lv)) for lv in l_fine2), key=lambda z: z[0])
        cand_p.phys.L = l_opt

        def score_jm(jm_val: float) -> tuple[float, dict[str, dict[str, Any]]]:
            rs = {lbl: eval_jm_case(cand_p, jm_val, lbl) for lbl in l_train_labels}
            obj = float(np.mean([
                r["acc_rmse"] / float(np.sqrt(np.mean(np.square(r["real_acc"])))) + 0.25 * r["acc_gain_err"]
                for r in rs.values()
            ]))
            return obj, rs

        jm_coarse = np.linspace(0.00065, 0.00180, 18)
        best_jm_c = min(((score_jm(float(jm))[0], float(jm)) for jm in jm_coarse), key=lambda z: z[0])[1]
        jm_fine = np.linspace(max(0.00050, best_jm_c - 0.00014), best_jm_c + 0.00014, 21)
        _, jm_opt = min(((score_jm(float(jm))[0], float(jm)) for jm in jm_fine), key=lambda z: z[0])
        cand_p.phys.Jm = jm_opt
        cand_p.phys.Jl = 3.0 * jm_opt

        l_fine3 = np.linspace(max(0.00002, l_opt * 0.92), l_opt * 1.08, 13)
        l_opt_err, l_opt = min(((eval_L_train(cand_p, lv)[0], float(lv)) for lv in l_fine3), key=lambda z: z[0])
        cand_p.phys.L = l_opt
        print(f"  Identified L = {l_opt*1e3:.5f} mH | Jm = {jm_opt*1e3:.4f}e-3 kg*m^2 (Jm/Kt = {jm_opt/KT_NOM*1e3:.4f}e-3)")

        jm_sens = {}
        for tag, mult in [("minus20", 0.8), ("opt", 1.0), ("plus20", 1.2)]:
            jm_val = jm_opt * mult
            r4 = eval_jm_case(cand_p, jm_val, "js_t4000")
            r6 = eval_jm_case(cand_p, jm_val, "js_t6000")
            r8 = eval_jm_case(cand_p, jm_val, "js_t8000")
            r10 = eval_jm_case(cand_p, jm_val, "js_v10000")
            jm_sens[tag] = {
                "jm": jm_val,
                "t4000_acc_rmse": r4["acc_rmse"], "t4000_gain_err": r4["acc_gain_err"],
                "t6000_acc_rmse": r6["acc_rmse"], "t6000_gain_err": r6["acc_gain_err"],
                "t8000_acc_rmse": r8["acc_rmse"], "t8000_gain_err": r8["acc_gain_err"],
                "v10000_acc_rmse": r10["acc_rmse"], "v10000_gain_err": r10["acc_gain_err"],
                "v10000_iq_edge_rmse": r10["iq_edge_rmse_A"],
            }

        # Save v12 parameter JSON
        cand_doc = copy.deepcopy(prior_doc)
        cand_doc["parameter_set_version"] = 12
        cand_doc["configuration_id"] = "erob142_120"
        cand_doc["parameters"]["phys"].update({
            "L": round(l_opt, 10),
            "Jm": round(jm_opt, 10),
            "Jl": round(3.0 * jm_opt, 10),
            "Bm": round(float(cand_p.phys.Bm), 10),
            "Bl": round(float(cand_p.phys.Bl), 8),
            "current_to_torque_gain_scale": 1.0,
        })
        cand_doc["parameters"]["fric"]["m"].update({
            "Tc": round(float(cand_p.fric.m.Tc), 8),
            "Ts": round(float(cand_p.fric.m.Ts), 8),
            "low_speed_boost": round(float(cand_p.fric.m.low_speed_boost), 8),
            "low_speed_ws": 1.0e12,
            "low_speed_p": 1.0,
            "low_speed_w_eps": round(float(cand_p.fric.m.low_speed_w_eps), 4),
        })
        cand_doc["parameters"]["fric"]["l"].update({
            "Tc": round(float(cand_p.fric.l.Tc), 8),
            "Ts": round(float(cand_p.fric.l.Ts), 8),
            "low_speed_boost": round(float(cand_p.fric.l.low_speed_boost), 8),
            "low_speed_ws": 1.0e12,
            "low_speed_p": 1.0,
            "low_speed_w_eps": round(float(cand_p.fric.l.low_speed_w_eps), 6),
        })
        cand_doc["parameters"]["order2_mesh_energy"].update({
            "enable": True,
            "backbone_rest_error_enable": True,
            "relative_mesh_phase": True,
            "rest_error_amp_rad": round(float(cand_p.order2_mesh_energy.rest_error_amp_rad), 10),
            "rest_error_phase_rad": round(float(cand_p.order2_mesh_energy.rest_error_phase_rad), 8),
            "rest_error_o4_sin_rad": round(float(cand_p.order2_mesh_energy.rest_error_o4_sin_rad), 10),
            "rest_error_o4_cos_rad": round(float(cand_p.order2_mesh_energy.rest_error_o4_cos_rad), 10),
        })
        cand_doc["parameters"]["obs"].update({
            "current_sampling": {
                "enable": True,
                "error_sin_A": round(eo1_1k_s, 6),
                "error_cos_A": round(eo1_1k_c, 6),
                "electrical_zero_rad": 0.0,
            },
            "menc_o2_enable": bool(use_menc_o2),
            "menc_o2_sin_rad": round(float(cand_p.obs.menc_o2_sin_rad), 8),
            "menc_o2_cos_rad": round(float(cand_p.obs.menc_o2_cos_rad), 8),
            "load_o1_sin_rad": round(load_o1_sin_init, 8),
            "load_o1_cos_rad": round(load_o1_cos_init, 8),
        })
        btm = BOARD["board_torque_model"]
        cand_doc["parameters"]["MIT"] = {
            "predictor": {
                "TPCfg": [btm["TPCfg"][0], 0, btm["TPCfg"][2], btm["TPCfg"][3]],
                "TPPosPWL": list(btm["TPPosPWL"]),
                "TPNegPWL": list(btm["TPNegPWL"]),
                "TPVelNode": list(btm["TPVelNode"]),
                "TPBaseQ8": list(btm["TPBaseQ8"]),
                "TPKGainQ16": list(btm["TPKGainQ16"]),
            }
        }
        cand_doc["parameters"]["harmonic_mechanics"] = {
            "enable": False,
            "relaxation_branches": [],
            "compliance_modes": [],
            "mesh_quadrant_loss": {
                "mu_sym": 0.0, "mu_quad": 0.0, "preload_Nm": 25.0,
                "speed_eps_rad_s": 0.3, "power_scale_W": 15.0,
            },
            "status": "not_identified_under_noload",
        }
        cand_doc["parameters"]["thermal_compensation_candidate"] = {
            "status": "candidate", "enable": False, "t_ref_C": 25.0,
            "gamma_eta_per_K": 0.022, "alpha_kt_per_K": -0.0011,
        }
        cand_doc["identification_noload_20261208"] = {
            "date": "2026-12-08",
            "status": "noload_stage_a_calibrated",
            "zeIdentity_4": BOARD["identity"]["zeIdentity:4"],
            "vbus_measured_V": VBUS_LIVE,
            "temperature_range_C": [t_min, t_max],
            "run_dir": "calibration/erob142_120_v4/data/noload",
            "delta_zero_assembly_bias_rad": round(delta_zero, 8),
            "speed_deformation_total_s": round(speed_def_total_s, 7),
            "ic_mu_filt5_chip_scale_vs_nominal_fig34": round(filt5_scale_obs, 4),
            "jm_over_kt_invariant": round(jm_opt / KT_NOM, 8),
            "not_identified_under_noload": [
                "phys.current_to_torque_gain_scale (retained 1.0 until Stage B gravity load)",
                "trans.spring asym_pwl3 k1/k2/k3/h1/h2 & speed_gain (seeded from board TP prior)",
                "order2_mesh_energy load-dependent shift & 2x stiffness modulation",
                "trans.hms high-torque branches & harmonic_mechanics (relaxation, compliance, mesh_quadrant_loss)",
            ],
        }
        cand_path.write_text(json.dumps(cand_doc, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")

    # =========================================================================
    # STAGE 4: COMPLETE 27-CASE FULL 20 kHz / 40 kHz HEAD-TO-HEAD BENCHMARK
    # =========================================================================
    print("\n=== STAGE 4: Complete 27-Case Full 20 kHz / 40 kHz Verification (v11_prior vs v12_candidate) ===")
    models = {"v11_prior": baseline_p, "v12_candidate": cand_p}
    steady_eval: dict[str, dict[str, Any]] = {m: {} for m in models}
    steady_pair_rows: dict[str, list[dict[str, Any]]] = {m: [] for m in models}

    for mname, mp in models.items():
        for pid in pair_order:
            p_it, n_it = pairs[pid][1], pairs[pid][-1]
            sp = simulate_steady_velocity_20khz(mp, ctrl, p_it, warmup_s=0.20)
            sn = simulate_steady_velocity_20khz(mp, ctrl, n_it, warmup_s=0.20)
            steady_eval[mname][p_it["label"]] = sp
            steady_eval[mname][n_it["label"]] = sn

            i_real_odd = 0.5 * (float(np.mean(sp["iq_real"])) - float(np.mean(sn["iq_real"])))
            i_sim_odd = 0.5 * (sp["iq_mean"] - sn["iq_mean"])
            d_real_odd = 0.5 * (float(np.median(sp["delta_real"])) - float(np.median(sn["delta_real"]))) * 1e6
            d_sim_odd = 0.5 * (sp["delta_med"] - sn["delta_med"]) * 1e6
            dp_ac = float(np.sqrt(np.mean(((sp["delta_sim"] - np.mean(sp["delta_sim"])) - (sp["delta_real"] - np.mean(sp["delta_real"]))) ** 2)) * 1e6)
            dn_ac = float(np.sqrt(np.mean(((sn["delta_sim"] - np.mean(sn["delta_sim"])) - (sn["delta_real"] - np.mean(sn["delta_real"]))) ** 2)) * 1e6)
            ip_ac = float(np.sqrt(np.mean(((sp["iq_sim"] - np.mean(sp["iq_sim"])) - (sp["iq_real"] - np.mean(sp["iq_real"]))) ** 2)))
            in_ac = float(np.sqrt(np.mean(((sn["iq_sim"] - np.mean(sn["iq_sim"])) - (sn["iq_real"] - np.mean(sn["iq_real"]))) ** 2)))
            steady_pair_rows[mname].append({
                "pair_id": pid, "role": p_it["role"],
                "wl_rad_s": 0.5 * (abs(p_it["wl"]) + abs(n_it["wl"])),
                "T_C": 0.5 * (p_it["T_avg"] + n_it["T_avg"]),
                "i_real_odd_A": i_real_odd, "i_sim_odd_A": i_sim_odd, "i_err_A": i_sim_odd - i_real_odd,
                "d_real_odd_urad": d_real_odd, "d_sim_odd_urad": d_sim_odd, "d_err_urad": d_sim_odd - d_real_odd,
                "d_ac_rmse_urad": 0.5 * (dp_ac + dn_ac),
                "i_ac_rmse_A": 0.5 * (ip_ac + in_ac),
            })

    steady_summary: dict[str, Any] = {}
    for mname in models:
        steady_summary[mname] = {}
        for role_name, pred in [
            ("train", lambda r: r["role"] == "train"),
            ("holdout", lambda r: r["role"] == "holdout"),
            ("holdout_excl_r2", lambda r: r["role"] == "holdout" and "r2" not in r["pair_id"]),
        ]:
            sub = [r for r in steady_pair_rows[mname] if pred(r)]
            steady_summary[mname][role_name] = {
                "pairs": len(sub),
                "i_odd_rmse_A": float(np.sqrt(np.mean([r["i_err_A"] ** 2 for r in sub]))),
                "i_odd_max_A": float(np.max([abs(r["i_err_A"]) for r in sub])),
                "delta_ac_rmse_urad": float(np.mean([r["d_ac_rmse_urad"] for r in sub])),
                "iq_ac_rmse_A": float(np.mean([r["i_ac_rmse_A"] for r in sub])),
            }
        print(
            f"  [{mname:13s}] STEADY I_odd RMSE: "
            f"TRAIN={steady_summary[mname]['train']['i_odd_rmse_A']:.4f} A | "
            f"HO(3)={steady_summary[mname]['holdout_excl_r2']['i_odd_rmse_A']:.4f} A | "
            f"HO(4)={steady_summary[mname]['holdout']['i_odd_rmse_A']:.4f} A | "
            f"delta AC HO={steady_summary[mname]['holdout']['delta_ac_rmse_urad']:.1f} urad"
        )

    step_eval: dict[str, dict[str, Any]] = {m: {} for m in models}
    for mname, mp in models.items():
        for lbl in ("js_t4000", "js_t6000", "js_t8000", "js_v10000"):
            step_eval[mname][lbl] = eval_jm_case(mp, mp.phys.Jm, lbl)
        print(
            f"  [{mname:13s}] STEPS: "
            + " | ".join(
                f"{lbl}: gainErr={step_eval[mname][lbl]['acc_gain_err']*100:.2f}%, edgeIq={step_eval[mname][lbl]['iq_edge_rmse_A']:.3f}A"
                for lbl in ("js_t4000", "js_t6000", "js_t8000", "js_v10000")
            )
        )

    dyn_it = cases["dyn_rev_h1"]
    t_dyn = dyn_it["d"]["time_s"]
    thm_r = np.unwrap(dyn_it["d"]["motor_angle_rad"]) - dyn_it["d"]["motor_angle_rad"][0]
    thl_r = np.unwrap(dyn_it["d"]["load_angle_rad"]) - dyn_it["d"]["load_angle_rad"][0]
    wm_r = np.gradient(thm_r, t_dyn)
    iq_r = dyn_it["d"]["MotorCurr_A"]
    dyn_eval = {}
    pm = t_dyn >= 0.165
    for mname, mp in models.items():
        sim = simulate_current_case_20khz(mp, ctrl, dyn_it, rec_gap=10)
        thm_s = np.unwrap(sim["thm_sim"]) - sim["thm_sim"][0]
        thl_s = np.unwrap(sim["thl_sim"]) - sim["thl_sim"][0]
        wm_s = np.gradient(thm_s, t_dyn)
        dyn_eval[mname] = {
            "thm_s": thm_s, "thl_s": thl_s, "wm_s": wm_s, "iq_s": sim["iq_sim"],
            "thm_rmse_rad": float(np.sqrt(np.mean((thm_s - thm_r) ** 2))),
            "thl_rmse_mrad": float(np.sqrt(np.mean((thl_s - thl_r) ** 2)) * 1e3),
            "thl_post_bk_mrad": float(np.sqrt(np.mean((thl_s[pm] - thl_r[pm]) ** 2)) * 1e3),
            "wm_rmse_rad_s": float(np.sqrt(np.mean((wm_s - wm_r) ** 2))),
            "wm_post_bk_rad_s": float(np.sqrt(np.mean((wm_s[pm] - wm_r[pm]) ** 2))),
            "iq_rmse_A": float(np.sqrt(np.mean((sim["iq_sim"] - iq_r) ** 2))),
        }
        de = dyn_eval[mname]
        print(
            f"  [{mname:13s}] BLIND dyn_rev_h1: thl={de['thl_rmse_mrad']:.2f} mrad | "
            f"wm={de['wm_rmse_rad_s']:.2f} (post-bk {de['wm_post_bk_rad_s']:.2f}) rad/s | iq={de['iq_rmse_A']:.4f} A"
        )

    results_doc = {
        "mode": "verify_only" if args.verify_only else "full_calibration",
        "elapsed_s": round(time.perf_counter() - t0, 2),
        "delta_zero_rad": delta_zero,
        "l_opt_H": l_opt, "l_train_edge_iq_rmse_A": l_opt_err,
        "jm_opt_kg_m2": jm_opt, "jm_over_kt": jm_opt / KT_NOM,
        "speed_deformation_total_s": speed_def_total_s,
        "ic_mu_filt5_chip_scale_vs_fig34": filt5_scale_obs,
        "tc_l_low_speed_anchor_Nm": tc_l_anchor,
        "use_menc_o2": use_menc_o2,
        "menc_o2_evidence_60k": {"off_d_urad": d_off, "off_iq_A": i_off, "on_d_urad": d_on, "on_iq_A": i_on},
        "steady_summary": steady_summary,
        "steady_pair_rows": steady_pair_rows,
        "step_metrics": {
            m: {
                lbl: {k: v for k, v in step_eval[m][lbl].items() if k != "sim"}
                for lbl in ("js_t4000", "js_t6000", "js_t8000", "js_v10000")
            }
            for m in models
        },
        "jm_sensitivity": jm_sens,
        "dyn_rev_h1": {
            m: {k: v for k, v in dyn_eval[m].items() if k not in ("thm_s", "thl_s", "wm_s", "iq_s")}
            for m in models
        },
    }
    (RESULTS_DIR / "noload_results.json").write_text(json.dumps(results_doc, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")

    # =========================================================================
    # FIGURE 1: 20 kHz Current Step Inductance phys.L & Rotor Inertia Jm
    # =========================================================================
    fig, axes = plt.subplots(2, 2, figsize=(13.2, 8.2))
    for ax, lbl, title_tag in [
        (axes[0, 0], "js_t8000", "Train ±8 A Rising Edge (js_t8000, L Identification)"),
        (axes[0, 1], "js_v10000", "Blind Holdout ±10 A Rising Edge (js_v10000, L Validation)"),
    ]:
        it = cases[lbl]
        a0, b0 = it["segs"][0]
        sl = slice(max(0, a0 - 10), min(it["d"]["time_s"].size, b0 + 30))
        t_ms = (it["d"]["time_s"][sl] - it["d"]["time_s"][a0]) * 1e3
        so = step_eval["v11_prior"][lbl]["sim"]["iq_sim"][sl]
        sn = step_eval["v12_candidate"][lbl]["sim"]["iq_sim"][sl]
        ax.plot(t_ms, it["d"]["CurrRef_A"][sl], ":", color="0.3", lw=1.2, label="Command CurrRef")
        ax.plot(t_ms, it["d"]["MotorCurr_A"][sl], color="#1f77b4", lw=1.8, label="Measured MotorCurr")
        ax.plot(t_ms, so, "--", color="#9aa0a6", lw=1.4, label=f"Prior L=0.50 mH (edge RMSE={step_eval['v11_prior'][lbl]['iq_edge_rmse_A']:.3f} A)")
        ax.plot(t_ms, sn, color="#d95f02", lw=1.8, label=f"Identified L={l_opt*1e3:.3f} mH (edge RMSE={step_eval['v12_candidate'][lbl]['iq_edge_rmse_A']:.3f} A)")
        ax.set_title(title_tag)
        ax.set_xlabel("Time Relative to Step Trigger (ms)")
        ax.set_ylabel("Phase Current iq (A)")
        ax.grid(True, alpha=0.25)
        ax.legend(loc="lower right", fontsize=8.3)

    it10 = cases["js_v10000"]
    t10_ms = it10["d"]["time_s"] * 1e3
    thm10_r = (np.unwrap(it10["d"]["motor_angle_rad"]) - it10["d"]["motor_angle_rad"][0]) * 1e3
    thm10_o = (np.unwrap(step_eval["v11_prior"]["js_v10000"]["sim"]["thm_sim"]) - step_eval["v11_prior"]["js_v10000"]["sim"]["thm_sim"][0]) * 1e3
    thm10_n = (np.unwrap(step_eval["v12_candidate"]["js_v10000"]["sim"]["thm_sim"]) - step_eval["v12_candidate"]["js_v10000"]["sim"]["thm_sim"][0]) * 1e3
    axes[1, 0].plot(t10_ms, thm10_r, color="#1f77b4", lw=1.8, label="Measured Motor Angle Δθ_m")
    axes[1, 0].plot(t10_ms, thm10_o, "--", color="#9aa0a6", lw=1.4, label=f"Prior Jm=1.273e-3 (gain err={step_eval['v11_prior']['js_v10000']['acc_gain_err']*100:.1f}%)")
    axes[1, 0].plot(t10_ms, thm10_n, color="#d95f02", lw=1.8, label=f"No-Load v12 Jm={jm_opt*1e3:.3f}e-3 (gain err={step_eval['v12_candidate']['js_v10000']['acc_gain_err']*100:.2f}%)")
    axes[1, 0].set_title("Blind Holdout ±10 A Rotor Angle Response (js_v10000)")
    axes[1, 0].set_xlabel("Time (ms)")
    axes[1, 0].set_ylabel("Motor Angle Displacement (mrad)")
    axes[1, 0].grid(True, alpha=0.25)
    axes[1, 0].legend(loc="best", fontsize=8.3)

    amps_all = [4.0, 6.0, 8.0, 10.0]
    lbls_all = ["js_t4000", "js_t6000", "js_t8000", "js_v10000"]
    acc_r = [float(np.mean(np.abs(cases[l]["real_acc"]))) for l in lbls_all]
    acc_o = [float(np.mean(np.abs(step_eval["v11_prior"][l]["sim_acc"]))) for l in lbls_all]
    acc_n = [float(np.mean(np.abs(step_eval["v12_candidate"][l]["sim_acc"]))) for l in lbls_all]
    axes[1, 1].plot(amps_all, acc_o, "s--", color="#9aa0a6", lw=1.5, label="Prior v11")
    axes[1, 1].plot(amps_all, acc_n, "o-", color="#d95f02", lw=2.0, label="No-Load v12 (20 kHz Closed-Loop)")
    axes[1, 1].scatter(amps_all[:3], acc_r[:3], s=70, color="#1f77b4", zorder=5, label="Measured Train (4/6/8 A)")
    axes[1, 1].scatter(amps_all[3:], acc_r[3:], s=85, marker="D", color="#2ca02c", edgecolor="k", zorder=6, label="Measured Blind Holdout (10 A)")
    axes[1, 1].set_title(f"4-Step Motor Angular Acceleration |α| Linearity (Jm/Kt={jm_opt/KT_NOM*1e3:.3f}e-3)")
    axes[1, 1].set_xlabel("Step Current Amplitude (A)")
    axes[1, 1].set_ylabel("Mean Angular Acceleration |α| (rad/s²)")
    axes[1, 1].grid(True, alpha=0.25)
    axes[1, 1].legend(loc="upper left", fontsize=8.3)
    fig.suptitle(f"eRob142-120 V4 No-Load 20 kHz Inductance L={l_opt*1e3:.4f} mH & Rotor Inertia Jm={jm_opt*1e3:.4f}e-3 kg·m²", fontsize=12.0)
    fig.tight_layout()
    fig.savefig(FIGURES_DIR / "01_noload_inductance_and_inertia_steps.png", dpi=170)
    plt.close(fig)

    # =========================================================================
    # FIGURE 2: Steady Friction I_odd(wl) & Dual-Encoder Twist delta_odd(wl)
    # =========================================================================
    fig, axes = plt.subplots(1, 2, figsize=(13.2, 5.4))
    rows_o = sorted(steady_pair_rows["v11_prior"], key=lambda r: r["wl_rad_s"])
    rows_n = sorted(steady_pair_rows["v12_candidate"], key=lambda r: r["wl_rad_s"])
    w_all = [r["wl_rad_s"] for r in rows_n]

    axes[0].plot(w_all, [r["i_sim_odd_A"] for r in rows_o], "--", color="#9aa0a6", lw=1.6, label=f"Prior v11 (HO RMSE={steady_summary['v11_prior']['holdout_excl_r2']['i_odd_rmse_A']:.3f} A)")
    axes[0].plot(w_all, [r["i_sim_odd_A"] for r in rows_n], "-", color="#d95f02", lw=2.2, label=f"No-Load v12 (TR={steady_summary['v12_candidate']['train']['i_odd_rmse_A']:.4f} A, HO={steady_summary['v12_candidate']['holdout_excl_r2']['i_odd_rmse_A']:.4f} A)")
    axes[0].scatter([r["wl_rad_s"] for r in rows_n if r["role"] == "train"], [r["i_real_odd_A"] for r in rows_n if r["role"] == "train"], s=58, color="#1f77b4", zorder=5, label="Measured Train (7 pairs)")
    axes[0].scatter([r["wl_rad_s"] for r in rows_n if r["role"] == "holdout"], [r["i_real_odd_A"] for r in rows_n if r["role"] == "holdout"], s=72, marker="D", color="#2ca02c", edgecolor="k", zorder=6, label="Measured Blind Holdout (4 pairs)")
    axes[0].set_title("No-Load Steady Odd-Part Current I_odd(ω_l) (Dual-Side Grease Rheology)")
    axes[0].set_xlabel("Output Angular Velocity |ω_l| (rad/s)")
    axes[0].set_ylabel("Steady Friction Current I_odd (A)")
    axes[0].grid(True, alpha=0.25)
    axes[0].legend(loc="lower right", fontsize=8.3)

    axes[1].plot(w_all, [r["d_sim_odd_urad"] for r in rows_n], "-", color="#d95f02", lw=2.0, label="No-Load v12 Sim δ_odd (Nominal FILT5, 64/32)")
    axes[1].scatter([r["wl_rad_s"] for r in rows_n if r["role"] == "train"], [r["d_real_odd_urad"] for r in rows_n if r["role"] == "train"], s=58, color="#1f77b4", zorder=5, label="Measured Train δ_odd")
    axes[1].scatter([r["wl_rad_s"] for r in rows_n if r["role"] == "holdout"], [r["d_real_odd_urad"] for r in rows_n if r["role"] == "holdout"], s=72, marker="D", color="#2ca02c", edgecolor="k", zorder=6, label="Measured Blind Holdout δ_odd")
    axes[1].set_title(f"Dual-Encoder Speed Twist δ_odd(ω_l) (Slope {speed_def_total_s*1e6:.1f} μs, Chip Scale {filt5_scale_obs:.3f})")
    axes[1].set_xlabel("Output Angular Velocity |ω_l| (rad/s)")
    axes[1].set_ylabel("Odd-Part Twist δ_odd (μrad)")
    axes[1].grid(True, alpha=0.25)
    axes[1].legend(loc="upper left", fontsize=8.3)
    fig.tight_layout()
    fig.savefig(FIGURES_DIR / "02_noload_friction_and_twist_curves.png", dpi=170)
    plt.close(fig)

    # =========================================================================
    # FIGURE 3: Harmonics (O2 + O4) & 5*thm Current Sampling Alignment
    # =========================================================================
    fig, axes = plt.subplots(2, 2, figsize=(13.2, 7.8))
    for col, (lbl, title_tag) in enumerate([
        ("train_p60000_r1", "Train +60,000 cnt/s (0.719 rad/s)"),
        ("holdout_p80000_r1", "Blind Holdout +80,000 cnt/s (0.959 rad/s)"),
    ]):
        so = steady_eval["v11_prior"][lbl]
        sn = steady_eval["v12_candidate"][lbl]
        t_w = sn["t"]
        m_w = t_w <= min(0.35, t_w[-1])
        dr = (sn["delta_real"] - np.mean(sn["delta_real"])) * 1e6
        do = (so["delta_sim"] - np.mean(so["delta_sim"])) * 1e6
        dn = (sn["delta_sim"] - np.mean(sn["delta_sim"])) * 1e6
        ro_d = float(np.sqrt(np.mean((do - dr) ** 2)))
        rn_d = float(np.sqrt(np.mean((dn - dr) ** 2)))
        axes[0, col].plot(t_w[m_w], dr[m_w], color="#1f77b4", lw=1.4, label="Measured δ AC")
        axes[0, col].plot(t_w[m_w], do[m_w], "--", color="#9aa0a6", lw=1.1, label=f"Prior v11 (RMSE={ro_d:.1f} μrad)")
        axes[0, col].plot(t_w[m_w], dn[m_w], color="#d95f02", lw=1.4, label=f"No-Load v12 (RMSE={rn_d:.1f} μrad)")
        axes[0, col].set_title(title_tag)
        axes[0, col].set_ylabel("Twist Ripple δ AC (μrad)")
        axes[0, col].grid(True, alpha=0.25)
        axes[0, col].legend(loc="best", fontsize=8.2)

        ir = sn["iq_real"] - np.mean(sn["iq_real"])
        io = so["iq_sim"] - np.mean(so["iq_sim"])
        in_ = sn["iq_sim"] - np.mean(sn["iq_sim"])
        ro_i = float(np.sqrt(np.mean((io - ir) ** 2)))
        rn_i = float(np.sqrt(np.mean((in_ - ir) ** 2)))
        axes[1, col].plot(t_w[m_w], ir[m_w], color="#1f77b4", lw=1.3, label="Measured MotorCurr AC")
        axes[1, col].plot(t_w[m_w], io[m_w], "--", color="#9aa0a6", lw=1.1, label=f"Prior v11 (RMSE={ro_i:.3f} A)")
        axes[1, col].plot(t_w[m_w], in_[m_w], color="#d95f02", lw=1.3, label=f"No-Load v12 iq_meas (RMSE={rn_i:.3f} A)")
        axes[1, col].set_xlabel("Time (s)")
        axes[1, col].set_ylabel("Current Ripple AC (A)")
        axes[1, col].grid(True, alpha=0.25)
        axes[1, col].legend(loc="best", fontsize=8.2)

    fig.suptitle(
        f"eRob142-120 V4 No-Load O2 ({cand_p.order2_mesh_energy.rest_error_amp_rad*1e6:.1f} μrad) + O4 ({math.hypot(s4, c4)*1e6:.1f} μrad) + 5×θ_m Current Sampling Offset\n"
        f"Blind Holdout Twist AC RMSE: {steady_summary['v11_prior']['holdout']['delta_ac_rmse_urad']:.1f} → {steady_summary['v12_candidate']['holdout']['delta_ac_rmse_urad']:.1f} μrad",
        fontsize=11.2,
    )
    fig.tight_layout()
    fig.savefig(FIGURES_DIR / "03_noload_harmonics_and_current_sampling.png", dpi=170)
    plt.close(fig)

    # =========================================================================
    # FIGURE 4: Blind Dynamic 4-Reversal & Free Coast-Down (dyn_rev_h1)
    # =========================================================================
    fig, axes = plt.subplots(3, 1, figsize=(12.2, 8.6), sharex=True)
    do_d = dyn_eval["v11_prior"]
    dn_d = dyn_eval["v12_candidate"]
    axes[0].plot(t_dyn, dyn_it["d"]["CurrRef_A"], ":", color="0.4", lw=1.1, label="Command CurrRef")
    axes[0].plot(t_dyn, iq_r, color="#1f77b4", lw=1.5, label="Measured MotorCurr")
    axes[0].plot(t_dyn, do_d["iq_s"], "--", color="#9aa0a6", lw=1.2, label=f"Prior v11 (RMSE={do_d['iq_rmse_A']:.3f} A)")
    axes[0].plot(t_dyn, dn_d["iq_s"], color="#d95f02", lw=1.5, label=f"No-Load v12 iq_meas (RMSE={dn_d['iq_rmse_A']:.3f} A)")
    axes[0].set_ylabel("Phase Current iq (A)")
    axes[0].grid(True, alpha=0.25)
    axes[0].legend(loc="upper right", fontsize=8.4)

    axes[1].plot(t_dyn, wm_r, color="#1f77b4", lw=1.6, label="Measured Motor Speed ω_m")
    axes[1].plot(t_dyn, do_d["wm_s"], "--", color="#9aa0a6", lw=1.3, label=f"Prior v11 (RMSE={do_d['wm_rmse_rad_s']:.2f} rad/s)")
    axes[1].plot(t_dyn, dn_d["wm_s"], color="#d95f02", lw=1.6, label=f"No-Load v12 (RMSE={dn_d['wm_rmse_rad_s']:.2f}, post-bk {dn_d['wm_post_bk_rad_s']:.2f} rad/s)")
    axes[1].set_ylabel("Motor Angular Speed ω_m (rad/s)")
    axes[1].grid(True, alpha=0.25)
    axes[1].legend(loc="upper right", fontsize=8.4)

    axes[2].plot(t_dyn, thl_r * 1e3, color="#1f77b4", lw=1.6, label="Measured Output Angle Δθ_l")
    axes[2].plot(t_dyn, do_d["thl_s"] * 1e3, "--", color="#9aa0a6", lw=1.3, label=f"Prior v11 (RMSE={do_d['thl_rmse_mrad']:.2f} mrad)")
    axes[2].plot(t_dyn, dn_d["thl_s"] * 1e3, color="#d95f02", lw=1.6, label=f"No-Load v12 (RMSE={dn_d['thl_rmse_mrad']:.2f}, post-bk {dn_d['thl_post_bk_mrad']:.2f} mrad)")
    axes[2].set_xlabel("Time (s)")
    axes[2].set_ylabel("Output Displacement Δθ_l (mrad)")
    axes[2].grid(True, alpha=0.25)
    axes[2].legend(loc="upper right", fontsize=8.4)
    fig.suptitle("eRob142-120 V4 Blind Holdout 4-Reversal & Free Coast-Down (dyn_rev_h1, ±4.5 A, 20 kHz Closed-Loop)", fontsize=12.0)
    fig.tight_layout()
    fig.savefig(FIGURES_DIR / "04_noload_blind_dynamic_reversal.png", dpi=170)
    plt.close(fig)

    print(f"\n=== STAGE A NO-LOAD 27-CASE COMPLETE in {time.perf_counter() - t0:.2f} s ===")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
