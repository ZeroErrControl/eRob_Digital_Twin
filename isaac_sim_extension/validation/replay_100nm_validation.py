"""Reproduce the 100 N·m loaded eRob110-120 V6 bench validation (500 Hz EtherCAT vs 20 kHz plugin solver).

Usage (from isaac_sim_extension/):
    python validation/replay_100nm_validation.py
    python validation/replay_100nm_validation.py --plot validation_repro.png
"""
from __future__ import annotations

import argparse
import importlib.util
import json
import math
import os
from pathlib import Path
import sys

import numpy as np

VAL_DIR = Path(__file__).resolve().parent
EXT_ROOT = VAL_DIR.parent
DEFAULT_NPZ = VAL_DIR / "real_100nm_bench_500hz.npz"
FS = 20_000


def load_plugin_worker():
    worker_path = EXT_ROOT / "runtime" / "worker.py"
    spec = importlib.util.spec_from_file_location("zeroerr_plugin_worker", str(worker_path))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    mod.load_product()
    return mod


def build_pp_ref_deg(theta_start: float, meta: dict, t_query: np.ndarray, latency_s: float = 0.006) -> np.ndarray:
    """Reconstruct the drive's 20 kHz trapezoidal Profile Position reference from segment triggers."""
    v_max = float(meta["speed_dps"])
    a_max = float(meta["accel_dps2"])
    segs = meta["segments"]
    ref = np.full_like(t_query, theta_start, dtype=np.float64)
    cur = float(theta_start)
    for i, seg in enumerate(segs):
        t_s = float(seg["t_ack_s"]) + latency_s
        tgt = float(seg["target_deg"])
        t_n = (float(segs[i + 1]["t_ack_s"]) + latency_s) if i + 1 < len(segs) else float(t_query[-1]) + 10.0
        msk = (t_query >= t_s) & (t_query < t_n)
        if msk.any():
            tau = t_query[msk] - t_s
            d = tgt - cur
            sgn = 1.0 if d >= 0.0 else -1.0
            dist = abs(d)
            if dist > 1.0e-9:
                ta = v_max / a_max
                da = 0.5 * a_max * ta * ta
                if 2.0 * da >= dist:
                    ta = math.sqrt(dist / a_max)
                    tc = 0.0
                    vp = a_max * ta
                else:
                    tc = (dist - 2.0 * da) / v_max
                    vp = v_max
                tt = 2.0 * ta + tc
                s = np.where(
                    tau < ta,
                    0.5 * a_max * tau * tau,
                    np.where(
                        tau < ta + tc,
                        da + vp * (tau - ta),
                        np.where(tau < tt, dist - 0.5 * a_max * (tt - tau) ** 2, dist),
                    ),
                )
                ref[msk] = cur + sgn * s
            else:
                ref[msk] = cur
        cur = tgt
    return ref


def estimate_vertical_offset_deg(theta_deg: np.ndarray, vel_dps: np.ndarray, iq_a: np.ndarray) -> float:
    """Fit mechanical vertical zero offset theta0 (deg) from Run 1 lifting/lowering midpoint symmetry."""
    angles = np.arange(-75, 76, 5, dtype=np.float64)
    th_pts, iq_mid = [], []
    for a in angles:
        mp = (np.abs(theta_deg - a) < 1.5) & (vel_dps > 8.0)
        mn = (np.abs(theta_deg - a) < 1.5) & (vel_dps < -8.0)
        if mp.sum() > 20 and mn.sum() > 20:
            th_pts.append(a)
            iq_mid.append(0.5 * (float(iq_a[mp].mean()) + float(iq_a[mn].mean())))
    th_rad = np.deg2rad(np.array(th_pts, dtype=np.float64))
    y = np.array(iq_mid, dtype=np.float64)
    coef, *_ = np.linalg.lstsq(np.column_stack([np.sin(th_rad), np.cos(th_rad)]), y, rcond=None)
    return math.degrees(math.atan2(-coef[1], coef[0]))


def replay_run(pw, model_id: str, t: np.ndarray, theta_hw: np.ndarray, meta: dict, theta0_deg: float, tau_g_nm: float, j_add: float):
    from engine.runtime.angle_torque import AngleTorqueSource

    n_tot = int(round(float(t[-1]) * FS)) + 1
    t_sim = np.arange(n_tot, dtype=np.float64) / FS
    ref_20k = build_pp_ref_deg(float(theta_hw[0]), meta, t_sim, latency_s=0.006)
    th_start = float(ref_20k[0])
    ref_rel_rad = np.deg2rad(ref_20k - th_start)
    phase_rad = math.radians(th_start - theta0_deg)
    load = AngleTorqueSource(0.0, tau_g_nm, phase_rad)

    model = pw.TwinModel(model_id)
    model.reset()
    model.configure(model_id, 1, j_add)

    # Pre-hold 0.3 s if starting near horizontal (matches brake release with pre-charged loop integral)
    if abs(math.sin(phase_rad)) > 0.1:
        pre_n = 6000
        pre = model.runtime.run(
            np.zeros(pre_n, dtype=np.float64),
            np.arange(pre_n, dtype=np.float64) / FS,
            rng=model.rng,
            tau_ext_l=load,
            runtime_state=model.state,
        )
        model.state = pre.final_state
        model.tick = 0

    # Step in Isaac Sim 60 Hz chunks (333 ticks/frame)
    chunk = 333
    th_out = np.empty(n_tot, dtype=np.float64)
    vel_out = np.empty(n_tot, dtype=np.float64)
    iq_out = np.empty(n_tot, dtype=np.float64)
    idx = 0
    while idx < n_tot:
        i1 = min(idx + chunk, n_tot)
        res = model.runtime.run(
            ref_rel_rad[idx:i1],
            t_sim[idx:i1],
            rng=model.rng,
            tau_ext_l=load,
            runtime_state=model.state,
        )
        model.state = res.final_state
        h = res.histories
        th_out[idx:i1] = np.rad2deg(h["theta_l"]) + th_start
        vel_out[idx:i1] = np.rad2deg(h["omega_l"])
        iq_out[idx:i1] = h["iq"]
        idx = i1

    return {
        "theta_deg": np.interp(t, t_sim, th_out),
        "vel_dps": np.interp(t, t_sim, vel_out),
        "iq_a": np.interp(t, t_sim, iq_out),
        "param_version": model.param_version,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--data", type=Path, default=DEFAULT_NPZ, help="Path to real_100nm_bench_500hz.npz")
    parser.add_argument("--plot", type=Path, default=None, help="Optional output PNG path for 6-panel plot")
    args = parser.parse_args()

    data = np.load(args.data, allow_pickle=False)
    model_id = str(data["model_id"])
    j_add = float(data["fixture_j_add_kg_m2"])
    tau_g = float(data["fixture_peak_gravity_nm"])

    pw = load_plugin_worker()
    theta0_deg = estimate_vertical_offset_deg(
        data["run1_theta_deg"].astype(np.float64),
        data["run1_vel_dps"].astype(np.float64),
        data["run1_iq_a"].astype(np.float64),
    )

    print(f"Dataset : {data['dataset_name']} ({data['recorded_date']}, {data['actuator_model']})")
    print(f"Fixture : {data['fixture_plates']} | J_add={j_add:.4f} kg·m² | Peak gravity={tau_g:.2f} N·m | theta0={theta0_deg:+.2f}°")
    print("-" * 102)
    print(f"{'Run':24s} | {'N':>6s} | {'Pos RMS':>8s} | {'Vel RMS':>8s} | {'Iq R2':>7s} | {'Mv R2':>7s} | {'Mv MAE':>7s} | {'Peak HW vs Sim':>18s}")
    print("-" * 102)

    bundles = []
    for key in ("run1", "run2", "run3"):
        t = data[f"{key}_time_s"].astype(np.float64)
        th = data[f"{key}_theta_deg"].astype(np.float64)
        vel = data[f"{key}_vel_dps"].astype(np.float64)
        iq = data[f"{key}_iq_a"].astype(np.float64)
        meta = json.loads(str(data[f"{key}_meta_json"]))

        sim = replay_run(pw, model_id, t, th, meta, theta0_deg, tau_g, j_add)
        m = t >= 0.1
        mm = m & (np.abs(vel) > 2.0)
        pos_rms = float(np.sqrt(np.mean((th[m] - sim["theta_deg"][m]) ** 2)))
        vel_rms = float(np.sqrt(np.mean((vel[m] - sim["vel_dps"][m]) ** 2)))
        r2_all = 1.0 - float(np.sum((iq[m] - sim["iq_a"][m]) ** 2)) / float(np.sum((iq[m] - iq[m].mean()) ** 2))
        r2_mv = 1.0 - float(np.sum((iq[mm] - sim["iq_a"][mm]) ** 2)) / float(np.sum((iq[mm] - iq[mm].mean()) ** 2))
        mae_mv = float(np.mean(np.abs(iq[mm] - sim["iq_a"][mm])))
        pk_hw = float(np.max(np.abs(iq[m])))
        pk_sim = float(np.max(np.abs(sim["iq_a"][m])))
        pk_pct = abs(pk_sim - pk_hw) / pk_hw * 100.0

        print(
            f"{key + ' (' + meta['description'][:17] + ')':24s} | {len(t):6d} | {pos_rms:7.4f}° | {vel_rms:6.2f}°/s | "
            f"{r2_all:7.4f} | {r2_mv:7.4f} | {mae_mv:6.2f}A | {pk_hw:5.2f} vs {pk_sim:5.2f}A ({pk_pct:.1f}%)"
        )
        bundles.append((key, t, th, vel, iq, sim, meta, pos_rms, vel_rms, r2_all, mae_mv))

    print("-" * 102)
    print(f"Verified model_id={model_id} (parameter_version=v{bundles[0][5]['param_version']}), zero tuning, zero filtering.")

    if args.plot is not None:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt

        fig, axes = plt.subplots(3, 2, figsize=(15, 11.5), dpi=150)
        fig.suptitle(
            f"eRob110-120 V6 100 N·m Bench (500 Hz) vs Open-Source 20 kHz Solver (v{bundles[0][5]['param_version']}, Zero Tuning)",
            fontsize=13, fontweight="bold",
        )
        (_, t1, th1, v1, iq1, s1, _, p1, _, r2_1, mae1) = bundles[0]
        (_, t2, th2, v2, iq2, s2, _, _, _, r2_2, mae2) = bundles[1]
        (_, t3, th3, v3, iq3, s3, _, p3, vr3, r2_3, mae3) = bundles[2]

        axes[0, 0].plot(t1, th1 - theta0_deg, lw=1.8, label="Hardware 500 Hz")
        axes[0, 0].plot(t1, s1["theta_deg"] - theta0_deg, "--", lw=1.3, label="Plugin 20 kHz")
        axes[0, 0].set_title(f"Run 1 (10 deg/s, 180 deg): Position (RMS {p1:.4f} deg)")
        axes[0, 0].set_ylabel("Angle (deg)"); axes[0, 0].grid(True, alpha=0.3); axes[0, 0].legend()

        axes[0, 1].plot(t1, iq1, color="#d62728", lw=1.0, label="Hardware Iq")
        axes[0, 1].plot(t1, s1["iq_a"], color="#1f77b4", lw=1.2, label="Plugin Iq")
        axes[0, 1].set_title(f"Run 1 (+/-100 Nm): Iq (R2={r2_1:.4f}, moving MAE={mae1:.2f} A)")
        axes[0, 1].set_ylabel("Iq (A)"); axes[0, 1].grid(True, alpha=0.3); axes[0, 1].legend()

        mv = np.abs(v1) > 8.0
        axes[1, 0].scatter((th1 - theta0_deg)[mv][::4], iq1[mv][::4], s=4, alpha=0.4, color="#d62728", label="Hardware")
        axes[1, 0].plot((s1["theta_deg"] - theta0_deg)[mv][::4], s1["iq_a"][mv][::4], ".", ms=2, alpha=0.7, color="#1f77b4", label="Plugin")
        axes[1, 0].set_title("Run 1: Four-Quadrant Gravity + Harmonic Friction Hysteresis")
        axes[1, 0].set_xlabel("Angle (deg)"); axes[1, 0].set_ylabel("Iq (A)"); axes[1, 0].grid(True, alpha=0.3); axes[1, 0].legend()

        axes[1, 1].plot(t2, iq2, color="#d62728", lw=1.0, label="Hardware Iq")
        axes[1, 1].plot(t2, s2["iq_a"], color="#1f77b4", lw=1.2, label="Plugin Iq")
        axes[1, 1].set_title(f"Run 2 (20 deg/s, +/-60 deg): Iq (R2={r2_2:.4f}, moving MAE={mae2:.2f} A)")
        axes[1, 1].set_ylabel("Iq (A)"); axes[1, 1].grid(True, alpha=0.3); axes[1, 1].legend()

        axes[2, 0].plot(t3, iq3, color="#d62728", lw=1.0, label="Hardware Iq")
        axes[2, 0].plot(t3, s3["iq_a"], color="#1f77b4", lw=1.2, label="Plugin Iq")
        axes[2, 0].set_title(f"Run 3 (30 deg/s, 60 deg/s^2, +/-45 deg): Iq (R2={r2_3:.4f}, moving MAE={mae3:.2f} A)")
        axes[2, 0].set_xlabel("Time (s)"); axes[2, 0].set_ylabel("Iq (A)"); axes[2, 0].grid(True, alpha=0.3); axes[2, 0].legend()

        axes[2, 1].plot(t3, v3, color="#2ca02c", lw=1.1, label="Hardware Vel")
        axes[2, 1].plot(t3, s3["vel_dps"], "--", color="#1f77b4", lw=1.4, label="Plugin Vel")
        axes[2, 1].set_title(f"Run 3: Velocity Tracking (Pos RMS={p3:.4f} deg, Vel RMS={vr3:.2f} deg/s)")
        axes[2, 1].set_xlabel("Time (s)"); axes[2, 1].set_ylabel("Velocity (deg/s)"); axes[2, 1].grid(True, alpha=0.3); axes[2, 1].legend()

        plt.tight_layout(rect=[0, 0, 1, 0.96])
        fig.savefig(args.plot, dpi=150)
        print(f"Saved reproduction plot to: {args.plot}")


if __name__ == "__main__":
    main()
