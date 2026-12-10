"""Local deterministic single-axis ZeroErr eRob Digital Twin solver worker.

Supports Position (mode 1, deg), Velocity (mode 2, deg/s), and Current (mode 3, A)
closed-loop simulation directly against the open-source ZeroErrControl/eRob_Digital_Twin
engine and parameter library, with exact chunk-stitched energy/efficiency tracking.
"""
from __future__ import annotations

import argparse
import json
import math
import os
from pathlib import Path
import sys

sys.dont_write_bytecode = True

FS = 20_000
DEFAULT_MODEL = "erob110_120_v6"
FIELDS = (
    "theta_l",
    "theta_l_meas",
    "omega_l",
    "tau_ext_l",
    "tau_tr_l",
    "tau_g_l",
    "iq",
    "v_q_delay",
    "alpha_l",
    "tau_f_l",
    "tau_em",
    "omega_m",
)
MAX_STEPS = 20_000
VALID_MODES = {1, 2, 3}


def resolve_repo_root() -> Path:
    """Locate the ZeroErr eRob_Digital_Twin repository root containing engine/ and parameters/."""
    candidates: list[Path] = []
    env_root = os.environ.get("EROB_TWIN_ROOT")
    if env_root:
        candidates.append(Path(env_root))
    ext_root = Path(__file__).resolve().parents[1]
    cfg = ext_root / "runtime_config.json"
    if cfg.is_file():
        try:
            data = json.loads(cfg.read_text(encoding="utf-8-sig"))
            if data.get("repo_root"):
                candidates.append(Path(data["repo_root"]))
        except (OSError, ValueError):
            pass
    # Direct sibling/parent layout when bundled inside eRob_Digital_Twin/isaac_sim_extension
    candidates.extend([ext_root.parent, ext_root])
    for cand in candidates:
        cand = cand.resolve()
        if (cand / "engine" / "joint.py").is_file() and (cand / "parameters" / "models").is_dir():
            return cand
    raise FileNotFoundError(
        "Could not locate ZeroErr eRob_Digital_Twin root (engine/joint.py & parameters/models). "
        "Set EROB_TWIN_ROOT or run setup_runtime.py."
    )


def load_product() -> Path:
    repo_root = resolve_repo_root()
    cache_dir = os.environ.get("EROB_TWIN_NUMBA_CACHE")
    if not cache_dir:
        cache_dir = str(Path(__file__).resolve().parents[1] / ".cache" / "numba")
    os.environ["NUMBA_CACHE_DIR"] = cache_dir
    sys.dont_write_bytecode = True
    if str(repo_root) not in sys.path:
        sys.path.insert(0, str(repo_root))
    return repo_root


def scalar(value, key: str) -> float:
    if type(value) not in {int, float} or not math.isfinite(value):
        raise ValueError(f"{key} must be a finite number.")
    return float(value)


def control_mode_int(value) -> int:
    if type(value) is not int or value not in VALID_MODES:
        raise ValueError("control_mode must be 1 (Position), 2 (Velocity), or 3 (Current).")
    return value


class TwinModel:
    def __init__(self, model_id: str = DEFAULT_MODEL):
        import numpy as np

        self.np = np
        self.model_id = model_id
        self.control_mode: int | None = None
        self.added_inertia_kg_m2: float | None = None
        self.runtime = None
        self.params = None
        self.c_3ph = 1.0
        self.param_version = None
        self.reset()

    def reset(self):
        self.tick = 0
        self.state = None
        self.rng = self.np.random.default_rng(0)
        self.e_in_j = 0.0
        self.e_out_j = 0.0
        self.prev_p_in: float | None = None
        self.prev_p_out: float | None = None
        if self.runtime is None:
            self.configure(self.model_id, 1, 0.0)

    def configure(self, model_id: str, control_mode: int, added_inertia_kg_m2: float):
        """Select model, control mode, and rigidly attached load inertia at rest (tick == 0)."""
        mode = control_mode_int(control_mode)
        inertia = scalar(added_inertia_kg_m2, "added_inertia_kg_m2")
        if inertia < 0.0:
            raise ValueError("Added output-shaft inertia must be non-negative.")
        if (
            model_id == self.model_id
            and mode == self.control_mode
            and inertia == self.added_inertia_kg_m2
            and self.runtime is not None
        ):
            return
        if self.tick != 0:
            raise ValueError(
                "Stop playback and reset before changing model, control mode, or attached load inertia."
            )

        from parameters import (
            OperatingCondition,
            _controller_vector_for_runtime,
            load_parameter_set,
            make_parameters,
        )
        from engine.joint import default_controller
        from engine.runtime.two_inertia import effective_motor_kt, prepare_runtime

        pset = load_parameter_set(model_id)
        condition = OperatingCondition(additional_load_inertia_kg_m2=inertia)
        params = make_parameters(model_id, condition=condition)
        if int(round(float(params.sim.Fs))) != FS:
            raise ValueError(f"Expected {FS} Hz solver rate, got {params.sim.Fs}.")
        gains = _controller_vector_for_runtime(default_controller(model_id), params, mode)
        self.runtime = prepare_runtime(gains, params, mode, capture_fields=FIELDS)
        self.params = params
        self.model_id = model_id
        self.control_mode = mode
        self.added_inertia_kg_m2 = inertia
        self.param_version = getattr(pset, "parameter_set_version", None)

        phys = params.phys
        kt_eff = float(effective_motor_kt(phys))
        ke = float(phys.pole_pairs) * float(phys.psi_f)
        self.c_3ph = kt_eff / ke if ke > 1.0e-12 else 1.0

    def step(self, target_value: float, load, count: int, target_start: float | None = None):
        np = self.np
        if self.control_mode in (1, 2):
            ref_end = float(np.deg2rad(target_value))
            ref_start = float(np.deg2rad(target_start)) if target_start is not None else None
        else:
            ref_end = float(target_value)
            ref_start = float(target_start) if target_start is not None else None
        if ref_start is not None and count >= 2:
            reference = ref_start + (ref_end - ref_start) * (
                np.arange(1, count + 1, dtype=np.float64) / float(count)
            )
        else:
            reference = np.full(count, ref_end, dtype=np.float64)
        times = np.arange(self.tick, self.tick + count, dtype=np.float64) / FS
        result = self.runtime.run(
            reference,
            times,
            rng=self.rng,
            tau_ext_l=load,
            runtime_state=self.state,
        )
        self.state = result.final_state
        self.tick += count

        h = result.histories
        theta_deg = np.rad2deg(h["theta_l"])
        enc_deg = np.rad2deg(h["theta_l_meas"])
        omega_deg_s = np.rad2deg(h["omega_l"])
        tau_ext = h["tau_ext_l"]
        tau_tr = h["tau_tr_l"]
        iq = h["iq"]

        if not all(np.isfinite(v).all() for v in (theta_deg, enc_deg, omega_deg_s, tau_ext, tau_tr, iq)):
            raise ArithmeticError("Non-finite solver output.")

        # Exact running trapezoidal energy integration matching engine/runtime/efficiency.py
        v_q = h["v_q_delay"]
        omega_l = h["omega_l"]
        tau_g = h["tau_g_l"]
        alpha_l = h["alpha_l"]
        j_add = max(0.0, float(self.added_inertia_kg_m2 or 0.0))

        p_in_pos = np.maximum(self.c_3ph * v_q * iq, 0.0)
        tau_out_useful = tau_ext + tau_g + j_add * alpha_l
        p_out_pos = np.maximum(tau_out_useful * omega_l, 0.0)
        dt = 1.0 / FS
        if self.prev_p_in is not None:
            self.e_in_j += 0.5 * (self.prev_p_in + float(p_in_pos[0])) * dt
            self.e_out_j += 0.5 * (self.prev_p_out + float(p_out_pos[0])) * dt
        if count >= 2:
            self.e_in_j += float(np.sum(0.5 * (p_in_pos[:-1] + p_in_pos[1:]) * dt))
            self.e_out_j += float(np.sum(0.5 * (p_out_pos[:-1] + p_out_pos[1:]) * dt))
        self.prev_p_in = float(p_in_pos[-1])
        self.prev_p_out = float(p_out_pos[-1])

        eff_pct = (
            float(np.clip(self.e_out_j / self.e_in_j, 0.0, 1.0) * 100.0)
            if self.e_in_j > 1.0e-9
            else 0.0
        )
        return {
            "theta_deg": theta_deg,
            "enc_deg": enc_deg,
            "omega_deg_s": omega_deg_s,
            "tau_ext": tau_ext,
            "tau_tr": tau_tr,
            "iq": iq,
            "efficiency_pct": eff_pct,
        }


def emit(data: dict):
    print(json.dumps(data, allow_nan=False), flush=True)


def serve(model: TwinModel):
    from engine.runtime.angle_torque import AngleTorqueSource

    # Warm up scalar and AngleTorqueSource kernels before entering live loop.
    model.step(0.0, 0.0, 1)
    model.step(0.0, AngleTorqueSource(0.0, 0.1, 0.0), 1)
    model.reset()
    emit(
        {
            "ready": True,
            "fs": FS,
            "model": model.model_id,
            "parameter_version": model.param_version,
            "supported_modes": [1, 2, 3],
        }
    )

    for line in sys.stdin:
        try:
            req = json.loads(line)
            if not isinstance(req, dict):
                raise ValueError("Expected a JSON object.")
            op = req["op"]
            if op == "reset":
                model.reset()
                emit({"ok": True, "reset": True, "tick": 0})
                continue
            if op == "quit":
                emit({"ok": True, "tick": model.tick})
                break
            if op != "step":
                raise ValueError("Unknown operation.")
            if type(req["start_tick"]) is not int or req["start_tick"] != model.tick:
                raise ValueError("start_tick differs from the current solver tick.")
            count = req["steps"]
            if type(count) is not int or not 1 <= count <= MAX_STEPS:
                raise ValueError(f"steps must be an integer between 1 and {MAX_STEPS}.")
            req_model = req.get("model_id", model.model_id)
            mode = req.get("control_mode", model.control_mode or 1)
            inertia = req.get("added_inertia_kg_m2", model.added_inertia_kg_m2 or 0.0)
            model.configure(req_model, mode, inertia)
            raw_target = req["target_value"] if "target_value" in req else req["target_deg"]
            target = scalar(raw_target, "target_value")
            raw_start = req.get("target_start")
            target_start = scalar(raw_start, "target_start") if raw_start is not None else None
            bias = scalar(req.get("external_load_nm", 0.0), "external_load_nm")
            amplitude = scalar(req.get("amplitude_nm", 0.0), "amplitude_nm")
            phase = scalar(req.get("phase_rad", 0.0), "phase_rad")
            load = AngleTorqueSource(bias, amplitude, phase) if amplitude else bias
        except (TypeError, ValueError, KeyError, OverflowError) as exc:
            emit({"ok": False, "error": str(exc), "tick": model.tick})
            continue

        out = model.step(target, load, count, target_start=target_start)
        emit(
            {
                "ok": True,
                "tick": model.tick,
                "model": model.model_id,
                "control_mode": model.control_mode,
                "physical_deg": float(out["theta_deg"][-1]),
                "encoder_deg": float(out["enc_deg"][-1]),
                "velocity_deg_s": float(out["omega_deg_s"][-1]),
                "external_load_applied_nm": float(out["tau_ext"][-1]),
                "transmitted_torque_nm": float(out["tau_tr"][-1]),
                "iq_a": float(out["iq"][-1]),
                "efficiency_pct": float(out["efficiency_pct"]),
                "electrical_input_j": float(model.e_in_j),
                "mechanical_output_j": float(model.e_out_j),
                "added_inertia_kg_m2": float(model.added_inertia_kg_m2),
            }
        )


def self_test(model: TwinModel):
    from engine.joint import OperatingCondition, simulate
    from engine.runtime.angle_torque import AngleTorqueSource

    np = model.np
    gravity = AngleTorqueSource(-0.05, 0.98, 0.35)
    mode_specs = [
        (1, "position", [(0.0, 17), (3.0, 333), (3.0, 661), (-1.5, 999), (0.0, 390)]),
        (2, "velocity", [(0.0, 20), (30.0, 480), (30.0, 500), (-15.0, 500)]),
        (3, "current", [(0.0, 20), (2.5, 480), (2.5, 500), (-1.5, 500)]),
    ]
    report = {}
    pos_curves = {}

    for mode, mode_name, commands in mode_specs:
        target_ui = np.concatenate([np.full(n, val, dtype=np.float64) for val, n in commands])
        target_solver = np.deg2rad(target_ui) if mode in (1, 2) else target_ui
        time_s = np.arange(len(target_ui), dtype=np.float64) / FS
        cases = [(0.0, 0.0), (0.0, 0.25), (0.0, -0.25), (0.0, gravity), (0.01, 0.0), (0.02, gravity)]
        mode_errors = {}

        for inertia, load in cases:
            model.reset()
            model.configure(DEFAULT_MODEL, mode, inertia)
            blocks = [model.step(val, load, n) for val, n in commands]
            full = simulate(
                target_solver,
                time_s,
                model_id=DEFAULT_MODEL,
                control_mode=mode,
                condition=OperatingCondition(additional_load_inertia_kg_m2=inertia),
                external_load_torque_nm=load,
                random_seed=0,
                capture_fields=("theta_l", "theta_l_meas", "omega_l", "tau_ext_l", "tau_tr_l", "iq"),
            )
            ch_map = [
                ("theta_deg", "theta_l", True),
                ("enc_deg", "theta_l_meas", True),
                ("omega_deg_s", "omega_l", True),
                ("tau_ext", "tau_ext_l", False),
                ("tau_tr", "tau_tr_l", False),
                ("iq", "iq", False),
            ]
            ch_err = {}
            for blk_key, sim_key, to_deg in ch_map:
                stitched = np.concatenate([b[blk_key] for b in blocks])
                ref = np.rad2deg(full.debug[sim_key]) if to_deg else full.debug[sim_key]
                delta = float(np.max(np.abs(stitched - ref)))
                if not math.isfinite(delta) or delta > 1.0e-9:
                    raise AssertionError(
                        f"Parity failed mode={mode_name} J={inertia} load={load} ch={sim_key}: {delta}"
                    )
                ch_err[sim_key] = delta
                if mode == 1 and sim_key == "theta_l":
                    pos_curves[(inertia, load)] = stitched

            full_eff_pct = (
                float(full.efficiency.overall_efficiency * 100.0)
                if full.efficiency and full.efficiency.overall_efficiency is not None
                else 0.0
            )
            worker_eff_pct = float(blocks[-1]["efficiency_pct"])
            eff_diff = abs(worker_eff_pct - full_eff_pct)
            if eff_diff > 1.0e-6:
                raise AssertionError(
                    f"Efficiency parity failed mode={mode_name} J={inertia} load={load}: "
                    f"worker={worker_eff_pct} vs full={full_eff_pct} (diff={eff_diff})"
                )
            ch_err["efficiency_pct_diff"] = eff_diff
            case_label = f"J={inertia},load={'gravity' if isinstance(load, AngleTorqueSource) else load}"
            mode_errors[case_label] = ch_err

        report[mode_name] = mode_errors

    opp_delta = float(np.max(np.abs(pos_curves[(0.0, 0.25)] - pos_curves[(0.0, -0.25)])))
    if opp_delta < 1.0e-6:
        raise AssertionError(f"External torque did not affect flange angle: {opp_delta}")
    inertia_delta = float(np.max(np.abs(pos_curves[(0.01, 0.0)] - pos_curves[(0.0, 0.0)])))
    if inertia_delta < 1.0e-6:
        raise AssertionError(f"Added inertia did not affect flange angle: {inertia_delta}")

    # 19th case: intra-step linear ramp parity under real 100 Nm / 4.49234 kg*m^2 benchmark load
    heavy_load = AngleTorqueSource(0.0, 99.90, 0.0)
    heavy_j = 4.49234
    ramp_chunks = [(0.0, 0.5, 333), (0.5, 1.0, 333), (1.0, 1.5, 334), (1.5, 1.5, 333)]
    model.reset()
    model.configure(DEFAULT_MODEL, 1, heavy_j)
    ramp_blocks = [model.step(end_d, heavy_load, n, target_start=start_d) for start_d, end_d, n in ramp_chunks]
    ramp_ref_rad = np.concatenate(
        [
            np.deg2rad(start_d)
            + (np.deg2rad(end_d) - np.deg2rad(start_d)) * (np.arange(1, n + 1, dtype=np.float64) / float(n))
            for start_d, end_d, n in ramp_chunks
        ]
    )
    ramp_t = np.arange(len(ramp_ref_rad), dtype=np.float64) / FS
    ramp_full = simulate(
        ramp_ref_rad,
        ramp_t,
        model_id=DEFAULT_MODEL,
        control_mode=1,
        condition=OperatingCondition(additional_load_inertia_kg_m2=heavy_j),
        external_load_torque_nm=heavy_load,
        random_seed=0,
        capture_fields=("theta_l", "omega_l", "iq", "tau_ext_l", "tau_tr_l"),
    )
    ramp_err = {}
    for blk_key, sim_key, to_deg in (
        ("theta_deg", "theta_l", True),
        ("omega_deg_s", "omega_l", True),
        ("iq", "iq", False),
        ("tau_ext", "tau_ext_l", False),
        ("tau_tr", "tau_tr_l", False),
    ):
        stitched = np.concatenate([b[blk_key] for b in ramp_blocks])
        ref = np.rad2deg(ramp_full.debug[sim_key]) if to_deg else ramp_full.debug[sim_key]
        delta = float(np.max(np.abs(stitched - ref)))
        if not math.isfinite(delta) or delta > 1.0e-9:
            raise AssertionError(f"Ramp parity failed ch={sim_key}: {delta}")
        ramp_err[sim_key] = delta
    report["position_ramp_100nm"] = ramp_err

    emit(
        {
            "ok": True,
            "model": DEFAULT_MODEL,
            "parameter_version": model.param_version,
            "fs": FS,
            "modes_verified": ["position", "velocity", "current", "position_ramp_100nm"],
            "opposite_load_difference_deg": opp_delta,
            "added_inertia_difference_deg": inertia_delta,
            "max_errors": report,
        }
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    group = parser.add_mutually_exclusive_group()
    group.add_argument("--stdio", action="store_true")
    group.add_argument("--self-test", action="store_true")
    parser.add_argument("--model", default=DEFAULT_MODEL)
    args = parser.parse_args()
    load_product()
    model = TwinModel(model_id=args.model)
    if args.self_test:
        self_test(model)
    else:
        serve(model)
