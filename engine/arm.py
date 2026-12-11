"""Run the installed six-axis Newton arm with unified 20 kHz / 40 kHz pure-mechanistic dynamics."""
import json
from pathlib import Path

import numpy as np

from .arm_flexible_spatial import FlexibleArmSpatial
from .arm_servo_ports import FullServoBank
from .csp_replay_kernel import ADAPTIVE_DEFAULT_STRIDE, replay as advance
from .v4_csp import board_csp_six_sync

ASSEMBLY = Path(__file__).resolve().parents[1] / "assembly"
AXES = ASSEMBLY / "installed_axes.json"
FS = 20_000
GROUP_HZ = 800
STRIDE = FS // GROUP_HZ
RPC = 2 * np.pi / 524288


def _board_reference(counts, mapping, registers):
    zeros = np.asarray(mapping["aux_zero"], dtype=np.int64)
    signs = np.asarray(mapping["native_sign"], dtype=np.int64)
    enabled = np.array([1 if mapping["position_filters"][axis][0] else 0 for axis in range(6)], dtype=np.int64)
    coeff_mat = np.array([mapping["position_filters"][axis][1] for axis in range(6)], dtype=np.int64)
    ff_gains = np.array([registers[f"J{axis + 1}"]["Velffwfactor"] for axis in range(6)], dtype=np.int64)
    ff_filts = np.array([registers[f"J{axis + 1}"]["Velffwfilt"] for axis in range(6)], dtype=np.int64)
    ref, feed = board_csp_six_sync(
        np.ascontiguousarray(counts, dtype=np.int32), STRIDE,
        zeros, signs, enabled, coeff_mat, ff_gains, ff_filts,
        np.ones(6, dtype=np.float64), RPC,
    )
    return ref[:-1], feed


def replay(counts_local, *, spatial_stride=ADAPTIVE_DEFAULT_STRIDE, arm_calibration=None):
    """Replay integer N×6 module-local targets at 800 Hz. Units are m, rad, A and N·m.

    Uses the accelerated V4 coupled core (20 kHz servo + 40 kHz implicit mechanics +
    causal FOH multi-rate Newton coupling; default spatial_stride=40 = 500 Hz Newton,
    <0.5 um TCP RMS vs 20 kHz stride=1). Pass spatial_stride=1 for every-tick Newton.
    """
    counts = np.asarray(counts_local)
    if counts.ndim != 2 or counts.shape[1] != 6 or len(counts) < 2 or not np.issubdtype(counts.dtype, np.integer):
        raise ValueError("Supply at least two synchronous six-axis integer count groups")
    if not isinstance(spatial_stride, (int, np.integer)) or int(spatial_stride) < 1:
        raise ValueError("spatial_stride must be a positive integer (1 for 20 kHz Newton, default 40 for 500 Hz adaptive FOH)")
    spatial_stride = int(spatial_stride)
    cal_path = AXES if arm_calibration is None else Path(arm_calibration)
    mapping = json.loads((ASSEMBLY / "controller_mapping.json").read_text(encoding="utf-8-sig"))
    axes = json.loads(cal_path.read_text(encoding="utf-8-sig"))["joints"]
    registers = {name: row["csp_servo"] for name, row in axes.items()}
    demand, feed = _board_reference(counts, mapping, registers)
    arm = FlexibleArmSpatial(0.0, arm_calibration=cal_path)
    bank = FullServoBank(
        demand[0], mode=1, seed=1, arm_calibration=cal_path,
        external_velocity_ff=True, board_gains=registers,
    )
    ticks = len(demand)
    nf = len(arm.flex_names)
    boundary = {name: np.empty((ticks + 1, 6)) for name in ("q", "qd", "alpha", "vm")}
    for name in ("flex_q", "flex_v"):
        boundary[name] = np.empty((ticks + 1, nf))
    sample = {name: np.empty((ticks, 6)) for name in (
        "torque", "torque_last_substep", "abs_peak_substep_torque", "iq", "iq_sampled",
        "iq_command", "current_clipped", "voltage_clipped", "motor_encoder", "load_encoder",
        "side", "first_closure_offset_s", "peak_torque_offset_s",
    )}
    sample["contact_closure_count"] = np.empty((ticks, 6), dtype=np.uint16)
    flex = arm.gravity_equilibrium(bank.beta)
    advance(
        arm.newton_terms, arm, bank, demand[0], demand, FS, FS, 2, spatial_stride,
        boundary, sample, flex, np.zeros(nf), np.zeros(nf), np.empty((6, 10)),
        np.empty((6, 16)), np.empty((2, 6)), np.empty((6, 3)), np.zeros(6),
        np.zeros(6), np.zeros(12 + nf), board_velocity_ff=feed,
    )
    group = np.arange(len(counts)) * STRIDE
    load = sample["load_encoder"][group] / RPC
    motor = sample["motor_encoder"][group] / RPC
    current = sample["iq_sampled"][group]
    q, flex_out = boundary["q"][group], boundary["flex_q"][group]
    xyz, rotations = arm.poses(q, flex_out)
    current_demand = np.max(np.abs(sample["iq_command"]), axis=0)
    return dict(
        t=group / FS,
        q=q,
        flex_q=flex_out,
        load=load,
        motor=motor,
        current=current,
        predicted_load=load,
        predicted_current=current,
        predicted_delta_q=np.zeros_like(q),
        xyz=xyz,
        predicted_xyz=xyz,
        axis=rotations[:, :, 0],
        predicted_axis=rotations[:, :, 0],
        torque_peak_Nm=sample["abs_peak_substep_torque"].max(axis=0),
        torque_demand_peak_Nm=current_demand * np.abs(bank.kt * bank.ratios),
        current_demand_peak_A=current_demand,
        current_clipped_ticks=np.count_nonzero(sample["current_clipped"], axis=0),
        voltage_clipped_ticks=np.count_nonzero(sample["voltage_clipped"], axis=0),
    )
