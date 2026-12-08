"""Run the installed six-axis Newton arm with unified 20 kHz / 40 kHz pure-mechanistic dynamics."""
import json
from pathlib import Path

import numpy as np

from .arm_flexible_spatial import FlexibleArmSpatial
from .arm_servo_ports import FullServoBank
from .csp_replay_kernel import replay as advance
from .v4_csp import board_csp_setpoints, v4_csp_reference

ASSEMBLY = Path(__file__).resolve().parents[1] / "assembly"
AXES = ASSEMBLY / "installed_axes.json"
FS = 20_000
GROUP_HZ = 800
STRIDE = FS // GROUP_HZ
RPC = 2 * np.pi / 524288


def _board_reference(counts, mapping, registers):
    ticks = len(counts) * STRIDE
    slots = np.full(ticks, -1, dtype=np.int8)
    slots[::STRIDE] = 0
    demand = np.empty((ticks, 6))
    feed = np.empty_like(demand)
    for axis in range(6):
        sign = mapping["native_sign"][axis]
        zero = mapping["aux_zero"][axis]
        native = np.asarray(zero + sign * counts[:, axis], dtype=np.int32)
        raw = v4_csp_reference(native, slots, native[:1], control_bit=0)[:, 0]
        enabled, coefficients = mapping["position_filters"][axis]
        board = registers[f"J{axis + 1}"]
        pos, velocity_ff = board_csp_setpoints(
            raw, np.array(coefficients, dtype=np.int64), enabled,
            board["Velffwfactor"], board["Velffwfilt"],
        )
        demand[:, axis] = (pos - zero) * sign * RPC
        feed[:, axis] = velocity_ff * sign * RPC
    return demand, feed


def replay(counts_local, *, spatial_stride=1, arm_calibration=None):
    """Replay integer N×6 module-local targets at 800 Hz. Units are m, rad, A and N·m.

    All physical transmission laws (asymmetric PWL stiffness, backlash, multi-branch HMS
    hysteresis, Generalized Maxwell viscoelastic relaxation, internal dynamic compliance,
    4-quadrant harmonic mesh friction, flexspline series mode, structural compliance, and
    conserved O2/O4 kinematics) act directly inside the 20 kHz / 40 kHz closed loop.
    """
    counts = np.asarray(counts_local)
    if counts.ndim != 2 or counts.shape[1] != 6 or len(counts) < 2 or not np.issubdtype(counts.dtype, np.integer):
        raise ValueError("Supply at least two synchronous six-axis integer count groups")
    if spatial_stride not in (1, 8):
        raise ValueError("Select Newton update stride 1 or adaptive stride 8")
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
