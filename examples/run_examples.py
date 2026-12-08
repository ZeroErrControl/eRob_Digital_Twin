"""Run the published trajectories or plan and improve new command frames from the two timed TCP targets."""
from pathlib import Path
import json
import sys

import numpy as np
from scipy.integrate import cumulative_trapezoid
from scipy.ndimage import gaussian_filter1d, maximum_filter1d

HERE = Path(__file__).resolve().parent
PACKAGE = HERE.parent
sys.path.insert(0, str(PACKAGE))
from examples.arm_analytic_ik import solve_axis_path

# Set these three values to select the example, operation, and optional new duration.
PATTERNS = ("pattern_1", "pattern_2")
OPERATION = "replay"  # replay / optimize
DURATION_S = None    # None selects each artwork's published time law.
OPTIMIZATION_TRIALS = 4
HZ = 800


def at_times(t, values, at):
    return np.column_stack([np.interp(at, t, column) for column in values.T])


def redistribute_time(source, new_clock):
    """Allocate more time to geometry with high joint velocity or acceleration demand."""
    robot = read_json(PACKAGE / "assembly/robot.json")
    original = source["time_s"]
    # Estimate derivatives on evenly spaced samples even for a nonuniform input clock.
    t = np.linspace(0., original[-1], max(3, round(original[-1]*HZ) + 1))
    points = at_times(original, source["tcp_m"], t)
    axis = at_times(original, source["axis"], t)
    axis /= np.linalg.norm(axis, axis=1, keepdims=True)
    q = solve(dict(axis=axis, initial=source["initial_q_rad"]), points, robot)
    speed = np.gradient(gaussian_filter1d(q, 2., axis=0), t, axis=0)
    accel = np.gradient(speed, t, axis=0)
    # Relative time weights used by the six-axis drawing example. The replay
    # determines tracking and feasibility at the requested total duration.
    rates = np.abs(local_counts_scale()) * np.array([28465, 100206, 219242, 148763, 82882, 4160])
    accelerations = np.array([30., 55., 85., 45., 20., 15.])
    density = np.maximum(np.max(np.abs(speed) / rates, axis=1),
                         np.sqrt(np.max(np.abs(accel) / accelerations, axis=1)))
    density = np.maximum(.15, gaussian_filter1d(maximum_filter1d(density, 21), 5.))
    new_stamps = cumulative_trapezoid(density, t, initial=0.)
    new_stamps *= new_clock[-1] / new_stamps[-1]
    return np.interp(new_clock, new_stamps, t)


def load_target(folder, duration_s=None):
    """Resample the fixed stroke order and within-stroke time law on the drive clock."""
    with np.load(folder / "target.npz") as source:
        t = source["time_s"]
        duration = t[-1] if duration_s is None else float(duration_s)
        if duration <= 0:
            raise ValueError("The requested duration must be positive.")
        steps = round(duration * HZ)
        if steps < 2:
            raise ValueError("The drawing must span at least two command intervals.")
        clock = np.arange(steps + 1) / HZ
        sample = clock if duration_s is None else redistribute_time(source, clock)
        xyz = at_times(t, source["tcp_m"], sample)
        axis = at_times(t, source["axis"], sample)
        axis /= np.linalg.norm(axis, axis=1, keepdims=True)
        # A drawing group must be supported by the same stroke on both sides.
        high = np.clip(np.searchsorted(t, sample - 1e-11), 0, len(t) - 1)
        low = np.where(np.abs(t[high] - sample) <= 1e-11, high, np.maximum(high - 1, 0))
        stroke = source["stroke_id"]
        labels = np.where(stroke[high] == stroke[low], stroke[high], -1)
        return dict(t=clock, xyz=xyz, axis=axis, labels=labels, frame=source["frame"],
                    initial=source["initial_q_rad"], folder=folder)


def read_json(path):
    return json.loads(path.read_text(encoding="utf-8-sig"))


def local_counts_scale():
    mapping = read_json(PACKAGE / "assembly/controller_mapping.json")
    return np.array(mapping["native_sign"]) * np.array(mapping["rad_per_aux_count"])


def solve(target, points, robot):
    offsets = np.array([j["origin_parent_m"] for j in robot["joints"]])
    tool = np.array(robot["tool"]["origin_parent_m"])
    return solve_axis_path(points, target["axis"], target["initial"], offsets, tool)


def nominal(target, robot):
    angles = solve(target, target["xyz"], robot)
    # Keep the registered raised starting pose as a boundary condition. At staging,
    # the equilibrium TCP is slightly displaced from the FK of completely rigid links.
    clock = target["t"]
    ramp = np.clip(np.minimum(clock, clock[-1] - clock) / .18, 0., 1.)
    blend = ramp * ramp * (3. - 2. * ramp)
    angles += (1. - blend[:, None]) * (target["initial"] - angles[0])
    return np.rint(angles / local_counts_scale()).astype("i4")


def command_features(counts):
    """Describe joint motion in windows spanning 2.5 through 87.5 ms at 800 Hz."""
    moving = counts[:, :5].astype(float)
    velocity = np.gradient(moving, axis=0)
    features = [moving]
    for width in (2., 5., 12., 30., 70.):
        for order in (0, 1, 2):
            features.append(gaussian_filter1d(velocity, width, order=order, axis=0) * width**order)
    return np.column_stack(features)


def initial_feedforward(target, robot, counts):
    """Transfer a motion-dependent command lead from the other published artwork."""
    other = "pattern_2" if target["folder"].name == "pattern_1" else "pattern_1"
    folder = HERE / other
    donor = nominal(load_target(folder), robot)
    with np.load(folder / "command.npz") as packet:
        lead = packet["counts_local"] - donor
    features = command_features(donor)
    center, scale = features.mean(axis=0), np.maximum(features.std(axis=0), .1)
    design = (features - center) / scale
    coefficients = np.linalg.solve(design.T @ design + 30. * np.eye(design.shape[1]),
                                   design.T @ (lead - lead.mean(axis=0)))
    correction = lead.mean(axis=0) + (command_features(counts) - center) / scale @ coefficients
    # Limit extrapolation of the fitted inverse response outside the donor trajectory.
    low, high = np.percentile(lead, [.5, 99.5], axis=0)
    correction = gaussian_filter1d(np.clip(correction, low, high), 3., axis=0, mode="nearest")
    clock = target["t"]
    edge = np.clip(np.minimum(clock, clock[-1] - clock) / .18, 0., 1.)
    return counts + np.rint(correction * (edge**2 * (3 - 2 * edge))[:, None]).astype("i4")


def scores(target, trace):
    if not np.allclose(trace["t"], target["t"], rtol=0, atol=1e-9):
        raise ValueError("The replay and target group times differ.")
    ink = target["labels"] >= 0
    error = (trace["predicted_xyz"][ink] - target["xyz"][ink]) @ target["frame"] * 1000.
    xy = np.linalg.norm(error[:, :2], axis=1)
    z = error[:, 2]
    return dict(planar_rms_mm=float(np.sqrt(np.mean(xy ** 2))),
                normal_rms_mm=float(np.sqrt(np.mean(z ** 2))),
                planar_peak_mm=float(xy.max()), normal_peak_mm=float(np.max(np.abs(z))))


def physical_limits(target, trace, robot):
    allowed = np.array([j["start_stop_allowable_torque_Nm"] for j in robot["joints"]])
    demand = trace["torque_demand_peak_Nm"]
    torque_ratio = float(np.max(demand / allowed))
    ink = target["labels"] >= 0
    tilt = -trace["predicted_axis"][ink] @ target["frame"][:, 2]
    pen_angle = float(np.degrees(np.arcsin(np.clip(tilt.min(), -1., 1.))))
    clipped = int(sum(np.sum(trace[k]) for k in ("current_clipped_ticks", "voltage_clipped_ticks")))
    return dict(torque_limit_fraction=torque_ratio, torque_limits_passed=bool(np.all(demand <= allowed)),
                torque_demand_peak_Nm=demand.tolist(), allowable_torque_Nm=allowed.tolist(),
                min_pen_angle_deg=pen_angle, clipped_axis_ticks=clipped)


def merit(metrics):
    # Both peaks enter the iteration and prevent hiding local error with a small RMS.
    return np.hypot(metrics["planar_rms_mm"], metrics["normal_rms_mm"]) + .15 * (
        metrics["planar_peak_mm"] + metrics["normal_peak_mm"])


def candidate_rank(limits, errors):
    excess = max(0., limits["torque_limit_fraction"] - 1.)
    angle_shortfall = max(0., 87. - limits["min_pen_angle_deg"])
    return angle_shortfall, excess, limits["clipped_axis_ticks"], merit(errors)


def change(target, current, robot):
    # Smooth the world-frame TCP residual, then advance it 6 ms to compensate
    # tracking lag. This is an offline, noncausal trajectory-planning operation.
    residual = target["xyz"] - current["predicted_xyz"]
    smoothed = gaussian_filter1d(residual, 11., axis=0, mode="nearest")
    clock = target["t"]
    correction = at_times(clock, smoothed, clock + .006)
    angles = solve(target, target["xyz"] + correction, robot) - solve(target, target["xyz"], robot)
    taper = np.clip(np.minimum(clock, clock[-1] - clock) / .18, 0., 1.)
    return angles / local_counts_scale() * (taper * taper * (3 - 2 * taper))[:, None]


def relieve_drive_peaks(proposal, trace, robot, width):
    """Soften rapid changes around the drive-current peaks of the preceding replay."""
    allowed = np.array([joint["start_stop_allowable_torque_Nm"] for joint in robot["joints"]])
    torque_per_amp = trace["torque_demand_peak_Nm"] / np.maximum(trace["current_demand_peak_A"], 1e-10)
    demand = np.max(abs(trace["current"]) * torque_per_amp / allowed, axis=1)
    weight = np.clip((maximum_filter1d(demand, 29) - .72) / .23, 0., 1.)
    weight = gaussian_filter1d(weight, 4, mode="nearest")
    smooth = gaussian_filter1d(proposal.astype(float), width, axis=0, mode="nearest")
    candidate = np.rint(proposal + (smooth - proposal) * weight[:, None]).astype("i4")
    candidate[[0, -1]] = proposal[[0, -1]]
    return candidate


def optimize(target, robot, replay, trials):
    counts = initial_feedforward(target, robot, nominal(target, robot))
    current = replay(counts)
    measured = scores(target, current)
    bounds = physical_limits(target, current, robot)
    print("IK with motion-dependent feedforward:", measured, bounds, flush=True)
    gain = .5
    for i in range(trials):
        proposal = counts + np.rint(gain * change(target, current, robot)).astype("i4")
        if not bounds["torque_limits_passed"] or bounds["clipped_axis_ticks"]:
            proposal = relieve_drive_peaks(proposal, current, robot, width=5 + 3*i)
        trial = replay(proposal)
        metrics = scores(target, trial)
        trial_bounds = physical_limits(target, trial, robot)
        print(f"Trial {i+1}, gain {gain:.3f}:", metrics, trial_bounds, flush=True)
        if candidate_rank(trial_bounds, metrics) < candidate_rank(bounds, measured):
            counts, current, measured, bounds = proposal, trial, metrics, trial_bounds
        else:
            gain *= .5
    return counts, current, measured


def write_candidate(file, counts, assessment):
    mapping = read_json(PACKAGE / "assembly/controller_mapping.json")
    native = counts * np.array(mapping["native_sign"], dtype="i8") + np.array(mapping["aux_zero"], dtype="i8")
    group = np.arange(len(counts), dtype="i8")
    np.savez_compressed(file, counts_local=counts, auxpos_targets=native, apply_tick=25 * group,
                        sequence_relative=group, group_hz=HZ, servo_hz=20000, consume_mode=2, **assessment)


def plot_prediction(path, target, trace):
    from matplotlib.figure import Figure
    from matplotlib.collections import LineCollection
    from matplotlib.backends.backend_agg import FigureCanvasAgg
    valid = target["labels"] >= 0
    boundaries = np.flatnonzero(np.r_[True, np.diff(target["labels"]) != 0, True])
    spans = [slice(a, b) for a, b in zip(boundaries[:-1], boundaries[1:]) if valid[a]]
    frame = target["frame"][:, :2]
    origin = target["xyz"][valid].mean(axis=0)
    fig = Figure(figsize=(10, 5), layout="constrained")
    FigureCanvasAgg(fig)
    axes = fig.subplots(1, 2, sharex=True, sharey=True)
    for ax, xyz, title, color in zip(axes, (target["xyz"], trace["predicted_xyz"]),
                                      ("Target", "Digital twin"), ("#263546", "#bd4939")):
        uv = (xyz - origin) @ frame * 1000
        ax.add_collection(LineCollection([uv[s] for s in spans], colors=color, linewidths=.8))
        ax.autoscale()
        ax.set_aspect("equal")
        ax.set_title(title)
        ax.axis("off")
    fig.savefig(path, dpi=145, facecolor="white")


def run(folder, operation, duration_s=None, trials=4):
    from engine.arm import replay
    target = load_target(folder, duration_s)
    robot = read_json(PACKAGE / "assembly/robot.json")
    out = folder / "output"
    out.mkdir(exist_ok=True)
    if operation == "replay":
        if duration_s is not None:
            raise ValueError("Use optimize when changing the duration of a published command.")
        with np.load(folder / "command.npz") as packet:
            counts = packet["counts_local"]
        response = replay(counts)
        metrics = scores(target, response)
    elif operation == "optimize":
        counts, _, _ = optimize(target, robot, lambda c: replay(c, spatial_stride=8), trials)
        response = replay(counts, spatial_stride=1)
        metrics = scores(target, response)
    else:
        raise ValueError("Choose replay or optimize.")
    bounds = physical_limits(target, response, robot)
    if operation == "optimize":
        name = "candidate.npz" if bounds["torque_limits_passed"] else "candidate_over_limit.npz"
        bounds["candidate_file"] = name
        write_candidate(out / name, counts, {**metrics, **bounds})
    np.savez_compressed(out / "prediction.npz", t=target["t"], stroke=target["labels"],
                        target_m=target["xyz"], predicted_m=response["predicted_xyz"], **metrics, **bounds)
    plot_prediction(out / "prediction.png", target, response)
    print(folder.name, operation, f'{target["t"][-1]:.3f} s', metrics, bounds, flush=True)
    return {**metrics, **bounds}


if __name__ == "__main__":
    for pattern in PATTERNS:
        run(HERE / pattern, OPERATION, DURATION_S, OPTIMIZATION_TRIALS)
