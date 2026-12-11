# Six-Axis Newton Application Examples: TCP Trajectory Planning & Optimization

**English** | **[简体中文](README_zh.md)**

**Scope:** The two examples below demonstrate task specification, inverse kinematics, closed-loop optimization, and offline replay. The 800 Hz rate indicates that all six joints simultaneously adopt a new target group every 1.25 ms in simulation. Production hardware deployment requires implementing synchronized cyclic target dispatch over `CANopen` or `EtherCAT`; see [Multi-Axis CSP for Production Modules](../communication/README.md#multi-axis-csp-for-production-modules).

| Pattern | Strokes | Path Duration | 800 Hz Command Groups | Targets, Commands & Real-Hardware Validation |
|---|---:|---:|---:|---|
| Pattern 1 · Mecha | 23 | 29.985 s | 23,989 | [Target SVG](pattern_1/target.svg) · [Target vs. Twin](pattern_1/preview.png) · [Command](pattern_1/command.npz) · [Real 3-Ch Alignment](pattern_1/real_alignment.png) · [Real 720p Video](pattern_1/real_demo_720p.mp4) · [Real Data](pattern_1/real_measurement.npz) |
| Pattern 2 · Great Wave (continuous line art) | 35 | 28.000 s | 22,401 | [Target SVG](pattern_2/target.svg) · [Target vs. Twin](pattern_2/preview.png) · [Command](pattern_2/command.npz) · [Real 3-Ch Alignment](pattern_2/real_alignment.png) · [Real Data](pattern_2/real_measurement.npz) |

Both command packets are planned for the `R8` compliant pen holder (`43.5 mm` from J6 flange to uncompressed pen tip), with a target pen depth of `-1.0 mm` along the outward canvas normal. Each segment starts and ends at a raised staging pose, including inter-stroke transitions. Durations represent the active interval between the first and last command groups; external approach/retract paths are separate.

## Running the Examples

Install dependencies from the repository root (`requirements.txt`), then run:

```bash
python examples/run_examples.py
```

Edit the configuration block at the top of [run_examples.py](run_examples.py) to customize runs:
- `PATTERNS`: select `("pattern_1", "pattern_2")` or a single pattern;
- `OPERATION`: `"replay"` (verify published `command.npz`) or `"optimize"` (re-plan from `target.npz`);
- `DURATION_S`: `None` retains the published time law, or set a custom total duration (seconds) to automatically redistribute time according to joint velocity and acceleration demand;
- `OPTIMIZATION_TRIALS`: number of full closed-loop optimization candidates.

Each run saves `output/prediction.png` (side-by-side target vs. twin TCP path) and `output/prediction.npz` (time-aligned target and predicted TCP coordinates). Re-planned commands are saved to `output/candidate.npz` (if all six axes pass start/stop torque limits) or `output/candidate_over_limit.npz` (with pre-limit peak demand, allowable torque limits, pass flag, and accuracy metrics). First-time execution includes Numba/Warp kernel compilation warm-up. Production hardware deployment also requires assembly-specific board tracking, collision, and boundary-pose checks.

## Pipeline: From Target to Executable Command

1. **Task specification (`target.npz`).** Stores ordered spatial TCP points `tcp_m` (base frame, m), unit pen-axis vector `axis` pointing toward the tip, timestamps `time_s`, starting joint angles `initial_q_rad`, and `stroke_id` (`>= 0` on paper, `-1` pen lifted). The three columns of `frame` are canvas U, V, and outward normal. SVG files are for visual preview; the solver consumes the 3D `target.npz`.
2. **Velocity & pose planning.** Published timing allocates extra time at sharp corners, high curvature, and high joint velocity/torque segments. When changing duration, analytic IK (`examples/arm_analytic_ik.py`) solves the 5-DOF pen tip position and pen axis while keeping J6 roll constant, redistributes time using velocity and $\sqrt{\text{acceleration}}$ demand ratios, and resamples at 800 Hz. Arm geometry comes from `assembly/robot.json`; `assembly/controller_mapping.json` maps joint angles to local integer counts.
3. **Coupling six joints into Newton (`engine.arm.replay`).** Accepts 800 Hz synchronous six-axis count groups (`1.25 ms` per group). Each axis runs its model parameters, unit calibration (`assembly/installed_axes.json`), and board filters. The 34-DOF spatial mechanical model couples motor rotors, joint outputs, flange tilt compliances, and two CAD-section flexible beams inside Newton, driven by electromagnetic torque, dual-side shear-thinning grease rheology, multi-branch HMS hysteresis, generalized Maxwell relaxation, internal dynamic compliance, four-quadrant meshing loss, and O2/O4 wave-generator kinematics (20 kHz servo / 40 kHz mechanics). `predicted_xyz` (identical to `xyz`) comes directly from the unified closed loop and flexible FK.
4. **Closed-loop command refinement.** `optimize` initializes with analytic IK plus cross-pattern motion feedforward, iteratively applies smoothed lead-compensated TCP residuals back through IK, smooths localized high-current windows when torque or saturation limits are approached, and ranks candidates by pen-axis angle, torque/saturation feasibility, and ink RMS/peak error using the accelerated FOH adaptive Newton solver (`spatial_stride=40` by default; pass `spatial_stride=1` to `engine.arm.replay` for every-tick Newton verification).
5. **Command packet fields (`command.npz`).** `counts_local` holds module-local integer targets, `auxpos_targets` holds installed absolute encoder counts, `sequence_relative` is the relative group index, and `apply_tick` is the 20 kHz servo tick offset (`25 * group`).

## Reading Simulation Results

The published commands additionally leveraged pose-dependent frequency-response perturbations (J1–J5) to invert dynamic tracking lag while reshaping high-current segments. Ink-only TCP accuracy (U/V planar norm RMS and normal RMS against `target.npz`):

| Published Command Prediction | Scoring Rate | Planar RMS | Normal RMS | Planar Peak | Max Extra Down | Max Extra Lift |
|---|---:|---:|---:|---:|---:|---:|
| Mecha (`pattern_1`) | 20 kHz | 0.0397 mm | 0.0533 mm | 0.2127 mm | 0.3546 mm | 0.5012 mm |
| Great Wave (`pattern_2`) | 20 kHz | 0.0553 mm | 0.1047 mm | 0.2555 mm | 0.6446 mm | 0.8904 mm |

At the 800 Hz CSP group scoring rate used by `run_examples.py`, reference values are **0.0400 / 0.0534 mm** (Pattern 1) and **0.0556 / 0.1047 mm** (Pattern 2).

Pre-limit peak torque demand across the entire path (ink + lift transitions, N·m):

| | J1 | J2 | J3 | J4 | J5 | J6 |
|---|---:|---:|---:|---:|---:|---:|
| Module Start/Stop Allowable Torque | 217.0 | 217.0 | 217.0 | 36.0 | 36.0 | 36.0 |
| Mecha (`pattern_1`) Demand | 196.4 | 206.0 | 204.2 | 32.8 | 24.4 | 3.0 |
| Great Wave (`pattern_2`) Demand | 196.3 | 210.7 | 211.4 | 32.8 | 32.0 | 2.7 |

All six axes pass start/stop allowable torque checks on both patterns (max utilization: Pattern 1 J2 at 94.9%, Pattern 2 J3 at 97.4%, zero current/voltage saturation ticks).

## Real-Hardware Validation: Position / Velocity / Current Alignment

Both unmodified published command packets (`pattern_1/command.npz` and `pattern_2/command.npz`) were executed on paper on the physical six-axis arm equipped with the `R8` pen holder and marker (2026-12-08, zero faults, single pass each). Below is the exact-tick 6-axis comparison of our 20 kHz / 40 kHz pure-mechanistic digital twin versus **ideal rigid-body inverse dynamics** (which ignores rotor inertia, harmonic compliance/hysteresis, nonlinear grease friction, and servo loop lag) against real drive feedback:

| 6-Axis Exact-Tick Metric (Ink / Full Path) | Pattern 1 · Mecha (29.985 s) | Pattern 2 · Great Wave (28.000 s) |
|---|---:|---:|
| **Position RMS** (vs. ideal rigid zero-lag) | **7.60 cnt** (`0.0052°`) vs. `38.39 cnt` (**5.0×**) | **9.66 cnt** (`0.0066°`) vs. `44.94 cnt` (**4.7×**) |
| J1–J4 tracking-error waveform `R²` | **0.946 – 0.968** | **0.935 – 0.966** |
| **Velocity RMS** (vs. ideal command derivative) | **0.191 °/s** vs. `1.858 °/s` (**9.7×**) | **0.204 °/s** vs. `2.610 °/s` (**12.8×**) |
| J1–J4 velocity waveform `R²` (peak real speed) | **0.99955 – 0.99993** (peak `87.6 °/s`) | **0.99938 – 0.99993** (peak `101.6 °/s`) |
| **Current RMS** (vs. ideal rigid-body dynamics) | **0.532 A** vs. `3.159 A` (**5.9×**) | **0.619 A** vs. `3.872 A` (**6.3×**) |
| J1–J4 current waveform `R²` (rigid `R²` / peak) | **0.967 – 0.979** (rigid `-0.07–0.16` / peak `15.9 A`) | **0.968 – 0.982** (rigid `-0.04–0.12` / peak `17.4 A`) |
| **TCP (20 Hz Sync)** Twin vs. Real (planar / normal) | **0.0879 / 0.1224 mm** (507 groups) | **0.0995 / 0.1471 mm** (465 groups) |
| **TCP (20 Hz Sync)** Real vs. Target (planar / normal) | **0.1209 / 0.1275 mm** | **0.1323 / 0.1799 mm** |

- **Visual evidence:** [Pattern 1 720p Real-Hardware Video](pattern_1/real_demo_720p.mp4) · [Pattern 1 3-Channel Alignment Plot](pattern_1/real_alignment.png) · [Pattern 2 3-Channel Alignment Plot](pattern_2/real_alignment.png).
- **Lightweight pure measurement datasets (~220 KB each):** [pattern_1/real_measurement.npz](pattern_1/real_measurement.npz) · [pattern_2/real_measurement.npz](pattern_2/real_measurement.npz) contain exclusively real measured signals (zero simulated arrays), unified into the same module-local frame and sign convention as `command.npz` / `engine.arm.replay(counts_local)` (`524288 cnt/rev`):
  - `J{1..6}_time_s`: exact hardware sample timestamps relative to `command.npz` group 0 (s);
  - `J{1..6}_load_local_cnt`, `J{1..6}_ref_local_cnt`: measured load encoder position and drive position reference (cnt);
  - `J{1..6}_vel_local_rad_s`: drive filtered load-equivalent angular velocity feedback (rad/s);
  - `J{1..6}_current_local_A`: measured motor q-axis current (A);
  - `sync_20hz_time_s`, `sync_20hz_load_local_cnt`: strictly synchronous 20 Hz six-axis load encoder feedback (zero inter-axis interpolation for TCP verification).
