# Missing Model Parameters for Position, Velocity, and Current Modes

Of 44 profiles, 9 have the parameters needed for position, velocity and current control. These cover `eRob70-100 V4`, `eRob70-100 V5`, `eRob80-100 V5`, `eRob80-100 V6`, `eRob90-100 V6`, `eRob110-120 V4`, `eRob110-120 V6`, `eRob142-120` and `eRob170-120`. The table groups the remaining 35 profiles by the number of independent inputs still needed. See the [model index](models.json) for individual fields.

| Model Group | Profile Count | Independent Missing Parameters in Enabled Equations |
|---|---:|---|
| All pending series except eRob170 | 32 | 18 per profile |
| eRob170-50, eRob170-80, eRob170-100 | 3 | 14 per profile |

## Missing independent parameters

All three control modes advance motor angle, load angle, and q-axis current. Even under direct current command, the motor still rotates, its angular velocity induces back-EMF, and the load side responds dynamically. All parameters below participate in all three modes. Field names carry the `parameters.` prefix.

| Missing Group & Count | Exact Field Names | Units | Role in Equations |
|---|---|---|---|
| Inductance, 1 | `phys.L` | `H` | Together with resistance, governs how fast q-axis current changes under applied effective voltage |
| Motor-side viscous damping, 1 | `phys.Bm` | `N·m·s/rad` | Multiplied by motor angular velocity to produce motor-side resistive torque |
| Piecewise torsional stiffness, 6 | `trans.spring.k1_positive`, `k2_positive`, `k3_positive`, `k1_negative`, `k2_negative`, `k3_negative` (all under `trans.spring`) | `N·m/rad` | Slopes of the three segments for positive and negative torsional deflection, mapping deflection to transmitted torque |
| Piecewise breakpoints, 4 | `trans.spring.h1_positive`, `h2_positive`, `h1_negative`, `h2_negative` (same parent) | `rad` | Two breakpoints each for positive and negative directions, expressed as positive magnitudes of output-equivalent deflection angle |
| Motor-side friction, 3 | `fric.m.Tc`, `fric.m.Ts`, `fric.m.low_speed_boost` | `N·m`, motor side | Coulomb friction, Stribeck main low-speed amplitude, and additional low-speed friction boost |
| Load-side friction, 3 | `fric.l.Tc`, `fric.l.Ts`, `fric.l.low_speed_boost` | `N·m`, load side | Corresponding three friction amplitudes on the load side, evaluated using load-shaft angular velocity |

The eRob170 profiles with ratios 50, 80 and 100 already include inductance (`phys.L`) and the three load-side friction values. They still need motor-side damping, ten directional stiffness and breakpoint values, and three motor-side friction values. The index lists 19 fields for each of these profiles because it includes five derived spring fields in addition to the 14 independent inputs. The derivation is given below.

The table lists nominal ratios. Entries without a version suffix retain the original model designation.

| Series | Pending configurations by nominal ratio |
|---|---|
| `eRob70` | No suffix (50, 80); V5 (50, 80) |
| `eRob70F` | No suffix (50, 80, 100); V4 (50, 80, 100) |
| `eRob80` | No suffix (50, 80); V6 (50, 80, 120) |
| `eRob80F` | 100 |
| `eRob90` | No suffix (50, 80, 100); V6 (50, 80, 120) |
| `eRob110` | No suffix (50, 80, 100); V6 (50, 80, 100, 160) |
| `eRob142` | 50, 80, 100 |
| `eRob170` | 50, 80, 100 |

Some models use `Ts = 1.2 × Tc` or fix motor-side low-speed friction boost at zero during identification. Apply such constraints only where specified for that model. Counts exclude `null` values in disabled branches such as HMS or the 16th-order load disturbance.

## Loaded calibration for selected models

- **`eRob70-100 V5`** (`erob70_100_v5`, `v13`): nominal ratio `100` (kinematic reduction ratio `101`), `R = 1.33 Ω`, closed-loop equivalent inductance `L = 1.4144 mH`, `Kt = 0.108 N·m/A` (`current_to_torque_gain_scale = 0.845`); full loaded pure-physics calibration completed (dual-side rheological friction, O2/O4 geometric meshing completion, dual-encoder `FILT5` filtering, current-sampling offset, and full `harmonic_mechanics`). See [erob70_100_v5.json](../parameters/models/erob70_100_v5.json).
- **`eRob80-100 V5`** (`erob80_100`, `v13`): nominal ratio `100` (kinematic reduction ratio `101`), `R = 0.74 Ω`, closed-loop equivalent inductance `L = 0.6480 mH`, `Kt = 0.124 N·m/A` (`current_to_torque_gain_scale = 0.8947`, effective `0.1109 N·m/A`); model-level reference aggregated across 3 installed `eRob80T-100 V5` units (`2` gravity-loaded units for `speed_gain` and `mesh_quadrant_loss`), with per-unit assembly phases and electrical current-sampling offsets zeroed. See [erob80_100.json](../parameters/models/erob80_100.json).
- **`eRob80-100 V6`** (`erob80_100_v6`, `v17`): nominal ratio `100` (kinematic reduction ratio `101`), `R = 0.83 Ω`, closed-loop equivalent inductance `L = 0.8294 mH`, `Kt = 0.126 N·m/A` (`current_to_torque_gain_scale = 0.7397`); upgraded to full loaded pure-physics calibration (enabling dual-side rheological friction, O2/O4 geometric meshing completion, dual-encoder `FILT5` filtering, current-sampling offset, and full `harmonic_mechanics`). See [erob80_100_v6.json](../parameters/models/erob80_100_v6.json).
- **`eRob90-100 V6`** (`v15`): nominal ratio `100` (kinematic reduction ratio `101`), `R = 0.28 Ω`, closed-loop equivalent inductance `L = 0.3585 mH`; upgraded to full loaded pure-physics calibration (enabling dual-side rheological friction, O2/O4 geometric meshing completion, and `harmonic_mechanics` viscoelastic relaxation / internal dynamic compliance / four-quadrant meshing loss).
- **`eRob110-120 V6`** (`v16`): nominal ratio `120`, `R = 0.128 Ω`, `L = 0.1633 mH`; upgraded to full loaded pure-physics calibration (including dual-encoder `FILT5` filtering, current-sampling error compensation, and the complete `harmonic_mechanics` branch).
- **`eRob142-120`** (`v13`): nominal ratio `120`, `R = 0.059 Ω`, `L = 0.2167 mH`, `Kt = 0.22 N·m/A`; full loaded pure-physics calibration completed, now supporting full closed-loop dynamic simulation in position, velocity, and current modes.
- **`eRob170-120`** (`v13`) supports position, velocity and current control (uses `motor_filt = load_filt = 6` as a newer-module example; `FILT 5` vs. `FILT 6` depends on older vs. newer module revision rather than model). See its [loaded calibration parameters](../parameters/models/erob170_120.json).

## How the Five Compatibility Fields Are Derived

This batch of profiles uses spring type `asym_pwl3`. The physical equations evaluate the positive and negative three-segment stiffnesses and four directional breakpoints directly. When loading a model, compatibility fields `h1` and `h2` are computed as the arithmetic mean of the corresponding positive/negative breakpoints; `k1` is the arithmetic mean of the first-segment stiffnesses on both sides; `k0` is the arithmetic mean of the third-segment stiffnesses on both sides; and `h0 = h2`. The loader generates these compatibility fields from the directional branch values.

For `eRob80-100 V6` (`v17`), all ten directional branch values are populated, yielding `k1 = 13014.8912`, `k0 = 19500.9553 N·m/rad`, `h1 = 0.00083024`, and `h2 = h0 = 0.00133092 rad`.

## Inductance and Complete Parameter Status of eRob80-100 V6

The `eRob80-100 V6` current loop uses `R = 0.83 Ω` and integrator clamp `uImax = 23.28 V`. In `v17`, it uses the loaded-calibrated closed-loop equivalent inductance `L = 0.82943 mH` (`0.0008294273 H`), full asymmetric 3-segment stiffness, `order2_mesh_energy`, and `harmonic_mechanics`, enabling full closed-loop dynamic simulation across position, velocity, and current modes.

## Default States of Optional Branches

Three of the 44 profiles enable `order2_flex_series` (`eRob110-120 V4`, `eRob110-120 V6` and `eRob70-100 V4`). The other 41 disable it. All 9 calibrated runnable profiles enable both `order2_mesh_energy` and `harmonic_mechanics` (`eRob70-100 V4`, `eRob70-100 V5`, `eRob80-100 V5`, `eRob80-100 V6`, `eRob90-100 V6`, `eRob110-120 V4`, `eRob110-120 V6`, `eRob142-120` and `eRob170-120`). The other 35 disable both branches. HMS and base torsional stiffness are configured via `trans.hms` and `trans.spring`, respectively.

See [Model Registry](../parameters/registry.py), [3-Segment Spring & Current Equations](../engine/runtime/two_inertia.py), [Friction Equations](../engine/runtime/friction.py), and [Coaxial Mechanics Conditions](../engine/runtime/coaxial.py).
