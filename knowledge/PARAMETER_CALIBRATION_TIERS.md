# Parameter Generality & Calibration Tiers Guide

**English** | **[简体中文](PARAMETER_CALIBRATION_TIERS_zh.md)**

All 44 actuator models and the six-axis arm assembly share the same purely physics-based closed-loop simulation architecture; different models, reduction ratios, and installed units are distinguished solely by their parameter sets (base model library in [parameters/models/](../parameters/models), installed-unit example in [assembly/installed_axes.json](../assembly/installed_axes.json), and machine-readable classification table in [parameter_classification.json](parameter_classification.json)).

In practical engineering deployment, **neither must every parameter be recalibrated per unit, nor can every parameter be transferred directly across units**. Based on installed-hardware statistics across multiple units of the same model (`eRob110T-120` and `eRob70T-100`), all parameters are categorized into four tiers by **within-model generality** and **required calibration condition**:

---

## 1. Overview & Itemized Breakdown of the Four Tiers

### Tier 0: Specification Ground Truth & Drive-Direct Readouts (Exact · No Calibration Needed)

These parameters are uniquely determined by actuator design drawings or the active drive configuration and **require no fitting**:

| Parameter Field | Physical Meaning & Units | How to Obtain |
|---|---|---|
| `model_id`, `phys.N`, `phys.Nkin` | Model identifier, nominal ratio $N$, kinematic ratio $N_{\text{kin}}=N+1$ | Lookup from actuator nameplate |
| `phys.Vdc`, `phys.R`, `phys.L`, `pole_pairs` | DC bus voltage (`V`), phase resistance (`Ω`), equivalent inductance (`H`), pole pairs | Provided directly in model parameter library |
| `enc`, `encoder_filter` | Dual-encoder resolution (`17 / 19 bit`), iC-MU filter setting and magnetic pole periods | Read directly from model spec & hardware config |
| `csp_servo` / `controller` | Position, velocity, and current loop gains, velocity feedforward, and biquad filter Q16 coefficients | Read back directly from drive registers |
| `structural`, mass & flange tilting stiffness | Whole-module mass, CoM, inertia tensor, flange tilting stiffness (`180 kN·m/rad` for 110T V4, `86 kN·m/rad` for 70T V4), link cross-section stiffness | Determined from [mechanics/](../mechanics/README.md) and CAD net volume |

---

### Tier 1: Largely Model-Generic Parameters (Low Unit Spread · Reusable Cross-Unit Initial Values)

These parameters are governed mainly by the motor magnetic circuit, rotor geometry, flexspline cup wall thickness, and grease grade. Spread across units of the same model and ratio is small, so **standard model values can be reused directly when per-unit calibration has not been performed**:

| Parameter Field | Physical Meaning & Units | Observed Cross-Unit Characteristics | Calibration Advice |
|---|---|---|---|
| `current_to_torque_gain_scale` | Effective electromagnetic torque constant $K_t$ scale factor (electromagnetic calibration only, excluding mechanical efficiency) | `110T` spread `< 2.5%` (`0.80–0.82`); `70T` approx. `0.81–0.96` | **Largely generic**; also serves as the torque-scale reference for no-load identification; calibrate via forward/reverse half-sum under known gravity if higher absolute torque accuracy is required |
| `input_grease_knee_rad_s`, `output_grease_knee_rad_s` | High-speed input (`rad/s`) and low-speed output (`rad/s`) grease shear-thinning knee angular velocities | Output side: `0.29–0.34 rad/s` for `110T-120`, `0.64–0.66 rad/s` for `70T-100` (input side scaled by $N_{\text{kin}}$) | **Highly generic** (determined by grease grade and gear ratio); fine-tunable with no-load multi-speed tests |
| `input_viscous_scale` | High-speed input-side (wave-generator) asymptotic viscous damping $B_m$ scale factor | `110T`: `0.83–1.21`; `70T`: `0.70–1.25` | **Largely generic**; refine under no-load stepped speeds if high-speed current accuracy is critical |
| `k_high_pos_scale`, `k_high_neg_scale` | Mid/high-torque ($>h_1$) forward/reverse main torsional stiffness scale factors | After full multi-tooth engagement, main stiffness $K_2, K_3$ shows `CV 5%–15%` within a model | **Largely generic**; fine-tunable under load for heavy-load high-precision applications |
| `bulk_damping_Nm_s_per_rad` | Flexspline bulk viscous damping (`N·m·s/rad`) | `110T`: approx. `16–40`; `70T`: approx. `3.9–5.6` | Order of magnitude is stable; transferable within a model |
| `hms_multi_r_arcsec`, `load_presliding_travel_rad` | Multi-scale hysteresis yield-angle grid and characteristic pre-sliding travel | Fixed grid `[4, 18, 80, 320] arcsec`, `0.0005 rad` | Fixed uniformly across models |

---

### Tier 2: Strongly Unit-Specific · Calibratable Under No-Load (Not Transferable · Requires Per-Unit No-Load Calibration)

These parameters are dominated by **random per-unit assembly zero-phase**, **oil-seal / crossed-roller bearing preload tolerances**, or **grease fill variation**. Spread across units of the same model is large, so **values must not be borrowed from another axis**; calibrate per unit under no-load or zero-gravity conditions:

| Parameter Field | Physical Meaning & Units | Cause & Magnitude of Unit-to-Unit Spread | Calibration Notes |
|---|---|---|---|
| `rest_error_phase_rad` | Wave-generator second-harmonic (`O2`) kinematic transmission error phase (`rad`) | **Uniformly random** over $[-\pi, \pi]$; borrowing another unit's phase can double the ripple error | **Must be calibrated per unit (set to `0` if uncalibrated)**: observable at slow constant speed under no-load |
| `rest_error_amp_rad`, `rest_error_o4_sin/cos_rad` | Wave-generator `O2` amplitude and `O4` fourth-harmonic components (`rad`) | Amplitude `30–111 μrad` (**2–3.7×** spread within the same model) | Observable under no-load free of gravity elastic deflection; set `O4` to `0` if uncalibrated |
| `friction_m_scale`, `friction_l_scale` | High-speed input-side and low-speed output-side solid Coulomb dry-friction scale factors | `0.19–0.70` (**3.6×** spread due to oil-seal and bearing preload) | Requires per-unit no-load multi-speed calibration |
| `input_grease_thixotropic_Nm` | High-speed input-side (wave-generator bearing & inner wall) low-speed grease thixotropic drag (`N·m`, acting on $\omega_m$) | `110T`: `0.098–0.144 N·m`; `70T`: `0.013–0.051 N·m` | Accounts for the dominant share (`~96.5%`) of reflected rheological loss; calibrated under no-load multi-speed runs |
| `output_grease_thixotropic_Nm`, `output_viscous_Nms_per_rad` | Low-speed output-side (crossed-roller bearing & meshing cavity) grease thixotropic drag (`N·m`) and viscous damping $B_l$ (`N·m·s/rad`, acting on $\omega_l$) | `110T` $B_l$: `0.66–0.96`; `70T`: `0.08–0.14 N·m·s/rad` | Governs speed-dependent no-load flexspline twist and zero-crossing backlash damping; jointly calibrated from no-load current and dual-encoder twist difference |
| `rotor_inertia_scale` | Motor rotor inertia $J_m$ scale factor (corresponds to $J_m / K_t$ under no-load) | `110T` spread `< 2%`; `70T` approx. `1.01–1.22` | Model default is already close; further refinable with high-acceleration no-load runs |
| `current_sampling_sincos_A` | First-harmonic electrical-angle current-sampling offset (`A`) | `0–0.04 A`, random electrical zero phase | Observable during slow no-load runs; set to `[0, 0]` if uncalibrated |
| `backlash_arcsec`, `load_presliding_Nm` | Equivalent total backlash (`arcsec`) and micro-amplitude pre-sliding capacity (`N·m`) | Backlash `2.8–10.2 arcsec` (generic default `5 arcsec`) | Preliminarily observable in micro-amplitude no-load zero-crossing reversals; refined under loaded reversals |

> **Key distinction within friction and damping**: Although nominal friction/damping values can be initialized from the same model, there is a pronounced internal split — **"shear-thinning knee velocity + mid/high-speed viscous damping" are strongly generic, whereas "ultra-low-speed Coulomb static friction + grease thixotropic amplitude" are strongly unit-specific**. Per-unit calibration is recommended for high-precision low-speed applications.

---

### Tier 3: Unit- / Installation-Specific · Requires Loaded Calibration (Unobservable Under No-Load)

Under no-load conditions, transmitted reducer torque is only `1%–3%` of rated torque, which cannot excite the mid/high-torque elastic stiffening regime or loaded tooth-flank coupling. For general control simulation, use the Tier 1 values for the model. **Submillimeter tracking and highly dynamic reversals under heavy load require per-unit or installed calibration using loaded recordings.** See the [calibration workflow](../calibration/CALIBRATION_WORKFLOW.md).

| Parameter Field | Physical Meaning & Units | Why Loaded Calibration Is Required |
|---|---|---|
| `k_pos_scale`, `k_neg_scale`, `h1_scale` | Low-torque initial meshing stiffness forward/reverse scale factors and piecewise knee scale factor | Transmitted torque must cross the soft-meshing region (`> 20%–25%` rated torque) in both positive and negative load directions to become observable |
| `rest_error_abs_sin/cos_rad_per_Nm` | Load-magnitude-dependent `O2` meshing error drift rate (`rad/N·m`) | Reflects harmonic phase shift caused by tooth-flank contact migration under load; explicitly set to `0` if uncalibrated |
| `stiffness_mod_depth`, `stiffness_phase_rad` | Second-harmonic periodic meshing-stiffness modulation depth and phase | Phase is uniformly random with assembly zero position and cannot be transferred across units; set depth to `0` if uncalibrated |
| `hms_multi_W_Nm`, `transmission_relaxation` | Multi-scale pre-sliding hysteresis capacities and primary viscoelastic relaxation branch | Large-scale hysteresis branches and abrupt-stop dwell creep require excitation under loaded acceleration/deceleration and rapid-stop dwells |
| `harmonic_mechanics` | Additional viscoelastic relaxation, internal dynamic compliance modes (`7–26 Hz`), and the sole loaded tooth-meshing friction entry `mesh_quadrant_loss` | Four-quadrant meshing friction `mu_sym` / `mu_quad` (driving vs. regenerative braking) requires bidirectional loaded power flow; internal dynamic compliance couples with the arm mounting base and cantilevered links |

### Candidate Parameter Layer: Per-Unit Thermal-Rheology Compensation (`thermal_compensation_candidate`)

| Parameter Field | Physical Meaning & Units | Lifecycle & Policy |
|---|---|---|
| `thermal_compensation_candidate` (`enable`, `t_ref_C`, `gamma_eta_per_K`, `alpha_kt_per_K`) | Reference temperature $T_{\text{ref}}$ (`°C`), grease viscosity-temperature exponent $\gamma_\eta$ (`K⁻¹`), reversible permanent-magnet drift $\alpha_{K_t}$ (`K⁻¹`) | **Candidate status (`status: "candidate"`, `enable: false` by default)**; not forced to be identical across units of the same model; when enabled, scales both input-side and output-side rheological damping simultaneously by $\exp[-\gamma_\eta (T - T_{\text{ref}})]$ using the unit's `gamma_eta_per_K` |

---

## 2. Deep Dive: Is Stiffness Model-Generic or Unit-Specific?

**Conclusion: Stiffness exhibits a clear "four-layer stratification" — geometric structural stiffness and mid/high-torque main stiffness are strongly generic, whereas low-torque initial meshing stiffness (including forward/reverse asymmetry) and installed dynamic compliance are strongly unit-specific.**

1. **Layer 1: Output Flange Tilting Stiffness & Link Structural Stiffness — Highly Generic**
   - Bending/tilting stiffness perpendicular to the output axis (`180,000 N·m/rad` for `110T V4`, `86,000 N·m/rad` for `70T V4`) and link bending/torsion stiffness are determined strictly by crossed-roller bearing span and metallic cross-section geometry. Keeping the structural stiffness multiplier at `1.0` achieves high-accuracy full-arm end-effector alignment with no per-unit calibration required.
2. **Layer 2: Harmonic Drive Mid/High-Torque Main Stiffness ($K_2, K_3$ segments, $>15\%\sim 20\%$ rated torque) — Largely Model-Generic**
   - Once twist angle passes the initial tooth-flank seating knee ($h_1 \approx 0.9\sim 1.4\text{ mrad}$), a large number of flexspline teeth engage simultaneously, and stiffness is governed primarily by flexspline wall thickness and heat-treated modulus. Measured within-model spread is only **`CV 5%–15%`** (e.g., three `110T-120` units fall in `102–132 kN·m/rad`, and three `70T-100` units fall in `12–15 kN·m/rad` in the high-load segment), making it directly reusable without loaded calibration.
3. **Layer 3: Low-Torque Initial Meshing Stiffness ($K_1$ segment), Forward/Reverse Asymmetry, and Knee $h_1$ — Moderately-to-Strongly Unit-Specific (Especially on Smaller Actuators)**
   - In the low-load micro-deflection zone ($< h_1$), only partial tooth tips make contact; micron-level tolerances in wave-generator elliptical interference and assembly concentricity alter contact progression and bidirectional symmetry:
     - **Larger actuators (e.g., `110T`)**: larger part dimensions reduce relative tolerance impact; across units in the same direction, `k_pos_scale` (`1.04–1.15`) and `k_neg_scale` (`1.32–1.50`) spread by only `~10%–12%`, yet **each individual unit exhibits a consistent `~25%–30%` forward-vs.-reverse asymmetry**;
     - **Smaller actuators (e.g., `70T`)**: much more sensitive to micron-level elliptical interference and assembly eccentricity; loaded `k_pos_scale` and `k_neg_scale` can differ by **`1.5–3×`** across units and directions, and the knee `h1_scale` varies across `0.74–1.41`.
   - Recommendation: use standard piecewise model stiffness for routine control planning; when pursuing ultimate end-effector accuracy during light-load or wrist micro-reversals, calibrate `k_pos_scale`, `k_neg_scale`, and `h1_scale` separately in both directions under load.
4. **Layer 4: Meshing-Stiffness Angular Modulation Phase & Installed Dynamic Compliance — Strongly Unit- / Installation-Specific**
   - `stiffness_phase_rad` is randomly distributed with assembly zero position and cannot be borrowed across units (set `stiffness_mod_depth` to `0` when uncalibrated); `harmonic_mechanics.compliance_modes` (`7–26 Hz` dynamic compliance) couples with the mounting base and cantilevered links and should only be enabled during full-system dynamic calibration.

---

## 3. Choosing Calibration Depth by Application

| Application Scenario | Recommended Parameter Combination | Required Hardware Effort |
|---|---|---|
| **Actuator sizing, routine single-axis / full-arm control simulation** | Tier 0 (spec + drive register readback) + Tier 1 (same-model standard catalog, unknown phase terms explicitly set to `0`) | **Zero (no measurements)** |
| **Single-module high-accuracy current / position / torque alignment, eliminating low-speed ripple & reversal error** (for fully parameterized and unit-calibrated modules) | Building on the above, update Tier 2 parameters via per-unit no-load calibration (`O2/O4` amplitude & phase, per-unit low-speed Coulomb/thixotropic rheology, $J_m/K_t$) | **Single-axis no-load data capture** |
| **Six-axis arm sub-`0.15 mm` trajectory planning & high-dynamic loaded feedforward optimization** | Complete Tier 3 asymmetric stiffness, loaded harmonics, and dynamic compliance via full closed-loop loaded calibration | **Full-arm multi-speed / multi-pose loaded capture** |

---

## 4. Actuator Parameter Support & Developer Contact

The repository includes a [calibration workflow](../calibration/CALIBRATION_WORKFLOW.md) and an [eRob142-120 V4 bench example](../calibration/erob142_120_v4/README.md) with measurements, fitting scripts and held-out results. Check the hardware configuration, input data and operating conditions before adapting this example to another model.

**If you need assistance with joint parameters, please contact the developers for parameter identification support or complete simulation parameter sets for additional actuator models.**
