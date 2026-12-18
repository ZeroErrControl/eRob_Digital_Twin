# Standard Parameter Calibration Workflow for ZeroErr eRob Digital Twin

**English** | **[简体中文](CALIBRATION_WORKFLOW_zh.md)**

> **Scope:** Single-module bench calibration across the ZeroErr `eRob` actuator family (`eRob70`–`eRob170`, all gear ratios) and rapid unit-specific refinement on installed multi-axis arms.  
> **Unified Simulation Kernel:** `engine/runtime/two_inertia.py`, `fast_core.py`, `harmonic_mechanics.py` (20 kHz triple-loop servo + 40 kHz coupled flexible mechanics).  
> **Related Guides:** [knowledge/PARAMETER_CALIBRATION_TIERS.md](../knowledge/PARAMETER_CALIBRATION_TIERS.md) · [engine/MODEL_ARCHITECTURE.md](../engine/MODEL_ARCHITECTURE.md) · [Worked Example: eRob142-120 V4](erob142_120_v4/README.md)

---

## 1. End-to-End Identification Pipeline

Calibrating a physics-based actuator digital twin requires decoupling parameters at operating points where their **signal-to-noise ratio is highest** and **parameter collinearity is lowest**. All train/holdout splits are frozen strictly prior to fitting.

```mermaid
flowchart TD
    S0["Stage 0: Read-Only Hardware Snapshot (< 2 s, motor disabled)<br/>Identity, firmware, gear ratio, FILT 5/6, servo gains, Q16 filters, board TP stiffness"]
    S1["Stage A Acquisition: 27 No-Load Bench Cases (~6 min)<br/>4 current steps + 1 dynamic 4-reversal holdout + 11 bidirectional speed pairs"]
    S2["Stage A Offline Fitting (Stages 0–4, 20 kHz Closed-Loop)<br/>Equivalent L, dual-side grease rheology, O2/O4 kinematics, eO1 sampling offset, Jm/Kt"]
    S3["Stage B Acquisition: 12 Gravity-Pendulum Loaded Cases (~7 min)<br/>CAD-verified TauG = 50%–115% rated: 5 full-rev 4Q pairs + 2 high-gravity stop-go"]
    S4["Stage B Offline Unified Fitting (Stages L1–L5, 20 kHz Closed-Loop)<br/>Absolute s_Kt & true Jm, low-torque stiffness (k3 locked), speed_gain, 4Q mesh loss, HMS/damping/relaxation/compliance"]
    S5["Full 39-Case Frozen Blind-Holdout Verification<br/>15 unseen holdout cases + 8 diagnostic plots → promote to parameters/models/"]
    S6["Installed Multi-Axis Arm (Optional Unit Refinement)<br/>25.6 s no-load sweep per axis for Tier-2 individual offsets + task-level trajectory check"]

    S0 --> S1 --> S2 --> S3 --> S4 --> S5 --> S6
```

---

## 2. Four-Tier Parameter Observability & Transferability

The 35+ pure-physics parameters in `parameters/models/*.json` fall into four tiers according to acquisition method, unit-to-unit spread, observability under no-load vs. loaded excitation, and cross-ratio transferability (see also [knowledge/PARAMETER_CALIBRATION_TIERS.md](../knowledge/PARAMETER_CALIBRATION_TIERS.md)):

| Tier | Parameter Group (Field Names & Units) | Unit Spread & Cross-Ratio Scope | Identification Path |
|---|---|---|---|
| **Tier 0**<br>Direct Readout & Datasheet Truth | `N`, `Nkin = N + 1`, `pole_pairs`, `R` (`Ω`), nominal `Kt` (`N·m/A`), `psi_f` (`V·s/rad`), `EncRes / LoadEncRes`, `Vdc` (`V`), `MEncMUFilt / LEncMUFilt` (`5` or `6`), `motor_mpc / load_mpc`, servo gains (`Pos/Vel/Curr`) & Q16 `VelFilt`, board `TPPosPWL / TPNegPWL` (4→2 prior), CAD `module_body` mass/inertia | 100% deterministic; never fitted | **Stage 0 read-only snapshot + datasheet / CAD** |
| **Tier 1**<br>Frame-Shared Base Transferable | Closed-loop equivalent inductance `phys.L` (`H`), absolute torque scale `current_to_torque_gain_scale` (`s_Kt`), true rotor inertia `Jm` (`kg·m²`), `Jl = 3·Jm`, output bearing/seal friction `fric.l.{Tc, Ts, low_speed_boost}` & `phys.Bl` | Largely preserved across gear ratios of the same motor/bearing frame | `L` from Stage A current steps; `s_Kt` & true `Jm` anchored by Stage B gravity torque; `fric.l / Bl` from Stage A twist |
| **Tier 2**<br>Unit-Specific, Observable Under No-Load | Wave-generator `O2 / O4` kinematics (`rest_error_amp_rad`, `rest_error_phase_rad`, `rest_error_o4_sin/cos`), full-rev dual-encoder assembly bias `delta_zero`, motor-side Coulomb `fric.m.Tc`, grease thixotropic boost & shear-thinning knee (`fric.m.low_speed_boost`, `low_speed_w_eps`), high-speed viscous `phys.Bm`, inertia invariant `Jm / Kt`, electrical-1× current sampling offset `obs.current_sampling` (`pole_pairs × θ_m`), load `1×` eccentricity `load_o1` | **Cannot be borrowed across units** (`O2` phase is random in `[−π, π]`; low-speed grease drag varies 3–4× across units & grease states) | **Stage A no-load 27 cases** (or 25.6 s installed-axis sweep on an assembled arm) |
| **Tier 3**<br>Unobservable Under No-Load; Requires Known Load | Absolute `s_Kt` (breaks common scale with `Jm` & friction), asymmetric 3-segment stiffness low/transition segments (`k1, k2, h1, h2` with high-torque `k3` locked to board prior), speed-dependent stiffness `speed_gain`, four-quadrant load loss `mesh_quadrant_loss` (`mu_sym`, `mu_quad`, `preload_Nm`), load-dependent `O2` drift & `2×` stiffness modulation (`rest_error_abs_*`, `stiffness_mod_*`), 4-branch `trans.hms` pre-sliding hysteresis, bulk & mesh torsional damping (`bulk_damping`, `damping`), 2-branch generalized Maxwell relaxation (`relaxation_branches`), dynamic compliance mode (`compliance_modes`) | **Strongly gear-ratio dependent**; must remain explicitly marked `not_identified` after no-load calibration | **Stage B gravity-pendulum 12 loaded cases** |

> **Thermal drift note (`thermal_compensation_candidate`):** Routine 12-minute bench captures span only `ΔT ≈ 3–6 °C`, where viscosity/Kt thermal coefficients (`gamma_eta_per_K`, `alpha_kt_per_K`) are not independently observable. Keep `enable: false` unless executing a dedicated wide-temperature sweep (e.g., `15 °C → 45 °C`).

---

## 3. Excitation Matrix: Which Operating Conditions Identify Which Parameters

### 3.1 Stage 0 — Read-Only Hardware Baseline (Motor Disabled, `< 2 s`)

Record a read-only snapshot via your standard drive interface (`CANopen` / `EtherCAT` / bench recorder; see [communication/README.md](../communication/README.md)) before enabling the motor:

- **Identity & timing:** serial/identity code, exact kinematic `GearRatio` (`Nkin = N + 1`, e.g. `101` for `-100` or `121` for `-120`), `PolePrs`, `EncRes`, `LoadEncRes`.
- **State & safety:** live `VBus` (inject exact measured bus voltage into closed-loop replay), `PwrTemp`, `FaultFlag`, `ErrorCode`, `MEncMUFilt / LEncMUFilt` (`5` or `6`).
- **Control & filtering:** active `PosGain`, `VelGain`, `VelKi`, `CurrGain`, `CurrKi`, `Velffwfactor`, exact Q16 second-order velocity filter coefficients (`VelFilt_fb_Q16`, `VelFilt_out_Q16`).
- **Pre-stored stiffness baseline:** read the drive's four-quadrant piecewise-linear torque-sensor tables (`TPPosPWL` / `TPNegPWL`) and average each flank's two quadrants into a two-flank (`positive` / `negative`) `asym_pwl3` initial stiffness prior:
  $$k\ [\text{N}\cdot\text{m/rad}] = \frac{\text{raw}_k}{\frac{2\pi}{\text{LoadEncRes}}\cdot 1000\cdot 65536}, \qquad h\ [\text{rad}] = \text{raw}_h \cdot \frac{2\pi}{\text{LoadEncRes}\cdot 256}$$

### 3.2 Stage A — No-Load 27-Case Excitation Suite (`~6 min`)

All recordings capture **4 synchronized internal drive channels** (`2000` samples for dynamic/step runs, `1200` samples for steady runs) at base rate `20 kHz / RecGap`:

| Sub-Batch | Control Mode | Cases (17 Train / 10 Frozen Holdout) | Rate & Window | Excitation Profile | Target Parameters |
|---|---|---|---|---|---|
| **A1. Current Steps** (4 cases) | Current (`mode = 3`) | **Train (3):** low / mid / high symmetric step currents (e.g., `±4 / ±6 / ±8 A` for `eRob142`)<br>**Holdout (1):** higher unseen amplitude (e.g., `±10 A`)<br>Channels: `MotorEncPos, SpdActual, MotorCurr, CurrRef` | **`20 kHz`**<br>(`RecGap = 1`, `0.10 s`, 2000 pts) | Short symmetric pulses: `0 → +I (6–8 ms) → 0 → -I (6–8 ms) → 0` | 1. **Closed-loop inductance `phys.L`** from rising/falling current edges (fixing datasheet `R`)<br>2. **Inertia invariant `Jm / Kt`** from quadratic angle fit of unwrapped `MotorEncPos` over `1.0–4.8 ms` (where $J_m N^2$ accounts for `95%–99.9%` of effective inertia) |
| **A2. Dynamic Reversal** (1 case) | Current (`mode = 3`) | **Frozen Holdout (1):** `dyn_rev_h1` at mid-range amplitude (e.g., `±4.5 A`)<br>Channels: `MotorEncPos, LoadEncPos, MotorCurr, CurrRef` | **`2 kHz`**<br>(`RecGap = 10`, `1.0 s`, 2000 pts) | Four consecutive square-wave reversals (`+I → -I → +I → -I → 0`) + `0.45 s` free inertial coast-down | **Never fitted** — independently tests `Jm`, static/dynamic breakaway, zero-crossing stiction, and coast-down deceleration |
| **A3. Low/Mid Steady Pairs** (14 cases, 7 pairs) | Velocity (`mode = 2`) | **Train (4 pairs):** `±1k, ±3k, ±10k_r1, ±20k cnt/s`<br>**Holdout (2 pairs):** `±5k, ±30k cnt/s`<br>**End Repeat Holdout (1 pair):** `±10k_r2 cnt/s` (thermal drift check)<br>Channels: `MotorEncPos, LoadEncPos, MotorCurr, SpdActual` | `182–500 Hz`<br>(`RecGap = 40–110`, 1200 pts) | Wait `≥ 1.4 s` for thermal/velocity settling; each run covers `≥ 1.1` motor revolutions | 1. Output Coulomb `fric.l.{Tc, Ts}` from ultra-low-speed (`±1k / ±3k`) physical twist<br>2. Input Coulomb `fric.m.Tc` & grease shear-thinning knee (`low_speed_boost`, `low_speed_w_eps`)<br>3. Clean unloaded `O2 / O4` wave-generator kinematics<br>4. Electrical-1× current sampling offset `obs.current_sampling` (`pole_pairs × θ_m`) |
| **A4. High-Speed Full-Rev Pairs** (8 cases, 4 pairs) | Velocity (`mode = 2`) | **Train (3 pairs):** `±45k, ±60k, ±120k cnt/s`<br>**Holdout (1 pair):** `±80k cnt/s`<br>Channels same as A3 | `98–256 Hz`<br>(`RecGap = 78–205`, 1200 pts) | Each run covers `≥ 1.02` complete output revolutions (`~0.54–1.44 rad/s`) | 1. Full-revolution assembly bias `delta_zero` (eliminates partial-rev `O2` leakage)<br>2. High-speed linear viscous damping `phys.Bm / Bl`<br>3. Verification of nominal `iC-MU FILT 5/6` speed-dependent group delay<br>4. Load `1×` mounting eccentricity `load_o1` |

### 3.3 Stage B — Gravity-Pendulum Loaded 12-Case Suite (`~7 min`)

Mount a CAD-verified single- or dual-rod pendulum fixture onto the output flange with **360° unobstructed rotation** so that peak gravity torque $\tau_G = M g R_{\mathrm{com}}$ reaches **`50%–115%` of rated torque** (spanning both stiffness breakpoints `h1`, `h2` well into the high-torque `k3` slope while staying safely inside momentary peak torque and bus-voltage limits).

| Sub-Batch | Control Mode | Cases (7 Train / 5 Frozen Holdout) | Rate & Window | Excitation Profile | Target Parameters |
|---|---|---|---|---|---|
| **B1. Full-Revolution 4-Quadrant Steady** (10 cases, 5 pairs) | Velocity (`mode = 2`) | **Train (3 pairs):** `±10k, ±40k, ±80k cnt/s`<br>**Holdout (2 pairs):** `±25k, ±60k cnt/s`<br>Channels: `MotorEncPos, LoadEncPos, MotorCurr, SpdActual` | `36–286 Hz`<br>(`RecGap = 70–550`, 2000 pts) | `≥ 1.05` output revolutions per run; continuously sweeps `-τ_G → 0 → +τ_G` across all four motoring/regenerating quadrants; `±40k` sweeps wave-generator `2×` excitation right across the payload-flexspline natural frequency $f_n$ | 1. Absolute `s_Kt` & gravity zero phase `theta_g0` from even-part fundamental current<br>2. True physical `Jm = s_Kt · (Jm/Kt)`<br>3. Revised 3-segment stiffness low/transition segments (`±10k` even-part twist, `k3` locked)<br>4. Speed-dependent stiffness `speed_gain` (`10k/40k/80k` train → `25k/60k` blind check)<br>5. Four-quadrant meshing loss (`mu_sym, mu_quad, preload_Nm`)<br>6. Load-dependent `O2` shift & `2×` stiffness modulation |
| **B2. High-Gravity Stop-Go, Dwell & Reversal** (2 cases) | Position / Velocity (`PosRef` logged) | **Train (1):** `dyn_stopgo_pos_train` at **`+τ_G` horizontal cantilever** (e.g., `±45k cnt/s`, `a = 120k cnt/s²`)<br>**Holdout (1):** `dyn_stopgo_neg_ho` at **`-τ_G` opposite cantilever** with **different speed & higher acceleration** (`±55k`, `a = 150k`)<br>Channels: `MotorEncPos, LoadEncPos, MotorCurr, PosRef` | **`500 Hz`**<br>(`RecGap = 40`, `4.0 s`, 2000 pts) | Rapid lift/brake/dwell/reverse cycles under maximum gravity torque; strongly excites `10–30 Hz` torsional ringing, `0.04–0.4 s` dwell creep relaxation, and loaded pre-sliding hysteresis | 1. Decoupled structural `bulk_damping` vs. local `mesh_damping`<br>2. 4-branch `trans.hms` pre-sliding weights `W`<br>3. 2-branch generalized Maxwell relaxation (`τ = 0.04 s, 0.40 s`)<br>4. Zero-DC dynamic compliance mode (`compliance_modes`) |

> **Safe shutdown after Stage B:** Guide the pendulum slowly back to its bottom vertical zero-gravity equilibrium (`|ActualTorque| ≈ 0`) computed from the `±10k` gravity phase, zero velocity, engage brake / disable drive, and restore original acceleration limits.

---

## 4. Stage-by-Stage 20 kHz Closed-Loop Fitting Algorithm

Every official parameter candidate is produced inside the **full 20 kHz / 40 kHz closed-loop twin** (injecting live `VBus`, board servo gains, Q16 `VelFilt`, and nominal `iC-MU FILT 5/6`) rather than open-loop algebraic surrogates.

### 4.1 Stage A — No-Load Identification (Stages 0–4)

1. **Stage 0 (`phys.L`):** Fix datasheet `R` and live `VBus`; minimize rising/falling edge `iq_meas` RMSE across the 3 training current steps via coarse logarithmic + fine linear search. Validate on the unseen higher-amplitude step.
2. **Stage 1 (Dual-Side Shear-Thinning Rheology):**
   - Subtract nominal `FILT 5/6` group-delay lag $\Delta\delta_{\mathrm{filt}} = \omega_l(\tau_l(\omega_l) - \tau_m(\omega_m))$ from `±1k / ±3k` odd-part twist to anchor output-side Coulomb friction `fric.l.Tc` on the board stiffness prior.
   - Initialize dual-side rheology with $I_{\mathrm{odd}}(\omega_l) = I_c + I_{\mathrm{thix}}\tanh(\omega_l / \omega_k) + I_v \omega_l$, then run 20 kHz closed-loop `scipy.optimize.least_squares` on the 7 training steady pairs for `[Tc_m, low_speed_boost, low_speed_w_eps, Bm]` (with `Ts = 1.2 · Tc`).
3. **Stage 2 (`O2 / O4` Harmonics, `menc_o2` Gate & `5×θ_m` Sampling Offset):**
   - Extract relative mesh-phase `2(θ_m - θ_l)` (`O2`), `4(θ_m - θ_l)` (`O4`), and load `1×` (`load_o1`) harmonics on full-revolution training runs; refine `O2 / O4` inside 20 kHz closed-loop.
   - **Anti-overfitting gate for `obs.menc_o2`:** Enable motor-encoder `2×` only if it improves twist AC RMSE by `> 3 μrad` **without** degrading current AC RMSE (`Δiq_ac ≤ +0.015 A`); otherwise keep disabled.
   - Extract electrical-1× (`pole_pairs × θ_m`) current sampling offset on low-speed training pairs and always evaluate `iq_meas` against measured `MotorCurr_A`.
4. **Stage 3 (`Jm / Kt` & Final `L` Polish):** Fix friction & observation chain; match quadratic angular accelerations over `1.0–4.8 ms` on the 3 training current steps in 20 kHz closed-loop to lock `Jm / Kt` (`Jl = 3 · Jm`), then re-polish `L` with exact back-EMF speed.
5. **Stage 4 (27-Case Verification):** Benchmark `v11_prior` vs. `v12_noload` across all 27 cases (including all 10 unseen no-load holdouts).

### 4.2 Stage B — Unified Loaded + No-Load Identification (Stages L1–L5)

First anchor the exact full-revolution dual-encoder assembly bias $\delta_{0,\text{full}}$ strictly from the high-speed no-load full-revolution training pairs (`±45k / ±60k / ±120k`), eliminating partial-revolution `O2` bias.

1. **Stage L1 (`s_Kt` & `theta_g0`):** Bin positive and negative loaded steady runs (`±10k / ±40k / ±80k`) onto a 360-point load-angle grid and form the **even part** $I_{\mathrm{even}}(\theta_l) = \frac{1}{2}(I_+ + I_-)$ (which cancels all odd-symmetric friction and meshing losses identically). Fit the fundamental amplitude $I_{\mathrm{amp}}$ and peak angle $q_{\mathrm{pos}}$:
   $$s_{K_t} = \frac{\tau_G}{I_{\mathrm{amp}} \cdot N_{\mathrm{kin}} \cdot K_{t,\mathrm{nom}}}, \qquad \theta_{g0} = q_{\mathrm{pos}} - \frac{\pi}{2}$$
   Rescale `Jm`, `Jl`, `Bm`, `Bl`, and thixotropic boosts by $s_{K_t}$ to preserve every no-load current and acceleration waveform identically.
2. **Stage L2 (Board 4→2 Stiffness Revision & `speed_gain`):**
   - Subtract half-backlash from `±10k` even-part twist $\delta_{\mathrm{even}}(\theta_l)$; **lock the high-torque slope `k3`** strictly to the board 4→2 baseline and revise only `(k1, k2, h1, h2)` where low/mid-torque data deviates.
   - Fit `speed_gain` from the cross-speed fundamental twist ratio $g(v) = \delta_{\mathrm{amp}}(10\text{k}) / \delta_{\mathrm{amp}}(v)$ on training speeds (`10k / 40k / 80k`), then validate blindly on `25k` and `60k`.
3. **Stage L2B & L3 (Load-Dependent `O2` & 4-Quadrant Meshing Loss):**
   - Initialize `rest_error_abs_sin/cos` and `stiffness_mod_depth/phase` on `±10k`.
   - Optimize `[s_Kt, mu_sym, mu_quad]` (or all four with `preload_Nm` when multi-load data are available) in normalized coordinates inside full 20 kHz closed-loop over all 6 loaded training full-revolution cases, matching the 1–3× four-quadrant current envelope while enforcing **exact no-load Coulomb conservation**:
     $$T_{c,m}^{\text{new}} = \frac{s_{K_t}\big(N_{\mathrm{kin}} T_{c,m}^{(v12)} + T_{c,l}^{(v12)}\big) - T_{c,l} - \tau_{\mathrm{preload}}\cdot \mu_{\mathrm{sym}}}{N_{\mathrm{kin}}}$$
   - **Single-load collinearity boundary (`mu_sym` vs. `preload_Nm`):** Under a single gravity-load amplitude (`0` vs. `τ_G`), `mu_sym` and `preload_Nm` are strongly collinear (`r ≈ +0.975`)—the data uniquely identify the combined load-loss curve, not both parameters separately. For single-load runs, anchor `preload_Nm` to a rated-torque prior (e.g., `~25%` rated) and allow sufficient `max_nfev` for natural convergence; independent identification of `preload_Nm` requires multiple load amplitudes (lightly regularized via `--free-preload`).
4. **Stage L4A & L4B (Dynamic Ringing, Hysteresis, Relaxation & Compliance):**
   - Refine load-dependent `O2` & `2×` stiffness modulation (`L4A`) and the 8 dynamic parameters `[bulk_damping, mesh_damping, hms_scale, k_rel_fast, k_rel_slow, k_cmp, zeta_cmp, s_k_sym]` (`L4B`) jointly on `dyn_stopgo_pos_train` (`+τ_G`) + `±40k` resonance band in 20 kHz closed-loop driven directly by recorded `PosRef(t)`.
5. **Stage L5A & L5B (Full 39-Case Frozen Regression):** Evaluate `v11_prior` vs. `v12_noload` vs. `v13_unified` across all 12 loaded cases and re-verify all 27 no-load cases with zero retuning, confirming no-load parity and blind-holdout pass across all 8 diagnostic plots.

---

## 5. Acceptance Criteria & Multi-Axis Installed-Arm Extension

- **Quantitative blind-holdout gates:**
  1. Unseen no-load current step (`A1` holdout): acceleration gain error `< 3%` and substantial reduction in current rising/falling edge RMSE.
  2. Unseen no-load steady speed pairs (`A3/A4` holdouts): `I_odd` RMSE `< 2%` of rated current and zero degradation after Stage B unification.
  3. Unseen loaded 4-quadrant full-revolution pairs (`B1` holdouts): 1–3× current envelope RMSE `< 2%` of peak current; `speed_gain` blind prediction error `< 1%`.
  4. Unseen opposite-cantilever high-gravity stop-go (`B2` holdout): simultaneous reduction of current RMSE, dual-encoder twist RMSE, and output tracking RMSE without phase-lag artifacts.
- **Installed multi-axis arm refinement (Stage 6):** Once a model family's Tier-1 and Tier-3 parameters are established on the bench, adapting to individual joints installed on a six-axis robot arm only requires a **short (~25 s) no-load bidirectional sweep per axis** to lock Tier-2 unit-specific `O2` amplitude/phase, assembly zero bias, and individual low-speed grease drag—without disassembling the robot.
