# Worked Calibration Example: ZeroErr `eRob142-120 V4` (39 Bench Cases)

**English** | **[简体中文](README_zh.md)**

> **Actuator:** `eRob142-120 V4` (`N = 120`, exact kinematic ratio `Nkin = 121`, `PolePrs = 5`, standard `iC-MU FILT 5`)  
> **Dataset:** 27 no-load cases ([data/noload/manifest.json](data/noload/manifest.json), `5.9 min`) + 12 gravity-loaded cases ([data/loaded_133nm/manifest.json](data/loaded_133nm/manifest.json), `TauG = 133.023 N·m` = `83.1%` rated, `6.5 min`) — **12.4 min total bench capture**  
> **Workflow Reference:** [../CALIBRATION_WORKFLOW.md](../CALIBRATION_WORKFLOW.md)  
> **Promoted Parameter File:** [../../parameters/models/erob142_120.json](../../parameters/models/erob142_120.json) (promoted baseline from the same 39-case dataset; [results/erob142_120_v4_unified_v13.json](results/erob142_120_v4_unified_v13.json) is the reproducible output with Stage L3 `preload_Nm` anchored at the `40.0 N·m` single-load prior — `< 0.6%` torque-loss difference across `0–133 N·m`)

This worked example walks step-by-step from an **uncalibrated prior (`v11_prior`)** → **no-load calibrated (`v12`)** → **unified no-load + loaded (`v13`)** using strictly frozen train/holdout splits (**24 train + 15 blind holdout**) and full **20 kHz / 40 kHz closed-loop simulation**.

---

## 1. Quick Reproduction

Run from the **repository root**:

```bash
# Verify 39 cases (24 fitting, 15 held out) and regenerate 8 plots (~1–2 min)
python calibration/erob142_120_v4/calibrate_noload.py --verify-only
python calibration/erob142_120_v4/calibrate_unified.py --verify-only

# Full end-to-end parameter fitting from uncalibrated prior_v11.json
python calibration/erob142_120_v4/calibrate_noload.py
python calibration/erob142_120_v4/calibrate_unified.py

# Optional (for multi-load datasets): jointly optimize preload_Nm with light prior regularization
python calibration/erob142_120_v4/calibrate_unified.py --free-preload
```

---

## 2. Stage 0: Read-Only Hardware Baseline & CAD Load Reference

Recorded from [data/board_snapshot.json](data/board_snapshot.json) prior to motor enable:

| Category | Measured / CAD Value | Modeling Role |
|---|---|---|
| **Identity & Kinematics** | `GearRatio = 121` (`Nkin = 121`), `PolePrs = 5`, `EncRes = 131,072` (17-bit), `LoadEncRes = 524,288` (19-bit) | Exact dual-encoder twist $\delta = \theta_m/121 - \theta_l - \delta_0$ |
| **Encoder Filter Chain** | `MEncMUFilt = 5`, `LEncMUFilt = 5`, `motor_mpc = 64`, `load_mpc = 32` | Nominal iC-MU `FILT 5` group delay (never curve-fitted) |
| **Supply & Temperature** | No-load: `VBus = 47.601 V`, `24 → 26 °C`; Loaded: `VBus = 47.391–47.612 V`, `26 → 29 °C` | Live bus voltage injected directly into 20 kHz closed-loop |
| **Active Servo Gains & Q16 Filters** | `PosGain = 550`, `VelGain = 4000`, `VelKi = 25`, `CurrGain = 25`, `CurrKi = 20`, `Velffwfactor = 16384` | Exact Q16 `VelFilt_fb = [887, 1774, 887, -110580, 48593]`, `VelFilt_out = [501, 1003, 501, -112020, 48492]` |
| **Motor Datasheet Truth** | `R = 0.059 Ω`, nominal `Kt = 0.22 N·m/A`, `psi_f = 0.021052 V·s/rad`, prior `Jm = 1.2733×10⁻³ kg·m²` | Fixed `R`; `phys.L` (prior `0.50 mH`) and absolute `s_Kt` identified from measurements |
| **Board Stiffness Prior (4→2)** | Positive `kp = [121.1, 121.1, 125.8] kN·m/rad`, `hp = [0.141, 0.770] mrad`<br>Negative `kn = [119.6, 123.4, 123.4] kN·m/rad`, `hn = [0.484, 0.845] mrad` | Seeded directly from drive `TPPosPWL / TPNegPWL`; high-torque `k3` locked during Stage B |
| **CAD Gravity Pendulum** | Dual-rod fixture + `5 × 4 kg` disks on outer rod (`r = 0.547817 m`): `M = 29.639 kg`, `R_com = 0.45766 m`<br>**`TauG = 133.023 N·m`** (`83.1%` of `160 N·m` rated), **`J_ext = 7.135767 kg·m²`** | Absolute torque anchor breaking `Kt`–`Jm`–friction scale degeneracy ($f_n \approx 16\text{ Hz}$) |

---

## 3. Complete 39-Case Acquisition Matrix (24 Train + 15 Frozen Holdout)

### 3.1 Stage A — 27 No-Load Bench Cases (`351.1 s = 5.9 min`)

| # | Case `label` | Batch | Split | Command | `RecGap` | `fs` / `T` / `N` | Measured `I_mean` / `|I|_max` | Temp | Channels |
|---:|---|---|---|---:|---:|---|---:|---|---|
| 01 | `js_t4000` | Current step | **train** | `±4.0 A` (8 ms) | 1 | `20.0 kHz` / `0.10 s` / 2000 | `+0.090 / 3.66 A` | `24 °C` | `MotorEncPos, SpdActual, MotorCurr, CurrRef` |
| 02 | `js_t6000` | Current step | **train** | `±6.0 A` (8 ms) | 1 | `20.0 kHz` / `0.10 s` / 2000 | `+0.061 / 5.46 A` | `24 °C` | Same as above |
| 03 | `js_t8000` | Current step | **train** | `±8.0 A` (8 ms) | 1 | `20.0 kHz` / `0.10 s` / 2000 | `+0.043 / 7.40 A` | `25 °C` | Same as above |
| 04 | `js_v10000` | Current step | **holdout** | `±10.0 A` (8 ms) | 1 | `20.0 kHz` / `0.10 s` / 2000 | `+0.031 / 9.39 A` | `25 °C` | Same as above |
| 05 | `dyn_rev_h1` | 4-reversal + coast | **holdout** | `±4.5 A` | 10 | `2.0 kHz` / `1.00 s` / 2000 | `+0.037 / 4.53 A` | `25 °C` | `MotorEncPos, LoadEncPos, MotorCurr, CurrRef` |
| 06–07 | `train_p/n01000_r1` | Steady low | **train** | `±1,000 cnt/s` (`0.012 rad/s`) | 110 | `181.8 Hz` / `6.60 s` / 1200 | `+1.034 / -1.062 A` | `25 °C` | `MotorEncPos, LoadEncPos, MotorCurr, SpdActual` |
| 08–09 | `train_p/n03000_r1` | Steady low | **train** | `±3,000 cnt/s` (`0.036 rad/s`) | 60 | `333.3 Hz` / `3.60 s` / 1200 | `+1.287 / -1.306 A` | `25 °C` | Same as above |
| 10–11 | `holdout_p/n05000_r1` | Steady low | **holdout** | `±5,000 cnt/s` (`0.060 rad/s`) | 45 | `444.4 Hz` / `2.70 s` / 1200 | `+1.424 / -1.394 A` | `25 °C` | Same as above |
| 12–13 | `train_p/n10000_r1` | Steady mid | **train** | `±10,000 cnt/s` (`0.120 rad/s`) | 40 | `500.0 Hz` / `2.40 s` / 1200 | `+1.738 / -1.819 A` | `25 °C` | Same as above |
| 14–15 | `train_p/n20000_r1` | Steady mid | **train** | `±20,000 cnt/s` (`0.240 rad/s`) | 40 | `500.0 Hz` / `2.40 s` / 1200 | `+2.318 / -2.471 A` | `25 °C` | Same as above |
| 16–17 | `holdout_p/n30000_r1` | Steady mid | **holdout** | `±30,000 cnt/s` (`0.360 rad/s`) | 40 | `500.0 Hz` / `2.40 s` / 1200 | `+2.924 / -2.974 A` | `25 °C` | Same as above |
| 18–19 | `train_p/n45000_r1` | Full-rev high | **train** | `±45,000 cnt/s` (`0.539 rad/s`) | 205 | `97.6 Hz` / `12.29 s` / 1200 | `+3.330 / -3.328 A` | `25 °C` | Same as above |
| 20–21 | `train_p/n60000_r1` | Full-rev high | **train** | `±60,000 cnt/s` (`0.719 rad/s`) | 154 | `129.9 Hz` / `9.23 s` / 1200 | `+3.685 / -3.600 A` | `25→26 °C` | Same as above |
| 22–23 | `holdout_p/n80000_r1` | Full-rev high | **holdout** | `±80,000 cnt/s` (`0.959 rad/s`) | 116 | `172.4 Hz` / `6.95 s` / 1200 | `+3.859 / -3.745 A` | `26 °C` | Same as above |
| 24–25 | `train_p/n120000_r1` | Full-rev max | **train** | `±120,000 cnt/s` (`1.438 rad/s`) | 78 | `256.4 Hz` / `4.68 s` / 1200 | `+4.161 / -4.145 A` | `26 °C` | Same as above |
| 26–27 | `holdout_p/n10000_r2` | Thermal repeat | **holdout** | `±10,000 cnt/s` (`0.120 rad/s`) | 40 | `500.0 Hz` / `2.40 s` / 1200 | `+1.568 / -1.764 A` | `26 °C` | Same as above |

### 3.2 Stage B — 12 Loaded Bench Cases (`TauG = 133.023 N·m`, `391.7 s = 6.5 min`)

| # | Case `label` | Batch | Split | Command | `RecGap` | `fs` / `T` / `N` | Measured `I_mean` / `|I|_max` | Temp | Channels |
|---:|---|---|---|---:|---:|---|---:|---|---|
| 28–29 | `train_p/n10000` | Full-rev 4Q | **train** | `±10,000 cnt/s` (`0.120 rad/s`) | 550 | `36.4 Hz` / `54.97 s` / 2000 | `+2.46/-1.88 A` / `9.72 A` | `26→28 °C` | `MotorEncPos, LoadEncPos, MotorCurr, SpdActual` |
| 30–31 | `holdout_p/n25000` | Full-rev 4Q | **holdout** | `±25,000 cnt/s` (`0.300 rad/s`) | 225 | `88.9 Hz` / `22.49 s` / 2000 | `+3.23/-3.15 A` / `11.18 A` | `27→28 °C` | Same as above |
| 32–33 | `train_p/n40000` | Full-rev 4Q | **train** | `±40,000 cnt/s` (`0.479 rad/s`) | 140 | `142.9 Hz` / `13.99 s` / 2000 | `+3.76/-3.78 A` / `11.48 A` | `28 °C` | Same as above |
| 34–35 | `holdout_p/n60000` | Full-rev 4Q | **holdout** | `±60,000 cnt/s` (`0.719 rad/s`) | 94 | `212.8 Hz` / `9.40 s` / 2000 | `+3.85/-3.24 A` / `11.40 A` | `28→29 °C` | Same as above |
| 36–37 | `train_p/n80000` | Full-rev 4Q | **train** | `±80,000 cnt/s` (`0.959 rad/s`) | 70 | `285.7 Hz` / `7.00 s` / 2000 | `+3.66/-4.40 A` / `11.84 A` | `28→29 °C` | Same as above |
| 38 | `dyn_stopgo_pos_train` | High-gravity stop-go | **train** | `+133 N·m`: `±45k cnt/s`, `a=120k` | 40 | `500.0 Hz` / `4.00 s` / 2000 | `+7.36 A` / `13.13 A` | `29 °C` | `MotorEncPos, LoadEncPos, MotorCurr, PosRef` |
| 39 | `dyn_stopgo_neg_ho` | High-gravity stop-go | **holdout** | **`-133 N·m`**: `±55k cnt/s`, `a=150k` | 40 | `500.0 Hz` / `4.00 s` / 2000 | `-7.34 A` / `13.78 A` | `29 °C` | Same as above |

---

## 4. Real Measurement Data Samples

Excerpted directly from `data/noload/current_step/js_t8000.csv` and `data/loaded_133nm/steady/holdout_p25000.csv` (twist computed with `Nkin = 121`, $\delta_{0,\text{full}} = -2.125965\text{ rad}$):

### 4.1 20 kHz Current-Step Rising Edge (`js_t8000.csv`, `+8 A` Pulse)

| Row | `time_s` (`s`) | `CurrRef_A` (`A`) | `MotorCurr_A` (`A`) | `MotorEncPos` (`cnt`) | `SpdActual` (`cnt/s`) | Physical Phase |
|---:|---:|---:|---:|---:|---:|---|
| 785 | `0.03925` | `+8.000` | `+0.007` | `85893` | `0` | Command step trigger |
| 790 | `0.03950` | `+8.000` | `+1.720` | `85893` | `0` | `+0.25 ms`: pure `di/dt` slope identifying `phys.L` |
| 805 | `0.04025` | `+8.000` | `+5.244` | `85894` | `10` | `+1.00 ms`: breakaway start (`Jm` window start) |
| 865 | `0.04325` | `+8.000` | `+7.351` | `85990` | `1760` | `+4.00 ms`: quadratic acceleration fit ($\alpha_m = +1157.1\text{ rad/s}^2$) |

### 4.2 Loaded `133 N·m` Four-Quadrant Blind Holdout (`holdout_p25000.csv`, `+25k cnt/s`)

| Row | `time_s` (`s`) | `MotorEncPos` (`cnt`) | `LoadEncPos` (`cnt`) | `SpdActual` (`cnt/s`) | `MotorCurr_A` (`A`) | Twist $\delta$ (`μrad`) | Quadrant |
|---:|---:|---:|---:|---:|---:|---:|---|
| 0 | `0.000` | `4343560` | `320877` | `25172` | **`+9.338`** | **`+1303.3`** | Q1: lifting against `+133 N·m` gravity |
| 400 | `4.500` | `7744565` | `433386` | `24953` | `+3.471` | `+355.6` | Near top zero-gravity crossing |
| 800 | `9.000` | `11144751` | `21585` | `24667` | **`-2.810`** | **`-653.0`** | Q4: regenerating / braking with gravity |
| 1600 | `18.000` | `17954800` | `246583` | `25247` | `+6.793` | `+876.1` | Re-entering uphill motoring |

---

## 5. Parameter Evolution (`v11_prior` → `v12_noload` → `v13_unified`)

| Parameter | Unit | Prior `v11` | No-Load `v12` | Unified `v13` | Stage & Role |
|---|---|---:|---:|---:|---|
| `phys.R` / nominal `Kt` | `Ω` / `N·m/A` | `0.059` / `0.22` | `0.059` / `0.22` | `0.059` / `0.22` | Stage 0 fixed datasheet |
| `phys.L` | `mH` | `0.5000` | **`0.21667`** | **`0.21667`** | Stage 0 & 3 (invariant in Stage B) |
| `phys.current_to_torque_gain_scale` (`s_Kt`) | — | `1.0000` | `1.0000` | **`0.71836`** (`Kt_eff=0.1580`) | Stage L1 & L3 anchored by `133.023 N·m` |
| `phys.Jm` / `phys.Jl` (unloaded) | `10⁻³ kg·m²` | `1.2733 / 3.8199` | `1.2588 / 3.7765` | **`0.9043 / 2.7129`** | Stage 3 (`Jm/Kt`) → Stage L3 true physical unit |
| `phys.Bm` / `phys.Bl` | `N·m·s/rad` | `0.00050 / 0.0` | `0.001016 / 0.5396` | **`0.000730 / 0.3876`** | Stage 1 + Stage L3 physical scaling |
| `fric.m.Tc` / `Ts` | `N·m` | `0.150 / 0.180` | `0.2067 / 0.2480` | **`0.1145 / 0.1374`** | Stage 1 + Stage L3 Coulomb-conserving deduction |
| `fric.m.low_speed_boost` / `w_eps` | `N·m` / `rad/s` | `0.0 / 40.0` | `0.4894 / 48.11` | **`0.3516 / 48.11`** | Input-side grease shear-thinning |
| `fric.l.Tc` / `low_speed_boost` / `w_eps` | `N·m` / `N·m` / `rad/s` | `1.50 / 0.0 / 0.40` | `2.164 / 2.148 / 0.398` | **`2.164 / 1.543 / 0.398`** | Output bearing/seal friction |
| `order2_mesh_energy` O2 amp / phase | `μrad` / `rad` | `0.0 / 0.0` | **`80.42 / +2.952`** | **`80.42 / +2.952`** | Stage 2 unloaded 2× kinematics |
| `order2_mesh_energy` O4 `sin / cos` | `μrad` | `0.0 / 0.0` | **`+12.16 / -9.64`** | **`+12.16 / -9.64`** | Stage 2 unloaded 4× kinematics (`15.5 μrad`) |
| `obs.current_sampling` (`5×θ_m`) | `A` | disabled | **`-0.0266 / +0.0431`** | **`-0.0266 / +0.0431`** | Stage 2 electrical-1× sampling offset (`menc_o2=false`) |
| `trans.spring` POS `k1 / k2 / k3` | `kN·m/rad` | `122.0 / 122.0 / 122.0` | board prior | **`159.7 / 114.4 / 126.3`** | Stage L2 `k3` locked + low-torque revision (`h=[0.101, 0.615] mrad`) |
| `trans.spring` NEG `k1 / k2 / k3` | `kN·m/rad` | `117.9 / 125.5 / 125.5` | board prior | **`175.9 / 111.0 / 123.8`** | Stage L2 `k3` locked + low-torque revision (`h=[0.113, 0.697] mrad`) |
| `trans.spring.speed_gain` (`10k→80k→170k`) | ratio | `1.000→1.024→1.066` | same | **`1.000 → 1.140 → 1.174`** | Stage L2 (blind `25k/60k` errors `-0.64% / -0.15%`) |
| `mesh_quadrant_loss` (`mu_sym / mu_quad / preload`) | — / — / `N·m` | disabled | `not_identified` | **`0.0875 / -0.0330 / 40.00`** | Stage L3 4-quadrant meshing loss (`preload_Nm` anchored at 25%-rated prior) |
| `order2_mesh_energy` loaded `abs` & `k_mod` | `μrad/N·m` / — | `0` / `0` | `0` / `0` | **`+0.444/-0.106` & `4.62%`** | Stage L2B & L4A load-dependent O2 & stiffness mod |
| `bulk_damping` / `mesh_damping` | `N·m·s/rad` | `0` / `0` | `0` / `0` | **`698.4 / 11.78`** | Stage L4B decoupled structural vs. mesh damping |
| `trans.hms` 4-branch `∑W` | `N·m` | disabled | disabled | **`3.887`** (`4/18/80/320″`) | Stage L4B pre-sliding hysteresis |
| `relaxation_branches` (`τ=0.04 / 0.40 s`) | `N·m/rad` | disabled | disabled | **`1249.4 / 355.7`** | Stage L4B generalized Maxwell creep |
| `compliance_modes` (`11.5 Hz`) | `N·m/rad` / — | disabled | disabled | **`k=5488.3`, `ζ=0.265`** | Stage L4B dynamic compliance mode |

> **Observability & Cross-Environment Reproducibility Note (`mu_sym` vs. `preload_Nm`):**  
> With only no-load (`0 N·m`) and a single gravity-load amplitude (`133.023 N·m`), `mesh_quadrant_loss.mu_sym` and `preload_Nm` are strongly collinear (`r ≈ +0.975`): moving both together along the ridge changes the load-dependent loss curve by `< 0.6%` across `0–133 N·m` (`< 0.9%` up to `250 N·m`), so free 4-parameter fitting can stop at different points along the ridge across NumPy/SciPy versions. To guarantee reproducible cross-environment convergence (`cond ≈ 7.6`, natural `xtol` convergence in `nfev = 13` with `max_nfev = 16` and `tr_solver="exact"`), `calibrate_unified.py` locks `preload_Nm = 40.0 N·m` (`25%` of `160 N·m` rated torque) by default. Independently separating the low-load transition knee `preload_Nm` from `mu_sym` requires bench captures at multiple load levels (e.g., `25% / 60% / 100%` rated torque); pass `--free-preload` when extending this script to multi-load datasets.

---

## 6. Frozen Blind-Holdout Results (All 15 Unseen Cases) & Diagnostic Figures

### 6.1 Summary Table Across All 15 Unseen Holdout Cases

| Unseen Holdout Group | Specific Cases | Metric | Prior `v11` | No-Load `v12` | Unified `v13` | Gain (`v11 → v13`) |
|---|---|---|---:|---:|---:|---:|
| **No-Load Current Step** | `js_v10000` (`±10 A`) | Edge `Iq` RMSE / Gain err | `2.212 A` / `16.98%` | `0.318 A` / `2.62%` | **`0.316 A` / `2.63%`** | **7.0× / 6.5×** |
| **No-Load 4-Reversal** | `dyn_rev_h1` (`±4.5 A`) | `ω_m` RMSE (post-bk) / `θ_l` RMSE | `8.46 (8.39) rad/s` / `14.96 mrad` | `1.11 (0.74) rad/s` / `2.44 mrad` | **`1.11 (0.73) rad/s` / `2.46 mrad`** | **7.6× (11.4×) / 6.1×** |
| **No-Load Steady Pairs** | `±5k`, `±30k`, `±80k` (3 pairs) | `I_odd` RMSE | `2.060 A` | `0.0460 A` | **`0.0458 A`** | **45.0×** |
| | Incl. thermal repeat `±10k_r2` (4 pairs) | `I_odd` RMSE / Twist AC RMSE | `1.839 A` / `76.3 μrad` | `0.0629 A` / `44.5 μrad` | **`0.0622 A` / `44.9 μrad`** | **29.6× / 1.7×** |
| **Loaded 4Q Steady** | `±25k`, `±60k` @ `133 N·m` (4 cases) | `Iq` RMSE (1–3× env) | `2.793 (2.763) A` | `1.377 (1.275) A` | **`0.460 (0.150) A`** | **6.1× (18.4×)** |
| | | Twist `δ` RMSE (zero-mean AC) | `121.3 (113.6) μrad` | `143.3 (128.0) μrad` | **`98.0 (77.6) μrad`** | **1.24× (1.46×)** |
| **Loaded Stop-Go Blind** | `dyn_stopgo_neg_ho` (`-133 N·m`) | `Iq` RMSE / Twist `δ` / Track `θ_l` | `3.017 A` / `118.8 μrad` / `0.198 mrad` | `2.144 A` / `167.0 μrad` / `0.165 mrad` | **`0.563 A` / `76.8 μrad` / `0.109 mrad`** | **5.4× / 1.55× / 1.82×** |

### 6.2 Stage A Diagnostic Figures (No-Load)

![Stage A — Inductance L & Rotor Inertia Jm Steps](results/figures/01_noload_inductance_and_inertia_steps.png)

![Stage A — Dual-Side Grease Rheology & Dual-Encoder Speed Twist](results/figures/02_noload_friction_and_twist_curves.png)

![Stage A — O2/O4 Harmonics & 5x Electrical Current Sampling Offset](results/figures/03_noload_harmonics_and_current_sampling.png)

![Stage A — Blind Holdout 4-Reversal & Free Coast-Down](results/figures/04_noload_blind_dynamic_reversal.png)

### 6.3 Stage B Diagnostic Figures (Loaded + Full 39-Case Scoreboard)

![Stage B — Loaded 133 Nm Four-Quadrant Current Alignment](results/figures/05_loaded_four_quadrant_current.png)

![Stage B — Stiffness Curve Revision & Speed-Dependent Stiffness Gain](results/figures/06_loaded_stiffness_and_speed_gain.png)

![Stage B — High-Gravity Stop-Go Ringing & Opposite-Cantilever Blind Holdout](results/figures/07_loaded_dynamic_stopgo_train_and_blind.png)

![Results across 39 cases (24 fitting, 15 held out)](results/figures/08_unified_39case_blind_scoreboard.png)
