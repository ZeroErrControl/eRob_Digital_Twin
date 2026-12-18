# Actuator Parameter Calibration Workflow & Reproducible Example

**English** | **[简体中文](README_zh.md)**

This directory provides the **end-to-end physics-based parameter identification workflow** for ZeroErr `eRob` rotary actuators together with a **complete, reproducible 39-case hardware calibration example** (`eRob142-120 V4`) that runs directly on this repository's 20 kHz / 40 kHz closed-loop solver (`engine/` + `parameters/`).

---

## Contents

| Path | Description |
|---|---|
| [CALIBRATION_WORKFLOW.md](CALIBRATION_WORKFLOW.md) · [CALIBRATION_WORKFLOW_zh.md](CALIBRATION_WORKFLOW_zh.md) | Standalone general calibration SOP: 4-tier parameter observability, Stage 0 board snapshot, 27-case no-load + 12-case pendulum gravity-load excitation design, 20 kHz closed-loop fitting chain (Stage 0–4 & L1–L5), acceptance criteria, and multi-axis installed-joint quick refinement |
| [erob142_120_v4/README.md](erob142_120_v4/README.md) · [erob142_120_v4/README_zh.md](erob142_120_v4/README_zh.md) | Complete worked example for `eRob142-120 V4` (`Nkin = 121`, `FILT 5`, `133.023 N·m` gravity load): full 39-case manifest, real CSV samples, `v11 → v12 → v13` parameter evolution, and all 15 unseen blind-holdout results with 8 diagnostic figures |
| [erob142_120_v4/calibrate_noload.py](erob142_120_v4/calibrate_noload.py) | Stage A (27 no-load cases) 20 kHz closed-loop identification & verification script |
| [erob142_120_v4/calibrate_unified.py](erob142_120_v4/calibrate_unified.py) | Stage B (12 loaded + 27 no-load = 39 cases) unified 20 kHz closed-loop identification & verification script |
| [erob142_120_v4/data/](erob142_120_v4/data/) | Real bench measurement dataset: read-only board snapshot, uncalibrated `v11` prior, and all 39 normalized CSV recordings (`~6.2 MB`) |
| [erob142_120_v4/results/](erob142_120_v4/results/) | Fitted `v12` / `v13` parameter JSONs, numerical verification reports, and 8 diagnostic comparison plots |

---

## Quick Reproduction (`eRob142-120 V4`, 39 Real Bench Cases)

Run from the **repository root** after `pip install -r requirements.txt`:

### Verify all 39 cases (24 fitting, 15 held out, ~1–2 min)

Replays all 39 real hardware recordings (27 no-load + 12 loaded @ `133.023 N·m`) head-to-head across `v11_prior`, `v12_noload`, and `v13_unified`, writing numerical JSON reports and regenerating all 8 plots:

```bash
python calibration/erob142_120_v4/calibrate_noload.py --verify-only
python calibration/erob142_120_v4/calibrate_unified.py --verify-only
```

### Full End-to-End Parameter Refitting (From Uncalibrated `v11` Prior)

Executes the full Stage 0–4 and Stage L1–L5 closed-loop optimizations from scratch using only the 24 training cases, then evaluates all 15 strictly frozen blind-holdout cases:

```bash
python calibration/erob142_120_v4/calibrate_noload.py
python calibration/erob142_120_v4/calibrate_unified.py
```

---

## Headline Frozen Blind-Holdout Results (`eRob142-120 V4`)

All metrics below are computed exclusively on the **15 unseen holdout cases** excluded from every fitting stage:

| Blind Holdout Scenario | Key Metric | Uncalibrated Prior `v11` | No-Load Only `v12` | Unified Final `v13` | Improvement (`v11 → v13`) |
|---|---|---:|---:|---:|---:|
| **No-Load ±10 A Step** (`js_v10000`) | Rising/falling edge `Iq` RMSE | `2.212 A` | `0.318 A` | **`0.316 A`** | **7.0×** |
| | Rotor acceleration gain error | `16.98%` | `2.62%` | **`2.63%`** | **6.5×** |
| **No-Load 4-Reversal + Coast-Down** (`dyn_rev_h1`, `±4.5 A`) | Motor speed `ω_m` RMSE (post-breakaway) | `8.46 (8.39) rad/s` | `1.11 (0.74) rad/s` | **`1.11 (0.73) rad/s`** | **7.6× (11.4×)** |
| | Output displacement `θ_l` RMSE | `14.96 mrad` | `2.44 mrad` | **`2.46 mrad`** | **6.1×** |
| **No-Load Unseen Speed Pairs** (`±5k / ±30k / ±80k`) | Steady odd-part `I_odd` RMSE | `2.060 A` | `0.0460 A` | **`0.0458 A`** | **45.0×** |
| **Loaded 133 N·m 4-Quadrant Full-Rev** (`±25k / ±60k`) | Full-waveform `Iq` RMSE (1–3× envelope) | `2.793 (2.763) A` | `1.377 (1.275) A` | **`0.460 (0.150) A`** | **6.1× (18.4×)** |
| | Dual-encoder twist `δ` RMSE | `121.3 μrad` | `143.3 μrad` | **`98.0 μrad`** | **1.24×** |
| **Loaded `-133 N·m` Opposite-Cantilever Stop-Go** (`dyn_stopgo_neg_ho`) | Phase current `Iq` RMSE | `3.017 A` | `2.144 A` | **`0.563 A`** | **5.4×** |
| | Dual-encoder twist `δ` RMSE | `118.8 μrad` | `167.0 μrad` | **`76.8 μrad`** | **1.55×** |
| | Output tracking error `θ_l` RMSE | `0.198 mrad` | `0.165 mrad` | **`0.109 mrad`** | **1.82×** |

> **Single-load observability note:** Under one gravity-load amplitude (`0` vs. `133 N·m`), `mu_sym` and `preload_Nm` in `mesh_quadrant_loss` are strongly collinear (`r ≈ +0.975`). `calibrate_unified.py` therefore locks `preload_Nm = 40.0 N·m` (`25%` rated) by default for cross-environment reproducibility; pass `--free-preload` when fitting multi-load-level datasets.

For the full calibration methodology, read **[CALIBRATION_WORKFLOW.md](CALIBRATION_WORKFLOW.md)**; for the step-by-step `eRob142-120 V4` walkthrough and all 8 figures, read **[erob142_120_v4/README.md](erob142_120_v4/README.md)**.
