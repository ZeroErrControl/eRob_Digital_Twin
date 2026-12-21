# ZeroErr eRob Digital Twin

Physics-based closed-loop digital twin, model parameter library, six-axis Newton trajectory examples, and standard-protocol (`CANopen` / `EtherCAT`) communication toolkit for **ZeroErr** `eRob` rotary actuators.

> **Language:** Documentation, datasets, CLI tools, and the single-joint desktop workbench GUI (`joint_workbench.pyw`) are maintained in English.

All single-joint models and six-axis arm examples share one unified physics architecture: **20 kHz servo current loop + 40 kHz coupled flexible mechanics / 34-DOF Newton spatial dynamics**, modeling wave-generator O2/O4 kinematics, unilateral backlash contact, multi-branch HMS pre-sliding hysteresis, generalized Maxwell viscoelastic relaxation, internal dynamic compliance, dual-side shear-thinning grease rheology, and four-quadrant load-dependent meshing loss. The solver supports production **position (`1`), velocity (`2`), and current (`3`)** closed-loop control modes and computes interval-integrated **electromechanical efficiency** automatically.

**Model coverage:** The repository includes **44 actuator parameter files**, of which **9 models have complete calibrated parameters and run full closed-loop dynamic simulation out of the box**:
- `eRob70-100 V4` (`erob70_100`)
- `eRob70-100 V5` (`erob70_100_v5`, newly calibrated loaded model `v13`)
- `eRob80-100 V5` (`erob80_100`, newly calibrated 3-unit reference `v13`)
- `eRob80-100 V6` (`erob80_100_v6`, updated loaded calibration `v17`)
- `eRob90-100 V6` (`erob90_100_v6`, updated loaded calibration `v15`)
- `eRob110-120 V4` (`erob110_120`)
- `eRob110-120 V6` (`erob110_120_v6`, updated loaded calibration `v16`)
- `eRob142-120` (`erob142_120`, loaded calibration `v13`)
- `eRob170-120` (`erob170_120`, loaded calibration `v13`)

The remaining 35 parameter files have pending physical parameters (see [knowledge/MODEL_PARAMETER_GAPS.md](knowledge/MODEL_PARAMETER_GAPS.md) and [CAPABILITIES.md](CAPABILITIES.md)) and will be populated incrementally as calibration progresses.

> **Using an eRob110I V6 in Isaac Sim?** [Choose an OpenUSD asset on Hugging Face](https://huggingface.co/datasets/zeroerr/simready-erob) to check fit or rotate the flange. For a loaded simulation, follow the [Isaac Sim guide](Isaac-Sim-110.md) and install the [20 kHz extension](isaac_sim_extension/README.md).

---

## Real-Hardware Validation: Position / Velocity / Current Alignment

Both published six-axis drawing trajectories ([pattern_1/command.npz](examples/pattern_1/command.npz) and [pattern_2/command.npz](examples/pattern_2/command.npz)) were executed **unmodified on paper** on the physical six-axis arm (`J1–J3: eRob110T V4`, `J4–J6: eRob70T V4`, `R8` compliant pen holder). Below is the exact-tick 6-axis comparison against real drive feedback, contrasted with **ideal rigid-body inverse dynamics** (which neglects rotor inertia, harmonic compliance/hysteresis, nonlinear grease friction, and servo dynamics):

| 6-Axis Exact-Tick Metric (Ink / Full Path) | Pattern 1 · Mecha (29.985 s) | Pattern 2 · Great Wave (28.000 s) |
|---|---:|---:|
| **Position RMS** (vs. ideal rigid zero-lag) | **7.60 cnt** (`0.0052°`) vs. `38.39 cnt` (**5.0×**) | **9.66 cnt** (`0.0066°`) vs. `44.94 cnt` (**4.7×**) |
| **Velocity RMS** (vs. ideal command derivative) | **0.191 °/s** vs. `1.858 °/s` (**9.7×**, J1–J4 `R² ≥ 0.9995`) | **0.204 °/s** vs. `2.610 °/s` (**12.8×**, J1–J4 `R² ≥ 0.9994`) |
| **Current RMS** (vs. ideal rigid-body dynamics) | **0.532 A** vs. `3.159 A` (**5.9×**, J1–J4 `R² = 0.967–0.979`) | **0.619 A** vs. `3.872 A` (**6.3×**, J1–J4 `R² = 0.968–0.982`) |
| **TCP (20 Hz Sync)** Twin vs. Real (planar / normal) | **0.0879 / 0.1224 mm** (Real vs. Target `0.1209 / 0.1275 mm`) | **0.0995 / 0.1471 mm** (Real vs. Target `0.1323 / 0.1799 mm`) |

- **Real-hardware Mecha drawing video (720p MP4, 9.2 MB):** [examples/pattern_1/real_demo_720p.mp4](examples/pattern_1/real_demo_720p.mp4)
- **Alignment figures & lightweight pure measurement datasets (~220 KB each, zero simulated arrays):** [Pattern 1 plot](examples/pattern_1/real_alignment.png) · [Pattern 1 data](examples/pattern_1/real_measurement.npz) · [Pattern 2 plot](examples/pattern_2/real_alignment.png) · [Pattern 2 data](examples/pattern_2/real_measurement.npz) · [Full report](examples/README.md#real-hardware-validation-position--velocity--current-alignment)

---

## Quick Start

### 1. Environment Setup

- Recommended environment: **64-bit Windows, Python 3.11+** (verified on Windows x64 / Python 3.14.4 with Tkinter).
- Install dependencies from the repository root:

```bash
python -m pip install -r requirements.txt
```

### 2. Launch the Single-Joint Workbench GUI

```bash
python joint_workbench.pyw
```

Interactive single-joint closed-loop workbench supporting preset models (`eRob70`–`eRob170`) and calibrated six-axis units (`J1–J6`), 6 standard excitation waveforms, servo PID & filter tuning, tiered physical parameter editing, A/B baseline waveform overlay, 8 engineering KPIs (including electromechanical efficiency `η`), and parameter JSON import/export.

> Tip: The GUI loads the six-axis example axis `J1 (erob110_120)` (V4) by default. To test `eRob110-120 V6`, `eRob142-120`, or `eRob170-120`, choose them from the preset dropdown. On first run, Numba compiles and caches kernels locally under `.cache/`.

### 3. Local Offline Python API

All simulations run 100% locally with no network or cloud dependency. Call `engine.joint.simulate` directly for batch sweeps:

```python
import numpy as np
from engine.joint import OperatingCondition, simulate

t = np.arange(20001) / 20000.0                 # 1.0 s @ 20 kHz
ref = np.where(t >= 0.05, 1.0, 0.0)            # 1.0 rad/s velocity step

result = simulate(
    ref,
    t,
    model_id="erob110_120_v6",
    control_mode=2,                            # 1=position (rad), 2=velocity (rad/s), 3=current (A)
    condition=OperatingCondition(
        additional_load_inertia_kg_m2=0.0,
        gravity_torque_amplitude_nm=0.0,
    ),
    external_load_torque_nm=60.0,              # Constant external load torque (N·m)
    capture_fields=("omega_l", "iq", "tau_tr_l"),
)

eff = result.efficiency
print(f"Overall electromechanical efficiency: {eff.overall_efficiency * 100:.1f}%")
print(
    f"Electrical input: {eff.electrical_input_energy_j:.2f} J, "
    f"Mechanical output: {eff.mechanical_output_energy_j:.2f} J, "
    f"Copper loss: {eff.copper_loss_energy_j:.2f} J"
)
```

### 4. Six-Axis Newton Trajectory Examples

Run the default offline replay script from the repository root to reproduce both six-axis pen-drawing trajectories (`J1–J3: eRob110T V4`, `J4–J6: eRob70T V4`):

```bash
python examples/run_examples.py
```

Verified default replay results at the **800 Hz** CSP command-group scoring rate (see [examples/README.md](examples/README.md) for 20 kHz metrics, plots, and optimization workflow):

| Example Pattern | 800 Hz Command Groups | Planar / Normal RMS (800 Hz) | Peak Torque Demand Check (All 6 Axes) |
|---|---:|---|---|
| **Pattern 1 · Mecha** ([details](examples/pattern_1/README.md)) | 23,989 | **0.0400 / 0.0534 mm** | **PASS** (max J2: 206.0 / 217.0 N·m = 94.9%, 0 saturation) |
| **Pattern 2 · Great Wave** ([details](examples/pattern_2/README.md)) | 22,401 | **0.0556 / 0.1047 mm** | **PASS** (max J3: 211.4 / 217.0 N·m = 97.4%, 0 saturation) |

### 5. Standard-Protocol Communication Toolkit (`CANopen` / `EtherCAT`)

The CLI and AI-agent hardware control toolkit (**V2.1.0**) under [communication/ai_control_toolkit/](communication/ai_control_toolkit/README.md) shares the production firmware `X5072917X` protocol dictionaries in `communication/reference/` (`CANopen` 250 objects + EDS V1.5, `EtherCAT` 236 objects + ESI V3.2.0, plus 396 fault codes):

```bash
python communication/ai_control_toolkit/scripts/zeroerr.py detect
```

> **Note on third-party drivers & Custom-CAN:** No third-party proprietary DLLs are redistributed in this repository. Windows `CANopen` users with GCAN USB-CAN adapters should install official drivers following [communication/vendor/README.md](communication/vendor/README.md). Proprietary Custom-CAN documentation and runtime libraries are not included in this public repository and may be requested separately from ZeroErr.

### 6. Actuator Parameter Calibration Workflow & Reproducible Example

A standalone physics-based parameter identification guide ([calibration/CALIBRATION_WORKFLOW.md](calibration/CALIBRATION_WORKFLOW.md)) and a complete **39-case real bench calibration example (`eRob142-120 V4`)** with normalized measurement CSVs, runnable 20 kHz closed-loop fitting scripts, and 15 frozen blind-holdout benchmarks are included under [calibration/](calibration/README.md):

```bash
# Verify all 39 cases (24 fitting, 15 held out, ~1–2 min)
python calibration/erob142_120_v4/calibrate_noload.py --verify-only
python calibration/erob142_120_v4/calibrate_unified.py --verify-only
```

| `eRob142-120 V4` Frozen Blind Holdout (15 Unseen Cases) | Uncalibrated Prior `v11` | Unified Final `v13` | Improvement |
|---|---:|---:|---:|
| No-load unseen speed pairs `I_odd` RMSE (`±5k / ±30k / ±80k`) | `2.060 A` | **`0.0458 A`** | **45.0×** |
| No-load 4-reversal + coast-down `ω_m` RMSE (`dyn_rev_h1`) | `8.46 rad/s` | **`1.11 rad/s`** | **7.6×** |
| Loaded `133 N·m` 4-quadrant steady `Iq` RMSE (1–3× envelope) | `2.793 (2.763) A` | **`0.460 (0.150) A`** | **6.1× (18.4×)** |
| Loaded `-133 N·m` opposite-cantilever stop-go `Iq` / `δ` / `θ_l` | `3.017 A` / `118.8 μrad` / `0.198 mrad` | **`0.563 A` / `76.8 μrad` / `0.109 mrad`** | **5.4× / 1.55× / 1.82×** |

---

## Using eRob110I V6 in NVIDIA SimReady & Isaac Sim

1. **Path A · Fit and motion.** Open [ZeroErr in SimReady Central](https://nvidia-simready-central.hf.space/?lib=zeroerr) or search for `robot joint actuator`. For flange motion, choose **`erob110i_v6_brake_joint.usdc`** with **1 moving part**. Fix `housing` to the base and attach the load to `output`. Use the rigid version for a single-body assembly. [Download both assets and the separate fixed-base example](https://huggingface.co/datasets/zeroerr/simready-erob) · [Asset tests](https://huggingface.co/datasets/zeroerr/simready-erob/blob/main/TEST_RESULTS.md).
2. **Path B · Loaded simulation.** Follow the [Isaac Sim guide](Isaac-Sim-110.md) to connect the same articulated `1.0.2_00` asset to the 20 kHz `erob110_120_v6` solver. Enter the mass, center of mass and added inertia of your fixture. The extension estimates shaft motion, current, torque and efficiency.

The 3D appearance follows the `eRob110H120I-BHS-18ET`. The [published 100 N·m bench comparison](isaac_sim_extension/README.md) covers an `eRob110H120I-BHM-18ET`, three specific trajectories and a fixture with five 4 kg plates. Replaying the 500 Hz EtherCAT recordings gives position RMS errors of **0.0075° to 0.0191°** and moving-current R² values of **0.9943 to 0.9981**. These results describe that fixture and solver. The standalone USD uses a generic drive.

---

## Repository Structure

All relative paths are also indexed in [product_index.json](product_index.json):

| Path | Description |
|---|---|
| [README.md](README.md) | Main repository guide |
| [CAPABILITIES.md](CAPABILITIES.md) | Feature scope, model coverage, and pending items |
| [Isaac-Sim-110.md](Isaac-Sim-110.md) | End-to-end NVIDIA SimReady Central → Isaac Sim guides (Path A assembly & Path B closed-loop plugin) |
| [isaac_sim_extension/](isaac_sim_extension/README.md) | Open-source NVIDIA Isaac Sim extension (`zeroerr.erob.twin`) coupling HF `1.0.2_00` USD to the 20 kHz solver + `100 N·m` validation chart |
| [joint_workbench.pyw](joint_workbench.pyw) | Single-joint closed-loop simulation & tuning workbench GUI |
| [engine/](engine/MODEL_ARCHITECTURE.md) | 20 kHz / 40 kHz single-joint solver (`joint.py`), efficiency analyzer (`runtime/efficiency.py`), and 34-DOF flexible Newton six-axis solver (`arm.py`) |
| [parameters/](parameters/models) | 44 actuator model parameter files (9 calibrated & runnable, 35 pending) and installed-axis mapping layer |
| [assembly/](assembly/robot.json) | Six-axis example arm definition (`robot.json`), calibrated axis parameters (`installed_axes.json`), and encoder mapping |
| [knowledge/](knowledge/PARAMETER_CALIBRATION_TIERS.md) | Model index (`models.json`), calibration tiers, usage/diagnostics guide, and pending parameter list |
| [mechanics/](mechanics/README.md) | Mass, CoM, and flange-origin inertia tables for 18 mechanical variants (36 brake/non-brake sets), drawings, and [CAD portal](mechanics/cad_downloads.html) |
| [communication/](communication/README.md) | `CANopen` / `EtherCAT` dictionaries, official EDS/ESI, fault codes, GCAN setup guide, and [AI control toolkit](communication/ai_control_toolkit/SKILL.md) |
| [examples/](examples/README.md) | Six-axis Newton trajectory planning, optimization, offline replay, and real-hardware 3-channel validation (`pattern_1` + 720p video, `pattern_2`) |
| [calibration/](calibration/README.md) | Standalone parameter calibration workflow (`CALIBRATION_WORKFLOW.md`) and reproducible 39-case `eRob142-120 V4` bench dataset, fitting scripts, and blind-holdout results |
| [LICENSE](LICENSE) · [NOTICE](NOTICE) | Apache License 2.0 and ZeroErr Control attribution notice |

---

## Scope & Modeling Notes

- **Efficiency definition:** `SimulationResult.efficiency` integrates three-phase dq-equivalent electrical input power and net mechanical output power (after internal actuator friction) over the simulation interval. It accounts for winding copper loss and mechanical transmission damping/friction losses, and does not model motor iron loss or inverter switching loss.
- **Parameter identification:** The full bench calibration workflow and a reproducible 39-case `eRob142-120 V4` calibration example (datasets + 20 kHz closed-loop fitting scripts + blind-holdout verification) are published under [calibration/](calibration/README.md); see [knowledge/PARAMETER_CALIBRATION_TIERS.md](knowledge/PARAMETER_CALIBRATION_TIERS.md) for parameter generality tiers, or contact ZeroErr support for additional model calibrations.
- **Multi-axis hardware CSP:** The six-axis examples demonstrate offline planning and closed-loop simulation; production multi-axis hardware deployment should implement synchronized `CANopen` or `EtherCAT` CSP cycles on the host master (see [communication/README.md](communication/README.md)).

---

## License & Attribution

- This repository (code, documentation, parameter sets, and examples) is licensed under the **[Apache License 2.0](LICENSE)**. Any redistribution, modification, publication, or integration must retain the copyright and source attribution in **[NOTICE](NOTICE)** crediting **ZeroErr Control**.
- Public OpenUSD assets hosted on Hugging Face (`zeroerr/simready-erob`) are separately licensed under **CC BY 4.0**. Third-party Python packages and external drivers (GCAN, Npcap) remain under their original licenses; see [communication/ai_control_toolkit/THIRD_PARTY.md](communication/ai_control_toolkit/THIRD_PARTY.md).
