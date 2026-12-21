# ZeroErr eRob Digital Twin — NVIDIA Isaac Sim Extension (`zeroerr.erob.twin`)

This extension couples the open-source **20 kHz closed-loop `eRob110-120 V6` digital twin solver** (`engine/` + `parameters/` in this repository) directly to the unmodified public **SimReady OpenUSD 3D asset** (`1.0.2_00`) hosted on Hugging Face ([`zeroerr/simready-erob`](https://huggingface.co/datasets/zeroerr/simready-erob)) inside **NVIDIA Isaac Sim** (verified on Isaac Sim 5.1 & 6.1).

> **Coming from NVIDIA SimReady Central?**
> - If you already downloaded `erob110i_v6_brake_joint` from [NVIDIA SimReady Central](https://huggingface.co/spaces/nvidia/simready-central) / Hugging Face, prepare the solver in Step 1, then use Step 2 with `--model-dir <your-downloaded-folder>`.
> - Starting fresh from GitHub? Run `python setup_runtime.py --fetch-hf-model` in Step 2 to anonymously pull and SHA-256 verify the exact `1.0.2_00` USD asset automatically. For basic 3D assembly & clearance checks (Path A), see [../Isaac-Sim-110.md](../Isaac-Sim-110.md).

## Key Features

- **Direct coupling to unmodified Hugging Face `1.0.2_00` USD**: Wraps `erob110i_v6_brake_joint.usdc` non-destructively via `model/eRob110I_V6.usda`; no binary `.usdc` or texture files are duplicated in Git.
- **Full 3-Mode Closed-Loop Physics at 20 kHz**:
  - **Mode 1 — Position (`deg`)** (with optional intra-step linear ramp `target_start` for zero-chatter trajectory streaming)
  - **Mode 2 — Velocity (`deg/s`)**
  - **Mode 3 — Current (`A`)**
- **Real Gravity + Rigid Load Inertia**: Computes exact sinusoidal output-shaft gravity torque from the USD `PhysicsScene`, mount orientation, payload mass, and COM (`payloadComM`), plus rigid output-axis inertia (`addedInertiaKgM2`).
- **Live Telemetry in UI & USD Attributes**: Shaft angle, 19-bit encoder angle, output velocity, gravity torque, transmitted harmonic torque, q-axis current (`Iq`), and cumulative average efficiency (`Avg Eff`).
- **Out-of-process Numba Worker**: Runs the 20 kHz solver in an isolated Python subprocess so Isaac Sim's Kit viewport stays responsive.

---

## Real-Hardware Verification (`100 N·m` Loaded Bench, Zero Tuning)

Before releasing this extension, we validated the unmodified open-source `erob110_120_v6` solver (`v16` parameters) against live **500 Hz EtherCAT** recordings from an `eRob110H120I-BHM-18ET` (`eRob110-120 V6`, `48.3 V`, `40–48 °C`) mounted with a **5 × 4 kg counterweight fixture** (`J_add = 4.4923 kg·m²`, `99.90 N·m` horizontal gravity torque from CAD — zero parameter tuning, zero filtering):

![eRob110-120 V6 100 Nm real hardware vs Isaac Sim plugin](assets/loaded_100nm_vs_r26.png)

| Bench Run (500 Hz EtherCAT) | Position RMS (HW vs Plugin) | Velocity RMS | Full-Run `Iq` `R²` (`r`) | Moving `Iq` `R²` / MAE | Peak `Iq` (HW vs Plugin) |
|---|---:|---:|---:|---:|---:|
| **Run 1**: `10°/s · 10°/s²`, full `180°` 4-quadrant (`±100 N·m`) | `0.0075°` | `0.21°/s` | **`0.9963`** (`0.9982`) | **`0.9981`** / `0.21 A` | `11.525 A` vs `11.35 A` (`1.5%`) |
| **Run 2**: `20°/s · 30°/s²`, `±60°` dynamic swing through `0°` | `0.0121°` | `0.36°/s` | **`0.9963`** (`0.9982`) | **`0.9962`** / `0.25 A` | `9.725 A` vs `10.00 A` (`2.9%`) |
| **Run 3**: `30°/s · 60°/s²`, `±45°` inertial accel/decel | `0.0191°` | `0.35°/s` | **`0.9916`** (`0.9962`) | **`0.9943`** / `0.25 A` | `8.175 A` vs `8.25 A` (`0.9%`) |

**Reproduce locally from raw 500 Hz hardware measurements** (pure hardware arrays, `558 KB`, zero simulated arrays):
- Pure measurement dataset: [`validation/real_100nm_bench_500hz.npz`](validation/real_100nm_bench_500hz.npz)
- Replay & chart script: [`validation/replay_100nm_validation.py`](validation/replay_100nm_validation.py)
  ```bash
  cd isaac_sim_extension
  python validation/replay_100nm_validation.py --plot repro_100nm.png
  ```

---

Recorded peaks above are shown to three decimal places. The replay script rounds the stored floating-point samples to two places (11.52, 9.73 and 8.18 A). All three tests use the same actuator profile and fixture.

## Quick Start (3 Steps)

### 1. Prepare a Python environment for the 20 kHz solver

From the repository root (`eRob_Digital_Twin`):

On Linux, use `source .venv/bin/activate` in place of the PowerShell activation command.

```powershell
python -m venv .venv
.\.venv\Scripts\Activate.ps1
python -m pip install numpy scipy numba
```

### 2. Fetch the public Hugging Face `1.0.2_00` USD model & run the 19-case parity self-test

```bash
cd isaac_sim_extension
python setup_runtime.py --fetch-hf-model
```

- **No Hugging Face login required**: anonymously downloads `erob110i_v6_brake_joint.usdc` and the 6 PBR textures (`12.7 MB` total) from [`zeroerr/simready-erob`](https://huggingface.co/datasets/zeroerr/simready-erob) (`1e4a71df...`) and verifies every file's SHA-256 checksum.
- **Offline / already downloaded**: pass `--model-dir /path/to/erob110i_v6_brake_joint` instead of `--fetch-hf-model`.
- Writes `runtime_config.json` and runs `runtime/worker.py --self-test` across **19 parity cases** (Position / Velocity / Current × static, sinusoidal gravity, added inertia + `100 N·m` smooth ramp) — expecting `"ok": true` with errors within the self-test tolerance.

### 3. Launch in NVIDIA Isaac Sim

Open a separate terminal in `eRob_Digital_Twin/isaac_sim_extension`. Use **Isaac Sim's own Python launcher** (`python.bat` / `python.sh` from a standalone install, or the `python` executable inside your pip-installed Isaac Sim 5.1 / 6.1 environment):

```bash
# Horizontal bench with gravity counterweight scene (recommended)
python open_in_isaac.py --payload

# Connector/housing studio view (default)
python open_in_isaac.py

# Output flange view
python open_in_isaac.py --flange
```

> Run the Isaac Sim launcher from its own environment. Review the NVIDIA license terms on first use and follow the prompts if you accept them.

Inside Isaac Sim:
1. Wait for the **ZeroErr eRob Digital Twin** panel status to change to `Ready. Press Play to run ZeroErr eRob Digital Twin.` (the first run compiles Numba kernels once and caches them in `.cache/numba`).
2. While stopped, pick **Control mode** (`Position`, `Velocity`, or `Current`) and **Added inertia (`kg·m²`)**.
3. Press **Play** and adjust target value, external resisting torque, or payload mass/COM live.

---

## Architecture & Files

```text
isaac_sim_extension/
├── setup_runtime.py                  # Fetches & SHA-256 verifies HF 1.0.2_00 USD, writes runtime_config.json, runs self-test
├── open_in_isaac.py                  # Launches Isaac Sim with --ext-folder and opens a demo stage
├── runtime/
│   └── worker.py                     # 20 kHz out-of-process closed-loop TwinModel solver & 19-case parity self-test
├── exts/zeroerr.erob.twin/
│   ├── config/extension.toml         # Kit extension manifest (zeroerr.erob.twin)
│   └── zeroerr_erob_twin/
│       ├── extension.py              # Isaac Sim UI panel & timeline/worker bridge
│       ├── model_scene.py            # USD attribute binding & exact 3D gravity torque projection
│       ├── model_clock.py            # Timeline-to-20 kHz deterministic step scheduler
│       └── worker_client.py          # Non-blocking JSON-stdio subprocess client
├── model/
│   ├── eRob110I_V6.usda              # Non-destructive USD wrapper around HF 1.0.2_00 erob110i_v6_brake_joint.usdc
│   └── studio.usda                   # Stage lighting
├── examples/
│   ├── horizontal_payload.usda       # Horizontal shaft + gravity pendulum payload demo
│   └── connector_view.usda           # Studio product view
├── assets/
│   └── loaded_100nm_vs_r26.png       # 100 N·m real hardware vs plugin 6-panel validation chart
└── validation/
    ├── real_100nm_bench_500hz.npz    # Pure 500 Hz EtherCAT 100 N·m hardware dataset (49,190 frames, zero simulated arrays)
    └── replay_100nm_validation.py    # One-command reproduction script for metrics & 6-panel plot
```

## License

- Extension source code & USD wrappers: **Apache-2.0** (matching `ZeroErrControl/eRob_Digital_Twin`).
- Public 3D USD model (`erob110i_v6_brake_joint.usdc` and PBR maps downloaded from [`zeroerr/simready-erob`](https://huggingface.co/datasets/zeroerr/simready-erob)): **CC-BY-4.0**.
