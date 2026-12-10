# Using ZeroErr eRob110I V6 in NVIDIA Isaac Sim

**English** | **[简体中文](Isaac-Sim-110_zh.md)**

If you are designing a robot wrist or arm assembly in **NVIDIA Isaac Sim**, this guide takes you seamlessly from **NVIDIA SimReady Central** through two paths:

- **Path A (Sections 1–3):** Download the public **SimReady OpenUSD asset (revision `1.0.2`)** for the 120:1 `eRob110I V6` brake actuator to verify 3D mounting, cable clearances, and basic flange rotation.
- **Path B (Section 4):** Couple that exact unmodified `1.0.2` USD asset to our open-source **20 kHz closed-loop `eRob110-120 V6` Isaac Sim extension** ([`isaac_sim_extension/`](isaac_sim_extension/README.md)) to simulate real payload gravity, rigid inertia, nonlinear harmonic friction, `Iq` current, and electromechanical efficiency (`Avg Eff`).

For offline desktop curves or six-axis Newton trajectory examples, return to the **[Repository Home](README.md)**.

## 1. Find & Download Revision 1.0.2

Search for `robot joint actuator` on **[NVIDIA SimReady Central](https://huggingface.co/spaces/nvidia/simready-central)** and verify the publisher **ZeroErr** and asset name **`erob110i_v6_brake_joint`** (you can also filter by vendor `ZeroErr`). While the registry update to 1.0.2 and catalog card/preview updates are in progress, Central entries may temporarily point to revision 1.0.1. To use the latest hardware-matched finish, connector-cover markings, and fixed-housing flange-check example directly, download pinned revision **1.0.2** from ZeroErr's Hugging Face repository:

- [NVIDIA SimReady Central](https://huggingface.co/spaces/nvidia/simready-central) · [ZeroErr 1.0.2 Files on Hugging Face](https://huggingface.co/datasets/zeroerr/simready-erob/tree/1e4a71dfe69e616565cc35d309d5a5657013d998) · [NVIDIA Registry List](https://github.com/NVIDIA-Omniverse/simready-central/blob/main/submissions/zeroerr/simready-erob)

With Python and `huggingface_hub` installed, run the following snippet to keep the folder and texture structure intact:

```python
from huggingface_hub import snapshot_download

snapshot_download(
    repo_id="zeroerr/simready-erob",
    repo_type="dataset",
    revision="1e4a71dfe69e616565cc35d309d5a5657013d998",
    allow_patterns=[
        "erob110i_v6_brake_joint/**",
        "examples/flange_check.usda",
    ],
    local_dir="zeroerr-erob110",
)
```

The articulated asset supports both clearance checks and flange rotation. If your robot model already defines the joint separately and you only need a single rigid body, ZeroErr also provides the **[Rigid Asset (`erob110i_v6_brake`)](https://huggingface.co/datasets/zeroerr/simready-erob/tree/1e4a71dfe69e616565cc35d309d5a5657013d998/erob110i_v6_brake)**.

## 2. Verify Forward & Reverse Flange Rotation

In **Isaac Sim 6.1** with the **PhysX** backend, open `examples/flange_check.usda` from the downloaded folder and press **Play**. Watch the orange pointer on the output flange rotate from the blue zero mark to **+15°**. In the **Stage** panel, select `/World/Actuator/joints/revolute_joint` and change the angular drive **Target Position** to `-5` deg—the pointer rotates past zero in the opposite direction while the connector housing remains fixed.

In Linux Isaac Sim 6.1 (PhysX, unloaded), this check measured **+14.961°** and **−4.985°** with a stationary housing. If running your own experiments with the **Newton** backend in Isaac Sim 6.1, press **Stop** before editing the target angle in the property panel (then press **Play**), or command the joint via the runtime API.

- [1.0.2 Test Conditions & Results](https://huggingface.co/datasets/zeroerr/simready-erob/blob/1e4a71dfe69e616565cc35d309d5a5657013d998/TEST_RESULTS.md) · [NVIDIA Isaac Sim 6.1 Newton Physics Docs](https://docs.isaacsim.omniverse.nvidia.com/6.1.0/physics/newton_physics.html)

## 3. Mount into Your Robot Assembly

1. Open your Isaac Sim stage and add a **USD Reference** to `erob110i_v6_brake_joint/simready_usd/erob110i_v6_brake_joint.usdc`. The reference origin sits at the center of the output-flange face, with local `+Z` pointing into the housing. Align mounting faces and axes against the mechanical drawing.
2. Check clearances around the housing, connectors, and adjacent links. The visual center bore is preserved, while the simplified collision hull fills the center hole. Refer to official CAD/drawings for bolt fit, cable routing, and machining tolerances: [ZeroErr 2D/3D Drawings](https://zeroerr.cn/download/eRob.html).
3. Fix `housing` to your test base (for single-axis tests) or to the parent robot link (for arm assemblies). Attach your massed payload or child link rigidly to `output`. If checking rotation direction visually, attach a lightweight visual marker under `output`.
4. Confirm the root variant `brake` is set to default `released`. Under PhysX, command `joints/revolute_joint` to `5` deg and then `-5` deg. Looking straight at the output flange face, positive angles rotate counter-clockwise while the housing remains fixed relative to its parent link.

## 4. Path B — High-Fidelity 20 kHz Closed-Loop Simulation in Isaac Sim

The public articulated USD asset (**1.0.2**) uses a generic OpenUSD position drive (with speed/torque caps and an approximate static-hold brake) and does not simulate the motor current loop, gearbox friction, backlash, or efficiency losses.

To unlock full **Position / Velocity / Current** closed-loop physics inside NVIDIA Isaac Sim using this repository's 20 kHz solver (`erob110_120_v6`), use our open-source extension **[`isaac_sim_extension/`](isaac_sim_extension/README.md)** (`zeroerr.erob.twin`, verified on Isaac Sim 5.1 & 6.1):

### End-to-End Customer Walkthrough (From SimReady Central or GitHub)

1. **Clone this repository** (brings both the 20 kHz solver and the Isaac Sim extension):
   ```bash
   git clone https://github.com/ZeroErrControl/eRob_Digital_Twin.git
   cd eRob_Digital_Twin
   ```
2. **Create a clean Python environment for the 20 kHz solver**:
   ```bash
   python -m venv .venv
   # Windows PowerShell: .\.venv\Scripts\Activate.ps1  |  Linux/macOS: source .venv/bin/activate
   pip install numpy scipy numba
   ```
3. **Link the `1.0.2` USD model and run the 19-case parity self-test**:
   ```bash
   cd isaac_sim_extension
   # Option 1 — Already downloaded erob110i_v6_brake_joint from SimReady Central / Section 1:
   python setup_runtime.py --model-dir /path/to/zeroerr-erob110/erob110i_v6_brake_joint

   # Option 2 — Or let setup_runtime.py anonymously fetch & SHA-256 verify 1.0.2 from Hugging Face:
   python setup_runtime.py --fetch-hf-model
   # (Mainland China mirror: add --hf-endpoint https://hf-mirror.com)
   ```
   Wait for `"ok": true` across all 19 parity checks (`0.0` error across Position, Velocity, Current, and `100 N·m` smooth ramp).
4. **Launch Isaac Sim with the extension enabled** (using Isaac Sim's own Python launcher; for pip-installed Isaac Sim 5.1/6.1 on first run, set `OMNI_KIT_ACCEPT_EULA=YES`):
   ```bash
   python open_in_isaac.py --payload
   ```
5. **Run interactive loaded simulation**: Wait for the **ZeroErr eRob Digital Twin** panel to show `Ready`, choose **Control mode** (`Position / Velocity / Current`) and **Added inertia (`kg·m²`)** while stopped, press **Play**, and tune target commands, external resisting torque, or payload mass/COM live while reading real-time shaft/encoder angles, gravity torque, transmitted torque, `Iq`, and `Avg Eff`.

### Verified Accuracy Against Real `100 N·m` Bench Hardware (Zero Tuning)

Directly inputting CAD mass/COM/inertia of a `5×4 kg` counterweight fixture (`J_add = 4.4923 kg·m²`, `99.90 N·m` horizontal gravity torque) into the unmodified `erob110_120_v6` solver matched live **500 Hz EtherCAT** recordings (`eRob110H120I-BHM-18ET`, `48.3 V`, `40–48 °C`) with:

- **10°/s full 180° 4-quadrant sweep (`±100 N·m`):** Position RMS **`0.0075°`**, moving `Iq` **`R² = 0.9981`** (`MAE = 0.21 A`), peak error **`1.5%`**
- **20°/s · 30°/s² (`±60°` continuous zero-crossing):** Position RMS **`0.0121°`**, `Iq` **`R² = 0.9963`** (`MAE = 0.25 A`), peak error **`2.9%`**
- **30°/s · 60°/s² (`±45°` inertial accel/decel):** Position RMS **`0.0191°`**, moving `Iq` **`R² = 0.9943`** (`MAE = 0.25 A`), peak error **`0.9%`**

See full 6-panel validation curves, pure 500 Hz measurement dataset ([`real_100nm_bench_500hz.npz`](isaac_sim_extension/validation/real_100nm_bench_500hz.npz)), and one-command replay script ([`replay_100nm_validation.py`](isaac_sim_extension/validation/replay_100nm_validation.py)) in **[isaac_sim_extension/README.md](isaac_sim_extension/README.md)**. For offline multi-model curves (`eRob70`–`eRob142`), use `joint_workbench.pyw` on the [Repository Home](README.md), or contact ZeroErr for custom payload evaluation or samples: [Contact ZeroErr Support](https://zeroerr.cn/inquiry/).
