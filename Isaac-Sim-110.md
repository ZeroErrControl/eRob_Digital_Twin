# Using ZeroErr eRob110I V6 in NVIDIA Isaac Sim

Choose the workflow that matches your experiment.

- **Path A · Fit and motion.** Use the OpenUSD model to check mounting space and rotate the output flange. Sections 1–3 use the generic joint drive.
- **Path B · Loaded response.** [Section 4](#4-path-b--high-fidelity-20-khz-closed-loop-simulation-in-isaac-sim) connects the same articulated asset to the [20 kHz extension](isaac_sim_extension/README.md) for gravity, inertia, friction, current and efficiency estimates.

For the offline workbench or six-axis Newton examples, see the [project home](README.md).

## 1. Find & Download Revision 1.0.2_00

Open [ZeroErr in NVIDIA SimReady Central](https://nvidia-simready-central.hf.space/?lib=zeroerr). You can also search for `erob110i` or `robot joint actuator` and filter by **ZeroErr**. Both entries represent the same 120:1 actuator with a brake.

| Choose | Filename | Central details |
|---|---|---|
| [Articulated](https://huggingface.co/datasets/zeroerr/simready-erob/tree/main/erob110i_v6_brake_joint) for flange rotation and Path B | `erob110i_v6_brake_joint.usdc` | 1 moving part, 2 rigid bodies |
| [Rigid](https://huggingface.co/datasets/zeroerr/simready-erob/tree/main/erob110i_v6_brake) for a single rigid body or an assembly with its own joint | `erob110i_v6_brake.usdc` | 0 joints, 1 rigid body |

Use **Download** and extract the entire ZIP. Keep the texture folders next to the USD entry file. Check that `com.nvidia.simready.packaging.json` identifies **`1.0.2_00`**.

**For the fixed-base example in Section 2**, download both the articulated asset and its companion scene. The scene is separate from the single-asset ZIP. Run `python -m pip install huggingface_hub` and then use this Python snippet for the [ZeroErr dataset](https://huggingface.co/datasets/zeroerr/simready-erob).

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

## 2. Verify Forward & Reverse Flange Rotation

In **Isaac Sim 6.1** with the **PhysX** backend, open `examples/flange_check.usda` from the downloaded folder and press **Play**. Watch the orange pointer on the output flange rotate from the blue zero mark to **+15°**. In the **Stage** panel, select `/World/Actuator/joints/revolute_joint` and change the angular drive **Target Position** to `-5` deg—the pointer rotates past zero in the opposite direction while the connector housing remains fixed.

In Linux Isaac Sim 6.1 (PhysX, unloaded), this check measured **+14.961°** and **−4.985°** with a stationary housing. If running your own experiments with the **Newton** backend in Isaac Sim 6.1, press **Stop** before editing the target angle in the property panel (then press **Play**), or command the joint via the runtime API.

- [1.0.2_00 Test Conditions & Results](https://huggingface.co/datasets/zeroerr/simready-erob/blob/main/TEST_RESULTS.md) · [NVIDIA Isaac Sim 6.1 Newton Physics Docs](https://docs.isaacsim.omniverse.nvidia.com/6.1.0/physics/newton_physics.html)

## 3. Mount into Your Robot Assembly

1. Open your Isaac Sim stage and add a **USD Reference** to `erob110i_v6_brake_joint/simready_usd/erob110i_v6_brake_joint.usdc`. The reference origin sits at the center of the output-flange face, with local `+Z` pointing into the housing. Align mounting faces and axes against the mechanical drawing.
2. Check clearances around the housing, connectors, and adjacent links. The visual center bore is preserved, while the simplified collision hull fills the center hole. Refer to official CAD/drawings for bolt fit, cable routing, and machining tolerances: [ZeroErr 2D/3D Drawings](https://www.zeroerr.com/support/download).
3. Fix `housing` to your test base (for single-axis tests) or to the parent robot link (for arm assemblies). Attach your massed payload or child link rigidly to `output`. If checking rotation direction visually, attach a lightweight visual marker under `output`.
4. Confirm the root variant `brake` is set to default `released`. Under PhysX, command `joints/revolute_joint` to `5` deg and then `-5` deg. Looking straight at the output flange face, positive angles rotate counter-clockwise while the housing remains fixed relative to its parent link.

## 4. Path B — High-Fidelity 20 kHz Closed-Loop Simulation in Isaac Sim

The public articulated USD asset (**1.0.2_00**) uses a generic OpenUSD position drive (with speed/torque caps and an approximate static-hold brake) and does not simulate the motor current loop, gearbox friction, backlash, or efficiency losses.

To unlock full **Position / Velocity / Current** closed-loop physics inside NVIDIA Isaac Sim using this repository's 20 kHz solver (`erob110_120_v6`), use our open-source extension **[`isaac_sim_extension/`](isaac_sim_extension/README.md)** (`zeroerr.erob.twin`, verified on Isaac Sim 5.1 & 6.1):

### End-to-End Customer Walkthrough (From SimReady Central or GitHub)

1. **Clone this repository** (brings both the 20 kHz solver and the Isaac Sim extension):
   ```bash
   git clone https://github.com/ZeroErrControl/eRob_Digital_Twin.git
   cd eRob_Digital_Twin
   ```
2. **Create a clean Python environment for the 20 kHz solver**:
   On Linux, replace the PowerShell activation command below with `source .venv/bin/activate`.
   ```powershell
   python -m venv .venv
   .\.venv\Scripts\Activate.ps1
   python -m pip install numpy scipy numba
   ```
3. **Link the `1.0.2_00` USD model and run the 19-case parity self-test**:
   ```bash
   cd isaac_sim_extension
   # Replace this example path with your extracted articulated asset directory.
   python setup_runtime.py --model-dir /path/to/zeroerr-erob110/erob110i_v6_brake_joint
   ```
   Alternatively, let the script fetch the files from Hugging Face and verify their hashes. Run this from `isaac_sim_extension` in place of the `--model-dir` command.
   ```bash
   python setup_runtime.py --fetch-hf-model
   ```
   Check that the self-test reports `"ok": true` and all 19 cases pass within the numerical tolerance. This compares two solver paths, independent of hardware measurements.
4. **Launch Isaac Sim with the extension enabled** in a new terminal opened in `eRob_Digital_Twin/isaac_sim_extension`. Use `python` from your Isaac Sim environment, or replace it with the path to Isaac Sim’s `python.bat` (Windows) or `python.sh` (Linux). Review the NVIDIA license terms before first use. If you accept them, follow the prompts in Isaac Sim.
   ```bash
   python open_in_isaac.py --payload
   ```
5. **Run interactive loaded simulation**: Wait for the **ZeroErr eRob Digital Twin** panel to show `Ready`, choose **Control mode** (`Position / Velocity / Current`) and **Added inertia** (`kg·m²`) while stopped, press **Play**, and tune target commands, external resisting torque, or payload mass/COM live while reading real-time shaft/encoder angles, gravity torque, transmitted torque, `Iq`, and `Avg Eff`.

### Verified Accuracy Against Real `100 N·m` Bench Hardware (Zero Tuning)

Directly inputting CAD mass/COM/inertia of a `5×4 kg` counterweight fixture (`J_add = 4.4923 kg·m²`, `99.90 N·m` horizontal gravity torque) into the unmodified `erob110_120_v6` solver matched live **500 Hz EtherCAT** recordings (`eRob110H120I-BHM-18ET`, `48.3 V`, `40–48 °C`) with:

- **10°/s full 180° 4-quadrant sweep (`±100 N·m`):** Position RMS **`0.0075°`**, moving `Iq` **`R² = 0.9981`** (`MAE = 0.21 A`), peak error **`1.5%`**
- **20°/s · 30°/s² (`±60°` continuous zero-crossing):** Position RMS **`0.0121°`**, moving `Iq` **`R² = 0.9962`** (`MAE = 0.25 A`), peak error **`2.9%`**
- **30°/s · 60°/s² (`±45°` inertial accel/decel):** Position RMS **`0.0191°`**, moving `Iq` **`R² = 0.9943`** (`MAE = 0.25 A`), peak error **`0.9%`**

See full 6-panel validation curves, pure 500 Hz measurement dataset ([`real_100nm_bench_500hz.npz`](isaac_sim_extension/validation/real_100nm_bench_500hz.npz)), and one-command replay script ([`replay_100nm_validation.py`](isaac_sim_extension/validation/replay_100nm_validation.py)) in **[isaac_sim_extension/README.md](isaac_sim_extension/README.md)**. For offline multi-model curves (`eRob70`–`eRob170`), use `joint_workbench.pyw` on the [Repository Home](README.md), or visit [ZeroErr product support](https://www.zeroerr.com/rotary_actuators/erob110i).
