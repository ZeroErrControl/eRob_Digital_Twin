# Using ZeroErr eRob110I V6 in NVIDIA Isaac Sim

**English** | **[简体中文](Isaac-Sim-110_zh.md)**

If you are designing a robot wrist or arm assembly, you can mount the **eRob110I V6** into your Isaac Sim stage first, then rotate the output flange to verify clearances and swept volume. This guide covers the public articulated **SimReady OpenUSD asset (revision 1.0.2)** for the 120:1 actuator with an integrated brake. For single-joint closed-loop response curves or six-axis Newton trajectory examples, return to the **[Repository Home](README.md)**.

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

## 4. Evaluating Payload Tracking, Current, or Efficiency

The public articulated asset (**1.0.2**) uses a generic position drive (with speed/torque caps and an approximate static-hold brake) and does not simulate the full electrical current loop or gearbox friction, backlash, and efficiency losses.

- **Offline single-joint & arm closed-loop analysis:** Use this repository's desktop workbench and Python API ([Repository Home](README.md)), which support 5 complete closed-loop actuator models (including `eRob110-120 V6`) across position, velocity, and current modes.
- **High-fidelity payload simulation inside Isaac Sim:** ZeroErr maintains a single-axis load-trial extension (1.1.0, coupled to a single-model solver), and an updated Isaac Sim extension coupled to this repository's latest solver will be added once same-condition verification is complete. For payload-specific tracking or bench comparisons, please share your **actuator model, shaft orientation, total payload + fixture mass, center of mass, total inertia about the output shaft, target trajectory, and Isaac Sim version**: [Contact ZeroErr Support](https://zeroerr.cn/inquiry/).
