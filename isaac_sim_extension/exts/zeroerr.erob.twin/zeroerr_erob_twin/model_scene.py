"""Map the ZeroErr eRob Digital Twin shaft, load, and telemetry conventions onto USD geometry."""
import math

from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics


PREFIX = "zeroerr:twin:"
DEFAULT_MODEL = "erob110_120_v6"
OUTPUT_OP = "xformOp:rotateZ:zeroerrTwin"
MODE_LABELS = {
    1: ("Position (deg)", "Target position (deg)", "Pos"),
    2: ("Velocity (deg/s)", "Target velocity (deg/s)", "Vel"),
    3: ("Current (A)", "Target current (A)", "Cur"),
}


def discover(stage):
    return [
        p
        for p in stage.Traverse()
        if p.GetAttribute(PREFIX + "model").Get() == DEFAULT_MODEL
    ]


def read_control_mode(root):
    attr = root.GetAttribute(PREFIX + "controlMode")
    val = attr.Get() if attr else 1
    if val is None:
        return 1
    mode = int(val)
    if mode not in MODE_LABELS:
        raise ValueError("Control mode must be 1 (Position), 2 (Velocity), or 3 (Current).")
    return mode


def read_input(root, time=Usd.TimeCode.Default()):
    def value(name, fallback=0.0):
        attr = root.GetAttribute(PREFIX + name)
        v = attr.Get(time) if attr else None
        return fallback if v is None else v

    target = value("targetValue", None)
    if target is None:
        target = value("targetDeg", 0.0)
    manual = value("externalLoadNm", 0.0)
    kg = value("payloadMassKg", 0.0)
    com = value("payloadComM", Gf.Vec3d(0, 0, 0))
    if not all(math.isfinite(n) for n in (target, manual, kg, *com)) or kg < 0:
        raise ValueError("Enter finite target/load values and a non-negative payload mass.")
    return float(target), float(manual), float(kg), com


def read_added_inertia(root):
    attr = root.GetAttribute(PREFIX + "addedInertiaKgM2")
    inertia = attr.Get() if attr else 0.0
    if inertia is None or not math.isfinite(inertia) or inertia < 0:
        raise ValueError("Added inertia about the output axis must be finite and non-negative (kg·m²).")
    return float(inertia)


def find_gravity_scenes(stage):
    return [UsdPhysics.Scene(p) for p in stage.Traverse() if p.IsA(UsdPhysics.Scene)]


def gravity_vector(stage, scenes=None, time=Usd.TimeCode.Default()):
    if scenes is None:
        scenes = find_gravity_scenes(stage)
    if len(scenes) > 1:
        raise ValueError("Static payload gravity needs one unambiguous PhysicsScene.")
    default_dir = Gf.Vec3d(0, -1, 0) if UsdGeom.GetStageUpAxis(stage) == "Y" else Gf.Vec3d(0, 0, -1)
    if not scenes:
        return default_dir * 9.81
    scene = scenes[0]
    direction = Gf.Vec3d(scene.GetGravityDirectionAttr().Get(time))
    magnitude = float(scene.GetGravityMagnitudeAttr().Get(time))
    if not all(math.isfinite(v) for v in direction) or math.isnan(magnitude):
        raise ValueError("Invalid gravity in the stage PhysicsScene.")
    direction = direction.GetNormalized() if direction.GetLength() else default_dir
    if magnitude == -math.inf:
        return direction * 9.81
    if not math.isfinite(magnitude) or magnitude < 0:
        raise ValueError("Invalid gravity magnitude in the stage PhysicsScene.")
    return direction * (magnitude * UsdGeom.GetStageMetersPerUnit(stage))


def gravity_profile(root, kg, com, gravity, time=Usd.TimeCode.Default()):
    """Derive exact sinusoidal shaft gravity torque from zero-angle mount, joint axis, and SI gravity."""
    if not kg or not any(com):
        return 0.0, 0.0
    cache = UsdGeom.XformCache(time)
    housing = root.GetChild("housing")
    joint = UsdPhysics.RevoluteJoint(root.GetChild("joints").GetChild("revolute_joint"))
    basis = {"X": (1, 0, 0), "Y": (0, 1, 0), "Z": (0, 0, 1)}[joint.GetAxisAttr().Get()]
    local_axis = Gf.Rotation(Gf.Quatd(joint.GetLocalRot0Attr().Get())).TransformDir(Gf.Vec3d(*basis))
    housing_xf = cache.GetLocalToWorldTransform(housing)
    shaft_axis = housing_xf.TransformDir(local_axis).GetNormalized()
    unit_axes = [housing_xf.TransformDir(Gf.Vec3d.Axis(i)) for i in range(3)]
    scales = [v.GetLength() for v in unit_axes]
    if min(scales) <= 0 or max(scales) - min(scales) > 1e-5 * max(scales):
        raise ValueError("Use a rigid or uniformly scaled mount for a payload.")
    axes = [v.GetNormalized() for v in unit_axes]
    if abs(Gf.Dot(Gf.Cross(axes[0], axes[1]), axes[2]) - 1) > 1e-5:
        raise ValueError("Use a rigid mount without shear or reflection for a payload.")
    arm_m = sum((axes[i] * com[i] for i in range(3)), Gf.Vec3d(0))

    def resistance(arm):
        return -Gf.Dot(shaft_axis, Gf.Cross(arm, gravity * kg))

    at_zero = resistance(arm_m)
    at_quarter_turn = resistance(Gf.Cross(shaft_axis, arm_m))
    amplitude = math.hypot(at_zero, at_quarter_turn)
    if amplitude <= 1e-14:
        return 0.0, 0.0
    return amplitude, math.atan2(at_zero, at_quarter_turn)


def pose(
    root,
    shaft,
    encoder,
    tick,
    gravity_nm,
    external_nm=0.0,
    iq_a=0.0,
    velocity_deg_s=0.0,
    transmitted_nm=0.0,
    efficiency_pct=0.0,
):
    stage = root.GetStage()
    with Usd.EditContext(stage, stage.GetSessionLayer()):
        # Neutral output frame is the published mesh frame; drive local Z is inverted relative to mesh.
        root.GetChild("output").GetAttribute(OUTPUT_OP).Set(-shaft)
        attrs = (
            ("shaftDeg", shaft, Sdf.ValueTypeNames.Double),
            ("encoderDeg", encoder, Sdf.ValueTypeNames.Double),
            ("velocityDegS", velocity_deg_s, Sdf.ValueTypeNames.Double),
            ("tick", int(tick), Sdf.ValueTypeNames.Int64),
            ("gravityLoadNm", gravity_nm, Sdf.ValueTypeNames.Double),
            ("appliedExternalLoadNm", external_nm, Sdf.ValueTypeNames.Double),
            ("transmittedTorqueNm", transmitted_nm, Sdf.ValueTypeNames.Double),
            ("iqA", iq_a, Sdf.ValueTypeNames.Double),
            ("efficiencyPct", efficiency_pct, Sdf.ValueTypeNames.Double),
        )
        for name, value, val_type in attrs:
            attr = root.GetAttribute(PREFIX + name)
            if not attr:
                attr = root.CreateAttribute(PREFIX + name, val_type)
            attr.Set(value)
