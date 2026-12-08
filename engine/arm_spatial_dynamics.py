"""CAD mounting convention and the six rotor/hub inertias used by the Newton assembly."""
import json
import os
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
os.environ.setdefault("NUMBA_CACHE_DIR", str(ROOT / ".cache" / "armnb"))
from numba import njit
from .zeroerr_plant import Robot


@njit(cache=True)
def _cross(a, b):
    return np.array((a[1]*b[2] - a[2]*b[1], a[2]*b[0] - a[0]*b[2], a[0]*b[1] - a[1]*b[0]))


@njit(cache=True)
def _rotation(a, angle):
    s, c = np.sin(angle), np.cos(angle)
    r = c*np.eye(3) + (1-c)*np.outer(a, a)
    x, y, z = s*a
    r[0, 1] -= z
    r[1, 0] += z
    r[0, 2] += y
    r[2, 0] -= y
    r[1, 2] -= x
    r[2, 1] += x
    return r


class ArmSpatial:
    """Group model-level rotor properties with the installed axes and CAD mount signs."""

    def __init__(self, payload_kg=5.0, *, include_tool_adapter=None, arm_calibration=None):
        self.robot = Robot(payload_kg, include_tool_adapter=include_tool_adapter)
        data = self.robot.data
        components = {comp["name"]: comp for comp in data["components"]}
        owners = [next(c for name, c in components.items() if name.startswith(f"J{i+1}_eRob"))
                  for i in range(6)]
        self.housing = np.array([int(c["link"][4:]) for c in owners])
        self.sign = np.array([-1. if link == i+1 else 1. for i, link in enumerate(self.housing)])
        parameters = {}
        for model in ("erob110_120", "erob70_100"):
            path = ROOT / "parameters/models" / (model + ".json")
            parameters[model] = json.loads(path.read_text(encoding="utf-8"))["parameters"]["phys"]
        selected = [parameters["erob110_120" if i < 3 else "erob70_100"] for i in range(6)]
        self.jr = np.array([v["Jm"] for v in selected])
        if arm_calibration is not None:
            axes = json.loads(Path(arm_calibration).read_text(encoding="utf8"))["joints"]
            self.jr *= [axes.get(f"J{i+1}", {}).get("rotor_inertia_scale", 1.) for i in range(6)]
        self.jl = np.array([v["Jl"] for v in selected])
        self.ratio = np.array([v["Nkin"] for v in selected])
        self.args = (self.sign, self.housing, self.robot.offset, self.robot.axes, self.robot.m,
                     self.robot.c, self.robot.I, self.jr, self.jl)
        self._model = None

