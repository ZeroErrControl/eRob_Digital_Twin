"""Interactive Isaac Sim extension for the open-source ZeroErr eRob Digital Twin."""
import math
from pathlib import Path
from queue import Empty

import carb
import omni.ext
import omni.kit.app
import omni.timeline
import omni.ui as ui
import omni.usd
from pxr import Sdf, Tf, Usd

from .model_clock import FS, ModelClock
from .model_scene import (
    DEFAULT_MODEL,
    MODE_LABELS,
    OUTPUT_OP,
    PREFIX,
    discover,
    find_gravity_scenes,
    gravity_profile,
    gravity_vector,
    pose,
    read_added_inertia,
    read_control_mode,
    read_input,
)
from .worker_client import Worker


class Extension(omni.ext.IExt):
    def on_startup(self, ext_id):
        app = omni.kit.app.get_app()
        ext_path = app.get_extension_manager().get_extension_path(ext_id)
        self.companion = Path(ext_path).resolve().parents[1]
        self.context = omni.usd.get_context()
        self.timeline = omni.timeline.get_timeline_interface()
        self.worker = self.root = self.stage = self.notice = None
        self.stage_id = None
        self.tick = 0
        self.was_stopped = True
        self.pending = None
        self.ready = self.failed = self.syncing = self.resetting = False
        self.gravity = None
        self.active_mode = None
        self.active_inertia = None
        self.dirty = True
        self.clock = ModelClock()
        self.previous_inputs = None
        self.status_text = ""
        self.fields = {}

        self.window = ui.Window("ZeroErr eRob Digital Twin", width=540, height=455)
        with self.window.frame:
            with ui.VStack(spacing=4):
                self.model_label = ui.Label(
                    f"Model: eRob110-120 V6 ({DEFAULT_MODEL}) · 20 kHz Closed-Loop Solver"
                )
                with ui.HStack():
                    ui.Label("Control mode (stop to change)")
                    self.mode_widget = ui.ComboBox(
                        0,
                        MODE_LABELS[1][0],
                        MODE_LABELS[2][0],
                        MODE_LABELS[3][0],
                        width=165,
                    )
                self.mode_model = self.mode_widget.model
                self.mode_model.add_item_changed_fn(
                    lambda m, _item: self._edit_mode(m.get_item_value_model().as_int + 1)
                )

                with ui.HStack():
                    self.target_label = ui.Label(MODE_LABELS[1][1])
                    target_field = ui.FloatField(precision=4, width=145).model
                self.fields["targetValue"] = target_field
                target_field.add_value_changed_fn(lambda m: self._edit("targetValue", m.as_float))

                for label, name in (
                    ("External resisting torque (Nm)", "externalLoadNm"),
                    ("Payload mass (kg)", "payloadMassKg"),
                ):
                    with ui.HStack():
                        ui.Label(label)
                        field = ui.FloatField(precision=4, width=145).model
                    self.fields[name] = field
                    field.add_value_changed_fn(lambda m, k=name: self._edit(k, m.as_float))

                ui.Label("Payload COM in rotating flange axes (m from shaft centre)")
                with ui.HStack():
                    for axis in "XYZ":
                        ui.Label(axis, width=20)
                        field = ui.FloatField(precision=4).model
                        self.fields[axis] = field
                        field.add_value_changed_fn(lambda m, k=axis: self._edit(k, m.as_float))

                inertia_tip = (
                    "Total added inertia of the fixture and payload about the output shaft, "
                    "including their offset from the axis. Mass and COM set gravity separately. "
                    "Stop playback to change inertia."
                )
                with ui.HStack():
                    ui.Label("Added inertia about output axis (kg·m²)", tooltip=inertia_tip)
                    self.inertia_widget = ui.FloatField(precision=6, width=145, tooltip=inertia_tip)
                self.fields["addedInertiaKgM2"] = self.inertia_widget.model
                self.inertia_widget.model.add_value_changed_fn(
                    lambda m: self._edit("addedInertiaKgM2", m.as_float)
                )

                self.estimate_button = ui.Button(
                    "Use point-mass estimate",
                    tooltip="Replaces total inertia with m × (X² + Y²). Ignores inertia about payload's own COM.",
                    clicked_fn=self._estimate_inertia,
                )
                ui.Label(
                    "Set control mode and inertia before Play. Point-mass estimate treats all mass at the COM.",
                    word_wrap=True,
                )
                self.status_label = ui.Label("Open the eRob110I V6 model.", word_wrap=True)
                self.readout = ui.Label("Model time 0.000 s", word_wrap=True)

        self.update_subscription = app.get_update_event_stream().create_subscription_to_pop(
            self._on_update, name="ZeroErr eRob Digital Twin live shaft"
        )

    def _status(self, text):
        if self.status_text != text:
            self.status_text = text
            self.status_label.text = text

    def _estimate_inertia(self):
        if not self.root or not self.timeline.is_stopped():
            return
        sample_time = Usd.TimeCode(self.timeline.get_current_time() * self.stage.GetTimeCodesPerSecond())
        try:
            _, _, mass, com = read_input(self.root, sample_time)
            inertia = mass * (com[0] * com[0] + com[1] * com[1])
            if not math.isfinite(inertia):
                raise ValueError("Point-mass estimate exceeds the numerical range.")
        except ValueError as exc:
            self._status(str(exc))
            return
        self._edit("addedInertiaKgM2", inertia)

    def _edit_mode(self, mode):
        if self.syncing or not self.root or not self.timeline.is_stopped():
            return
        if mode not in MODE_LABELS:
            return
        with Usd.EditContext(self.stage, self.stage.GetSessionLayer()):
            attr = self.root.GetAttribute(PREFIX + "controlMode")
            if not attr:
                attr = self.root.CreateAttribute(
                    PREFIX + "controlMode", Sdf.ValueTypeNames.Int, variability=Sdf.VariabilityUniform
                )
            attr.Set(int(mode))
        self.target_label.text = MODE_LABELS[mode][1]

    def _edit(self, name, value):
        if self.syncing or not self.root or not math.isfinite(value):
            return
        if name == "addedInertiaKgM2" and (not self.timeline.is_stopped() or value < 0):
            return
        if name in ("X", "Y", "Z"):
            com = self.root.GetAttribute(PREFIX + "payloadComM").Get()
            com["XYZ".index(name)] = value
            name, value = "payloadComM", com
        with Usd.EditContext(self.stage, self.stage.GetSessionLayer()):
            attr = self.root.GetAttribute(PREFIX + name)
            if not attr:
                vtype = Sdf.ValueTypeNames.Double3 if name == "payloadComM" else Sdf.ValueTypeNames.Double
                var = (
                    Sdf.VariabilityUniform
                    if name == "addedInertiaKgM2"
                    else Sdf.VariabilityVarying
                )
                attr = self.root.CreateAttribute(PREFIX + name, vtype, variability=var)
            attr.Set(value)

    def _sync(self, mode, target, manual, mass, com, inertia):
        self.syncing = True
        try:
            idx_model = self.mode_model.get_item_value_model()
            if idx_model.as_int != mode - 1:
                idx_model.set_value(mode - 1)
            self.target_label.text = MODE_LABELS[mode][1]
            for name, value in zip(
                ("targetValue", "externalLoadNm", "payloadMassKg", "X", "Y", "Z", "addedInertiaKgM2"),
                (target, manual, mass, *com, inertia),
            ):
                field = self.fields[name]
                if not math.isclose(field.as_float, value, rel_tol=1e-7, abs_tol=1e-9):
                    field.set_value(value)
        finally:
            self.syncing = False

    def _reset(self, reuse=False):
        if not reuse or self.failed or self.worker is None:
            self.resetting = False
            if self.worker:
                self.worker.close()
                self.worker = None
        elif self.ready:
            self.worker.send({"op": "reset"})
            self.resetting = True
        self.tick = 0
        self.pending = None
        self.active_mode = None
        self.active_inertia = None
        self.ready = self.failed = False
        self.clock = ModelClock()
        self.previous_inputs = None
        if self.root and self.root.GetChild("output").GetAttribute(OUTPUT_OP):
            pose(self.root, 0.0, 0.0, 0, 0.0)
        self.readout.text = (
            "Model time 0.000 s | Shaft 0 deg | Vel 0 deg/s | Encoder 0 deg | "
            "Gravity 0 Nm | Torque 0 Nm | Iq 0 A | Avg Eff 0.0%"
        )

    def _stage_changed(self, notice, stage):
        for path in notice.GetResyncedPaths():
            if path.IsPrimPath() or path.IsAbsoluteRootPath() or path.name == PREFIX + "model":
                self.dirty = True
                self.gravity = None
                return
        for path in notice.GetChangedInfoOnlyPaths():
            if path.IsAbsoluteRootPath() or path.name.startswith("physics:gravity"):
                self.gravity = None
            elif path.name == PREFIX + "model":
                self.dirty = True

    def _bind(self):
        current_stage_id = self.context.get_stage_id()
        if current_stage_id != self.stage_id or self.stage is None:
            if self.notice:
                self.notice.Revoke()
                self.notice = None
            self.root = None
            self._reset()
            self.stage = self.context.get_stage()
            self.stage_id = current_stage_id
            self.gravity = None
            self.dirty = True
            if self.stage:
                self.notice = Tf.Notice.Register(Usd.Notice.ObjectsChanged, self._stage_changed, self.stage)
        if self.stage and self.dirty:
            self.dirty = False
            matches = discover(self.stage)
            if len(matches) != 1:
                if self.root or self.worker:
                    self._reset()
                self.root = None
                self._status(
                    "Open or reference model/eRob110I_V6.usda."
                    if not matches
                    else "This controller supports one eRob Digital Twin assembly per stage. Remove the extra instance."
                )
            elif self.root != matches[0]:
                self._reset()
                self.root = matches[0]
                if self.stage.GetEndTimeCode() <= self.stage.GetStartTimeCode():
                    session = self.stage.GetSessionLayer()
                    start = self.stage.GetStartTimeCode()
                    session.startTimeCode = start
                    session.endTimeCode = start + 1440 * self.stage.GetTimeCodesPerSecond()
                self._reset()
            elif self.root and self.root.IsInstance():
                self._status("Disable Instanceable on the eRob reference to animate the output flange.")
        return self.root

    def _reply(self):
        try:
            msg = self.worker.events.get_nowait()
        except Empty:
            return
        if "error" in msg:
            raise RuntimeError(msg["error"])
        if self.resetting:
            if msg.get("reset") and msg.get("tick") == 0:
                self.resetting = False
                self.ready = True
            return
        if not self.ready:
            if not msg.get("ready") or msg.get("fs") != FS or msg.get("model") != DEFAULT_MODEL:
                raise RuntimeError("Unexpected handshake from eRob Digital Twin runtime.")
            pver = msg.get("parameter_version")
            ver_tag = f" · v{pver}" if isinstance(pver, int) else (f" · {pver}" if pver else "")
            self.model_label.text = (
                f"Model: eRob110-120 V6 ({DEFAULT_MODEL}{ver_tag}) · 20 kHz Closed-Loop Solver"
            )
            self.ready = True
            return
        if self.pending is None or msg.get("tick") != self.pending[0]:
            raise RuntimeError("Solver returned an unexpected model tick.")
        shaft = msg["physical_deg"]
        encoder = msg["encoder_deg"]
        vel = msg["velocity_deg_s"]
        total = msg["external_load_applied_nm"]
        trq = msg["transmitted_torque_nm"]
        iq = msg["iq_a"]
        eff = msg["efficiency_pct"]
        if not all(math.isfinite(n) for n in (shaft, encoder, vel, total, trq, iq, eff)):
            raise RuntimeError("Solver returned a non-finite response.")
        self.tick = msg["tick"]
        gravity = total - self.pending[1]
        mode_short = MODE_LABELS.get(msg.get("control_mode", 1), ("", "", "Pos"))[2]
        pose(self.root, shaft, encoder, self.tick, gravity, total, iq, vel, trq, eff)
        self.pending = None
        self.readout.text = (
            f"Time {self.tick / FS:.3f} s | {mode_short} | Shaft {shaft:.4f} deg | "
            f"Vel {vel:.2f} deg/s | Enc {encoder:.4f} deg | Grav {gravity:.3f} Nm | "
            f"Trq {trq:.3f} Nm | Iq {iq:.3f} A | Avg Eff {eff:.1f}%"
        )

    def _on_update(self, _event):
        try:
            if not self._bind():
                return
            stopped = self.timeline.is_stopped()
            if stopped and not self.was_stopped:
                self._reset(reuse=True)
            self.was_stopped = stopped
            if self.root.IsInstance():
                self._status("Disable Instanceable on the eRob reference to animate the output flange.")
                return
            if not self.root.GetChild("output").GetAttribute(OUTPUT_OP):
                self._status("The eRob asset is incomplete. Restore the USDC beside the wrapper.")
                return
            seconds = self.timeline.get_current_time()
            sample_time = Usd.TimeCode(seconds * self.stage.GetTimeCodesPerSecond())
            target, manual, mass, com = read_input(self.root, sample_time)
            self.mode_widget.enabled = stopped
            self.inertia_widget.enabled = stopped
            self.estimate_button.enabled = stopped

            if self.active_mode is None:
                mode = read_control_mode(self.root)
                if not stopped:
                    self.active_mode = mode
            else:
                mode = self.active_mode

            if self.active_inertia is None:
                inertia = read_added_inertia(self.root)
                if not stopped:
                    self.active_inertia = inertia
            else:
                inertia = self.active_inertia

            self._sync(mode, target, manual, mass, com, inertia)
            if self.failed:
                return
            if self.worker is None:
                self.worker = Worker(self.companion)
            if not self.ready:
                self._reply()
            if stopped:
                self.clock.anchor(seconds)
                self._status(
                    "Ready. Press Play to run ZeroErr eRob Digital Twin."
                    if self.ready
                    else "Preparing solver. Playback is ready when this message changes."
                )
                return
            if not self.timeline.is_playing():
                self._status("Paused. Play resumes from the displayed model time.")
                return
            if mass and any(com):
                if self.gravity is None:
                    self.gravity = find_gravity_scenes(self.stage)
                g = gravity_vector(self.stage, self.gravity, sample_time)
                amplitude, phase = gravity_profile(self.root, mass, com, g, sample_time)
            else:
                amplitude, phase = 0.0, 0.0
            inputs = (target, manual, amplitude, phase)
            self.clock.observe(seconds, self.previous_inputs if self.previous_inputs is not None else inputs)
            self.previous_inputs = inputs
            if not self.ready:
                self._status("Starting solver. The first run compiles Numba kernels.")
                return
            self._reply()
            if self.pending is None:
                request = self.clock.next(self.tick)
                if request:
                    steps, (target_at_tick, bias, amplitude, phase) = request
                    self.worker.send(
                        {
                            "op": "step",
                            "start_tick": self.tick,
                            "steps": steps,
                            "model_id": DEFAULT_MODEL,
                            "control_mode": self.active_mode,
                            "target_value": target_at_tick,
                            "external_load_nm": bias,
                            "amplitude_nm": amplitude,
                            "phase_rad": phase,
                            "added_inertia_kg_m2": self.active_inertia,
                        }
                    )
                    self.pending = (self.tick + steps, bias)
            lag = max(0, self.clock.due - self.tick) / FS
            self._status(
                f"Running ({MODE_LABELS[self.active_mode][0]})."
                if lag < 0.1
                else f"Solver catching up ({lag:.2f} s behind)."
            )
        except Exception as exc:
            if not self.failed:
                carb.log_error(f"[ZeroErr Twin] {exc}")
            if self.worker:
                self.worker.close()
                self.worker = None
            self.failed = True
            self._status(f"{exc}  Stop, correct the setup and press Play again.")

    def on_shutdown(self):
        self.update_subscription = None
        if self.notice:
            self.notice.Revoke()
        self._reset()
        self.fields.clear()
        self.window.destroy()
        self.window = self.root = self.stage = None
