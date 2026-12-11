"""CANopen test jobs: read-only monitor, move-and-wait, point sequences, velocity runs,
parameter round trip, fault reset and multi-node jobs.

- Every job advances in one thread by SDO polling. Multi-axis jobs are not synchronised
  control; the measured host-side time differences are reported as they are.
- When a motion job errors, times out or is cancelled (Ctrl+C), the involved axes get a
  Halt, and halt_sent / stopped are reported separately (stopped only from SpdActual/Pos).
  On Ctrl+C the CLI prints that result and exits 1; the public API (move_to, stop_axes) logs it
  and then raises Interrupted (a KeyboardInterrupt with .result) to the caller.
- A job recording (--record-*) runs through the Halt and standstill confirmation as well.
- The normal end action is always given explicitly by the caller: --after stop|preserve.
- Positions are device counts, speeds count/s. Output-side angle <-> count conversion is
  the caller's job; this module contains no resolution, gear ratio or current constants.
"""
from __future__ import annotations

import argparse
import csv
import functools
import inspect
import json
import math
import re
import time
from collections import deque
from pathlib import Path

import can
import canopen
from canopen.sdo.exceptions import SdoCommunicationError

import zeroerr_canopen as co

PP_MODE, PV_MODE = 1, 3
ZEROERR_VENDOR_ID = 0x5A65726F
MONITOR_SOURCES = "Statusword,ErrorCode,ModeDisplay,Pos,SpdActual"
IDENTITY_REFS = ("DeviceType", "VendorId", "ProductCode", "RevisionNumber", "ErrorRegister")
STATE_REFS = ("Statusword", "ErrorCode", "ModeDisplay", "Pos", "SpdActual")
SINGLE_ACTIONS = ("move-wait", "sequence", "velocity-run", "param-roundtrip")
MULTI_ACTIONS = ("identity", "stop-all", "disable-all", "axis-move", "queue", "multi-move", "capture-many")
ACTIONS = ("monitor",) + SINGLE_ACTIONS + MULTI_ACTIONS
POINT_JOBS = ("move-wait", "sequence", "axis-move", "queue", "multi-move")
JSON_OUTPUT_JOBS = POINT_JOBS + ("velocity-run",)
# Objects a parameter round trip must never touch: motion targets / control objects.
# 0x1000-0x1FFF (communication area: PDO, store/restore, heartbeat ...) is refused as a whole.
CONTROL_OBJECTS = {0x6040: "Controlword", 0x6060: "OperationMode", 0x607A: "TargetPosition",
                   0x60FF: "Speed", 0x6071: "TargetTorque", 0x60B0: "Position offset",
                   0x60B1: "Velocity offset", 0x60B2: "Torque offset", 0x60C1: "Interpolation data"}
FIRMWARE_NOTE = ("设备名称、硬件版本、固件版本分别尝试实读0x1008/0x1009/0x100A；"
                 "是否支持以实际应答为准。0x1018:3仍独立记录为RevisionNumber，不代替固件版本。")
MODEL_NOTE = "完整型号未确认；ProductCode 需厂家映射，不使用 EDS 默认值或历史标签代填"
NOT_SYNC_NOTE = "各轴设定点经 SDO 依次下发、单线程轮询推进，不是同步控制；时间差为主机侧实测值"
POINT_HELP = ("可重复，按顺序执行。格式 目标[:abs|rel|q0][:停留秒]：目标为整数 count，或 q0 / q0+N / q0-N"
              "（q0=作业开始时该轴位置，属绝对目标）；N:q0 与 q0+N 相同（与 EtherCAT 写法一致）；"
              "abs=绝对（默认），rel=相对本段起点；停留秒默认 0。负数目标写成 --point=-3000:rel 或 --point=-3000:q0")
POINT_METAVAR = "目标[:abs|rel|q0][:停留秒]"
POINT_FORMS = "q0 相对点位写 q0+N 或 N:q0（如 q0+4369 与 4369:q0 相同）"
_OD = None


def public_od():
    global _OD
    if _OD is None:
        _OD = canopen.import_od(str(co.EDS))
    return _OD


class JobFailure(RuntimeError):
    """A job criterion failed. kind: timeout/fault/disabled/position_guard/...; can_id: node at fault."""

    def __init__(self, kind, message, can_id=None, details=None):
        super().__init__(message)
        self.kind, self.can_id, self.details = kind, can_id, details or {}


class Interrupted(KeyboardInterrupt):
    """Ctrl+C on a public API call (move_to, stop_axes), raised to the caller only after the Halt and
    its standstill confirmation ran and the call was written to session.api_log; .result is the full
    result (halt_sent / stopped). Same idea as ethercat_runtime.Interrupted."""

    def __init__(self, result):
        super().__init__("已中断（Ctrl+C）：已先对相关节点发 Halt 并做停稳确认，halt_sent / stopped 见 .result")
        self.result = result


def drive_state(statusword):
    if statusword is None:
        return None
    for mask, value, name in ((0x4F, 0x08, "fault"), (0x4F, 0x0F, "fault_reaction_active"),
                              (0x4F, 0x00, "not_ready_to_switch_on"), (0x4F, 0x40, "switch_on_disabled"),
                              (0x6F, 0x21, "ready_to_switch_on"), (0x6F, 0x23, "switched_on"),
                              (0x6F, 0x27, "operation_enabled"), (0x6F, 0x07, "quick_stop_active")):
        if statusword & mask == value:
            return name
    return "unknown"


def with_elapsed(event, origin):
    return dict(event, elapsed_s=event["monotonic_s"] - origin) if event else event


def timed(command, origin, value=None):
    """A written command with SDO request-sent and confirmation host times."""
    return {"object": command.get("object"), "value": value,
            "sent": with_elapsed(command["sent"], origin),
            "acknowledged": with_elapsed(command["acknowledged"], origin)}


# ---------------------------------------------------------------- argument parsing
def node_list(text):
    if not text:
        raise ValueError("需要 --can-ids，如 1,2,3")
    try:
        return co.candidates(str(text))
    except ValueError as exc:
        raise ValueError(f"--can-ids 格式如 1,2,3 或 1-4，范围 1–127（{exc}）") from None


def unique_refs(refs):
    od, seen, result = public_od(), set(), []
    for ref in refs:
        key = co.object_key(co.resolve(od, ref))
        if key not in seen:
            seen.add(key)
            result.append(ref)
    return result


def split_refs(text):
    refs = [v.strip() for v in str(text or "").split(",") if v.strip()]
    if not refs:
        raise ValueError("字段列表为空")
    od = public_od()
    objects = [co.resolve(od, ref) for ref in refs]
    if len({co.object_key(o) for o in objects}) != len(objects):
        raise ValueError("字段列表含重复对象")
    for ref, obj in zip(refs, objects):
        if "r" not in obj.access_type:
            raise ValueError(f"{ref} 不可读")
    return refs


def parse_point(text):
    parts = str(text).strip().split(":")
    if not 1 <= len(parts) <= 3 or not parts[0].strip():
        raise ValueError(f"点位格式为 目标[:abs|rel|q0][:停留秒]，{POINT_FORMS}；收到 {text!r}")
    raw = parts[0].strip().lower()
    mode = parts[1].strip().lower() if len(parts) > 1 and parts[1].strip() else None
    if mode not in (None, "abs", "rel", "q0"):
        raise ValueError(f"点位方式只能是 abs、rel 或 q0，{POINT_FORMS}；收到 {text!r}")
    try:
        dwell = float(parts[2]) if len(parts) > 2 and parts[2].strip() else 0.0
    except ValueError:
        raise ValueError(f"停留秒需为数字，收到 {text!r}") from None
    if not math.isfinite(dwell) or dwell < 0:
        raise ValueError(f"停留秒需为非负有限数，收到 {text!r}")
    match = re.fullmatch(r"q0(?:([+-])(\d+))?", raw)
    if match:
        if mode in ("rel", "q0"):
            raise ValueError(f"q0 点位是相对作业起点的绝对目标，不能再加 {mode}，{POINT_FORMS}：{text!r}")
        offset = int(match[2] or 0) * (-1 if match[1] == "-" else 1)
        return {"spec": str(text), "kind": "q0", "offset": offset, "relative": False, "dwell_s": dwell}
    if not re.fullmatch(r"[+-]?\d+", raw):
        raise ValueError(f"点位目标需为整数 count、q0 或 q0±N，{POINT_FORMS}；收到 {text!r}")
    if mode == "q0":  # EtherCAT spelling N:q0 == q0+N
        return {"spec": str(text), "kind": "q0", "offset": int(raw), "relative": False, "dwell_s": dwell}
    return {"spec": str(text), "kind": "rel" if mode == "rel" else "abs", "value": int(raw),
            "relative": mode == "rel", "dwell_s": dwell}


def parse_plan(items):
    plans = {}
    for item in items or []:
        node, sep, rest = str(item).partition("=")
        if not sep or not node.strip().isdigit():
            raise ValueError(f"--plan 格式为 节点=点位,点位,…，收到 {item!r}")
        can_id = int(node)
        if not 1 <= can_id <= 127 or can_id in plans:
            raise ValueError(f"--plan 节点需为 1–127 且不重复：{item!r}")
        plans[can_id] = [parse_point(p) for p in rest.split(",") if p.strip()]
        if not plans[can_id]:
            raise ValueError(f"--plan 节点 {can_id} 没有点位")
    return plans


def parse_labels(text, ids):
    labels = {}
    for part in str(text or "").split(","):
        if not part.strip():
            continue
        node, sep, label = part.partition("=")
        if not sep or not node.strip().isdigit() or not label.strip():
            raise ValueError(f"--labels 格式为 节点=实物标签,…，收到 {part!r}")
        if int(node) not in ids:
            raise ValueError(f"--labels 中节点 {node} 不在 --can-ids 内")
        labels[int(node)] = label.strip()
    return labels


def speed_tolerance(args, session=None):
    """--stop-speed-tolerance of the command; the public API takes it from the session's connect options."""
    speed = getattr(args, "stop_speed_tolerance", None)
    if speed is None:
        speed = getattr(getattr(session, "args", None), "stop_speed_tolerance", None)
    return co.STOP_SPEED_TOLERANCE if speed is None else speed


def check_speed_tolerance(args, session=None):
    """Position jobs (profile speed; arrival hold and standstill share the tolerance) and velocity-run: the
    tolerance must be below |--speed|, refused before any command (release_wf_last-1)."""
    co.check_speed_threshold(speed_tolerance(args, session), args.speed)


def wait_criteria(args, session=None):
    """Arrival rule. The speed limit of the stable hold is the standstill speed tolerance (--stop-speed-tolerance,
    its existing tool-policy default; the public API takes it from the session's connect options), so arrival and
    standstill use one speed criterion in both protocols (2026-10-22 release review)."""
    window, seconds, timeout = args.position_window, args.stable_seconds, args.wait_timeout
    tolerance = window if args.stable_tolerance is None else args.stable_tolerance
    speed = speed_tolerance(args, session)
    if window < 0 or tolerance < 0:
        raise ValueError("--position-window 与 --stable-tolerance 不能为负")
    if not math.isfinite(seconds) or seconds < 0:
        raise ValueError("--stable-seconds 需为非负有限数")
    if not math.isfinite(timeout) or timeout <= 0:
        raise ValueError("--wait-timeout 需为正的有限秒数")
    if not math.isfinite(speed) or speed < 0:
        raise ValueError("--stop-speed-tolerance 需为非负有限数")
    return {"position_window_count": window, "stable_tolerance_count": tolerance,
            "stable_seconds": seconds, "timeout_s": timeout, "speed_tolerance_count_s": speed,
            "rule": "|Pos−目标| ≤ 窗口，且连续 stable_seconds 秒位置极差 ≤ 稳定阈值、每次读数 |SpdActual| ≤ "
                    "--stop-speed-tolerance（与停稳确认同一速度阈值）；超时未到位即失败"}


def point_plans(args, ids):
    action = args.action
    if action == "move-wait":
        return {args.can_id: [parse_point(f"{args.target}:{'rel' if args.relative else 'abs'}")]}
    if action == "sequence":
        return {args.can_id: [parse_point(p) for p in args.point]}
    if action == "axis-move":
        return {args.axis: [parse_point(p) for p in args.point]}
    points = [parse_point(p) for p in (args.point or [])]
    plans = parse_plan(args.plan)
    if points and plans:
        raise ValueError("--point（各轴相同点位）与 --plan（逐轴点位）二选一")
    if not points and not plans:
        raise ValueError("需要 --point，或逐轴 --plan 节点=点位,…")
    if plans:
        if set(plans) != set(ids):
            raise ValueError("--plan 的节点必须与 --can-ids 完全一致")
        return {can_id: plans[can_id] for can_id in ids}
    return {can_id: [dict(p) for p in points] for can_id in ids}


def free_path(path):
    if path and Path(path).exists():
        raise ValueError(f"输出文件已存在，不覆盖：{path}")


def param_target(od, ref, value):
    obj = co.resolve(od, ref)
    if obj.index < 0x2000:
        raise ValueError(f"{co.object_key(obj)} 属通讯参数区（含 PDO、保存/恢复），不做往返")
    if obj.index in CONTROL_OBJECTS:
        raise ValueError(f"{CONTROL_OBJECTS[obj.index]}（{co.object_key(obj)}）是控制/运动目标对象，拒绝往返")
    co.check_value(obj, value)  # read-only object or outside the public EDS range -> refused
    return obj


# ---------------------------------------------------------------- arrival and movers
class Arrival:
    """|Pos-target| <= window, and over the last S seconds the position spread <= tolerance and, when the
    criteria carry speed_tolerance_count_s (every job does), every read |SpdActual| <= that tolerance: an axis
    still passing through a wide window is not "arrived" (same rule as EtherCAT)."""

    def __init__(self, target, criteria):
        self.target, self.criteria = target, criteria
        self.history = deque()
        self.window_since = None
        self.spread = self.max_speed = None

    def update(self, now, position, speed=None):
        seconds = self.criteria["stable_seconds"]
        limit = self.criteria.get("speed_tolerance_count_s")
        self.history.append((now, position, speed))
        # Keep the newest sample at or before now-S so the spread covers the whole S seconds.
        while len(self.history) >= 2 and self.history[1][0] <= now - seconds:
            self.history.popleft()
        if abs(position - self.target) > self.criteria["position_window_count"]:
            self.window_since = None
            return False
        if self.window_since is None:
            self.window_since = now
        values = [p for _, p, _ in self.history]
        self.spread = max(values) - min(values)
        speeds = [v for _, _, v in self.history]
        self.max_speed = None if any(v is None for v in speeds) else max(abs(v) for v in speeds)
        if limit is not None and (self.max_speed is None or self.max_speed > limit):
            return False
        return (now - self.window_since >= seconds and self.history[0][0] >= self.window_since
                and self.spread <= self.criteria["stable_tolerance_count"])


def axis_health(session, can_id, phase="axis_health"):
    """Read all current alarm fields and require Operation enabled for a running axis."""
    with session.focus(can_id), session.phase(phase):
        try:
            values = session.fault_check()
        except co.DriveAlarmError as exc:
            raise JobFailure("fault", f"节点 {can_id} {exc}", can_id, exc.details) from exc
        status = values["Statusword"]
        if status & 0x6F != 0x27:
            raise JobFailure("disabled", f"节点 {can_id} 已退出 Operation enabled（状态字 0x{status:04X}）", can_id)
    return status


def target_for(point, q0, current, can_id):
    if point["kind"] == "q0":
        target = q0 + point["offset"]
    elif point["relative"]:
        target = current + point["value"]
    else:
        target = point["value"]
    if not -2 ** 31 <= target < 2 ** 31:
        raise JobFailure("target_range", f"目标 {target} 超出 TargetPosition int32 范围", can_id)
    return target


# 2026-11-04 (V2.1.0-rc4): on 10-29 an eRob joint acknowledged a PP set-point (bit12 high, then low after bit4
# was cleared) while 0x6062 stayed at the previous target and the joint never moved; with the discrete handshake
# (bit5=0) bit12 stayed high after positioning, so the next segment could not be sent at all. Jobs therefore use
# the immediate handshake (manual V1.10 §5.6.1) and confirm that each segment really starts: 0x6062 (position
# demand) moves from its value before the set-point towards the target, or Pos moves towards the target by more
# than max(stable tolerance, START_POSITION_FLOOR). No start within PP_START_CHECK_S of the acknowledgement ->
# the same absolute target is sent again, at most PP_MAX_RETRIGGERS times, only while at least PP_START_CHECK_S of
# the original segment timeout is left and the axis is still outside the position window; the bit4 edge of a
# resend is never raised after that deadline, and an axis found in Halt (or no longer commanded to operate) is
# never resent, so a resend can never clear a Halt. The resend adds no failure deadline: a segment fails at its
# original timeout ("pp_not_started" when it never started), or at once when the resend itself fails (same as a
# failed first handshake); run_job then Halts every axis. Never a disable/re-enable, never a repeated segment.
PP_START_CHECK_S = 1.0
PP_MAX_RETRIGGERS = 2
START_POSITION_FLOOR = 20  # count; above the 3-7 count standstill jitter recorded on 10-29 and 11-04
DEMAND_REF = "0x6062:0"
START_CHECK_RULE = (f"每段设定点确认后核对轨迹已启动：0x6062 内部规划位置从发送前的值朝目标方向变化，或实际位置朝目标前进超过"
                    f"max(稳定阈值, {START_POSITION_FLOOR} count)；{PP_START_CHECK_S:g} 秒内未启动则按同一绝对目标补发，"
                    f"最多 {PP_MAX_RETRIGGERS} 次，且只在离原段超时还剩至少 {PP_START_CHECK_S:g} 秒、轴仍在到位窗口外时；"
                    "补发的 bit4 上升沿不会晚于原段期限，轴处于 Halt 或控制字已变时不补发（不会清除 Halt）。"
                    "补发不新增失败期限：仍按原段超时判失败（从未启动记 pp_not_started）；补发握手本身失败则当场判 pp_not_started；"
                    "失败时对全部轴 Halt。不去使能、不重跑已完成的段")


def read_demand(session):
    """0x6062 position demand (count) of the focused node; None when the drive refuses the object."""
    try:
        return session.read(DEMAND_REF)
    except co.SdoAbortedError:
        return None


class Mover:
    """One axis: immediate PP set-point handshake -> start confirmation -> arrival criterion -> dwell -> next point."""

    def __init__(self, session, can_id, points, rounds, criteria, origin):
        self.session, self.can_id, self.points, self.criteria = session, can_id, points, criteria
        self.rounds, self.round, self.index = rounds, 1, 0
        self.origin = origin
        self.q0 = self.profile = None
        self.phase = "pending"
        self.segments, self.segment, self.arrival = [], None, None
        self.t_command = self.arrived_at = None
        self.start = None

    @property
    def done(self):
        return self.phase == "done"

    def rearm(self, round_number):
        self.round = self.rounds = round_number
        self.index, self.phase = 0, "pending"

    def start_segment(self):
        session, point = self.session, self.points[self.index]
        axis_health(session, self.can_id, "segment_precheck")
        window = self.criteria["position_window_count"]
        previous_target = self.segments[-1]["target"] if self.segments else None
        with session.focus(self.can_id), session.phase("segment_start"):
            current = session.read("Pos")
            target = target_for(point, self.q0, current, self.can_id)
            required = abs(target - current) > window  # a move inside the window cannot be told apart
            segment = {"can_id": self.can_id, "round": self.round, "index": self.index + 1,
                       "point": point["spec"],
                       "mode": {"q0": "absolute_q0", "rel": "relative", "abs": "absolute"}[point["kind"]],
                       "start_position": current, "target": target, "dwell_s": point["dwell_s"],
                       "result": "running", "pp_retriggers": []}
            self.segments.append(segment)
            self.segment = segment
            demand = read_demand(session) if required else None
            command = session.pp_setpoint(target, window)
            self.command = command
            segment["pp_preparation"] = command["preparation"]
            segment["pp_update_mode"] = command["update_mode"]
        segment["setpoint_sent"] = with_elapsed(command["setpoint_sent"], self.origin)
        segment["setpoint_acknowledged"] = with_elapsed(command["setpoint_acknowledged"], self.origin)
        segment["pp_handshake_complete"] = with_elapsed(command["handshake_complete"], self.origin)
        self.t_command = command["setpoint_sent"]["monotonic_s"]
        self.arrival = Arrival(target, self.criteria)
        self.start = {"confirmed": not required, "position": current, "demand": demand,
                      "direction": 1 if target >= current else -1,
                      "accepted_at": command["setpoint_acknowledged"]["monotonic_s"]}
        # previous_target is diagnostic only: at rest 0x6062 normally equals the axis's last target.
        segment["start_check"] = {"required": required, "position_before": current, "demand_before": demand,
                                  "previous_target": previous_target,
                                  "signal": None if required else "not_required"}
        self.phase = "moving"

    def started(self, position, demand):
        """Which signal shows the accepted set-point is being executed (progress towards the target), or None."""
        direction = self.start["direction"]
        if demand is not None and self.start["demand"] is not None and (demand - self.start["demand"]) * direction > 0:
            return "demand"
        tolerance = self.criteria.get("stable_tolerance_count", self.criteria["position_window_count"])
        if (position - self.start["position"]) * direction > max(tolerance, START_POSITION_FLOOR):
            return "position"
        return None

    def confirm_start(self, signal, position, demand):
        self.start["confirmed"] = True
        at = co.stamp()
        self.segment["start_check"].update(signal=signal, confirmed=with_elapsed(at, self.origin),
                                           confirmed_after_setpoint_s=at["monotonic_s"] - self.t_command,
                                           position_at_confirm=position, demand_at_confirm=demand)

    def retrigger(self, position, demand, status):
        """Acknowledged but not started: send the same absolute target again. The caller bounds count and time;
        a Halt (or a controlword no longer commanding operation) is never overwritten, and any resend failure
        ends the job as pp_not_started."""
        session, segment = self.session, self.segment
        attempts = segment["pp_retriggers"]
        at = co.stamp()
        attempt = {"attempt": len(attempts) + 1, "detected": with_elapsed(at, self.origin),
                   "since_setpoint_s": at["monotonic_s"] - self.t_command,
                   "since_accepted_s": at["monotonic_s"] - self.start["accepted_at"],
                   "position": position, "demand": demand, "statusword": status}
        attempts.append(attempt)  # recorded before the send, so a failed resend still shows up
        where = f"节点 {self.can_id} 第 {segment['round']} 轮第 {segment['index']} 段"
        try:
            with session.focus(self.can_id), session.phase("pp_retrigger"):
                control = session.read("Controlword")
                attempt["controlword_before"] = control
                if control & 0x100 or control & 0x0F != 0x0F:
                    raise JobFailure("halted" if control & 0x100 else "control_changed",
                                     f"{where}等待轨迹启动时控制字为 0x{control:04X}（Halt 或已不是运行命令，并非本作业写入）；"
                                     "不补发，也不改写控制字", self.can_id,
                                     {"target": segment["target"], "position": position, "controlword": control})
                command = session.pp_setpoint(segment["target"], self.criteria["position_window_count"],
                                              deadline=self.t_command + self.criteria["timeout_s"])
        except JobFailure:
            raise
        except Exception as exc:
            attempt["error"] = co.error_details(exc, session)
            raise JobFailure("pp_not_started", f"{where}轨迹未启动；按同一目标补发时失败：{type(exc).__name__}: {exc}",
                             self.can_id, {"target": segment["target"], "position": position, "demand": demand,
                                           "statusword": status, "retriggers": len(attempts),
                                           "resend_error": attempt["error"]}) from exc
        attempt.update(preparation=command["preparation"],
                       setpoint_sent=with_elapsed(command["setpoint_sent"], self.origin),
                       setpoint_acknowledged=with_elapsed(command["setpoint_acknowledged"], self.origin),
                       handshake_complete=with_elapsed(command["handshake_complete"], self.origin),
                       handshake_controlwords=command["handshake_controlwords"])
        self.command = command
        self.start["accepted_at"] = command["setpoint_acknowledged"]["monotonic_s"]

    def step(self):
        session, segment = self.session, self.segment
        status = axis_health(session, self.can_id, "move_wait")
        checking = self.phase == "moving" and not self.start["confirmed"]
        with session.focus(self.can_id), session.phase("move_wait"):
            position = session.read("Pos")
            speed = session.read("SpdActual") if self.phase == "moving" else None
            demand = read_demand(session) if checking and self.start["demand"] is not None else None
        now = time.perf_counter()
        if checking:
            signal = self.started(position, demand)
            if signal:
                self.confirm_start(signal, position, demand)
            elif (len(segment["pp_retriggers"]) < PP_MAX_RETRIGGERS
                  and now - self.start["accepted_at"] >= PP_START_CHECK_S
                  and self.criteria["timeout_s"] - (now - self.t_command) >= PP_START_CHECK_S
                  and abs(position - segment["target"]) > self.criteria["position_window_count"]):
                self.retrigger(position, demand, status)
                return
        segment["position"] = position
        error = abs(position - segment["target"])
        arrived = self.arrival.update(now, position, speed) if self.phase == "moving" else False
        if self.phase == "moving":
            # An SDO read may cross the original deadline; check before accepting success.
            if now - self.t_command > self.criteria["timeout_s"]:
                session.cancel_pp_handoff(self.can_id, "segment_timeout")
                if not self.start["confirmed"]:
                    raise JobFailure("pp_not_started",
                                     f"节点 {self.can_id} 第 {segment['round']} 轮第 {segment['index']} 段 "
                                     f"{self.criteria['timeout_s']} s 内轨迹始终没有启动：设定点已被确认，但 0x6062 内部规划位置"
                                     f"和实际位置都没有朝目标前进；期间按同一目标补发 {len(segment['pp_retriggers'])} 次",
                                     self.can_id, {"target": segment["target"], "position": position, "demand": demand,
                                                   "demand_before": self.start["demand"], "statusword": status,
                                                   "retriggers": len(segment["pp_retriggers"])})
                raise JobFailure("timeout", f"节点 {self.can_id} 第 {segment['round']} 轮第 {segment['index']} 段 "
                                 f"{self.criteria['timeout_s']} s 内未到位：位置 {position}，目标 {segment['target']}",
                                 self.can_id, {"position": position, "target": segment["target"]})
            if not arrived:
                return
            segment.update(arrival_s=now - self.t_command, arrived_elapsed_s=now - self.origin,
                           actual_at_arrival=position, error_at_arrival=position - segment["target"],
                           stable_spread_at_arrival=self.arrival.spread, statusword_at_arrival=status,
                           max_abs_speed_in_hold=self.arrival.max_speed,
                           target_reached_bit=bool(status & 0x400), max_abs_error_after_arrival=error)
            self.phase, self.arrived_at = "dwell", now
        segment["max_abs_error_after_arrival"] = max(segment["max_abs_error_after_arrival"], error)
        if now - self.arrived_at >= segment["dwell_s"]:
            segment.update(dwell_actual_s=now - self.arrived_at, end_position=position, result="ok",
                           ended_elapsed_s=now - self.origin)
            self.advance()

    def advance(self):
        self.index += 1
        if self.index < len(self.points):
            self.phase = "pending"
            return
        self.index = 0
        if self.round >= self.rounds:
            self.phase = "done"
            return
        self.round += 1
        self.phase = "pending"

    def summary(self, rounds):
        done = [s for s in self.segments if s["result"] == "ok"]
        errors = [s["max_abs_error_after_arrival"] for s in self.segments
                  if s.get("max_abs_error_after_arrival") is not None]
        arrivals = [s["arrival_s"] for s in self.segments if s.get("arrival_s") is not None]
        per_round = {}
        for segment in done:
            per_round[segment["round"]] = per_round.get(segment["round"], 0) + 1
        return {"can_id": self.can_id, "q0": self.q0, "profile": self.profile,
                "completed_segments": len(done), "total_segments": len(self.points) * rounds,
                "completed_rounds": sum(n == len(self.points) for n in per_round.values()),
                "max_abs_position_error": max(errors) if errors else None,
                "max_arrival_s": max(arrivals) if arrivals else None,
                "pp_retriggers": sum(len(s.get("pp_retriggers", ())) for s in self.segments),
                "segments": self.segments}


class Observer:
    """Non-target axes: position reads only, never a write; a change over tolerance fails the job."""

    def __init__(self, session, ids, tolerance):
        self.session, self.ids, self.tolerance = session, list(ids), tolerance
        self.rows = {}

    def read(self, can_id):
        try:
            with self.session.focus(can_id), self.session.phase("observe_axis"):
                return self.session.read("Pos")
        except can.CanError:
            raise
        except Exception as exc:
            raise JobFailure("observer_read", f"旁观轴 {can_id} 读取位置失败：{type(exc).__name__}: {exc}",
                             can_id, co.error_details(exc, self.session)) from exc

    def start(self):
        for can_id in self.ids:
            position = self.read(can_id)
            self.rows[can_id] = {"can_id": can_id, "start_position": position, "last_position": position,
                                 "max_abs_change": 0, "samples": 1}

    def poll(self):
        for can_id in self.ids:
            position = self.read(can_id)
            row = self.rows[can_id]
            change = position - row["start_position"]
            row.update(last_position=position, max_abs_change=max(row["max_abs_change"], abs(change)),
                       samples=row["samples"] + 1)
            if abs(change) > self.tolerance:
                raise JobFailure("other_axis_moved", f"非目标轴 {can_id} 位置变化 {change} count，超过阈值 "
                                 f"{self.tolerance} count", can_id, {"position": position,
                                                                     "start_position": row["start_position"]})

    def report(self):
        return [dict(row, tolerance_count=self.tolerance, within_tolerance=row["max_abs_change"] <= self.tolerance)
                for row in self.rows.values()]


class Recorder:
    """Polls fields per node; each value carries host time (monotonic + wall). No interpolation,
    no filling of missed slots, no alignment across nodes or fields."""
    COLUMNS = ["can_id", "name", "object", "value", "elapsed_s", "monotonic_s", "wall_time_s", "read_duration_s"]

    def __init__(self, session, ids, refs, interval_ms, path=None, strict=True):
        self.session, self.ids, self.refs, self.strict = session, list(ids), list(refs), strict
        self.interval = interval_ms / 1000
        od = public_od()
        self.keys = {ref: co.object_key(co.resolve(od, ref)) for ref in self.refs}
        self.series = {(can_id, ref): [] for can_id in self.ids for ref in self.refs}
        self.lost, self.due = {}, {}
        self.path = Path(path).resolve() if path else None
        self.handle = self.writer = None
        self.origin = self.wall_origin = None
        self.stopping, self.stop_phase_error = False, None

    def begin(self):
        self.origin = time.perf_counter()
        self.wall_origin = time.time()
        self.due = {can_id: self.origin for can_id in self.ids}
        if self.path:
            self.path.parent.mkdir(parents=True, exist_ok=True)
            self.handle = self.path.open("x", newline="", encoding="utf-8-sig")
            self.writer = csv.DictWriter(self.handle, fieldnames=self.COLUMNS)
            self.writer.writeheader()

    def next_due(self):
        live = [due for can_id, due in self.due.items() if can_id not in self.lost]
        return min(live) if live else None

    def poll(self):
        if self.origin is None:
            return
        for can_id in self.ids:
            now = time.perf_counter()
            if can_id in self.lost or now < self.due[can_id]:
                continue
            self.due[can_id] += self.interval
            if self.due[can_id] <= now:  # Behind schedule: skip missed slots, never catch up in a burst.
                self.due[can_id] = now + self.interval
            self.read_node(can_id)

    def stop_phase_poll(self):
        """Keep recording during the Halt and the standstill confirmation (run_job's stop phase).
        A failed read there only ends recording of that node (lost_nodes) and never interrupts the
        Halt or its confirmation; a bus error ends stop-phase recording (stop_phase_error)."""
        if self.origin is None or self.stop_phase_error is not None:
            return
        strict, self.strict, self.stopping = self.strict, False, True
        try:
            self.poll()
        except Exception as exc:
            self.stop_phase_error = co.error_details(exc, self.session)
        finally:
            self.strict = strict

    def read_node(self, can_id):
        with self.session.focus(can_id):
            for ref in self.refs:
                begin = time.perf_counter()
                try:
                    with self.session.phase("record"):
                        value = self.session.read(ref)
                except can.CanError:
                    raise
                except Exception as exc:
                    detail = {"ref": ref, "elapsed_s": begin - self.origin, **co.error_details(exc, self.session)}
                    detail["can_id"] = can_id
                    if self.stopping:
                        detail["recording_phase"] = "halt_and_confirm"
                    if self.strict:
                        raise JobFailure("record_read", f"节点 {can_id} 读取 {ref} 失败：{type(exc).__name__}: {exc}",
                                         can_id, detail) from exc
                    self.lost[can_id] = detail
                    return
                end, wall = time.perf_counter(), time.time()
                self.series[(can_id, ref)].append((end - self.origin, value, end - begin))
                if self.writer:
                    self.writer.writerow({"can_id": can_id, "name": ref, "object": self.keys[ref], "value": value,
                                          "elapsed_s": end - self.origin, "monotonic_s": end, "wall_time_s": wall,
                                          "read_duration_s": end - begin})

    def finish(self, window_s=None):
        if self.handle:
            handle, self.handle = self.handle, None
            handle.close()  # a flush/close failure is handled by run_job's finalizer protection
        if self.origin is None:
            return {"recorded": False}
        span = window_s if window_s is not None else time.perf_counter() - self.origin
        channels = []
        for (can_id, ref), rows in self.series.items():
            stamps = [row[0] for row in rows]
            durations = [row[2] for row in rows]
            gaps = [b - a for a, b in zip(stamps, stamps[1:])]
            hz = (len(stamps) - 1) / (stamps[-1] - stamps[0]) if len(stamps) > 1 and stamps[-1] > stamps[0] else None
            edges = [stamps[0], max(0.0, span - stamps[-1])] if stamps else [span]
            channels.append({"can_id": can_id, "name": ref, "object": self.keys[ref], "samples": len(rows),
                             "target_hz": 1 / self.interval, "actual_hz": hz,
                             "max_gap_s": max(gaps) if gaps else None, "max_gap_with_edges_s": max(gaps + edges),
                             "first_sample_s": stamps[0] if stamps else None,
                             "last_sample_s": stamps[-1] if stamps else None,
                             "mean_read_duration_s": sum(durations) / len(durations) if durations else None,
                             "max_read_duration_s": max(durations) if durations else None,
                             "rate_within_20pct": hz is not None and abs(hz * self.interval - 1) <= .2})
        report = {"recorded": True, "method": "sdo_polling", "interval_ms": self.interval * 1000,
                  "target_hz": 1 / self.interval, "window_s": span,
                  "time_base": {"monotonic_s": self.origin, "wall_time_s": self.wall_origin},
                  "channels": channels, "lost_nodes": list(self.lost.values()),
                  "output": str(self.path) if self.path else None,
                  "note": "SDO 逐字段轮询，按节点和字段分别统计；达不到目标频率时如实给出实际值，不插值、不伪造同步"}
        if self.stop_phase_error is not None:
            report["stop_phase_error"] = self.stop_phase_error
        return report


def make_recorder(session, ids, args):
    sources = getattr(args, "record_sources", None)
    if not sources:
        return None
    return Recorder(session, ids, split_refs(sources), args.record_interval_ms,
                    getattr(args, "record_output", None), strict=True)


# ---------------------------------------------------------------- snapshots and stopping
def snapshot(session, can_id, refs):
    values, errors, taken = {}, [], co.stamp()
    with session.focus(can_id):
        for ref in refs:
            try:
                with session.phase("snapshot"):
                    values[ref] = session.read(ref)
            except can.CanError:
                raise
            except Exception as exc:
                errors.append({"ref": ref, **co.error_details(exc, session)})
                if isinstance(exc, SdoCommunicationError):
                    break  # No response at all: do not wait out a timeout per field.
    status = values.get("Statusword")
    return {"can_id": can_id, "time": taken, "ok": not errors, "responded": bool(values), "values": values,
            "errors": errors, "state": drive_state(status),
            "enabled": None if status is None else status & 0x6F == 0x27,
            "fault": None if status is None else bool(status & 8)}


def halt_axes(session, ids, poll=None):
    """Halt every listed axis first, then confirm each; halt_sent and stopped stay separate.
    Ctrl+C here never costs an axis its Halt: the interrupted Halt is sent once more and every other
    listed axis still gets one; the remaining standstill confirmations are then given up (reported,
    not guessed) and the result says interrupted. poll (the job recorder) runs during confirmation."""
    axes, interrupted = [], False
    cancel = getattr(session, "cancel_pp_handoff", None)
    if cancel:
        for can_id in ids:
            cancel(can_id, "group_halt")

    def send(row):
        with session.focus(row["can_id"]):
            row["halt_command"] = session.send_halt()
        row["halt_sent"] = True

    for can_id in ids:
        row = {"can_id": can_id, "halt_sent": False, "stopped": False}
        try:
            send(row)
        except KeyboardInterrupt:
            interrupted = row["halt_interrupted"] = True
            try:
                send(row)
            except BaseException as exc:  # a further Ctrl+C must not skip the other axes either
                interrupted = True
                row["halt_error"] = co.error_details(exc, session)
        except Exception as exc:
            row["halt_error"] = co.error_details(exc, session)
        axes.append(row)
    for row in axes:
        if not row["halt_sent"]:
            row["stop_note"] = "Halt 未送达，无法确认停止"
            continue
        if interrupted:
            row.update(confirm_interrupted=True, stop_note="已中断（Ctrl+C），未做停稳确认")
            continue
        try:
            with session.focus(row["can_id"]):
                confirmation = session.confirm_stop(poll=poll)
                # The command belongs to this send attempt; confirmation must not
                # replace it with any session-wide last command.
                row.update({key: value for key, value in confirmation.items()
                            if key not in ("can_id", "halt_sent", "halt_command")})
        except KeyboardInterrupt as exc:
            interrupted = True
            row.update(confirm_interrupted=True, confirm_error=co.error_details(exc, session),
                       stop_note="停稳确认被中断（Ctrl+C），未确认静止")
        except Exception as exc:
            row["confirm_error"] = co.error_details(exc, session)
    result = {"action": "halt", "can_ids": list(ids),
              "halt_sent": bool(axes) and all(r["halt_sent"] for r in axes),
              "stopped": bool(axes) and all(r["stopped"] for r in axes), "axes": axes}
    if interrupted:
        result["interrupted"] = True
    return result


def final_states(session, ids):
    rows = []
    for can_id in ids:
        try:
            with session.focus(can_id):
                rows.append({"can_id": can_id, **session.final_state()})
        except Exception as exc:
            # focus() has restored the previous node; bind this error to the node just read.
            rows.append({**co.error_details(exc, session), "can_id": can_id})
    return rows


def count_commands(entries):
    counts = {}
    for entry in entries:
        counts[str(entry["can_id"])] = counts.get(str(entry["can_id"]), 0) + 1
    return counts


def record_failure(result, exc, session):
    detail = co.error_details(exc, session)
    can_id = getattr(exc, "can_id", None)
    if can_id is None:
        can_id = (getattr(exc, "context", None) or {}).get("can_id")
    kind = getattr(exc, "kind", None) or ("cancelled" if isinstance(exc, KeyboardInterrupt) else "error")
    result.update(ok=False, error=detail["error"])
    result["failure"] = {"kind": kind, "can_id": can_id, "error": detail["error"], "stage": detail.get("stage"),
                         "object": detail.get("object"), "operation": detail.get("operation"),
                         "details": getattr(exc, "details", None) or {}}
    if isinstance(exc, KeyboardInterrupt):
        result["cancelled"] = True
    return can_id


def run_job(session, result, halt_ids, after, body, poll=None, *, final_poll=None, finalize=None):
    """Run body; on success apply --after; on any error/timeout/cancel Halt halt_ids and confirm.
    Ctrl+C is reported (cancelled), never raised here: the CLI prints the result; the public API
    re-raises it afterwards (Interrupted). poll (the job recorder) keeps running through the Halt and
    the standstill confirmation, up to the return of run_job. final_poll can be strict while
    stop-phase poll remains best-effort; finalize closes recording inside the same failure boundary."""
    log_start = len(session.command_log)

    def fail_and_halt(exc, stop_poll):
        # Keep the original failure when closeout itself is interrupted or fails again.
        if result.get("failure"):
            detail = co.error_details(exc, session)
            result.setdefault("closeout_errors", []).append(detail)
            result["ok"] = False
            if isinstance(exc, KeyboardInterrupt):
                result["cancelled"] = True
            failed = getattr(exc, "can_id", None)
        else:
            failed = record_failure(result, exc, session)
        # The failing node last: a silent node must not delay the Halt of the healthy ones.
        order = [i for i in halt_ids if i != failed] + ([failed] if failed in halt_ids else [])
        if result.get("stop"):
            result.setdefault("earlier_stop_attempts", []).append(result["stop"])
        result["stop"] = halt_axes(session, order, stop_poll)
        text = co.stop_failure_text(result["stop"])
        if text:
            result["error"] = f"{result['error']}；{text}"

    try:
        body()
        if after == "stop":
            result["stop"] = halt_axes(session, halt_ids, poll)
            text = co.stop_failure_text(result["stop"])
            if text:
                result.update(ok=False, error=f"作业已完成，但 {text}")
        else:
            result["final_state"] = final_states(session, halt_ids)
            failed_states = [row for row in result["final_state"] if "error" in row or row.get("ok") is False]
            if failed_states:
                first = failed_states[0]
                raise JobFailure("final_state", f"结束状态读取失败：{first.get('error', '状态未确认')}",
                                 first["can_id"], {"failed_states": failed_states})
    except BaseException as exc:
        fail_and_halt(exc, poll)
    last_poll = final_poll if final_poll is not None else poll
    if last_poll:
        try:
            last_poll()  # last sample, so the record reaches the end of the job
        except BaseException as exc:
            # A failed/cancelled final recorder must not be re-entered during emergency closeout.
            fail_and_halt(exc, None)
    if finalize:
        try:
            finalize()
        except BaseException as exc:
            # CSV flush/close can fail or be cancelled too; never bypass the stop path.
            fail_and_halt(exc, None)
    attempts = result.get("earlier_stop_attempts", []) + [result.get("stop") or {}]
    if any(attempt.get("interrupted") for attempt in attempts):  # also retain an interrupted earlier attempt
        result.update(ok=False, cancelled=True)
        result.setdefault("failure", {"kind": "cancelled", "can_id": None,
                                      "error": "Halt 或停稳确认阶段被中断（Ctrl+C）", "stage": "halt",
                                      "object": None, "operation": None, "details": {}})
    result["commands_by_node"] = count_commands(session.command_log[log_start:])
    return result


def drive(movers, poll_s, deadline=None, extras=(), total_timeout=None, health=None):
    """Advance all movers in one thread; extras are read-only callbacks run each cycle.
    health(checked_ids) checks, every cycle, the job's other axes (finished, queued) whose
    Statusword was not already read by a mover step in that cycle."""
    active = None
    try:
        while not all(m.done for m in movers):
            checked = set()
            for mover in movers:
                if mover.done:
                    continue
                active = mover
                if mover.phase == "pending":
                    mover.start_segment()
                else:
                    mover.step()
                    checked.add(mover.can_id)
                active = None
            if health:
                health(checked)
            for extra in extras:
                extra()
            if deadline is not None and time.perf_counter() > deadline:
                raise JobFailure("total_timeout", f"作业总时长超过 {total_timeout} s")
            time.sleep(poll_s)
    except BaseException as exc:
        kind = getattr(exc, "kind", None) or ("cancelled" if isinstance(exc, KeyboardInterrupt) else "error")
        failed = getattr(exc, "can_id", None)
        if failed is None and not isinstance(exc, JobFailure):  # e.g. SDO timeout of a watched axis
            failed = (getattr(exc, "context", None) or {}).get("can_id")
        if failed is None and active is not None:
            failed = active.can_id
            if isinstance(exc, JobFailure):
                exc.can_id = failed
        for mover in movers:
            if mover.segment is not None and mover.segment["result"] == "running":
                own = failed is None or mover.can_id == failed
                mover.segment["result"] = kind if own else "aborted"
        raise


def prepare_pp(session, can_id, args, criteria):
    """Enable PP, write profile; read q0. Refuse a Halt state whose release would resume an old target."""
    with session.focus(can_id):
        session.motion_readiness_check()
        with session.phase("prepare"):
            for key, alias in (("accel", "Accel"), ("decel", "Decel")):
                if getattr(args, key, None) is not None:
                    session.write(alias, getattr(args, key))
        with session.phase("enable"):
            session.enable(PP_MODE)
        with session.phase("stale_target_check"):
            stale = session.stale_target(criteria["position_window_count"])
            if stale:
                raise JobFailure("stale_target", f"节点 {can_id} 处于 Halt，旧目标 {stale['pending_target']} 与当前位置 "
                                 f"{stale['position']} 不一致；清除 Halt 会继续旧目标，已拒绝。先 disable 再运行",
                                 can_id, stale)
        with session.phase("prepare"):
            session.write("ProfileVelocity", args.speed)
            profile = {ref: session.read(ref) for ref in ("ProfileVelocity", "Accel", "Decel")}
            q0 = session.read("Pos")
    return q0, profile


# ---------------------------------------------------------------- jobs
def monitor(session, ids, refs, seconds, interval_ms, output=None):
    """Read-only periodic reads; no object write, no NMT change."""
    log_start = len(session.command_log)
    result = {"ok": True, "action": "monitor", "read_only_job": True, "gateway_read_only": session.read_only,
              "can_ids": list(ids), "sources": list(refs), "requested_seconds": seconds, "interval_ms": interval_ms}
    snap_refs = unique_refs(STATE_REFS + IDENTITY_REFS + tuple(refs))
    recorder = Recorder(session, ids, refs, interval_ms, output, strict=False)
    try:
        result["start_snapshot"] = [snapshot(session, can_id, snap_refs) for can_id in ids]
        for snap in result["start_snapshot"]:
            if not snap["responded"]:
                recorder.lost[snap["can_id"]] = {"stage": "start_snapshot", "can_id": snap["can_id"],
                                                 "error": (snap["errors"] or [{}])[0].get("error")}
        recorder.begin()
        end = recorder.origin + seconds
        while time.perf_counter() < end:
            recorder.poll()
            due = recorder.next_due()
            if due is None:
                break  # Every node lost: nothing left to read.
            time.sleep(min(max(0.0, min(due, end) - time.perf_counter()), .05))
        result["observed_window_s"] = time.perf_counter() - recorder.origin
        result["end_snapshot"] = [snapshot(session, can_id, snap_refs) for can_id in ids if can_id not in recorder.lost]
    except Exception as exc:
        result.update(ok=False, **co.error_details(exc, session))
    finally:
        result["recording"] = recorder.finish(seconds if recorder.origin else None)
    starts = {s["can_id"]: s for s in result.get("start_snapshot", [])}
    ends = {s["can_id"]: s for s in result.get("end_snapshot", [])}
    result["summary"] = [node_summary(recorder, can_id, starts.get(can_id), ends.get(can_id)) for can_id in ids]
    result["node_errors"] = ([dict(e, can_id=s["can_id"], stage="start_snapshot") for s in starts.values()
                              for e in s["errors"]]
                             + [e for e in recorder.lost.values() if e.get("stage") != "start_snapshot"]
                             + [dict(e, can_id=s["can_id"], stage="end_snapshot") for s in ends.values()
                                for e in s["errors"]])
    result["commands_sent"] = len(session.command_log) - log_start
    if result["node_errors"] or result["commands_sent"] or len(ends) != len(ids):
        result["ok"] = False
        result.setdefault("error", "部分节点读取失败，见 node_errors（已按节点归属）")
    return result


def node_summary(recorder, can_id, start, end):
    def series(key):
        ref = next((r for r, k in recorder.keys.items() if k == key), None)
        return [row[1] for row in recorder.series.get((can_id, ref), [])] if ref else []

    def edge(snap, ref):
        return (snap or {}).get("values", {}).get(ref)

    status = [v for v in [edge(start, "Statusword"), *series("0x6041:0"), edge(end, "Statusword")] if v is not None]
    speeds, positions = series("0x606C:0"), series("0x6064:0")
    p0, p1 = edge(start, "Pos"), edge(end, "Pos")
    return {"can_id": can_id, "lost": can_id in recorder.lost,
            "states_seen": sorted({drive_state(v) for v in status}),
            "enabled_seen": any(v & 0x6F == 0x27 for v in status), "fault_seen": any(v & 8 for v in status),
            "enabled_at_start": (start or {}).get("enabled"), "enabled_at_end": (end or {}).get("enabled"),
            "max_abs_speed": max((abs(v) for v in speeds), default=None),
            "position_span": max(positions) - min(positions) if positions else None,
            "position_change": p1 - p0 if p0 is not None and p1 is not None else None}


def hex32(value):
    return f"0x{value:08X}" if isinstance(value, int) else None


def identity(session, ids, args):
    from identity_info import read_optional_identity
    labels = parse_labels(getattr(args, "labels", None), ids)
    simulated = co.is_simulated(session)
    marks = {"simulated": True} if simulated else {}
    nodes = []
    for can_id in ids:
        snap = snapshot(session, can_id, IDENTITY_REFS + STATE_REFS)
        values = snap["values"]
        vendor = values.get("VendorId")
        optional = read_optional_identity(session, can_id) if snap["responded"] else {}
        nodes.append({"can_id": can_id, "label": labels.get(can_id), "responded": snap["responded"],
                      "identified": vendor == ZEROERR_VENDOR_ID and all(r in values for r in IDENTITY_REFS),
                      "vendor_id": vendor, "device_type": values.get("DeviceType"),
                      "product_code": values.get("ProductCode"), "product_code_hex": hex32(values.get("ProductCode")),
                      "revision_number": values.get("RevisionNumber"),
                      "revision_number_hex": hex32(values.get("RevisionNumber")),
                      "error_register": values.get("ErrorRegister"), "statusword": values.get("Statusword"),
                      "state": snap["state"], "enabled": snap["enabled"], "fault": snap["fault"],
                      "error_code": values.get("ErrorCode"), "mode_display": values.get("ModeDisplay"),
                      "position": values.get("Pos"), "speed": values.get("SpdActual"),
                      "errors": snap["errors"], "time": snap["time"], **optional, **marks})
    found = [n for n in nodes if n["identified"]]
    result = {"ok": len(found) == args.expect_count, "ok_scope": "standard_identity_count",
              "action": "identity", "can_ids": ids,
              "expect_count": args.expect_count, "identified_count": len(found),
              "identified_ids": [n["can_id"] for n in found],
              "unresponsive_ids": [n["can_id"] for n in nodes if not n["responded"]],
              "mapping": [{"label": n["label"], "can_id": n["can_id"], "product_code": n["product_code"],
                           "product_code_hex": n["product_code_hex"], "revision_number": n["revision_number"],
                           "revision_number_hex": n["revision_number_hex"], "state": n["state"],
                           "fault": n["fault"], **marks}
                          for n in nodes],
              "nodes": nodes, "full_joint_model": None, "model_note": MODEL_NOTE, "firmware_note": FIRMWARE_NOTE}
    if simulated:
        result["identified_note"] = ("模拟器保留公开 EDS 的 VendorId 0x5A65726F 以走通识别流程；"
                                     "identified 只表示模拟节点按流程被识别，不代表识别到实物零差设备")
    co.mark_simulated(result, session)
    if not result["ok"]:
        result["error"] = f"识别到 {len(found)} 台 ZeroErr 节点，期望正好 {args.expect_count} 台"
    if getattr(args, "full_identity", False):
        from multi_identity import read_full_identities, merge_full_identities
        batch = read_full_identities(session, nodes,
                                     isolated_low_id_bus=getattr(args, "isolated_low_id_bus", False))
        merge_full_identities(result, batch)
        if not batch["ok"]:
            return result  # Stop this acquisition after protocol/scope failure, including observation.
    observe = getattr(args, "observe_seconds", 0) or 0
    if observe > 0 and found:
        observation = monitor(session, [n["can_id"] for n in found], split_refs(MONITOR_SOURCES),
                              observe, args.interval_ms)
        result["observation"] = observation
        result["ok"] = result["ok"] and observation["ok"]
    return result


def stop_all(session, ids):
    result = halt_axes(session, ids)
    result = {"ok": result["halt_sent"] and result["stopped"] and not result.get("interrupted"), **result}
    text = co.stop_failure_text(result)
    if result.get("interrupted"):
        text = "停止过程中被中断（Ctrl+C），每个节点的 Halt 仍已尝试发送" + (f"；{text}" if text else "")
    if text:
        result["error"] = text
    return result


def disable_all(session, ids):
    rows = []
    for can_id in ids:
        row = {"can_id": can_id, "disabled": False}
        try:
            with session.focus(can_id), session.phase("disable"):
                session.disable()
                status = session.read("Statusword")
            row.update(disabled=True, statusword=status, state=drive_state(status))
        except Exception as exc:
            row.update(co.error_details(exc, session))
        rows.append(row)
    return {"ok": all(r["disabled"] for r in rows), "action": "disable-all", "can_ids": ids, "axes": rows}


def point_job(session, kind, plans, args, mode="single", observe=()):
    """move-wait / sequence / axis-move (single), queue (axis by axis), multi-move (parallel)."""
    ids = list(plans)
    from identity_binding import ensure_identity_binding
    binding = ensure_identity_binding(session, args, ids)
    rounds = getattr(args, "rounds", 1)
    criteria = wait_criteria(args, session)
    check_speed_tolerance(args, session)  # also the public API (move_to): before any command
    for can_id in ids:
        with session.focus(can_id), session.phase("motion_readiness"):
            session.motion_readiness_check()
    origin_stamp = co.stamp()
    origin = origin_stamp["monotonic_s"]
    result = {"ok": True, "job": kind, "can_ids": ids, "completion_action": args.after, "criteria": criteria,
              "rounds": rounds, "speed": args.speed, "accel": args.accel, "decel": args.decel,
              "points": {str(i): [p["spec"] for p in plans[i]] for i in ids}, "time_base": origin_stamp,
              "pp_handshake": "立即更新（bit5=1，手册 V1.10 §5.6.1）", "pp_start_check": START_CHECK_RULE}
    if binding:
        result["identity_binding"] = binding
    movers = {}
    observer = Observer(session, observe, args.other_tolerance) if observe else None
    recorder = make_recorder(session, ids + list(observe), args)
    poll = args.poll_ms / 1000
    total_timeout = getattr(args, "total_timeout", None)

    def body():
        if observer:
            observer.start()
        for can_id in ids:
            q0, profile = prepare_pp(session, can_id, args, criteria)
            mover = Mover(session, can_id, plans[can_id], 1 if mode == "queue" else rounds, criteria, origin)
            mover.q0, mover.profile = q0, profile
            movers[can_id] = mover
        extras = [f for f in (observer and observer.poll, recorder and recorder.poll) if f]

        def health(checked):
            # Every poll cycle: all job axes, including finished and queued ones (all were
            # enabled above). Any fault / drop-out fails the job and run_job Halts every axis.
            for can_id in ids:
                if can_id not in checked:
                    axis_health(session, can_id)
        if recorder:
            recorder.begin()
        motion_start = time.perf_counter()
        result["motion_started_elapsed_s"] = motion_start - origin
        result["health_check"] = ("每个轮询周期读作业内全部轴的状态字（含已走完和排队中的轴）："
                                  "bit3 故障或退出 Operation enabled 即判失败，并对全部轴 Halt")
        deadline = motion_start + total_timeout if total_timeout else None
        if mode == "queue":
            for round_number in range(1, rounds + 1):
                for can_id in ids:  # The next axis starts only after this one arrived and settled.
                    movers[can_id].rearm(round_number)
                    drive([movers[can_id]], poll, deadline, extras, total_timeout, health)
        else:
            drive(list(movers.values()), poll, deadline, extras, total_timeout, health)
        result["motion_elapsed_s"] = time.perf_counter() - motion_start
        if observer:
            observer.poll()

    def finish_recording():
        result["recording"] = recorder.finish()
        result["recording"]["coverage"] = "作业全程：运动阶段，以及结束或出错后的 Halt 与停稳确认阶段，直到作业返回"

    run_job(session, result, ids, args.after, body,
            recorder.stop_phase_poll if recorder else None,
            final_poll=recorder.poll if recorder and args.after == "preserve" else None,
            finalize=finish_recording if recorder else None)
    axes = [movers[i].summary(rounds) for i in ids if i in movers]
    result["axes"] = axes
    result["completed_segments"] = sum(a["completed_segments"] for a in axes)
    result["total_segments"] = sum(len(plans[i]) for i in ids) * rounds
    result["completed_rounds"] = min((a["completed_rounds"] for a in axes), default=0) if len(axes) == len(ids) else 0
    errors = [a["max_abs_position_error"] for a in axes if a["max_abs_position_error"] is not None]
    result["max_abs_position_error"] = max(errors) if errors else None
    result["pp_retriggers_total"] = sum(a["pp_retriggers"] for a in axes)
    result["total_elapsed_s"] = time.perf_counter() - origin
    if observer:
        result["other_axes"] = observer.report()
        result["commands_to_other_axes"] = sum(result["commands_by_node"].get(str(i), 0) for i in observe)
        if result["commands_to_other_axes"]:
            result.update(ok=False, error="向非目标轴发送了命令")
    return result


def timing_report(axes):
    table = {}
    for axis in axes:
        for segment in axis["segments"]:
            table.setdefault((segment["round"], segment["index"]), {})[axis["can_id"]] = segment
    rows = []
    for (round_number, index), segments in sorted(table.items()):
        sent = {str(i): s["setpoint_sent"]["elapsed_s"] for i, s in segments.items() if s.get("setpoint_sent")}
        arrived = {str(i): s["arrived_elapsed_s"] for i, s in segments.items() if s.get("arrived_elapsed_s") is not None}
        row = {"round": round_number, "index": index, "setpoint_sent_s": sent, "arrived_s": arrived,
               "setpoint_spread_s": max(sent.values()) - min(sent.values()) if len(sent) > 1 else None,
               "arrival_spread_s": max(arrived.values()) - min(arrived.values()) if len(arrived) > 1 else None}
        resent = {str(i): len(s["pp_retriggers"]) for i, s in segments.items() if s.get("pp_retriggers")}
        if resent:
            row["pp_retriggers"] = resent
            row["note"] = "有补发的轴实际起步晚于 setpoint_sent_s（这里取首次发送时刻），时间差按首次发送计"
        rows.append(row)
    return rows


def velocity_run(session, can_id, args):
    """J04: per segment speed command -> run -> Halt -> confirm standstill -> rest (counted from the
    confirmed standstill; none after the last segment); position guard throughout."""
    from identity_binding import ensure_identity_binding
    binding = ensure_identity_binding(session, args, [can_id])
    check_speed_tolerance(args, session)
    with session.focus(can_id), session.phase("motion_readiness"):
        session.motion_readiness_check()
    directions = (1, -1) if args.reverse else (1,)
    window = (args.mean_window_start, args.mean_window_end) if args.mean_window_start is not None else None
    origin_stamp = co.stamp()
    origin = origin_stamp["monotonic_s"]
    poll = args.interval_ms / 1000
    result = {"ok": True, "job": "velocity-run", "can_id": can_id, "completion_action": args.after,
              "condition": {"speed": args.speed, "run_seconds": args.run_seconds,
                            "rest_seconds": args.rest_seconds, "rounds": args.rounds, "reverse": args.reverse,
                            "position_guard_count": args.position_guard,
                            "mean_window_s": list(window) if window else None,
                            "accel": args.accel, "decel": args.decel, "interval_ms": args.interval_ms},
              "t0_definition": "每段 t0 = 非零速度目标（0x60FF）的 SDO 下载请求发出时刻；解除 Halt 时目标速度已先置 0",
              "rest_definition": ("静止从 Halt 后停稳确认完成起算（halt_to_standstill_s 与 standstill_rest_s 分开报告）；"
                                  "最后一段停稳后不再静止，与 EtherCAT velocity-run 一致"),
              "time_base": origin_stamp, "segments": []}
    state = {"q0": None, "max_excursion": 0}
    if binding:
        result["identity_binding"] = binding

    def guard(position):
        excursion = position - state["q0"]
        state["max_excursion"] = max(state["max_excursion"], abs(excursion))
        if abs(excursion) > args.position_guard:
            raise JobFailure("position_guard", f"位置越界：相对起点 {excursion} count，限位 ±{args.position_guard} count",
                             can_id, {"position": position, "origin": state["q0"], "excursion": excursion,
                                      "limit_count": args.position_guard, "at": co.stamp()})

    def health():
        axis_health(session, can_id, "velocity_health")

    def body():
        with session.focus(can_id):
            session.motion_readiness_check()
            with session.phase("prepare"):
                for key, alias in (("accel", "Accel"), ("decel", "Decel")):
                    if getattr(args, key, None) is not None:
                        session.write(alias, getattr(args, key))
            with session.phase("enable"):
                session.enable(PV_MODE)
            with session.phase("prepare"):
                state["q0"] = result["q0"] = session.read("Pos")
                result["profile"] = {ref: session.read(ref) for ref in ("Accel", "Decel")}
            total, count = args.rounds * len(directions), 0
            for round_number in range(1, args.rounds + 1):
                for direction in directions:
                    count += 1
                    target = direction * args.speed
                    segment = {"round": round_number, "direction": "forward" if direction > 0 else "reverse",
                               "target_speed": target, "result": "running"}
                    result["segments"].append(segment)
                    with session.phase("velocity_command"):
                        health()
                        session.write("Speed", 0)
                        session.write("Controlword", 15, False)  # Clears Halt while the speed target is 0.
                        session.write("Speed", target)
                    command = session.last_download
                    t0 = command["sent"]["monotonic_s"]
                    segment["speed_command"] = timed(command, origin, target)
                    samples, next_health = [], t0
                    with session.phase("velocity_run"):
                        while time.perf_counter() - t0 < args.run_seconds:
                            position, speed = session.read("Pos"), session.read("SpdActual")
                            now = time.perf_counter()
                            samples.append((now - t0, speed, position))
                            guard(position)
                            if now >= next_health:
                                health()
                                next_health = now + .2
                            time.sleep(poll)
                    segment["samples"] = len(samples)
                    segment["max_abs_excursion"] = max((abs(p - state["q0"]) for _, _, p in samples), default=None)
                    if window:
                        segment["mean_window"] = co.mean_speed([(t, v) for t, v, _ in samples], *window, target)
                    if count == total and args.after == "preserve":
                        segment.update(result="ok", left_running=True,
                                       note="--after preserve：最后一段到时不 Halt，保持速度；位置限位随作业结束失效")
                        break
                    with session.phase("velocity_halt"):
                        halt = session.send_halt()
                    segment["halt_command"] = timed(halt, origin, halt.get("value"))
                    segment["run_s"] = halt["sent"]["monotonic_s"] - t0
                    stop = session.confirm_stop()
                    standstill = time.perf_counter()  # standstill confirmed (or confirmation gave up)
                    segment["stop"] = {key: stop[key] for key in
                                       ("halt_sent", "stopped", "verification_elapsed_s", "drive_fault_seen", "criteria")}
                    segment["halt_to_standstill_s"] = standstill - halt["sent"]["monotonic_s"]
                    if not stop["stopped"]:
                        raise JobFailure("not_stopped", f"第 {round_number} 轮 {segment['direction']} 段 Halt 后未确认停止",
                                         can_id)
                    if count == total:  # Last segment: no rest after it (as EtherCAT velocity-run).
                        segment.update(standstill_rest_s=None, rest_s=None, result="ok",
                                       rest_note="最后一段停稳后不再静止")
                        continue
                    with session.phase("velocity_rest"):
                        while time.perf_counter() < standstill + args.rest_seconds:
                            guard(session.read("Pos"))
                            time.sleep(poll)
                    segment["standstill_rest_s"] = time.perf_counter() - standstill
                    segment["rest_s"] = segment["standstill_rest_s"]  # same meaning, kept for older readers
                    segment["result"] = "ok"
        result["motion_elapsed_s"] = time.perf_counter() - origin

    run_job(session, result, [can_id], args.after, body)
    failure = result.get("failure") or {}
    for segment in result["segments"]:
        if segment["result"] == "running":
            segment["result"] = failure.get("kind", "aborted")
    result["completed_segments"] = sum(s["result"] == "ok" for s in result["segments"])
    result["total_segments"] = args.rounds * len(directions)
    result["command_timestamps"] = [{"round": s["round"], "direction": s["direction"],
                                     "speed_command": s.get("speed_command"), "halt_command": s.get("halt_command")}
                                    for s in result["segments"]]
    guard_report = {"limit_count": args.position_guard, "origin": state["q0"],
                    "max_abs_excursion": state["max_excursion"] if state["q0"] is not None else None,
                    "violated": failure.get("kind") == "position_guard"}
    if guard_report["violated"]:
        guard_report.update(failure["details"])
    result["position_guard"] = guard_report
    result["total_elapsed_s"] = time.perf_counter() - origin
    return result


def rpdo_objects(session):
    """Objects mapped in enabled RxPDOs of the focused node (read over SDO)."""
    mapped = set()
    for pdo in session.node.rpdo.values():
        pdo.read()
        if pdo.enabled:
            mapped.update(co.object_key(var.od) for var in pdo)
    return mapped


def param_roundtrip(session, can_id, ref, test_value):
    """J07: read original -> write test -> read back -> restore -> read back. Never stores (no 0x1010)."""
    with session.focus(can_id):
        obj = param_target(session.od, ref, test_value)
        key = co.object_key(obj)
        result = {"ok": False, "action": "param-roundtrip", "can_id": can_id, "object": key, "name": obj.name,
                  "test_value": test_value, "saved": False, "steps": [], "restored": None}
        log_start = len(session.command_log)
        with session.phase("param_precheck"):
            status = session.read("Statusword")
            result["state_before"] = {"statusword": status, "state": drive_state(status)}
            if status & 0x6F == 0x27:
                raise ValueError("参数往返需在失能状态下执行（当前 Operation enabled）")
            try:
                mapped = rpdo_objects(session)
            except Exception as exc:
                raise ValueError(f"无法读取 RxPDO 映射，不能确认该参数未被 PDO 使用，拒绝写入（{exc}）") from exc
            if key in mapped:
                raise ValueError(f"{key} 正被启用的 RxPDO 映射使用，拒绝往返")

        def step(name, action):
            entry = {"step": name, "at": co.stamp()}
            try:
                value = action()
                entry.update(ok=True, value=value)
                return value
            except BaseException as exc:  # Ctrl+C too: the step is recorded as failed.
                entry.update(ok=False, **co.error_details(exc, session))
                raise
            finally:
                result["steps"].append(entry)

        def write(value):
            session.write(ref, value, verify=False)
            return value

        def cancelled_by(exc):
            if not isinstance(exc, Exception):  # KeyboardInterrupt and other BaseException
                result["cancelled"] = True
                return True
            return False

        result["cancelled"] = False
        try:
            original = step("read_original", lambda: session.read(ref))
        except BaseException as exc:
            cancelled_by(exc)
            result["error"] = f"读原值{'时取消' if result['cancelled'] else '失败'}，未写入：{type(exc).__name__}: {exc}"
            return result
        result["original"] = original
        if original == test_value:
            result["error"] = "测试值与原值相同，往返无法证明写入生效；换一个测试值"
            return result
        failure = None
        try:
            step("write_test", lambda: write(test_value))
            readback = step("read_test", lambda: session.read(ref))
            result["test_readback"] = readback
            if readback != test_value:
                failure = f"测试值读回不一致：写入 {test_value}，读回 {readback}"
        except BaseException as exc:
            # Cancelled (Ctrl+C) or failed: the test value may already be in the drive; restore below.
            failure = (f"测试值写入/读回时取消，已尝试恢复原值：{type(exc).__name__}" if cancelled_by(exc)
                       else f"测试值写入/读回失败：{type(exc).__name__}: {exc}")
        try:  # Always try to restore, whatever happened above.
            step("restore", lambda: write(original))
            restored = step("read_restored", lambda: session.read(ref))
            result["restored_readback"] = restored
            result["restored"] = restored == original
            if not result["restored"]:
                failure = failure or f"恢复后读回 {restored}，原值 {original}"
        except BaseException as exc:
            result["restored"] = False
            failure = (failure or "") + (f"；恢复原值时再次取消（{type(exc).__name__}），测试值可能留在驱动里"
                                         if cancelled_by(exc) else f"；恢复原值失败：{type(exc).__name__}: {exc}")
            failure = failure.lstrip("；")
        writes = [c for c in session.command_log[log_start:] if c["kind"] == "sdo_download"]
        result["writes"] = [c["object"] for c in writes]
        result["store_parameters_written"] = any(c["object"].startswith("0x1010:") for c in writes)
        result["ok"] = (failure is None and result["restored"] is True and not result["store_parameters_written"]
                        and not result["cancelled"])
        if failure:
            result["error"] = failure
        return result


def fault_reset(session, can_id, args):
    """J13: read fault before, reset (bit7 edge) once, read fault and state after; never enables."""
    log_start = len(session.command_log)
    result = {"ok": False, "action": "fault-reset", "can_id": can_id, "auto_enable": False,
              "note": "只复位：Controlword 0 → 0x80（bit7 上升沿）→ 0；不使能、不下发运动目标"}
    result["before"] = snapshot(session, can_id, ("Statusword", "ErrorCode", "ModeDisplay"))
    with session.focus(can_id):
        with session.phase("fault_reset"):
            session.write("Controlword", 0, False)
            session.write("Controlword", 0x80, False)
            result["reset_command"] = session.last_download
            time.sleep(.05)
            session.write("Controlword", 0, False)
        cleared, deadline = False, time.perf_counter() + args.reset_timeout
        with session.phase("fault_reset_wait"):
            while True:
                if not session.read("Statusword") & 8:
                    cleared = True
                    break
                if time.perf_counter() >= deadline:
                    break
                time.sleep(.02)
    result["after"] = snapshot(session, can_id, STATE_REFS)
    result["fault_cleared"] = cleared
    result["ok"] = cleared
    if not cleared:
        result["error"] = "故障仍存在：按 after 中的 0x603F 故障码查官方手册处理"
    observe = getattr(args, "observe_seconds", 0) or 0
    if observe > 0:
        observation = monitor(session, [can_id], split_refs(MONITOR_SOURCES), observe,
                              getattr(args, "interval_ms", 100))
        summary = observation["summary"][0]
        result["observation"] = observation
        result["auto_enable_seen"] = summary["enabled_seen"]
        result["ok"] = result["ok"] and observation["ok"] and not summary["enabled_seen"]
        if summary["enabled_seen"]:
            result["error"] = "复位后的只读观察中出现 Operation enabled"
    result["controlword_writes"] = [c for c in session.command_log[log_start:] if c["object"] == "0x6040:0"]
    return result


# ---------------------------------------------------------------- public API (J12)
# Every public call is appended to session.api_log ({wall_time_s, monotonic_s, call, request,
# response}); save_log(session, path) writes it, like ethercat_runtime.Client.log / save_log.
def json_copy(value):
    """A JSON-safe snapshot, so later changes to a returned dict do not alter the log."""
    return json.loads(json.dumps(value, ensure_ascii=False, default=str))


def log_call(session, call, request, response, at=None):
    at = at or co.stamp()
    log = getattr(session, "api_log", None)
    if log is None:
        log = session.api_log = []
    log.append({"wall_time_s": at["wall_time_s"], "monotonic_s": at["monotonic_s"], "wall_time": at["wall_time"],
                "call": call, "request": json_copy(request), "response": json_copy(response)})


def logged(func):
    """Record a public call (named arguments and result, or the error) in session.api_log.
    An Interrupted (Ctrl+C after the Halt) is logged with its full .result, then re-raised."""
    signature = inspect.signature(func)

    @functools.wraps(func)
    def wrapper(session, *args, **kwargs):
        at = co.stamp()
        try:
            bound = signature.bind(session, *args, **kwargs)
            bound.apply_defaults()
            request = {k: v for k, v in bound.arguments.items() if k != "session"}
        except TypeError:
            request = {"args": list(args), "kwargs": kwargs}
        try:
            response = func(session, *args, **kwargs)
        except BaseException as exc:
            result = getattr(exc, "result", None)
            log_call(session, func.__name__, request,
                     result if isinstance(result, dict) else {"ok": False, "error": f"{type(exc).__name__}: {exc}"},
                     at)
            raise
        log_call(session, func.__name__, request, response, at)
        return response
    return wrapper


def connect(interface=None, channel=None, can_id=None, bus=None, **options):
    """Open a CANopen session for a customer program. Connects only: no enable, no motion.
    options are the CLI's root/stop settings, e.g. timeout=0.5, stop_stable_seconds=0.2.
    Close with session.close(); save the call log with save_log(session, path)."""
    at = co.stamp()
    args = co.parser().parse_args(["adapters"])
    args.interface, args.channel, args.can_id, args.can_ids, args.action = interface, channel, can_id, None, "api"
    for key, value in options.items():
        setattr(args, key, value)
    session = co.Session(args, bus=bus)
    response = co.mark_simulated({"ok": True, "read_only": session.read_only}, session)
    if co.binding_report(args):
        response["gcan_binding"] = co.binding_report(args)
    log_call(session, "connect", {"interface": interface, "channel": channel, "can_id": can_id,
                                  "bus_supplied": bus is not None, **options}, response, at)
    return session


@logged
def read_state(session, can_id):
    """Identity and state snapshot of one node (reads only)."""
    return co.mark_simulated(snapshot(session, can_id, IDENTITY_REFS + STATE_REFS), session)


@logged
def move_to(session, can_id, target, *, speed, position_window, stable_seconds, wait_timeout, after,
            relative=False, stable_tolerance=None, accel=None, decel=None, poll_ms=10):
    """PP move with the move-wait arrival rule. after ('stop' or 'preserve') has no default.
    Ctrl+C: Halt and standstill confirmation first, the call is logged, then Interrupted (a
    KeyboardInterrupt carrying .result) reaches the caller, so a customer loop does not go on."""
    if after not in ("stop", "preserve"):
        raise ValueError("after 必须明确给出 'stop' 或 'preserve'")
    if speed <= 0:
        raise ValueError("speed 需为正")
    args = argparse.Namespace(action="move-wait", can_id=can_id, target=target, relative=relative, speed=speed,
                              accel=accel, decel=decel, position_window=position_window,
                              stable_seconds=stable_seconds, stable_tolerance=stable_tolerance,
                              wait_timeout=wait_timeout, poll_ms=poll_ms, after=after)
    result = finish_point_job(point_job(session, "move-wait", point_plans(args, [can_id]), args), args)
    co.mark_simulated(result, session)
    if result.get("cancelled"):
        raise Interrupted(result)
    return result


@logged
def stop_axes(session, can_ids):
    """Halt and confirm standstill for explicitly listed nodes. Ctrl+C never skips a Halt; once every
    listed node got its Halt the call is logged and Interrupted (with .result) is raised."""
    result = co.mark_simulated(stop_all(session, list(can_ids)), session)
    if result.get("interrupted"):
        raise Interrupted(result)
    return result


def save_log(session, path, overwrite=False):
    """Write this session's public-API call log as JSON (J12); returns the absolute path.
    An existing file is refused unless overwrite=True (evidence is never replaced silently)."""
    target = Path(path).resolve()
    if target.exists() and not overwrite:
        raise FileExistsError(f"日志文件已存在，不覆盖：{target}（确需覆盖时传 overwrite=True）")
    target.parent.mkdir(parents=True, exist_ok=True)
    target.write_text(json.dumps(getattr(session, "api_log", []), ensure_ascii=False, indent=2) + "\n",
                      encoding="utf-8")
    return str(target)


# ---------------------------------------------------------------- CLI
def add_wait_arguments(sub):
    sub.add_argument("--speed", type=int, required=True, help="0x6081 轮廓速度上限，count/s，正值")
    sub.add_argument("--accel", type=int, help="0x6083 加速度 count/s²；省略则沿用驱动当前值并在结果中报告")
    sub.add_argument("--decel", type=int, help="0x6084 减速度 count/s²；省略则沿用驱动当前值")
    sub.add_argument("--position-window", type=int, required=True, help="到位窗口 W：|Pos−目标| ≤ W count")
    sub.add_argument("--stable-seconds", type=float, required=True,
                     help="进入窗口后连续 S 秒位置极差 ≤ 稳定阈值、且每次读数 |SpdActual| ≤ --stop-speed-tolerance "
                          "才判到位；0 表示进入窗口且该次速度达标即到位")
    sub.add_argument("--stable-tolerance", "--stable-window", dest="stable_tolerance", type=int,
                     help="稳定阈值（S 秒内位置极差）count，默认等于 --position-window")
    sub.add_argument("--wait-timeout", type=float, required=True,
                     help="单段到位超时，秒；超时即 Halt 并确认停止，ok=false")
    sub.add_argument("--poll-ms", type=int, default=10, help="轮询周期 ms，默认 10")


def add_finish_arguments(sub, record=True):
    sub.add_argument("--after", choices=["stop", "preserve"], required=True,
                     help="正常结束动作，必须明确：stop=Halt 并确认停止；preserve=保持当前目标，不发停止命令。"
                          "出错、超时、取消时一律 Halt")
    co.add_stop_arguments(sub)
    sub.add_argument("--output", help="把完整结果 JSON 另存到此文件（已存在则拒绝）")
    if record:
        sub.add_argument("--record-sources",
                         help="作业期间按节点轮询记录的字段，如 Pos,SpdActual,CurrentActual,Statusword；默认不记录")
        sub.add_argument("--record-interval-ms", type=int, default=100, help="记录周期 ms，默认 100（目标 10 Hz）")
        sub.add_argument("--record-output", help="记录逐值 CSV（节点、字段、值、单调钟与墙钟时刻）")


def add_parsers(actions):
    item = actions.add_parser("monitor", help="只读周期读取：不写任何对象、不改 NMT；--can-id 单节点或 --can-ids 多节点。"
                                               "GCAN-212 默认只读时可用（字段限身份/状态对象）")
    item.add_argument("--seconds", type=co.positive, required=True, help="观察秒数")
    item.add_argument("--interval-ms", type=int, default=100, help="每节点读取周期 ms，默认 100（10 Hz）")
    item.add_argument("--sources", default=MONITOR_SOURCES, help=f"逗号分隔字段，默认 {MONITOR_SOURCES}")
    item.add_argument("--output", help="逐值 CSV（含节点、主机时刻）；默认只输出汇总 JSON")

    item = actions.add_parser("move-wait", help="位置模式（PP）运动到目标并等待到位；未到位/故障/超时/取消 → Halt 并确认停止，ok=false")
    item.add_argument("--target", type=int, required=True, help="绝对目标 count；加 --relative 为相对当前位置的位移")
    item.add_argument("--relative", action="store_true")
    add_wait_arguments(item)
    add_finish_arguments(item)

    item = actions.add_parser("sequence", help="点位序列（J03/J09/J10）：逐段按 move-wait 判据到位并停留，可多轮；"
                                              "任一段失败即 Halt 并停止整个序列")
    item.add_argument("--point", action="append", required=True, metavar=POINT_METAVAR, help=POINT_HELP)
    item.add_argument("--rounds", type=int, default=1, help="整个点位列表重复的轮数，默认 1")
    item.add_argument("--total-timeout", type=float, help="可选：整个作业运动阶段的总时长上限，秒")
    add_wait_arguments(item)
    add_finish_arguments(item)

    item = actions.add_parser("velocity-run", help="速度模式分段运行（J04）：每段下发速度→运行→Halt→确认停稳→静止"
                                                  "（最后一段停稳后不静止）；全程相对起点位置限位，越界立即 Halt")
    item.add_argument("--speed", type=int, required=True, help="目标速度 count/s（非零，带符号）")
    item.add_argument("--run-seconds", type=co.positive, required=True, help="每段从速度指令 t0 起算的运行秒数，到时 Halt")
    item.add_argument("--rest-seconds", type=float, required=True,
                      help="每段 Halt 并确认停稳之后的静止秒数（从停稳确认完成起算；最后一段之后不静止）")
    item.add_argument("--rounds", type=int, default=1, help="轮数，默认 1")
    item.add_argument("--reverse", action="store_true", help="每轮先正向再反向各一段")
    item.add_argument("--position-guard", type=int, required=True, help="相对起点的位置限位 ±count，越界立即 Halt")
    item.add_argument("--mean-window-start", type=float, help="平均速度窗口起点，秒，相对每段 t0")
    item.add_argument("--mean-window-end", type=float, help="平均速度窗口终点，秒，相对每段 t0")
    item.add_argument("--accel", type=int, help="0x6083 count/s²；省略沿用驱动当前值")
    item.add_argument("--decel", type=int, help="0x6084 count/s²；省略沿用驱动当前值")
    item.add_argument("--interval-ms", type=int, default=10, help="轮询周期 ms，默认 10")
    add_finish_arguments(item, record=False)
    item.set_defaults(record_sources=None)

    item = actions.add_parser("param-roundtrip", help="失能状态下参数往返（J07）：读原值→写测试值→读回→恢复原值→读回；"
                                                     "不保存（不写 0x1010）；拒绝控制/运动目标对象和通讯参数区")
    item.add_argument("--object", required=True, help="公开可写参数，如 ProfileVelocity 或 0x6081")
    item.add_argument("--value", type=lambda v: int(v, 0), required=True, help="测试值（整数，需与原值不同）")

    item = actions.add_parser("identity", help="多节点识别（M01）：逐节点身份与状态映射表；识别数量与 --expect-count 不符则 ok=false")
    item.add_argument("--expect-count", type=int, required=True, help="期望正好识别到的节点数")
    item.add_argument("--output", help="保存完整身份结果及原始帧为新JSON文件，不覆盖")
    item.add_argument("--labels", help="可选：节点=实物标签，如 1=J1,2=J2")
    item.add_argument("--observe-seconds", type=float, default=0, help="识别后只读观察秒数，0 表示不观察")
    item.add_argument("--interval-ms", type=int, default=100, help="观察读取周期 ms")
    item.add_argument("--full-identity", action="store_true",
                      help="逐轴读取完整型号、序列号和LoadEncRes；须声明完整隔离总线")
    item.add_argument("--isolated-low-id-bus", action="store_true",
                      help="确认清单涵盖全部物理参与者、没有冲突COB-ID或其他主站；旧厂家路径限1..63")

    item = actions.add_parser("capture-many", help="临时PDO组采集；结束停机、失能并逐轴恢复，默认exact合同")
    item.add_argument("--seconds", type=co.positive, required=True)
    item.add_argument("--interval-ms", type=int, default=100)
    item.add_argument("--sources", default=co.DEFAULT_SOURCES)
    item.add_argument("--output-directory", required=True, help="不存在的新输出目录")
    item.add_argument("--exclusive-pdo-bus", action="store_true", required=True,
                      help="已核实独占和完整物理总线范围；并非程序自动证明")
    item.add_argument("--pdo-restore-contract", choices=("exact", "effective"), default="exact")
    item.add_argument("--after", choices=("stop",), required=True)
    co.add_stop_arguments(item)

    item = actions.add_parser("stop-all", help="对 --can-ids 列出的全部节点先逐个发 Halt，再逐个确认停止")
    co.add_stop_arguments(item)
    actions.add_parser("disable-all", help="对 --can-ids 列出的全部节点逐个失能")

    item = actions.add_parser("axis-move", help="只动一个轴（M02）：--axis 按点位往返，其余 --can-ids 节点只读位置；"
                                               "报告非目标轴最大位置变化，保证不向非目标轴发任何写命令")
    item.add_argument("--axis", type=int, required=True, help="唯一运动轴的 Node ID，须在 --can-ids 内")
    item.add_argument("--point", action="append", required=True, metavar=POINT_METAVAR, help=POINT_HELP)
    item.add_argument("--rounds", type=int, default=1)
    item.add_argument("--other-tolerance", type=int, required=True,
                      help="非目标轴位置变化阈值 count；超过即判失败并 Halt 运动轴")
    item.add_argument("--total-timeout", type=float)
    add_wait_arguments(item)
    add_finish_arguments(item)

    for name, text in (("queue", "逐轴顺序（M03）：按 --can-ids 顺序，前一轴到位稳定后再动下一轴，整个队列 --rounds 轮；"
                                 "任一轴失败即对全部轴 Halt"),
                       ("multi-move", "同一任务多轴（M05）：各轴独立点位在单线程轮询中推进，可设总超时；"
                                      "任一异常对全部轴 Halt；报告各轴时间差，不是同步控制")):
        item = actions.add_parser(name, help=text)
        item.add_argument("--point", action="append", metavar=POINT_METAVAR,
                          help="各轴相同的点位；" + POINT_HELP)
        item.add_argument("--plan", action="append", metavar="节点=点位,点位",
                          help="逐轴点位，可重复，如 --plan 1=q0+3000,q0 --plan 2=q0-2000,q0；与 --point 二选一")
        item.add_argument("--rounds", type=int, default=1)
        item.add_argument("--total-timeout", type=float, help="可选：运动阶段总时长上限，秒")
        add_wait_arguments(item)
        add_finish_arguments(item)


def validate(args):
    """All argument checks that need no bus; runs before any connection is opened."""
    action = args.action
    ids = node_list(args.can_ids) if getattr(args, "can_ids", None) else None
    if action in MULTI_ACTIONS:
        if args.can_id is not None:
            raise ValueError("多节点命令用 --can-ids 明确列出节点，不接受 --can-id")
        if not ids:
            raise ValueError("多节点命令需要 --can-ids，如 1,2,3")
    if action == "capture-many":
        split_refs(args.sources)
        if not 1 <= args.interval_ms <= 6553:
            raise ValueError("临时PDO周期须为1..6553毫秒")
        if Path(args.output_directory).exists():
            raise ValueError("组采集输出目录已存在，拒绝覆盖")
    if action == "monitor":
        if (args.can_id is None) == (ids is None):
            raise ValueError("monitor 用 --can-id 指定一个节点，或用 --can-ids 列出多个节点，二选一")
        split_refs(args.sources)
        free_path(args.output)
    if action == "fault-reset" and (not math.isfinite(args.observe_seconds) or args.observe_seconds < 0):
        raise ValueError("--observe-seconds 需为非负有限数")
    if action in POINT_JOBS:
        wait_criteria(args)
        if args.speed <= 0:
            raise ValueError("--speed（0x6081 轮廓速度 count/s）需为正")
        check_speed_tolerance(args)
        if getattr(args, "rounds", 1) < 1:
            raise ValueError("--rounds 需 ≥ 1")
        if not 1 <= args.poll_ms <= 1000:
            raise ValueError("--poll-ms 范围 1–1000")
        total = getattr(args, "total_timeout", None)
        if total is not None and (not math.isfinite(total) or total <= 0):
            raise ValueError("--total-timeout 需为正的有限秒数")
        if action == "axis-move":
            if args.axis not in ids:
                raise ValueError("--axis 必须在 --can-ids 列表内")
            if args.other_tolerance < 0:
                raise ValueError("--other-tolerance 不能为负")
        point_plans(args, ids)
    if action in POINT_JOBS + ("velocity-run",):
        if getattr(args, "record_sources", None):
            split_refs(args.record_sources)
            if not 1 <= args.record_interval_ms <= 65535:
                raise ValueError("--record-interval-ms 范围 1–65535")
        free_path(getattr(args, "record_output", None))
        free_path(args.output)
    if action == "velocity-run":
        if args.speed == 0:
            raise ValueError("--speed 不能为 0")
        check_speed_tolerance(args)
        if not math.isfinite(args.rest_seconds) or args.rest_seconds < 0:
            raise ValueError("--rest-seconds 需为非负有限数")
        if args.rounds < 1 or args.position_guard <= 0:
            raise ValueError("--rounds 需 ≥ 1，--position-guard 需为正整数 count")
        if not 1 <= args.interval_ms <= 1000:
            raise ValueError("--interval-ms 范围 1–1000")
        start, end = args.mean_window_start, args.mean_window_end
        if (start is None) != (end is None):
            raise ValueError("--mean-window-start 与 --mean-window-end 成对给出")
        if start is not None and not (math.isfinite(start) and math.isfinite(end)
                                      and 0 <= start < end <= args.run_seconds):
            raise ValueError("平均速度窗口需满足 0 ≤ 起点 < 终点 ≤ --run-seconds")
    if action == "param-roundtrip":
        param_target(public_od(), args.object, args.value)
    if action == "identity":
        free_path(getattr(args, "output", None))
        if not 1 <= args.expect_count <= len(ids):
            raise ValueError("--expect-count 需在 1 到 --can-ids 节点数之间")
        parse_labels(args.labels, ids)
        if not math.isfinite(args.observe_seconds) or args.observe_seconds < 0:
            raise ValueError("--observe-seconds 需为非负有限数")
        if getattr(args, "full_identity", False):
            from vendor_identity import validate_bus_scope
            validate_bus_scope(ids)
            if not args.isolated_low_id_bus or args.expect_count != len(ids):
                raise ValueError("完整身份读取须声明 --isolated-low-id-bus，且 --expect-count 等于完整节点清单长度")
        elif getattr(args, "isolated_low_id_bus", False):
            raise ValueError("--isolated-low-id-bus 仅与 --full-identity 一起使用")


def finish_point_job(result, args):
    if args.action in ("move-wait", "sequence"):
        axes = result.pop("axes")
        if axes:
            result.update(axes[0])
        else:
            result.update(can_id=args.can_id, segments=[])
    if args.action == "move-wait":
        segment = (result.get("segments") or [None])[0] or {}
        result.update(requested=args.target, mode="relative" if args.relative else "absolute",
                      target=segment.get("target"),
                      actual=segment.get("actual_at_arrival", segment.get("position")),
                      arrival_s=segment.get("arrival_s"), result=segment.get("result"))
    return result


def save_json(path, result):
    target = Path(path).resolve()
    try:
        target.parent.mkdir(parents=True, exist_ok=True)
        with target.open("x", encoding="utf-8") as handle:
            json.dump(result, handle, ensure_ascii=False, indent=2)
        result["output"] = str(target)
    except Exception as exc:
        result["output_error"] = f"{type(exc).__name__}: {exc}"


def run(session, args):
    action = args.action
    ids = node_list(args.can_ids) if getattr(args, "can_ids", None) else [args.can_id]
    if action == "monitor":
        return monitor(session, ids, split_refs(args.sources), args.seconds, args.interval_ms, args.output)
    if action == "identity":
        result = identity(session, ids, args)
        if getattr(args, "output", None):
            save_json(args.output, result)
            if result.get("output_error"):
                result["ok"] = False
        return result
    if action == "capture-many":
        from temporary_pdo import capture_many
        return capture_many(session, ids, args)
    if action == "stop-all":
        return stop_all(session, ids)
    if action == "disable-all":
        return disable_all(session, ids)
    if action == "param-roundtrip":
        return param_roundtrip(session, args.can_id, args.object, args.value)
    if action == "velocity-run":
        result = velocity_run(session, args.can_id, args)
    else:
        observe = [i for i in ids if i != args.axis] if action == "axis-move" else ()
        mode = {"queue": "queue", "multi-move": "parallel"}.get(action, "single")
        result = finish_point_job(point_job(session, action, point_plans(args, ids), args, mode, observe), args)
        if action == "multi-move":
            result["timing"] = timing_report(result["axes"])
            result["sync_note"] = NOT_SYNC_NOTE
    co.mark_simulated(result, session)  # before saving, so the --output file carries the marks too
    if args.output:
        save_json(args.output, result)
    return result
