"""CANopen SDO, PDO and CiA402 operations using ZeroErr's public EDS."""
from __future__ import annotations

import argparse
import json
import math
import os
from pathlib import Path
import queue
import re
import sys
import time
import struct
import threading
from contextlib import contextmanager

import can
import canopen
from canopen.objectdictionary import ODRecord, ODVariable
from canopen.sdo.exceptions import SdoAbortedError, SdoCommunicationError
from capture_data import CaptureData

ROOT = Path(__file__).resolve().parents[1]
EDS = ROOT.parents[1] / "reference/ZeroErr Driver_V1.5.eds"
CANOPEN_DICTIONARY = ROOT.parents[1] / "reference/canopen.json"
ALIASES = {
    "DeviceType": "0x1000", "ErrorRegister": "0x1001", "VendorId": "0x1018:1",
    "ProductCode": "0x1018:2", "RevisionNumber": "0x1018:3", "StoreParameters": "0x1010:1",
    "Controlword": "0x6040", "Statusword": "0x6041", "ErrorCode": "0x603F",
    "OperationMode": "0x6060", "ModeDisplay": "0x6061", "Pos": "0x6064",
    "SpdActual": "0x606C", "Speed": "0x60FF", "TargetPosition": "0x607A",
    "ProfileVelocity": "0x6081", "Accel": "0x6083", "Decel": "0x6084",
    "TargetTorque": "0x6071", "TorqueActual": "0x6077", "CurrentActual": "0x6078",
    "RatedCurrent": "0x6075", "VBus": "0x6079", "MotorEncPos": "0x2240",
    "DualEncoderDifference": "0x2241", "SupportedModes": "0x6502",
}
DEFAULT_SOURCES = "Pos,SpdActual,CurrentActual,TorqueActual,Statusword"


def error_details(exc, session=None):
    return {"error": f"{type(exc).__name__}: {exc}",
            **getattr(exc, "context", session.error_context() if session else {})}


class ContextSdoClient(canopen.sdo.SdoClient):
    def __init__(self, rx, tx, od, session, node_id):
        super().__init__(rx, tx, od)
        self.session, self.node_id = session, node_id
        self.last_response = None

    def on_response(self, can_id, data, timestamp):
        self.last_response = {"can_id": can_id, "length": len(data), "hex": bytes(data).hex()}
        super().on_response(can_id, data, timestamp)

    def read_response(self):
        response = super().read_response()
        if len(response) != 8:
            raise ValueError(f"SDO response length {len(response)}, expected 8")
        return response

    @contextmanager
    def transaction(self, index, subindex, operation):
        self.last_response = None
        self.session.current_object = f"0x{index:04X}:{subindex}"
        self.session.operation = operation
        try:
            yield
        except Exception as exc:
            exc.context = {**self.session.error_context(), "can_id": self.node_id,
                           "last_sdo_response": self.last_response}
            raise

    def upload(self, index, subindex):
        with self.transaction(index, subindex, "sdo_upload"):
            return super().upload(index, subindex)

    def download(self, index, subindex, data, force_segment=False):
        with self.transaction(index, subindex, "sdo_download"):
            return super().download(index, subindex, data, force_segment)


def load_object_dictionary():
    """Load the public EDS and merge mass-production X5072917X objects from the shared canopen.json."""
    od = canopen.import_od(str(EDS))
    if not CANOPEN_DICTIONARY.is_file():
        return od
    doc = json.loads(CANOPEN_DICTIONARY.read_text(encoding="utf-8-sig"))
    existing = set()
    for obj in od.values():
        if isinstance(obj, ODVariable):
            existing.add((obj.index, obj.subindex))
        else:
            for sub in obj.values():
                existing.add((sub.index, sub.subindex))
    grouped = {}
    for row in doc.get("objects", ()):
        idx_s, sub_s = str(row["object"]).split(":")
        idx, sub = int(idx_s, 16), int(sub_s, 0)
        if (idx, sub) not in existing:
            grouped.setdefault(idx, []).append((sub, row))
    for idx, entries in sorted(grouped.items()):
        entries.sort(key=lambda item: item[0])
        if len(entries) == 1 and entries[0][0] == 0 and idx not in od:
            _, row = entries[0]
            var = ODVariable(row["name"], idx, 0)
            var.data_type = int(row["type"])
            var.access_type = str(row["access"])
            var.pdo_mappable = bool(row["pdo"])
            var.min = row.get("min")
            var.max = row.get("max")
            if "default" in row:
                var.default = row["default"]
            od.add_object(var)
        else:
            container = od[idx] if idx in od else ODRecord(f"Object_0x{idx:04X}", idx)
            if idx not in od:
                od.add_object(container)
            for sub, row in entries:
                var = ODVariable(row["name"], idx, sub)
                var.data_type = int(row["type"])
                var.access_type = str(row["access"])
                var.pdo_mappable = bool(row["pdo"])
                var.min = row.get("min")
                var.max = row.get("max")
                if "default" in row:
                    var.default = row["default"]
                container.add_member(var)
    return od


class ContextNode(canopen.RemoteNode):
    def __init__(self, node_id, session):
        self.session = session
        super().__init__(node_id, load_object_dictionary())

    def add_sdo(self, rx_cobid, tx_cobid):
        client = ContextSdoClient(rx_cobid, tx_cobid, self.object_dictionary, self.session, self.id)
        self.sdo_channels.append(client)
        return client


def emit(value):
    print(json.dumps(value, ensure_ascii=False), flush=True)


def object_key(variable):
    return f"0x{variable.index:04X}:{variable.subindex}"


def variables(od):
    for obj in od.values():
        if isinstance(obj, ODVariable):
            yield obj
        else:
            yield from obj.values()


def resolve(od, ref):
    ref = next((v for k, v in ALIASES.items() if k.lower() == ref.lower()), ref)
    match = re.fullmatch(r"(?:0x)?([0-9a-fA-F]{4})(?::(0x[0-9a-fA-F]+|\d+))?", ref)
    if match:
        index, sub = int(match[1], 16), int(match[2] or "0", 0)
        obj = od[index]
        if isinstance(obj, ODVariable):
            if sub:
                raise ValueError("标量对象的子索引为 0")
            return obj
        return obj[sub]
    matches = [v for v in variables(od) if v.name.lower() == ref.lower()]
    if len(matches) != 1:
        raise ValueError(f"公开 EDS 中没有唯一对象 {ref}；使用 dictionary 查询")
    return matches[0]


def metadata(variable):
    return {"object": object_key(variable), "name": variable.name, "type": variable.data_type,
            "bits": len(variable), "access": variable.access_type, "pdo": variable.pdo_mappable,
            "min": variable.min, "max": variable.max}


def check_value(variable, value):
    if "w" not in variable.access_type:
        raise ValueError(f"只读对象：{object_key(variable)}")
    if variable.min is not None and value < variable.min or variable.max is not None and value > variable.max:
        raise ValueError(f"{variable.name} 超出公开 EDS 范围")
    return variable.encode_raw(value)


def positive(value):
    number = float(value)
    if not math.isfinite(number) or number <= 0:
        raise argparse.ArgumentTypeError("需要有限正数")
    return number


def candidates(text):
    result = []
    for part in text.split(","):
        left, dash, right = part.partition("-")
        result.extend(range(int(left), int(right) + 1) if dash else [int(left)])
    if not result or any(n < 1 or n > 127 for n in result):
        raise ValueError("CANopen Node ID 范围为 1–127")
    return list(dict.fromkeys(result))


def bus_options(args):
    interface = args.interface or os.environ.get("ZEROERR_CAN_INTERFACE")
    channel = args.channel if args.channel is not None else os.environ.get("ZEROERR_CAN_CHANNEL")
    if sys.platform == "win32" and not interface and channel is None:
        interface, channel = "ecan", "0"
    if not interface or channel is None:
        raise ValueError("指定 --interface 和 --channel，或设置 ZEROERR_CAN_INTERFACE/CHANNEL")
    opts = {"interface": interface, "channel": channel, "bitrate": args.bitrate}
    if interface in ("gs_usb", "canalystii", "ecan"):
        opts["channel"] = int(channel)
    if interface == "slcan":
        opts["tty_baudrate"] = args.serial_baud
    return opts


def make_bus(args):
    opts = bus_options(args)
    if opts["interface"] == "ecan":
        from ecan_bus import ECanBus, resolve_dll
        dll = resolve_dll(args.dll)
        opts.pop("interface")
        return ECanBus(**opts, dll=dll, device_type=args.device_type, device_index=args.device_index)
    return can.Bus(**opts, ignore_config=True)


class Session:
    def __init__(self, args, bus=None):
        self.args = args
        self.stage, self.current_object, self.operation = "connect", None, None
        self.observed = {}
        self.nmt_requested = None
        self.pdo_prepared = False
        self.network = canopen.Network(bus=bus if bus is not None else make_bus(args))
        try:
            self.network.connect()
        except BaseException:
            self.network.bus.shutdown()
            raise
        self.nodes = {}
        self.node = self.get_node(args.can_id) if args.can_id else None

    def get_node(self, node_id):
        if node_id not in self.nodes:
            node = self.network.add_node(ContextNode(node_id, self))
            node.sdo.RESPONSE_TIMEOUT = self.args.timeout
            node.sdo.MAX_RETRIES = 1
            self.nodes[node_id] = node
        return self.nodes[node_id]

    @property
    def od(self):
        return self.node.object_dictionary

    def error_context(self):
        return {"stage": self.stage, "can_id": self.args.can_id, "object": self.current_object,
                "operation": self.operation, "current_state": {
                    "nmt_requested": self.nmt_requested,
                    "last_observed": {k: {"value": v[0], "age_s": time.monotonic() - v[1]}
                                      for k, v in self.observed.items()}}}

    @contextmanager
    def phase(self, name):
        previous = self.stage
        self.stage = name
        try:
            yield
        except Exception as exc:
            if not hasattr(exc, "context"):
                exc.context = self.error_context()
            raise
        finally:
            self.stage = previous

    def set_nmt(self, state):
        self.current_object, self.operation = None, "nmt"
        self.node.nmt.state = state
        self.nmt_requested = state

    def final_state(self):
        with self.phase("final_state"):
            return {ref: self.read(ref) for ref in ("Statusword", "ErrorCode", "ModeDisplay", "Pos", "SpdActual")}

    def read(self, ref):
        obj = resolve(self.od, ref)
        raw = self.node.sdo.upload(obj.index, obj.subindex)
        value = obj.decode_raw(raw)
        if obj.index in (0x6040, 0x6041, 0x603F, 0x6061, 0x6064, 0x606C):
            self.observed[object_key(obj)] = (value, time.monotonic())
        return value

    def write(self, ref, value, verify=True):
        obj = resolve(self.od, ref)
        self.node.sdo.download(obj.index, obj.subindex, check_value(obj, value))
        if verify:
            actual = self.read(ref)
            if actual != value:
                raise RuntimeError(f"读回不一致：{ref}，写入 {value}，实际 {actual}")
            return actual

    def fault_check(self):
        self.network.check()
        if self.read("Statusword") & 8:
            raise RuntimeError(f"驱动故障 0x{self.read('ErrorCode'):04X}")

    def wait_for(self, predicate, label, seconds=3):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            if predicate():
                return
            self.fault_check()
            time.sleep(.01)
        raise TimeoutError(label)

    def disable(self):
        was_enabled = self.read("Statusword") & 0x6f == 0x27
        self.write("Controlword", 0, False)
        self.wait_for(lambda: self.read("Statusword") & 0x6f == 0x40, "等待失能超时")
        if was_enabled:
            time.sleep(.31)  # Public manual: >300 ms between servo off/on.

    def stop(self):
        with self.phase("stop_command"):
            control = self.read("Controlword")
            self.write("Controlword", control | 0x100, False)
        timeout = getattr(self.args, "stop_timeout", 5.0)
        speed_limit = getattr(self.args, "stop_speed_tolerance", 10)
        pos_limit = getattr(self.args, "stop_position_tolerance", 2)
        stable_for = getattr(self.args, "stop_stable_seconds", .2)
        start, stable_start, positions = time.monotonic(), None, []
        stopped = False
        with self.phase("stop_confirmation"):
            while time.monotonic() - start < timeout:
                speed, pos = self.read("SpdActual"), self.read("Pos")
                now = time.monotonic()
                if abs(speed) <= speed_limit:
                    if stable_start is None:
                        stable_start = now
                    positions.append(pos)
                    if max(positions) - min(positions) > pos_limit:
                        stable_start, positions = now, [pos]
                    if now - stable_start >= stable_for:
                        stopped = True
                        break
                else:
                    stable_start, positions = None, []
                self.fault_check()
                time.sleep(.02)
            state = self.final_state()
        return {"action": "halt", "halt_sent": True, "stopped": stopped,
                "verification_elapsed_s": time.monotonic() - start, "final_state": state,
                "criteria": {"speed_tolerance_count_s": speed_limit, "position_tolerance_count": pos_limit,
                             "stable_seconds": stable_for, "timeout_s": timeout}}

    def enable(self, mode):
        status = self.read("Statusword")
        if status & 8:
            self.fault_check()
        if status & 0x6f == 0x27 and self.read("ModeDisplay") == mode:
            return
        self.disable()
        # Targets are defined before enabling, with no software-reset command.
        self.write("Speed", 0)
        self.write("TargetTorque", 0)
        self.write("TargetPosition", self.read("Pos"))
        self.write("OperationMode", mode)
        self.wait_for(lambda: self.read("ModeDisplay") == mode, "运行模式未切换")
        self.set_nmt("OPERATIONAL")
        for command, state in ((6, 0x21), (7, 0x23), (15, 0x27)):
            self.write("Controlword", command, False)
            self.wait_for(lambda: self.read("Statusword") & 0x6f == state, "CiA402 状态转换超时")
        time.sleep(.5)  # Public manual: wait 500 ms after servo on before motion.

    def motion(self, args):
        for key, alias in (("accel", "Accel"), ("decel", "Decel")):
            if getattr(args, key, None) is not None:
                self.write(alias, getattr(args, key))
        modes = {"position": 1, "velocity": 3, "current": 4}
        with self.phase("enable"):
            self.enable(modes[args.mode])
        if args.mode == "velocity":
            self.write("Speed", args.speed)
            self.write("Controlword", 15, False)
        elif args.mode == "position":
            self.write("ProfileVelocity", args.speed)
            target = args.target + self.read("Pos") if args.relative else args.target
            self.write("Controlword", 15, False)
            self.wait_for(lambda: not (self.read("Statusword") & 0x1000), "PP 触发位未清除")
            self.write("TargetPosition", target)
            self.write("Controlword", 0x3f, False)
            self.wait_for(lambda: bool(self.read("Statusword") & 0x1000), "PP 目标未确认")
            self.write("Controlword", 0x2f, False)
        else:
            rated = self.read("RatedCurrent")
            if rated <= 0 or not math.isfinite(args.ma):
                raise ValueError("额定电流必须为正，目标电流必须为有限数")
            self.write("TargetTorque", round(args.ma * 1000 / rated))
            self.write("Controlword", 15, False)

    def configure_pdo(self, refs, period_ms):
        if not 1 <= period_ms <= 6553:
            raise ValueError("PDO interval-ms 范围 1–6553：Inhibit Time 为 uint16 × 100 μs")
        layout = pdo_layout(self.od, refs)
        if self.read("Statusword") & 0x6f == 0x27:
            raise ValueError("PDO 映射在失能时配置；正在运动时使用现有 PDO 或 SDO 采集")
        self.set_nmt("PRE-OPERATIONAL")
        result = []
        for number in range(1, 5):
            pdo = self.node.tpdo[number]
            pdo.read()
            pdo.clear()
            if number <= len(layout):
                for obj in layout[number - 1]:
                    pdo.add_variable(obj.index, obj.subindex)
                pdo.trans_type, pdo.event_timer, pdo.inhibit_time = 255, period_ms, period_ms * 10
                pdo.enabled = True
            else:
                pdo.enabled = False
            # This EDS represents mappings as ARRAY, whose active length becomes
            # zero during remapping. Write explicit slot indices, not values().
            flags = 0 if pdo.rtr_allowed else 0x40000000
            pdo.com_record[1].raw = pdo.cob_id | 0x80000000 | flags
            pdo.map_array[0].raw = 0
            for slot, var in enumerate(pdo, 1):
                pdo.map_array[slot].raw = var.index << 16 | var.subindex << 8 | var.length
            pdo.map_array[0].raw = len(pdo.map)
            if pdo.enabled:
                pdo.com_record[2].raw = pdo.trans_type
                pdo.com_record[3].raw = pdo.inhibit_time
                pdo.com_record[5].raw = pdo.event_timer
                pdo.com_record[1].raw = pdo.cob_id | flags
            pdo.read()
            result.append({"pdo": number, "enabled": pdo.enabled,
                           "event_timer_ms": pdo.event_timer, "inhibit_time_100us": pdo.inhibit_time,
                           "objects": [object_key(v.od) for v in pdo]})
        self.pdo_prepared = True
        return result

    def close(self):
        self.network.disconnect()


def pdo_layout(od, refs):
    groups, group, bits = [], [], 0
    for ref in refs:
        obj = resolve(od, ref)
        if not obj.pdo_mappable or "r" not in obj.access_type or not 0 < len(obj) <= 64:
            raise ValueError(f"{ref} 不支持 TxPDO 映射")
        if bits + len(obj) > 64:
            groups.append(group)
            group, bits = [], 0
        group.append(obj)
        bits += len(obj)
    if group:
        groups.append(group)
    if len(groups) > 4:
        raise ValueError("公开 EDS 提供 4 个 TxPDO，每个最多 8 字节；减少通道")
    return groups


class Capture:
    def __init__(self, session, refs, method, path=None, interval_ms=10):
        self.session, self.refs, self.method = session, refs, method
        self.events = queue.Queue()
        self.callbacks = []
        self.start = time.monotonic()
        self.end = None
        self.active = False
        self.lock = threading.Lock()
        self.closed = False
        self.targets = {object_key(resolve(session.od, ref)): ref for ref in refs}
        self.intervals = {key: interval_ms / 1000 for key in self.targets}
        if not self.targets or len(self.targets) != len(refs):
            raise ValueError("sources 必须包含非重复的公开对象")
        rated = session.read("RatedCurrent")
        if rated <= 0 and any(key in self.targets for key in ("0x6077:0", "0x6078:0")):
            raise ValueError("额定电流必须为正，才能换算电流")
        self.initial_settings = {ref: session.read(ref) for ref in
                                 ("ModeDisplay", "Speed", "TargetPosition", "TargetTorque", "Accel", "Decel")}
        self.data = CaptureData(self.targets, rated, path, emit)

    def begin(self, seconds):
        with self.lock:
            self.start = time.monotonic()
            self.end = self.start + seconds
            self.active = True

    def end_window(self):
        with self.lock:
            self.active = False

    def subscribe(self):
        seen = set()
        for pdo in self.session.node.tpdo.values():
            if not self.session.pdo_prepared:
                pdo.read()
            if not pdo.enabled:
                continue
            matches = [(v, self.targets[object_key(v.od)]) for v in pdo if object_key(v.od) in self.targets]
            if not matches:
                continue
            seen.update(object_key(v.od) for v, _ in matches)
            period = max(pdo.event_timer or 0, (pdo.inhibit_time or 0) / 10) / 1000
            if period > 0 and pdo.trans_type >= 254:
                for var, _ in matches:
                    self.intervals[object_key(var.od)] = period
            def callback(received, matches=matches):
                with self.lock:
                    now = time.monotonic()
                    if not self.active or now > self.end:
                        return
                    try:
                        rows = [{"host_elapsed_s": now - self.start, "receive_timestamp_s": received.timestamp,
                                 "method": "pdo", "pdo": received.cob_id, "object": object_key(var.od),
                                 "name": ref, "value": var.raw, "read_duration_s": ""} for var, ref in matches]
                        self.events.put(rows)
                    except Exception as exc:
                        exc.context = {"stage": "pdo_decode", "can_id": self.session.args.can_id,
                                       "pdo": received.cob_id, "objects": [object_key(v.od) for v, _ in matches]}
                        self.events.put(exc)
            pdo.add_callback(callback)
            self.callbacks.append((pdo, callback))
        missing = set(self.targets) - seen
        if missing:
            raise ValueError(f"当前 TxPDO 未映射 {sorted(missing)}；失能时运行 pdo-config，或改用 --method sdo")

    def sample(self):
        if self.method == "pdo":
            first_error = None
            while not self.events.empty():
                batch = self.events.get_nowait()
                if isinstance(batch, Exception):
                    self.data.errors.append(error_details(batch, self.session))
                    first_error = first_error or batch
                else:
                    self.data.output_batch(batch)
            if first_error:
                raise first_error
        else:
            rows = []
            try:
                for ref in self.refs:
                    start = time.monotonic()
                    if self.end is not None and start >= self.end:
                        break
                    value = self.session.read(ref)
                    end = time.monotonic()
                    rows.append({"host_elapsed_s": end - self.start, "receive_timestamp_s": "",
                        "method": "sdo", "pdo": "", "object": object_key(resolve(self.session.od, ref)),
                        "name": ref, "value": value, "read_duration_s": end - start})
            finally:
                self.data.output_batch(rows)

    def close(self):
        if self.closed:
            return
        self.end_window()
        self.closed = True
        for pdo, callback in self.callbacks:
            with pdo.receive_condition:
                pdo.callbacks.remove(callback)
        if self.method == "pdo":
            self.sample()


def timed_run(session, args, motion=False):
    refs = [v.strip() for v in args.sources.split(",") if v.strip()]
    capture = None
    motion_attempted = False
    capture_started = False
    completed = False
    result = {"ok": True, "completion_action": args.after, "requested_seconds": args.seconds,
              "final_state": None,
              "can_id": session.args.can_id, "protocol": "canopen",
              "dictionary_source": CANOPEN_DICTIONARY.name if CANOPEN_DICTIONARY.is_file() else EDS.name,
              "condition": {k: getattr(args, k, None) for k in
                            ("mode", "speed", "target", "relative", "ma", "accel", "decel", "method", "interval_ms", "sources")},
              "connection": {k: getattr(session.args, k, None) for k in
                             ("interface", "channel", "bitrate", "device_type", "device_index")}}
    start = None
    stop_attempted = False
    try:
        if motion and args.method == "pdo":
            with session.phase("capture_prepare"):
                session.disable()
                session.set_nmt("PRE-OPERATIONAL")
                if args.configure_pdo:
                    with session.phase("pdo_mapping"):
                        result["pdo_configuration"] = session.configure_pdo(refs, args.interval_ms)
        if args.output or not motion:
            with session.phase("capture_initialize"):
                capture = Capture(session, refs, args.method, args.output, args.interval_ms)
            if args.method == "pdo":
                with session.phase("pdo_subscription"):
                    capture.subscribe()
        if motion:
            if args.method == "pdo":
                with session.phase("nmt_operational"):
                    session.set_nmt("OPERATIONAL")
            motion_attempted = True
            with session.phase("motion_start"):
                session.motion(args)
        start = time.monotonic()
        if capture:
            capture.begin(args.seconds)
            start = capture.start
            capture_started = True
        next_sample, next_health = start, start
        while time.monotonic() - start < args.seconds:
            now = time.monotonic()
            if now >= next_health:
                with session.phase("run_monitor"):
                    session.fault_check()
                next_health = now + .2
            if capture and now >= next_sample:
                with session.phase("sampling"):
                    capture.sample()
                next_sample = now + args.interval_ms / 1000
            time.sleep(min(.005, args.interval_ms / 1000))
        completed = True
        result["observed_window_s"] = time.monotonic() - start
        if capture:
            capture.close()
        if args.after == "stop":
            stop_attempted = True
            result["stop"] = session.stop()
            result["ok"] = result["stop"]["stopped"]
            result["final_state"] = result["stop"]["final_state"]
        else:
            result["final_state"] = session.final_state()
    except BaseException as exc:
        result.update(ok=False, **error_details(exc, session))
        result.setdefault("observed_window_s", time.monotonic() - start if start else 0)
        if capture:
            capture.end_window()
        if not stop_attempted and (motion_attempted or (capture_started and args.after == "stop")):
            try:
                result["stop"] = session.stop()
                result["final_state"] = result["stop"]["final_state"]
            except Exception as stop_exc:
                result["stop_error"] = error_details(stop_exc, session)
                try:
                    session.disable()
                except Exception as disable_exc:
                    result["disable_error"] = error_details(disable_exc, session)
    finally:
        if capture:
            try:
                capture.close()
            except Exception as exc:
                result.update(ok=False, capture_close_error=error_details(exc, session))
            result["acquisition_completed"] = completed
            result["initial_drive_settings"] = capture.initial_settings
            result = capture.data.finish(result, capture.intervals)
    result.setdefault("acquisition_completed", completed)
    return result


def adapters():
    result = {"adapters": [], "serial_ports": [], "errors": []}
    if sys.platform == "win32":
        from ecan_bus import resolve_dll
        dll = resolve_dll()
        if dll.is_file():
            result["adapters"].append({"interface": "ecan", "channel": "0", "source": "sdk_candidate", "dll": str(dll)})
    try:
        from gs_usb.gs_usb import GsUsb
        result["adapters"].extend({"interface": "gs_usb", "channel": str(i)} for i, _ in enumerate(GsUsb.scan()))
    except ImportError:
        pass
    except Exception as exc:
        result["errors"].append(str(exc))
    from serial.tools import list_ports
    result["serial_ports"] = [{"device": p.device, "description": p.description} for p in list_ports.comports()]
    return result


def scan_nodes(session, node_ids, probe_timeout):
    rows, errors, silent, checked = [], [], [], []
    scan_complete = True
    with session.phase("discovery"):
        for node_id in node_ids:
            node = session.get_node(node_id)
            node.sdo.RESPONSE_TIMEOUT = probe_timeout
            checked.append(node_id)
            try:
                raw = node.sdo.upload(0x1018, 1)
                if len(raw) != 4:
                    raise ValueError(f"VendorId 长度 {len(raw)}，应为 4 字节")
                vendor = int.from_bytes(raw, "little")
                rows.append({"can_id": node_id, "vendor_id": vendor, "zeroerr": vendor == 0x5a65726f})
            except SdoCommunicationError as exc:
                if node.sdo.last_response is None:
                    silent.append(node_id)
                else:
                    errors.append({**error_details(exc, session), "can_id": node_id})
            except (SdoAbortedError, ValueError, struct.error) as exc:
                errors.append({**error_details(exc, session), "can_id": node_id,
                               "last_sdo_response": node.sdo.last_response})
            except can.CanError as exc:
                errors.append(error_details(exc, session))
                scan_complete = False
                break
            try:
                session.network.check()
            except Exception as exc:
                errors.append(error_details(exc, session))
                scan_complete = False
                break
    return {"ok": scan_complete, "scan_complete": scan_complete, "checked_ids": checked,
            "requested_ids": node_ids, "unresponsive_ids": silent, "errors": errors, "nodes": rows,
            "responding_ids": [r["can_id"] for r in rows if r["zeroerr"]]}


def discover(args):
    opts = bus_options(args)
    channels = args.channels.split(",") if args.channels else [str(opts["channel"])]
    indices = [int(v) for v in args.device_indices.split(",")] if args.device_indices else [args.device_index]
    if any(v < 0 for v in indices) or (opts["interface"] != "ecan" and args.device_indices):
        raise ValueError("device-indices 仅用于 ECanVCI 的非负设备序号")
    node_ids = candidates(args.candidates)
    probes = []
    for index in dict.fromkeys(indices):
        for channel in dict.fromkeys(channels):
            flags = ["--interface", opts["interface"], "--channel", channel, "--bitrate", str(args.bitrate)]
            if opts["interface"] == "ecan":
                flags += ["--device-index", str(index), "--device-type", str(args.device_type)]
                if args.dll:
                    flags += ["--dll", args.dll]
            elif opts["interface"] == "slcan":
                flags += ["--serial-baud", str(args.serial_baud)]
            scope = {"interface": opts["interface"], "device_index": index if opts["interface"] == "ecan" else None,
                     "channel": channel, "bitrate": args.bitrate, "requested_ids": node_ids}
            selected = argparse.Namespace(**{**vars(args), "interface": opts["interface"],
                                             "channel": channel, "device_index": index, "can_id": None})
            session = None
            try:
                session = Session(selected)
                probe = scan_nodes(session, node_ids, args.probe_timeout)
            except Exception as exc:
                probe = {"ok": False, "scan_complete": False, "checked_ids": [], "responding_ids": [],
                         "stage": "adapter_open", **error_details(exc, session)}
            finally:
                if session:
                    session.close()
            probes.append({**probe, "scope": scope, "backend_args": flags})
    result = {"ok": any(p["scan_complete"] for p in probes),
              "scan_complete": all(p["scan_complete"] for p in probes), "probes": probes}
    if len(probes) == 1:
        result.update({key: probes[0].get(key) for key in ("responding_ids", "nodes", "errors", "scope")})
    return result


def parser():
    root = argparse.ArgumentParser(description="ZeroErr CANopen（官网 EDS）")
    root.add_argument("--interface", help="ecan / gs_usb / slcan / pcan / kvaser / socketcan 等 python-can 后端")
    root.add_argument("--channel")
    root.add_argument("--can-id", type=int)
    root.add_argument("--bitrate", type=int, default=1000000)
    root.add_argument("--serial-baud", type=int, default=115200)
    root.add_argument("--dll", help="可选 GCAN DLL 路径；默认按 Python 位数使用包内 DLL")
    root.add_argument("--device-type", type=int, default=4)
    root.add_argument("--device-index", type=int, default=0)
    root.add_argument("--timeout", type=positive, default=.5)
    actions = root.add_subparsers(dest="action", required=True)
    look = actions.add_parser("dictionary")
    look.add_argument("query", nargs="?", default="")
    look.add_argument("--output")
    actions.add_parser("adapters")
    scan = actions.add_parser("discover")
    scan.add_argument("--candidates", default="1-64")
    scan.add_argument("--probe-timeout", type=positive, default=.06)
    scan.add_argument("--device-indices", help="GCAN 设备序号列表，如 0,1；默认仅 device-index")
    scan.add_argument("--channels", help="依次扫描通道列表，如 0,1；默认仅 channel")
    state = actions.add_parser("state").add_subparsers(dest="state_action", required=True)
    state.add_parser("read").add_argument("items", nargs="+")
    state.add_parser("write").add_argument("items", nargs="+")
    stop = actions.add_parser("stop")
    for action in ("disable", "fault-reset", "save"):
        actions.add_parser(action)
    config = actions.add_parser("pdo-config")
    config.add_argument("--sources", default=DEFAULT_SOURCES)
    config.add_argument("--interval-ms", type=int, default=10)
    capture = actions.add_parser("capture")
    motion = actions.add_parser("motion")
    motion.add_argument("mode", choices=["position", "velocity", "current"])
    motion.add_argument("--speed", type=int)
    motion.add_argument("--target", type=int)
    motion.add_argument("--relative", action="store_true")
    motion.add_argument("--ma", type=float)
    motion.add_argument("--accel", type=int)
    motion.add_argument("--decel", type=int)
    motion.add_argument("--configure-pdo", action="store_true")
    for item in (capture, motion):
        item.add_argument("--seconds", type=positive, required=True)
        item.add_argument("--after", choices=["stop", "preserve"], required=True,
                          help="明确指定结束动作：stop=Halt 停止；preserve=保持运动")
        item.add_argument("--method", choices=["sdo", "pdo"], default="sdo")
        item.add_argument("--interval-ms", type=int, default=10)
        item.add_argument("--sources", default=DEFAULT_SOURCES)
        item.add_argument("--output", help="CSV 路径；capture 省略则输出 JSONL")
    for item in (stop, capture, motion):
        item.add_argument("--stop-timeout", type=positive, default=5)
        item.add_argument("--stop-speed-tolerance", type=positive, default=10, help="count/s")
        item.add_argument("--stop-position-tolerance", type=positive, default=2, help="count，确认窗口内位置极差")
        item.add_argument("--stop-stable-seconds", type=positive, default=.2)
    return root


def main(argv=None):
    for stream in (sys.stdout, sys.stderr):
        if hasattr(stream, "reconfigure"):
            stream.reconfigure(encoding="utf-8")
    args = parser().parse_args(argv)
    session = None
    stage = "arguments"
    try:
        if args.action == "dictionary":
            od = load_object_dictionary()
            rows = [metadata(v) for v in variables(od)]
            query = ALIASES.get(args.query, args.query).lower()
            rows = [v for v in rows if query in (v["object"] + " " + v["name"]).lower()]
            source_name = CANOPEN_DICTIONARY.name if CANOPEN_DICTIONARY.is_file() else EDS.name
            result = {"ok": True, "source": source_name, "objects": rows}
            if args.output:
                path = Path(args.output)
                path.parent.mkdir(parents=True, exist_ok=True)
                path.write_text(json.dumps(result, ensure_ascii=False, indent=2), encoding="utf-8")
                result = {"ok": True, "output": str(path.resolve()), "objects": len(rows)}
            emit(result)
            return 0
        if args.action == "adapters":
            emit({"ok": True, **adapters()})
            return 0
        if args.action == "discover":
            result = discover(args)
            emit(result)
            return 0 if result["ok"] else 1
        if args.action != "discover" and (args.can_id is None or not 1 <= args.can_id <= 127):
            raise ValueError("指定 --can-id 1–127")
        if getattr(args, "interval_ms", 10) not in range(1, 65536):
            raise ValueError("interval-ms 范围为 1–65535 ms")
        if args.action == "motion":
            if args.configure_pdo and args.method != "pdo":
                raise ValueError("configure-pdo 与 method pdo 配套使用")
            if args.method == "pdo" and args.configure_pdo and args.interval_ms > 6553:
                raise ValueError("PDO interval-ms 最大 6553 ms")
            if args.mode in ("velocity", "position") and args.speed is None:
                raise ValueError("位置/速度运动需要 --speed")
            if args.mode == "position" and (args.target is None or args.speed <= 0):
                raise ValueError("位置运动需要 --target 和正值 --speed")
            if args.mode == "current" and (args.ma is None or not math.isfinite(args.ma)):
                raise ValueError("电流运动需要有限数 --ma")
        stage = "adapter_open"
        session = Session(args)
        result = {"ok": True, "can_id": args.can_id}
        session.stage = args.action
        if args.action == "state":
            rows = []
            for ref in args.items:
                if args.state_action == "read":
                    rows.append({"ref": ref, "value": session.read(ref)})
                else:
                    name, sep, value = ref.partition("=")
                    if not sep:
                        raise ValueError("使用 NAME=整数")
                    value = int(value, 0)
                    obj = resolve(session.od, name)
                    if obj.index == 0x1010:
                        raise ValueError("保存使用 save 命令")
                    before = session.read(name)
                    after = session.write(name, value) if before != value else before
                    rows.append({"ref": name, "before": before, "after": after})
            result["rows"] = rows
        elif args.action == "stop":
            result.update(session.stop())
            result["ok"] = result["stopped"]
        elif args.action == "disable":
            session.disable()
        elif args.action == "fault-reset":
            session.write("Controlword", 0, False)
            session.write("Controlword", 0x80, False)
            time.sleep(.05)
            session.write("Controlword", 0, False)
            session.wait_for(lambda: not session.read("Statusword") & 8, "故障仍存在")
        elif args.action == "save":
            session.write("StoreParameters", 0x65766173, False)
            session.wait_for(lambda: session.read("StoreParameters") == 2, "保存状态未到 2", 8)
            result["saved"] = True
        elif args.action == "pdo-config":
            with session.phase("pdo_mapping"):
                result["pdo"] = session.configure_pdo(args.sources.split(","), args.interval_ms)
            session.set_nmt("OPERATIONAL")
            result["nmt_requested"] = "OPERATIONAL"
        else:
            result.update(timed_run(session, args, motion=args.action == "motion"))
        emit(result)
        return 0 if result["ok"] else 1
    except (Exception, KeyboardInterrupt) as exc:
        emit({"ok": False, "stage": stage, "can_id": args.can_id, "object": None,
              "current_state": None, **error_details(exc, session)})
        return 1
    finally:
        if session:
            session.close()


if __name__ == "__main__":
    raise SystemExit(main())
