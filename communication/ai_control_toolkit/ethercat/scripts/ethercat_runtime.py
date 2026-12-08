"""One EtherCAT owner, cyclic PDO exchange, loopback command interface."""
from __future__ import annotations

import csv
import ctypes
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
import queue
import struct
import subprocess
import sys
import threading
import time
import urllib.error
import urllib.request

from zeroerr_ethercat import (
    Connection, as_text, backend, decode, dictionary, emit, encode, key, resolve,
)


def request(port, payload):
    data = json.dumps(payload).encode()
    req = urllib.request.Request(f"http://127.0.0.1:{port}/", data=data,
                                 headers={"Content-Type": "application/json"})
    try:
        with urllib.request.urlopen(req, timeout=15) as response:
            return json.load(response)
    except urllib.error.URLError as exc:
        raise RuntimeError("持续通讯服务不可用；先运行 serve") from exc


def service_available(port):
    try:
        return request(port, {"action": "ping"}).get("service") == "zeroerr-ethercat"
    except RuntimeError:
        return False


def connect_service(args):
    if not args.interface or args.slave is None:
        raise ValueError("connect 需要 --interface 和 --slave")
    if service_available(args.port):
        return request(args.port, {"action": "status", "interface": args.interface, "slave": args.slave})
    entry = Path(__file__).with_name("zeroerr_ethercat.py")
    command = [sys.executable, "-B", "-u", str(entry), "--port", str(args.port),
               "--interface", args.interface, "--slave", str(args.slave),
               "serve", "--period-ms", str(args.period_ms)]
    command.extend(["--sync", args.sync])
    process = subprocess.Popen(command, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE,
                               stderr=subprocess.STDOUT, encoding="utf-8",
                               start_new_session=sys.platform != "win32",
                               creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0))
    line = process.stdout.readline()
    process.stdout.close()
    if not line:
        raise RuntimeError(f"通讯服务启动失败，退出码 {process.wait()}")
    result = json.loads(line)
    if not result.get("ok"):
        raise RuntimeError(result.get("error", line))
    result["pid"] = process.pid
    return result


def wait_capture(port, capture_id, seconds):
    deadline = time.monotonic() + seconds + 15
    while time.monotonic() < deadline:
        result = request(port, {"action": "capture-result", "capture_id": capture_id})
        if not result.get("pending"):
            return result
        time.sleep(0.2)
    raise TimeoutError("采集结果未返回")


def position_target(current, target, relative):
    return target + current if relative else target


class Runtime:
    def __init__(self, connection, slave, period_ms, sync="free"):
        self.connection = connection
        self.master = connection.master
        self.slave_number = slave
        if connection.count != 1 or slave != 1:
            raise NotImplementedError("当前运动入口支持单从站；多从站可使用 discover 和 CoE 参数读取")
        if period_ms <= 0:
            raise ValueError("周期必须大于 0")
        self.device = self.master.slaves[slave - 1]
        self.period = period_ms / 1000
        self.sync = sync
        self.origin = time.perf_counter()
        self.next_tick = self.origin
        self.previous_tick = None
        self.running = True
        self.enabled = False
        self.motion = None
        self.last_error = None
        self.capture = None
        self.capture_results = {}
        self.sequence = 0
        self.snapshot = {}
        self.missing_wkc = 0
        self.dc_integral = 0
        self.bus_error = None
        self.outputs = {0x607A: self.read_value("Pos"), 0x60FF: 0, 0x6071: 0,
                        0x6072: self.read_value("0x6072"), 0x6040: 0, 0x6060: 3}
        self.rated_ma = self.read_value("RatedCurrent")
        self.rx = self.pdo_layout([0x1605])
        self.tx = self.pdo_layout([0x1A06, 0x1A1F, 0x1A07])
        self.device.setup_func = self.configure
        self.device.dc_sync(False, 0)
        if self.sync == "dc":
            self.master.config_dc()
            self.device.dc_sync(True, round(self.period * 1e9))
        self.master.config_map()
        self.device.output = self.encode_outputs()
        self.master.send_processdata()
        self.master.receive_processdata(2000)
        self.pump_for(0.1)
        self.master.state = backend().OP_STATE
        self.master.write_state()
        self.pump_until(lambda: self.master.state_check(backend().OP_STATE, 0) == backend().OP_STATE,
                        3, "EtherCAT OP")
        self.cycle()

    def read_value(self, ref):
        obj = resolve(ref)
        return decode(self.device.sdo_read(obj["index"], obj["subindex"]), obj)

    def write_value(self, ref, value):
        obj = resolve(ref)
        self.device.sdo_write(obj["index"], obj["subindex"], encode(value, obj))

    def pdo_layout(self, indices):
        import xml.etree.ElementTree as ET
        from zeroerr_ethercat import ESI, number
        device = ET.parse(ESI).getroot().find("Descriptions/Devices/Device")
        all_pdos = device.findall("RxPdo") + device.findall("TxPdo")
        layout = []
        for index in indices:
            pdo = next(p for p in all_pdos if number(p.findtext("Index")) == index)
            for field in pdo.findall("Entry"):
                idx = number(field.findtext("Index", "0"))
                sub = number(field.findtext("SubIndex", "0"))
                bits = number(field.findtext("BitLen"))
                if bits % 8:
                    raise ValueError("PDO 字段需按字节对齐")
                layout.append((idx, sub, bits // 8))
        return layout

    def configure(self, device):
        for index, assignments in ((0x1C12, [0x1605]), (0x1C13, [0x1A06, 0x1A1F, 0x1A07])):
            device.sdo_write(index, 0, b"\0")
            for sub, pdo in enumerate(assignments, 1):
                device.sdo_write(index, sub, struct.pack("<H", pdo))
            device.sdo_write(index, 0, bytes([len(assignments)]))
        if self.sync != "dc":
            device.sdo_write(0x1C32, 1, struct.pack("<H", 0 if self.sync == "free" else 1))
            device.sdo_write(0x1C33, 1, struct.pack("<H", 0 if self.sync == "free" else 34))

    def encode_outputs(self):
        parts = []
        for index, sub, size in self.rx:
            value = self.outputs.get(index, 0)
            obj = dictionary().get(key(index, sub), {})
            signed = obj.get("datatype") in ("SINT", "INT", "DINT", "LINT")
            parts.append(int(value).to_bytes(size, "little", signed=signed))
        return b"".join(parts)

    def decode_inputs(self):
        raw = self.device.input
        offset = 0
        result = {}
        for index, sub, size in self.tx:
            data = raw[offset:offset + size]
            offset += size
            if index:
                obj = dictionary()[key(index, sub)]
                alias = obj.get("aliases", [obj["name"]])[0]
                result[alias] = decode(data, obj)
        result["CurrentActual_mA"] = result["CurrentActual"] * self.rated_ma / 1000
        return result

    def cycle(self):
        now = time.perf_counter()
        delay = self.next_tick - now
        if delay > 0:
            time.sleep(delay)
        start = time.perf_counter()
        self.next_tick = max(self.next_tick + self.period, start)
        self.device.output = self.encode_outputs()
        self.master.send_processdata()
        wkc = self.master.receive_processdata(2000)
        end = time.perf_counter()
        # Phase-lock host send times to the slave DC clock; one frame per DC period.
        if self.sync == "dc":
            cycle_ns = round(self.period * 1e9)
            delta = (self.master.dc_time - cycle_ns // 2) % cycle_ns
            if delta > cycle_ns // 2:
                delta -= cycle_ns
            self.dc_integral += (delta > 0) - (delta < 0)
            self.next_tick += (-delta / 100 - self.dc_integral / 20) * 1e-9
        self.sequence += 1
        row = {"sample": self.sequence, "host_time_s": end - self.origin,
               "cycle_interval_s": 0 if self.previous_tick is None else start - self.previous_tick,
               "wkc": wkc, "valid": int(wkc == self.master.expected_wkc)}
        self.previous_tick = start
        if row["valid"]:
            row.update(self.decode_inputs())
            self.missing_wkc = 0
        else:
            self.missing_wkc += 1
        row.update({"TargetVelocity": self.outputs[0x60FF], "TargetPosition": self.outputs[0x607A],
                    "TargetTorque": self.outputs[0x6071], "Controlword": self.outputs[0x6040]})
        self.snapshot = row
        if self.enabled and row.get("Statusword", 0) & 8:
            self.outputs[0x60FF] = self.outputs[0x6071] = self.outputs[0x6040] = 0
            self.enabled = False
            self.last_error = f"CiA402 fault: 0x{row.get('ErrorCode', 0):04X}"
        if row["valid"]:
            self.enabled = row["Statusword"] & 0x6F == 0x27
        if self.missing_wkc == 3:
            self.outputs[0x60FF] = self.outputs[0x6071] = self.outputs[0x6040] = 0
            self.enabled = False
            self.last_error = "连续 PDO 通讯失败"
            self.master.read_state()
            self.bus_error = {"state": self.device.state, "al_status": self.device.al_status,
                              "description": backend().al_status_code_to_string(self.device.al_status)}
        if self.capture:
            cap = self.capture
            if end >= cap["next_sample"]:
                cap["rows"].append(row.copy())
                cap["next_sample"] = end + cap["interval"]
            if end >= cap["end"]:
                self.finish_capture()

    def pump_until(self, predicate, seconds, label):
        deadline = time.perf_counter() + seconds
        while time.perf_counter() < deadline:
            self.cycle()
            if predicate():
                return
        self.master.read_state()
        raise TimeoutError(f"{label} 未完成；state={self.device.state}, AL=0x{self.device.al_status:04X}, PDO={self.snapshot}")

    def pump_for(self, seconds):
        end = time.perf_counter() + seconds
        while time.perf_counter() < end:
            self.cycle()

    def disable_drive(self):
        was_enabled = self.enabled
        self.outputs[0x60FF] = self.outputs[0x6071] = 0
        self.outputs[0x6040] = 0
        self.pump_until(lambda: self.snapshot.get("Statusword", 0) & 0x6F == 0x40, 2,
                        "CiA402 失能")
        self.enabled = False
        if was_enabled:
            # Brake engagement precedes physical motor-off by 300 ms on this drive.
            # CiA402 can report disabled before this sequence has completed.
            deadline = time.perf_counter() + 4
            while not (self.read_value("0x60FE") & 1):
                if time.perf_counter() >= deadline:
                    raise TimeoutError("抱闸关闭状态未返回")
                self.pump_for(0.01)
            self.pump_for(0.31)

    def enable(self, mode):
        if self.enabled and self.snapshot.get("ModeDisplay") == mode:
            return
        self.disable_drive()
        self.outputs.update({0x6060: mode, 0x60FF: 0, 0x6071: 0,
                             0x607A: self.snapshot["Pos"]})
        self.pump_until(lambda: self.snapshot.get("ModeDisplay") == mode, 2, "运行模式确认")
        self.pump_for(0.05)
        for control, state in ((6, 0x21), (7, 0x23), (15, 0x27)):
            self.outputs[0x6040] = control
            self.pump_until(lambda: self.snapshot.get("Statusword", 0) & 0x6F == state, 2,
                            f"CiA402 0x{control:04X}")
        self.enabled = True
        self.last_error = None

    def stop(self):
        self.outputs[0x60FF] = 0
        self.outputs[0x6071] = 0
        self.outputs[0x6040] |= 0x100
        self.motion = None
        self.pump_for(0.1)

    def finish_capture(self):
        cap = self.capture
        self.capture = None
        if cap["stop"]:
            self.stop()
        rows = cap["rows"]
        fields = list(dict.fromkeys(name for row in rows for name in row))
        path = Path(cap["path"])
        path.parent.mkdir(parents=True, exist_ok=True)
        # Keep file I/O outside the cycle owner. Rows are immutable after detachment.
        def save():
            try:
                with path.open("w", newline="", encoding="utf-8-sig") as file:
                    writer = csv.DictWriter(file, fieldnames=fields)
                    writer.writeheader()
                    writer.writerows(rows)
                valid = [r for r in rows if r["valid"]]
                speeds = [r["SpdActual"] for r in valid]
                self.capture_results[cap["id"]] = {
                    "ok": True, "capture_id": cap["id"], "output": str(path), "samples": len(rows),
                    "valid_samples": len(valid), "elapsed_s": rows[-1]["host_time_s"] - rows[0]["host_time_s"],
                    "mean_speed_count_s": sum(speeds) / len(speeds) if speeds else None,
                    "mean_current_mA": sum(r["CurrentActual_mA"] for r in valid) / len(valid) if valid else None,
                    "enabled_samples": sum((r["Statusword"] & 0x6F) == 0x27 for r in valid),
                    "position_delta_count": valid[-1]["Pos"] - valid[0]["Pos"] if valid else None,
                    "max_cycle_interval_ms": 1000 * max(r["cycle_interval_s"] for r in rows),
                    "completion_action": "stop" if cap["stop"] else "preserve_motion",
                    "last_error": self.last_error,
                }
            except Exception as exc:
                self.capture_results[cap["id"]] = {"ok": False, "error": str(exc)}
        threading.Thread(target=save, daemon=False).start()

    def handle(self, payload):
        action = payload["action"]
        if payload.get("slave") not in (None, self.slave_number):
            raise ValueError("请求从站与服务连接从站不同")
        if payload.get("interface"):
            from zeroerr_ethercat import normalize_interface
            if normalize_interface(payload["interface"]) != self.connection.interface:
                raise ValueError("请求网卡与服务连接网卡不同")
        if action == "ping":
            return {"ok": True, "service": "zeroerr-ethercat"}
        if action in ("status", "discover"):
            return {"ok": True, "interface": self.connection.interface, "slave": self.slave_number,
                    "enabled": self.enabled, "last_error": self.last_error, "pdo": self.snapshot,
                    "bus_error": self.bus_error,
                    "expected_wkc": self.master.expected_wkc, "period_ms": self.period * 1000, "sync": self.sync}
        if action == "state":
            if payload["state_action"] == "read":
                rows = []
                for ref in payload["refs"]:
                    rows.extend(self.connection.read(self.slave_number, [ref]))
                    self.cycle()
                return {"ok": True, "slave": self.slave_number, "rows": rows}
            rows = []
            for item in payload["items"]:
                ref, _, value = item.partition("=")
                obj = resolve(ref)
                if obj["index"] in self.outputs:
                    raise ValueError("此对象由周期 PDO 管理，请使用 motion/stop/disable")
                before = self.read_value(ref)
                self.write_value(ref, value)
                after = self.read_value(ref)
                if encode(after, obj) != encode(value, obj):
                    raise RuntimeError(f"读回不同: {ref}={after}")
                rows.append({"ref": ref, "before": before, "after": after})
                self.cycle()
            return {"ok": True, "rows": rows}
        if action == "motion":
            for name, alias in (("accel", "Accel"), ("decel", "Decel")):
                if payload.get(name) is not None:
                    self.write_value(alias, payload[name])
            mode = payload["mode"]
            if mode == "velocity":
                self.enable(3)
                self.outputs.update({0x60FF: payload["speed"], 0x6040: 15})
            elif mode == "position":
                self.write_value("ProfileVelocity", payload["speed"])
                self.enable(1)
                # This drive implements absolute PP; relative requests become absolute targets.
                target = position_target(self.snapshot["Pos"], payload["target"], payload.get("relative"))
                self.outputs.update({0x6040: 15, 0x607A: target})
                self.pump_for(0.01)
                self.outputs[0x6040] = 0x3F
            elif mode == "current":
                self.enable(4)
                self.outputs.update({0x6071: round(payload["ma"] * 1000 / self.rated_ma), 0x6040: 15})
            self.motion = mode
            self.pump_for(0.02)
            return {"ok": True, "mode": mode, "pdo": self.snapshot}
        if action == "save":
            self.device.sdo_write(0x1010, 1, b"save")
            deadline = time.perf_counter() + 8
            while time.perf_counter() < deadline:
                self.pump_for(0.1)
                value = self.read_value("StoreParameters")
                if value == 2:
                    return {"ok": True, "command": "save", "value": value, "saved": True}
            raise TimeoutError(f"保存状态未到 2，当前 {value}")
        if action == "stop":
            self.stop()
        elif action == "disable":
            self.disable_drive()
        elif action == "fault-reset":
            self.outputs.update({0x60FF: 0, 0x6071: 0, 0x6040: 0x80})
            self.enabled = False
            self.pump_for(0.05)
            self.outputs[0x6040] = 0
            self.pump_for(0.05)
        elif action == "close":
            self.disable_drive()
            self.running = False
        elif action == "capture":
            if self.capture:
                raise RuntimeError("已有采集运行")
            if payload["seconds"] <= 0:
                raise ValueError("采集时长必须大于 0")
            now = time.perf_counter()
            capture_id = str(time.time_ns())
            self.capture = {"id": capture_id, "path": payload["output"], "rows": [],
                            "end": now + payload["seconds"], "next_sample": now,
                            "interval": payload.get("interval_ms", 0) / 1000,
                            "stop": payload.get("stop_after_capture", False)}
            return {"ok": True, "capture_id": capture_id}
        elif action == "capture-result":
            return self.capture_results.get(payload["capture_id"], {"ok": True, "pending": True})
        else:
            raise ValueError(f"未知命令: {action}")
        return {"ok": True, "enabled": self.enabled, "pdo": self.snapshot, "last_error": self.last_error}


def serve(args):
    requests = queue.Queue()

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *unused):
            pass

        def do_POST(self):
            try:
                payload = json.loads(self.rfile.read(int(self.headers["Content-Length"])))
                done = threading.Event()
                result = {}
                requests.put((payload, done, result))
                if not done.wait(12):
                    response = {"ok": False, "error": "通讯线程未返回"}
                else:
                    response = result["response"]
                data = json.dumps(response, ensure_ascii=False).encode()
                self.send_response(200)
                self.send_header("Content-Type", "application/json; charset=utf-8")
                self.send_header("Content-Length", str(len(data)))
                self.end_headers()
                self.wfile.write(data)
            except (BrokenPipeError, ConnectionResetError):
                pass

    server = ThreadingHTTPServer(("127.0.0.1", args.port), Handler)
    server.daemon_threads = True
    timer = ctypes.windll.winmm if hasattr(ctypes, "windll") else None
    if timer:
        timer.timeBeginPeriod(1)
        ctypes.windll.kernel32.SetPriorityClass(ctypes.windll.kernel32.GetCurrentProcess(), 0x80)
    try:
        with Connection(args.interface) as connection:
            runtime = Runtime(connection, args.slave, args.period_ms, args.sync)
            threading.Thread(target=server.serve_forever, daemon=True).start()
            emit({"ok": True, "service": "zeroerr-ethercat", "port": args.port,
                  "status": runtime.handle({"action": "status"})})
            try:
                while runtime.running:
                    runtime.cycle()
                    try:
                        payload, done, result = requests.get_nowait()
                    except queue.Empty:
                        continue
                    try:
                        result["response"] = runtime.handle(payload)
                    except Exception as exc:
                        if payload.get("action") == "motion":
                            runtime.outputs.update({0x60FF: 0, 0x6071: 0, 0x6040: 0})
                            runtime.enabled = False
                            runtime.pump_for(0.05)
                        result["response"] = {"ok": False, "error": f"{type(exc).__name__}: {exc}"}
                    finally:
                        done.set()
            finally:
                runtime.outputs.update({0x60FF: 0, 0x6071: 0, 0x6040: 0})
                runtime.enabled = False
                runtime.pump_for(0.05)
                if runtime.capture:
                    runtime.finish_capture()
                connection.master.state = backend().INIT_STATE
                connection.master.write_state()
                runtime.device.dc_sync(False, 0)
    finally:
        server.server_close()
        if timer:
            timer.timeEndPeriod(1)
