"""ZeroErr EtherCAT entry point; CoE types and indices come from the official ESI."""
from __future__ import annotations

import argparse
from functools import lru_cache
import json
import re
import sys
from pathlib import Path
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
ESI = ROOT.parents[1] / "reference/ZeroErr Driver_V3.2.0.xml"
ALIASES = {
    "DeviceName": "0x1008:0", "HardwareVersion": "0x1009:0", "SoftwareVersion": "0x100A:0",
    "Controlword": "0x6040:0", "Statusword": "0x6041:0", "ErrorCode": "0x603F:0",
    "OperationMode": "0x6060:0", "ModeDisplay": "0x6061:0",
    "Pos": "0x6064:0", "SpdActual": "0x606C:0", "Speed": "0x60FF:0",
    "MotorEncPos": "0x2240:0", "DualEncoderDifference": "0x2241:0",
    "TargetPosition": "0x607A:0", "TargetTorque": "0x6071:0",
    "TorqueActual": "0x6077:0", "CurrentActual": "0x6078:0",
    "RatedCurrent": "0x6075:0", "VBus": "0x6079:0",
    "Accel": "0x6083:0", "Decel": "0x6084:0", "ProfileVelocity": "0x6081:0",
    "FirmwareVersion": "0x2422:0", "SupportedModes": "0x6502:0",
    "AuxiliaryPosition": "0x20A0:0", "StoreParameters": "0x1010:1",
    "SerialNumber": "0x1018:4", "VendorId": "0x1018:1", "ProductCode": "0x1018:2",
}


def number(text):
    text = str(text).strip().replace("#x", "0x")
    return int(text, 16 if text.lower().startswith("0x") else 10)


def key(index, subindex=0):
    return f"0x{index:04X}:{subindex}"


def emit(value):
    print(json.dumps(value, ensure_ascii=False), flush=True)


@lru_cache(maxsize=1)
def dictionary():
    device = ET.parse(ESI).getroot().find("Descriptions/Devices/Device")
    profile = device.find("Profile/Dictionary")
    types = {t.findtext("Name"): t for t in profile.findall("DataTypes/DataType")}
    result = {}
    for obj in profile.findall("Objects/Object"):
        index = number(obj.findtext("Index"))
        dtype = obj.findtext("Type")
        type_node = types.get(dtype)
        items = type_node.findall("SubItem") if type_node is not None else []
        for field in items or [obj]:
            datatype = field.findtext("Type", dtype)
            bits = number(field.findtext("BitSize", obj.findtext("BitSize")))
            array = types.get(datatype)
            array_info = array.find("ArrayInfo") if array is not None else None
            if array_info is not None and items:
                lower = number(array_info.findtext("LBound"))
                count = number(array_info.findtext("Elements"))
                subindices = range(lower, lower + count)
                datatype = array.findtext("BaseType")
                bits //= count
            else:
                subindices = [number(field.findtext("SubIdx", "0"))]
            for sub in subindices:
                result[key(index, sub)] = {
                    "index": index, "subindex": sub,
                    "name": (obj.findtext("Name", "").strip()
                             + (" / " + field.findtext("Name", "").strip() if items else "")
                             + (f" [{sub}]" if array_info is not None and items else "")),
                    "datatype": datatype, "bits": bits,
                    "access": field.findtext("Flags/Access", obj.findtext("Flags/Access", "ro")),
                    "pdo_mapping": field.findtext("Flags/PdoMapping", obj.findtext("Flags/PdoMapping", "")),
                }
    for alias, ref in ALIASES.items():
        if ref in result:
            result[ref].setdefault("aliases", []).append(alias)
    return result


def resolve(ref):
    ref = next((v for n, v in ALIASES.items() if n.lower() == ref.lower()), ref)
    if re.fullmatch(r"(?:0x)?[0-9A-Fa-f]{4}(?::(?:0x[0-9A-Fa-f]+|[0-9]+))?", ref):
        idx, _, sub = ref.partition(":")
        ref = key(int(idx, 16), number(sub or "0"))
        if ref in dictionary():
            return dictionary()[ref]
    matches = [obj for obj in dictionary().values() if obj["name"].lower() == ref.lower()]
    if len(matches) != 1:
        raise ValueError(f"未知或有歧义的 CoE 对象: {ref}; 使用 dictionary 查询")
    return matches[0]


def decode(data, obj):
    if obj["datatype"].startswith("STRING"):
        return data.rstrip(b"\0").decode("utf-8", errors="replace")
    return int.from_bytes(data, "little", signed=obj["datatype"] in ("SINT", "INT", "DINT", "LINT"))


def encode(value, obj):
    if obj["access"] == "ro":
        raise ValueError(f"只读对象: {obj['name']}")
    if obj["datatype"].startswith("STRING"):
        return str(value).encode("utf-8")
    return number(value).to_bytes((obj["bits"] + 7) // 8, "little",
                                 signed=obj["datatype"] in ("SINT", "INT", "DINT", "LINT"))


def backend():
    try:
        import pysoem
    except ImportError as exc:
        requirement = "；Windows 还需 Npcap（WinPcap 兼容模式）" if sys.platform == "win32" else "；macOS 使用系统有线网口和 BPF 访问权限"
        raise RuntimeError("当前 Python 需要安装 pysoem（>=1.1.12）" + requirement) from exc
    return pysoem


def normalize_interface(interface):
    if sys.platform == "win32":
        return interface if interface.startswith("\\Device\\") else "\\Device\\NPF_" + interface
    return interface


def as_text(value):
    return value.decode("utf-8", errors="replace") if isinstance(value, bytes) else str(value)


class Connection:
    def __init__(self, interface):
        self.master = backend().Master()
        self.interface = normalize_interface(interface)

    def __enter__(self):
        try:
            self.master.open(self.interface)
        except OSError as exc:
            if sys.platform == "darwin":
                raise RuntimeError(f"无法打开网口 {self.interface}：{exc}。确认有线网口名称；BPF 权限不足时用 sudo 加当前虚拟环境 Python 的绝对路径运行 discover/connect") from exc
            raise
        try:
            self.count = self.master.config_init()
            if self.count <= 0:
                raise RuntimeError("EtherCAT 从站数为 0；核对网卡和模组 ECAT IN 接口")
            return self
        except BaseException:
            self.master.close()
            raise

    def __exit__(self, *args):
        self.master.close()

    def read(self, slave, refs):
        rows = []
        device = self.master.slaves[slave - 1]
        for ref in refs:
            obj = resolve(ref)
            data = device.sdo_read(obj["index"], obj["subindex"])
            rows.append({"ref": ref, "object": key(obj["index"], obj["subindex"]),
                         "value": decode(data, obj), "raw_hex": data.hex(), "datatype": obj["datatype"]})
        return rows


def parser():
    root = argparse.ArgumentParser(description="ZeroErr EtherCAT / CoE 通讯")
    root.add_argument("--interface", help="Windows: NPF 名称/GUID；macOS: en0/en5 等有线网口名")
    root.add_argument("--slave", type=int, help="EtherCAT 拓扑序号，从 1 开始")
    subs = root.add_subparsers(dest="action", required=True)
    subs.add_parser("adapters")
    subs.add_parser("discover")
    root.add_argument("--port", type=int, default=8792, help="本机持续通讯服务端口")
    serve = subs.add_parser("serve", help="保持 PDO 通讯，其他命令通过此服务执行")
    serve.add_argument("--period-ms", type=float, default=2.0)
    serve.add_argument("--sync", choices=("dc", "free", "sm"), default="free")
    connect = subs.add_parser("connect", help="在后台启动持续通讯服务")
    connect.add_argument("--period-ms", type=float, default=2.0)
    connect.add_argument("--sync", choices=("dc", "free", "sm"), default="free")
    subs.add_parser("status")
    subs.add_parser("stop")
    subs.add_parser("disable")
    subs.add_parser("fault-reset")
    subs.add_parser("close")
    subs.add_parser("save", help="显式保存参数到非易失存储器")
    monitor = subs.add_parser("monitor", help="定时显示 PDO，不改变运动")
    monitor.add_argument("--seconds", type=float, default=5)
    monitor.add_argument("--interval-ms", type=float, default=100)
    motion = subs.add_parser("motion")
    modes = motion.add_subparsers(dest="mode", required=True)
    velocity = modes.add_parser("velocity")
    velocity.add_argument("--speed", type=int, required=True, help="0x60FF，count/s")
    position = modes.add_parser("position")
    position.add_argument("--target", type=int, required=True, help="绝对位置 count；加 --relative 则为位移")
    position.add_argument("--relative", action="store_true")
    position.add_argument("--speed", type=int, required=True)
    current = modes.add_parser("current")
    current.add_argument("--ma", type=float, required=True)
    for mode in (velocity, position, current):
        mode.add_argument("--accel", type=int)
        mode.add_argument("--decel", type=int)
    capture = subs.add_parser("capture", help="PDO 实时采集；默认保持运动")
    capture.add_argument("--seconds", type=float, required=True)
    capture.add_argument("--output", required=True)
    capture.add_argument("--stop-after-capture", action="store_true")
    capture.add_argument("--interval-ms", type=float, default=0)
    look = subs.add_parser("dictionary")
    look.add_argument("query", nargs="?", default="")
    look.add_argument("--output", help="导出整理后的 CoE 字典 JSON")
    state = subs.add_parser("state").add_subparsers(dest="state_action", required=True)
    read = state.add_parser("read")
    read.add_argument("refs", nargs="+")
    write = state.add_parser("write")
    write.add_argument("items", nargs="+")
    return root


def main(argv=None):
    for stream in (sys.stdout, sys.stderr):
        if hasattr(stream, "reconfigure"):
            stream.reconfigure(encoding="utf-8")
    args = parser().parse_args(argv)
    try:
        if args.action == "dictionary":
            rows = [dict(object=ref, **obj) for ref, obj in dictionary().items()
                    if args.query.lower() in (ref + " " + obj["name"] + " " + " ".join(obj.get("aliases", []))).lower()]
            if args.output:
                path = Path(args.output)
                path.parent.mkdir(parents=True, exist_ok=True)
                path.write_text(json.dumps({"source": str(ESI.name), "objects": rows},
                                           ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
                emit({"ok": True, "output": str(path.resolve()), "count": len(rows)})
            else:
                emit({"ok": True, "objects": rows, "count": len(rows)})
            return 0
        if args.action == "adapters":
            emit({"ok": True, "adapters": [{"name": as_text(a.name), "description": as_text(a.desc)}
                                           for a in backend().find_adapters()]})
            return 0
        from ethercat_runtime import request, service_available, serve, wait_capture, connect_service
        if args.action == "connect":
            emit(connect_service(args))
            return 0
        if args.action == "serve":
            if not args.interface or args.slave is None:
                raise ValueError("serve 需要 --interface 和 --slave")
            serve(args)
            return 0
        if args.action == "monitor":
            import time
            if args.seconds <= 0 or args.interval_ms <= 0:
                raise ValueError("时长和显示间隔必须大于 0")
            end = time.monotonic() + args.seconds
            while time.monotonic() < end:
                emit(request(args.port, {"action": "status", "slave": args.slave}))
                time.sleep(args.interval_ms / 1000)
            return 0
        if args.action in ("status", "stop", "disable", "fault-reset", "close", "motion", "capture", "save"):
            payload = vars(args).copy()
            if args.action == "capture":
                payload["output"] = str(Path(args.output).resolve())
            result = request(args.port, payload)
            if result.get("ok") and args.action == "capture":
                result = wait_capture(args.port, result["capture_id"], args.seconds)
            emit(result)
            return 0 if result.get("ok") else 1
        if service_available(args.port):
            result = request(args.port, vars(args))
            emit(result)
            return 0 if result.get("ok") else 1
        if not args.interface:
            raise ValueError("请指定 --interface；adapters 列出网卡")
        if args.action == "state" and (args.slave is None or args.slave < 1):
            raise ValueError("state 需要显式 --slave 拓扑序号")
        with Connection(args.interface) as connection:
            if args.action == "discover":
                connection.master.read_state()
                emit({"ok": True, "interface": connection.interface, "slaves": [
                    {"slave": i + 1, "name": s.name, "vendor_id": hex(s.man),
                     "product_code": hex(s.id), "revision": hex(s.rev), "state": s.state,
                     "al_status": s.al_status} for i, s in enumerate(connection.master.slaves)]})
            else:
                if args.slave > connection.count:
                    raise ValueError(f"仅发现 {connection.count} 个从站")
                if args.state_action == "read":
                    emit({"ok": True, "slave": args.slave, "rows": connection.read(args.slave, args.refs)})
                else:
                    device = connection.master.slaves[args.slave - 1]
                    rows = []
                    for item in args.items:
                        ref, sep, value = item.partition("=")
                        if not sep:
                            raise ValueError("写入格式: 对象=值")
                        obj = resolve(ref)
                        data = encode(value, obj)
                        before = connection.read(args.slave, [ref])[0]
                        device.sdo_write(obj["index"], obj["subindex"], data)
                        after = connection.read(args.slave, [ref])[0]
                        rows.append({"ref": ref, "before": before["value"], "after": after["value"]})
                        if after["raw_hex"] != data.hex():
                            raise RuntimeError(f"写入后读回不同: {rows[-1]}")
                    emit({"ok": True, "slave": args.slave, "rows": rows})
        return 0
    except Exception as exc:
        emit({"ok": False, "error": f"{type(exc).__name__}: {exc}"})
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
