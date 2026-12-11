"""ZeroErr EtherCAT entry point; CoE types and indices come from the official ESI."""
from __future__ import annotations

import argparse
from functools import lru_cache
import json
import math
import os
import re
import sys
from pathlib import Path
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
_LOCAL_ESI = ROOT / "references/esi/ZeroErr Driver_V3.2.0.xml"
ESI = _LOCAL_ESI if _LOCAL_ESI.is_file() else ROOT.parents[1] / "reference/ZeroErr Driver_V3.2.0.xml"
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
# Read once per slave for discover/status so a physical joint can be mapped to its topology number.
IDENTITY = ("DeviceName", "HardwareVersion", "SoftwareVersion", "FirmwareVersion", "SerialNumber",
            "ProductCode", "VendorId")
JOB_COMMANDS = ("move-wait", "sequence", "velocity-run", "queue", "multi-move", "observe", "cyclic-run")
MOTION_JOBS = ("move-wait", "sequence", "velocity-run", "queue", "multi-move", "cyclic-run")
SERVICE_COMMANDS = ("status", "stop", "stop-all", "disable", "disable-all", "fault-reset", "close", "motion",
                    "job-result", "job-cancel", "capture", "save") + JOB_COMMANDS
# Position jobs: the standstill window defaults to the stable window, so a window is always in force.
WINDOW_JOBS = ("move-wait", "sequence", "queue", "multi-move")
# R2-1 decision (2026-10-22): every standstill check needs both the position window and the speed threshold;
# the speed threshold has no safe default. Refused before any command is sent.
STOP_SPEED_REQUIRED = "停稳确认需要同时给出位置窗口与速度阈值（--stop-speed-window）"
STOP_SPEED_DEFAULT_HINT = "作业的停稳窗口默认取稳定阈值，速度阈值没有默认值，须显式给出 --stop-speed-window（count/s）"
# stop / stop-all refused for an incomplete criterion: nothing was sent, say so (2026-10-22 release review).
NO_HALT_NOTE = ("未发 Halt，轴保持原状态（仍在运动的轴不会被停下）；要立即停止先运行不带窗口的 stop / stop-all（只发 Halt），"
                "再同时给出 --stop-window 与 --stop-speed-window 确认停稳")
# A speed threshold not below the motion speed passes an axis still moving at full speed (move-wait --speed 3000
# --stop-speed-window 5000 reported stopped:true while moving). Refused before any command (CLI, service, Client).
SPEED_THRESHOLD_INVALID = "速度阈值不小于运动速度，停稳判据无效；请给出明显小于运动速度的阈值"
# Commands whose --stop-speed-window is compared with --speed: position jobs (profile speed; the threshold is the
# arrival and the standstill rule), velocity-run, motion velocity / position (the standstill rule after Halt).
SPEED_THRESHOLD_ACTIONS = ("move-wait", "sequence", "queue", "multi-move", "velocity-run")
# EtherCAT AL states (ETG.1000): low nibble = state, 0x10 = error indication.
AL_STATES = {1: "INIT", 2: "PRE-OP", 3: "BOOT", 4: "SAFE-OP", 8: "OP"}
# Offline backend: interface "virtual..." (virtual:3, virtual:empty, "virtual:3;lost=2@4") -> virtual_ethercat.py.
VIRTUAL_PREFIX = "virtual"
SIMULATION_NOTE = "离线模拟，数值为模拟值，不代表实物"
POINT_FORMAT = "目标[:abs|rel|q0][:停留秒] 或 q0±N[:abs][:停留秒]"
Q0_TARGET = re.compile(r"q0(?:([+-])(\d+))?", re.IGNORECASE)


def number(text):
    text = str(text).strip().replace("#x", "0x")
    return int(text, 16 if text.lower().startswith("0x") else 10)


def key(index, subindex=0):
    return f"0x{index:04X}:{subindex}"


def emit(value):
    # ASCII only (Chinese as \uXXXX): any console code page or decoder (PowerShell 5.1 on code page 936, a default
    # subprocess on cp936) reads the same JSON; --output files stay UTF-8 (2026-10-22 release review).
    print(json.dumps(value, ensure_ascii=True), flush=True)


def state_name(state):
    """AL state number -> name, e.g. 2 -> PRE-OP, 0x14 -> SAFE-OP+ERROR."""
    if isinstance(state, bool) or not isinstance(state, int):
        return None
    name = AL_STATES.get(state & 0x0F, f"UNKNOWN(0x{state & 0x0F:X})")
    return name + ("+ERROR" if state & 0x10 else "")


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


def read_identity(read):
    """read(ref) -> value. Each field is read on its own; a failed field is reported, never fatal."""
    values, errors = {}, {}
    for ref in IDENTITY:
        try:
            value = read(ref)
        except Exception as exc:
            values[ref] = None
            errors[ref] = f"{type(exc).__name__}: {exc}"
            continue
        values[ref] = hex(value) if ref in ("ProductCode", "VendorId") and isinstance(value, int) else value
    return values, errors


def is_virtual(interface):
    """True for the offline simulation interface; decided by virtual_ethercat when it is importable."""
    if not interface:
        return False
    try:
        import virtual_ethercat
    except ImportError:
        return str(interface).startswith(VIRTUAL_PREFIX)
    return bool(virtual_ethercat.is_virtual(str(interface)))


def backend(interface=None):
    """pysoem for a real adapter; the offline namespace from virtual_ethercat for a virtual interface."""
    if is_virtual(interface):
        try:
            import virtual_ethercat
        except ImportError as exc:
            raise RuntimeError("离线模拟后端 virtual_ethercat.py 不可用（ethercat/scripts/virtual_ethercat.py）；"
                               "virtual 接口不会改用真实网卡") from exc
        return virtual_ethercat.backend()
    try:
        import pysoem
    except ImportError as exc:
        requirement = "；Windows 还需 Npcap（WinPcap 兼容模式）" if sys.platform == "win32" else "；macOS 使用系统有线网口和 BPF 访问权限"
        raise RuntimeError("当前 Python 需要安装 pysoem==1.1.13" + requirement) from exc
    return pysoem


def mark_simulated(result, simulated):
    """Every result from the offline backend says so at the top level."""
    if simulated and isinstance(result, dict):
        result["simulated"] = True
        result["simulation_note"] = SIMULATION_NOTE
    return result


def normalize_interface(interface):
    if is_virtual(interface):
        return interface
    if sys.platform == "win32":
        return interface if interface.startswith("\\Device\\") else "\\Device\\NPF_" + interface
    return interface


def as_text(value):
    return value.decode("utf-8", errors="replace") if isinstance(value, bytes) else str(value)


INIT_SCOPE = "指定网口所接整条 EtherCAT 链：枚举/站址及 AL 状态初始化，不是纯读取"
SERVICE_INIT_SCOPE = (INIT_SCOPE + "；新建周期主站还会写 PDO/Sync 配置、请求 OP、周期发送控制字 0/模式 3/零速度和零力矩；"
                      "不使能、不重放旧目标，但会改变设备通信与控制状态")


def require_init_permission(interface, allow_init=False):
    """Refuse real-bus initialization before loading/opening a backend. Virtual is offline only."""
    if not is_virtual(interface) and allow_init is not True:
        raise ValueError("未初始化 EtherCAT：当前没有可复用的连接，本命令会初始化整条链，不能当作只读。"
                         "先说明影响并取得操作者对该网口/整条链的初始化授权，再显式加 --allow-init（放在子命令前）。"
                         "已有服务请直接 status/state read；不要为了只读请求自动补此参数")


class Connection:
    def __init__(self, interface, *, allow_init=False):
        require_init_permission(interface, allow_init)
        self.api = backend(interface)
        self.master = self.api.Master()
        self.interface = normalize_interface(interface)
        self.simulated = is_virtual(interface)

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

    def write(self, slave, ref, value):
        obj = resolve(ref)
        self.master.slaves[slave - 1].sdo_write(obj["index"], obj["subindex"], encode(value, obj))


def parse_points(items):
    """点位 "目标[:abs|rel|q0][:停留秒]" 或 "q0±N[:abs][:停留秒]" -> 字典；负数目标写成 --point=-5000:rel:1。
    abs 绝对位置；rel 相对本段起点；q0 相对作业开始时该从站的位置（回 q0 写 0:q0 或 q0）。
    q0+4369 与 4369:q0 等价，和 CANopen 的点位写法通用。"""
    points = []
    for item in items or []:
        parts = str(item).strip().split(":")
        if not 1 <= len(parts) <= 3 or not parts[0].strip():
            raise ValueError(f"点位格式为 {POINT_FORMAT}，收到 {item!r}")
        raw = parts[0].strip()
        mode = parts[1].strip().lower() if len(parts) > 1 and parts[1].strip() else None
        if mode not in (None, "abs", "rel", "q0"):
            raise ValueError(f"点位模式只能是 abs、rel 或 q0，收到 {item!r}")
        try:
            dwell = float(parts[2]) if len(parts) > 2 and parts[2].strip() else 0.0
        except ValueError:
            raise ValueError(f"停留秒需为数字，收到 {item!r}") from None
        if not math.isfinite(dwell) or dwell < 0:
            raise ValueError(f"停留秒需为非负有限数，收到 {item!r}")
        match = Q0_TARGET.fullmatch(raw)
        if match:
            if mode == "rel":
                raise ValueError(f"q0±N 是相对作业开始位置的目标，不能再加 rel：{item!r}")
            target = int(match[2] or 0) * (-1 if match[1] == "-" else 1)
            points.append({"target": target, "relative": False, "dwell_s": dwell, "reference": "q0"})
            continue
        if not re.fullmatch(r"[+-]?\d+", raw):
            raise ValueError(f"点位目标须为整数 count 或 q0±N 写法，收到 {item!r}；格式 {POINT_FORMAT}")
        point = {"target": int(raw), "relative": mode == "rel", "dwell_s": dwell}
        if mode == "q0":
            point["reference"] = "q0"
        points.append(point)
    if not points:
        raise ValueError("至少需要一个点位")
    return points


def parse_lane(text):
    """--lane "从站=点位,点位" -> {"slave": n, "points": [...]}，如 2=3000:q0:1,0:q0:1。"""
    slave, sep, rest = str(text).partition("=")
    try:
        value = int(slave)
    except ValueError:
        value = 0
    if not sep or value < 1:
        raise ValueError(f"--lane 格式: 从站=点位,点位，如 2=3000:q0:1,0:q0:1；收到 {text!r}")
    return {"slave": value, "points": parse_points([p for p in rest.split(",") if p.strip()])}


def lanes_from(args):
    if args.lane:
        if args.slaves or args.point:
            raise ValueError("--lane 与 --slaves/--point 二选一")
        lanes = [parse_lane(text) for text in args.lane]
    else:
        if not args.slaves or not args.point:
            raise ValueError(f"{args.action} 需要 --lane，或 --slaves 加 --point")
        points = parse_points(args.point)
        lanes = [{"slave": n, "points": [dict(p) for p in points]} for n in args.slaves]
    numbers = [lane["slave"] for lane in lanes]
    if len(set(numbers)) != len(numbers):
        raise ValueError("同一作业中从站不能重复")
    return lanes


def slave_list(text):
    """--slaves 1,2,3 -> [1, 2, 3]。"""
    try:
        values = [int(part) for part in text.split(",") if part.strip()]
    except ValueError:
        raise argparse.ArgumentTypeError("--slaves 格式: 1,2,3") from None
    if not values or any(v < 1 for v in values) or len(set(values)) != len(values):
        raise argparse.ArgumentTypeError("--slaves 需为不重复的正整数，如 1,2,3")
    return values


def finite(text):
    """argparse type: a finite number; nan / inf are refused (they would disable every timeout)."""
    try:
        value = float(text)
    except ValueError:
        raise argparse.ArgumentTypeError(f"需为数字，收到 {text!r}") from None
    if not math.isfinite(value):
        raise argparse.ArgumentTypeError(f"需为有限数，收到 {text!r}")
    return value


def source_list(text):
    """--record-sources Pos,SpdActual -> ["Pos", "SpdActual"]。"""
    values = [part.strip() for part in str(text).split(",") if part.strip()]
    if not values:
        raise argparse.ArgumentTypeError("--record-sources 格式: Pos,SpdActual,Statusword")
    return values


def add_stop_arguments(sub, required=False, default="不给则只发 Halt、不做停稳确认，结果 ok=false"):
    sub.add_argument("--stop-window", type=int, required=required,
                     help=f"停稳确认：Halt 后位置极差 ≤ 此值 count 并保持 --stop-seconds 才算 stopped；{default}")
    sub.add_argument("--stop-speed-window", type=finite,
                     help="停稳确认的速度阈值 count/s：保持期间每帧 |SpdActual| ≤ 此值才算 stopped。凡有停稳窗口"
                          "（给了 --stop-window，或位置作业默认取稳定阈值）都必须同时给出，没有默认值；缺少时在发任何命令前拒绝。"
                          "须明显小于运动速度 |--speed|，不小于时同样在发任何命令前拒绝")
    sub.add_argument("--stop-seconds", type=finite, help="停稳需保持的时间 s，默认 0.2")
    sub.add_argument("--stop-timeout", type=finite, help="停稳确认超时 s，默认 3，最大 10；超时报告 stopped=false")


def add_after_argument(sub, help_text):
    sub.add_argument("--after", choices=["stop", "preserve"], required=True, help=help_text)


def add_record_arguments(sub):
    sub.add_argument("--record-output", help="作业期间在服务内按帧记录 PDO 到此 CSV（已存在则拒绝）；列名加前缀 s{n}_")
    sub.add_argument("--record-sources", type=source_list,
                     help="记录的字段，如 Pos,SpdActual,CurrentActual_mA,Statusword；默认全部 PDO 字段")
    sub.add_argument("--record-interval-ms", type=finite, default=0,
                     help="记录间隔 ms，0 表示每帧；只记录作业内的从站")


def add_wait_arguments(sub):
    sub.add_argument("--speed", type=int, required=True, help="0x6081 轮廓速度，count/s")
    sub.add_argument("--position-window", type=int, required=True, help="到位窗口 W：|Pos-目标| ≤ W count")
    sub.add_argument("--stable-seconds", type=finite, required=True,
                     help="进入窗口后连续 S 秒位置极差 ≤ 稳定阈值、且每帧 |SpdActual| ≤ --stop-speed-window 才判定到位；"
                          "0 表示进入窗口且该帧速度达标即到位")
    sub.add_argument("--stable-window", type=int, help="稳定阈值 count，默认与 --position-window 相同")
    sub.add_argument("--timeout", type=finite, required=True,
                     help="单段超时 T 秒（从触发帧起算）；超时返回 ok=false 并对作业内全部从站发 Halt")
    sub.add_argument("--accel", type=int)
    sub.add_argument("--decel", type=int)
    sub.add_argument("--others-window", type=int,
                     help="非目标从站位置变化阈值 count；超出时 ok=false，并对作业内从站发 Halt（不向非目标从站发命令）")
    add_after_argument(sub, "正常结束动作，必须明确：stop=对作业内全部从站 Halt 并确认停稳；preserve=保持目标与使能，"
                            "不发停止命令。出错、超时、取消时一律 Halt")
    add_stop_arguments(sub, default="默认取稳定阈值")
    add_record_arguments(sub)


def add_lane_arguments(sub):
    sub.add_argument("--lane", action="append", metavar="从站=点位,点位",
                     help="可重复，每个从站一条，如 --lane 1=3000:q0:1,0:q0:1 --lane 2=-2000:q0,0:q0")
    sub.add_argument("--slaves", type=slave_list, help="各从站用同一组 --point 时的简写，如 1,2,3")
    sub.add_argument("--point", action="append", metavar="目标[:abs|rel|q0][:停留秒]",
                     help="与 --slaves 配合；也可写 q0±N，如 --point q0+3000::1；负数目标用 = 连接，如 --point=-3000:q0:1")
    sub.add_argument("--rounds", type=int, default=1, help="整个点位表重复的轮数，默认 1")
    add_wait_arguments(sub)


def parser():
    # Called through scripts/zeroerr.py the usage line names that entry, not this internal file.
    root = argparse.ArgumentParser(prog=os.environ.get("ZEROERR_PROG") or None, description="ZeroErr EtherCAT / CoE 通讯")
    root.add_argument("--interface", help="Windows: NPF 名称/GUID；macOS: en0/en5 等有线网口名；"
                                          "virtual:N / virtual:empty 为离线模拟（结果带 simulated=true，数值为模拟值）")
    root.add_argument("--allow-init", action="store_true",
                      help="已获操作者对指定网口整条链的初始化授权；放在子命令前。新建连接不是只读；已有服务查询无需此项")
    root.add_argument("--slave", type=int,
                      help="EtherCAT 拓扑序号，从 1 开始。motion/move-wait/sequence/velocity-run/stop/disable/"
                           "fault-reset/state/save/param-roundtrip 必须指定；status/capture/observe 不指定表示全部从站；"
                           "serve/connect 可省略")
    subs = root.add_subparsers(dest="action", required=True)
    subs.add_parser("adapters")
    discover = subs.add_parser("discover", help="列出从站及身份；无服务时先初始化整条链，真实网口须 --allow-init")
    discover.add_argument("--expect-count", type=int, help="期望从站数；与实际不等时 ok=false")
    root.add_argument("--port", type=int, default=8792, help="本机持续通讯服务端口")
    serve = subs.add_parser("serve", help="前台常驻：保持整条链所有从站的 PDO 通讯，会一直占住终端，直到另一个终端 close；"
                                          "日常请用 connect（在后台启动同一服务）")
    serve.add_argument("--period-ms", type=finite, default=2.0)
    serve.add_argument("--sync", choices=("dc", "free", "sm"), default="free")
    connect = subs.add_parser("connect", help="在后台启动持续通讯服务（整条链）；--slave 可选，仅校验序号。"
                                              "新建服务须 --allow-init，会改通信/控制状态；不使能、不恢复旧目标")
    connect.add_argument("--period-ms", type=finite, default=2.0)
    connect.add_argument("--sync", choices=("dc", "free", "sm"), default="free")
    status = subs.add_parser("status", help="不带 --slave 返回全部从站快照与身份列表，带 --slave 返回该从站")
    status.add_argument("--expect-count", type=int, help="期望从站数；与实际不等时 ok=false")
    stop = subs.add_parser("stop", help="对 --slave 指定的从站发 Halt（同时取消用到它的作业）；"
                                        "给 --stop-window 与 --stop-speed-window 时确认停稳并报告 stopped；都不给则只发 Halt，"
                                        "ok=false（未确认）")
    add_stop_arguments(stop)
    stop_all = subs.add_parser("stop-all", help="对全部从站发 Halt；给 --stop-window 与 --stop-speed-window 时"
                                                "逐台确认停稳，都不给则 ok=false")
    add_stop_arguments(stop_all)
    subs.add_parser("disable", help="对 --slave 指定的从站失能")
    subs.add_parser("disable-all", help="对全部从站失能")
    reset = subs.add_parser("fault-reset", help="对 --slave 指定的从站复位故障（0x6040 bit7）；不使能、不续跑；"
                                                "ok=故障位已清除")
    reset.add_argument("--reset-timeout", type=finite, help="等待故障位 bit3 清除的秒数，默认 3，最大 10")
    reset.add_argument("--observe-seconds", type=finite, default=0,
                       help="复位后只读观察秒数，0 表示不观察；观察中出现使能则 ok=false")
    subs.add_parser("close", help="全部从站失能并关闭服务")
    subs.add_parser("save", help="显式保存 --slave 指定从站的参数到非易失存储器")
    monitor = subs.add_parser("monitor", help="定时显示 PDO，不改变运动")
    monitor.add_argument("--seconds", type=finite, default=5)
    monitor.add_argument("--interval-ms", type=finite, default=100)
    motion = subs.add_parser("motion", help="单从站运动指令；返回 command_time（该指令实际下发帧的时间戳）。"
                                            "--after 必须明确给出：preserve=下发后保持运动（不给 --seconds 时立即返回，"
                                            "需另行 stop；给 --seconds 则到时不发停止命令）；stop=运行 --seconds 秒后 Halt "
                                            "并确认停稳（必须同时给 --seconds、--stop-window 与 --stop-speed-window）")
    modes = motion.add_subparsers(dest="mode", required=True)
    velocity = modes.add_parser("velocity")
    velocity.add_argument("--speed", type=int, required=True, help="0x60FF，count/s")
    position = modes.add_parser("position")
    position.add_argument("--target", type=int, required=True, help="绝对位置 count；加 --relative 则为位移")
    position.add_argument("--relative", action="store_true")
    position.add_argument("--speed", type=int, required=True)
    current = modes.add_parser("current")
    current.add_argument("--ma", type=finite, required=True)
    for mode in (velocity, position, current):
        mode.add_argument("--accel", type=int)
        mode.add_argument("--decel", type=int)
        mode.add_argument("--seconds", type=finite,
                          help="运行秒数，从指令实际下发帧起算；--after stop 时必填，--after preserve 时可选")
        mode.add_argument("--after", choices=["stop", "preserve"], required=True,
                          help="结束动作，必须明确：stop=运行 --seconds 秒后 Halt 并确认停稳（需 --seconds、"
                               "--stop-window 与 --stop-speed-window）；preserve=保持运动（不给 --seconds 时下发后立即返回，需另行 stop）")
        add_stop_arguments(mode, default="--after stop 时必填")
    wait = subs.add_parser("move-wait", help="位置模式运动到目标并等待到位；服务内异步作业，本命令自动轮询到结束。"
                                             "失败（超时/故障/通讯中断）或 Ctrl+C 时对该从站发 Halt 并确认停稳")
    wait.add_argument("--target", type=int, required=True, help="绝对位置 count；加 --relative 则为位移")
    wait.add_argument("--relative", action="store_true")
    add_wait_arguments(wait)
    wait.add_argument("--output", help="把结果 JSON 另存到此文件（已存在则拒绝）")
    sequence = subs.add_parser("sequence", help="多点序列：按顺序运动到各点、到位后停留，可循环多轮；"
                                                "服务内异步作业，本命令自动轮询到结束。任一段失败或 Ctrl+C 即停止并对该从站发 Halt")
    sequence.add_argument("--point", action="append", required=True, metavar="目标[:abs|rel|q0][:停留秒]",
                          help="可重复；例 --point q0+3000::1 --point q0-3000::1 --point q0::1，"
                               "或 --point 3000:q0:1 --point=-3000:q0:1（负数目标用 = 连接）")
    sequence.add_argument("--rounds", type=int, default=1, help="整个点位列表重复的轮数，默认 1")
    add_wait_arguments(sequence)
    sequence.add_argument("--output", help="把逐段结果 JSON 另存到此文件（已存在则拒绝）")
    cyclic = subs.add_parser("cyclic-run", help="单轴有限周期样本：CSP8/CSV9/CST10；最多50000点、600s，"
                             "正常结束与取消均去使能并核对停稳，首个无效反馈停止样本推进")
    cyclic.add_argument("--mode", choices=["csp", "csv", "cst"], required=True)
    cyclic.add_argument("--trajectory", required=True, help="JSON文件：period_ms须匹配owner；samples为count偏移/"
                        "count/s/mA。CSP仅reference=q0，首值0；CSV/CST首末0。AI按提示词生成，不内置动作")
    cyclic.add_argument("--after", choices=["disable"], required=True)
    cyclic.add_argument("--limit-count", type=finite, required=True, help="相对起点允许的实际行程 count")
    cyclic.add_argument("--max-step", type=finite, required=True, help="外部样本相邻步长上限；单位随模式")
    cyclic.add_argument("--max-target", type=finite, help="CSV/CST必填：目标绝对值上限，count/s或mA")
    cyclic.add_argument("--position-window", type=finite, help="CSP必填：最终位置误差窗口count，不是运行期跟随切断")
    cyclic.add_argument("--max-cycle-ms", type=finite, help="最大发送间隔，默认max(5×owner周期,100ms)；"
                        "显式值不得小于owner周期。正常时序波动只记录，不追赶补发")
    cyclic.add_argument("--total-timeout", type=finite, default=600, help="含启动/运行/收尾的总预算，最大600s")
    cyclic.add_argument("--stop-window", type=finite, required=True, help="停稳期间位置极差上限count")
    cyclic.add_argument("--stop-speed-window", type=finite, required=True, help="停稳期间逐帧实际速度上限count/s")
    cyclic.add_argument("--stop-seconds", type=finite, help="连续停稳时间，默认0.2s，须为正")
    cyclic.add_argument("--stop-timeout", type=finite, help="停稳确认时限，默认3s、最大10s")
    add_record_arguments(cyclic)
    cyclic.add_argument("--output", help="结果JSON（已有文件拒绝覆盖）；录制请用--record-output")
    run = subs.add_parser("velocity-run", help="速度模式分段运行：t0 取速度指令实际下发帧的时刻，运行 --duration 秒（含加速）"
                                                "后 Halt，确认停稳后静止 --rest 秒；--reverse 每轮再反向一次。全程监督相对起点 "
                                                "±--limit，越界立即 Halt 并 ok=false。服务内异步作业，本命令自动轮询")
    run.add_argument("--speed", type=int, required=True, help="0x60FF，count/s；反向段取相反数")
    run.add_argument("--duration", type=finite, required=True, help="每段从 t0 起的运行时长 s，到时发 Halt")
    run.add_argument("--rest", type=finite, default=0.0, help="停稳后静止时长 s，默认 0；最后一段之后不再静止")
    run.add_argument("--reverse", action="store_true", help="每轮先正向后反向")
    run.add_argument("--rounds", type=int, default=1)
    run.add_argument("--limit", type=int, required=True, help="位置监督：相对起点 ±count，越界立即 Halt")
    run.add_argument("--measure-start", type=finite, help="平均速度统计区间起点，相对 t0 的秒数；默认 0.75×duration")
    run.add_argument("--measure-end", type=finite, help="平均速度统计区间终点，相对 t0 的秒数；默认 duration")
    run.add_argument("--accel", type=int)
    run.add_argument("--decel", type=int)
    add_after_argument(run, "正常结束动作，必须明确：stop=最后一段也 Halt 并确认停稳；preserve=最后一段到时不 Halt，"
                            "保持速度（位置限位随作业结束失效）。出错、越界、取消时一律 Halt")
    add_stop_arguments(run, required=True, default="必填")
    add_record_arguments(run)
    run.add_argument("--output", help="把结果 JSON 另存到此文件（已存在则拒绝）")
    queue = subs.add_parser("queue", help="跨从站顺序队列：每轮按 --lane 顺序逐轴执行点位，前一轴到位并稳定、停留结束后"
                                          "才下发下一轴目标；每周期检查队列内全部从站，任一从站故障/失能/通讯中断或"
                                          "任一段失败即停止队列并对队列内全部从站 Halt")
    add_lane_arguments(queue)
    queue.add_argument("--total-timeout", type=finite, help="整个队列最长时间 s，可选")
    queue.add_argument("--output", help="把结果 JSON 另存到此文件（已存在则拒绝）")
    multi = subs.add_parser("multi-move", help="同一任务多轴并发：各轴按自己的点位独立运动、独立判定到位，同一周期下发目标；"
                                               "不是同步插补控制。任一轴（含已走完的）异常、任一段超时或超过 "
                                               "--total-timeout，对全部参与从站 Halt")
    add_lane_arguments(multi)
    multi.add_argument("--total-timeout", type=finite, required=True, help="整体最长时间 s")
    multi.add_argument("--output", help="把结果 JSON 另存到此文件（已存在则拒绝）")
    observe = subs.add_parser("observe", help="只读观察：不发任何命令，给出开始/结束两组快照（含身份）与期间使能、故障、"
                                              "位置变化、输出是否变化")
    observe.add_argument("--seconds", type=finite, required=True)
    observe.add_argument("--slaves", type=slave_list, help="观察的从站，如 1,2；默认全部（给了 --slave 则只看该从站）")
    observe.add_argument("--output", help="把结果 JSON 另存到此文件（已存在则拒绝）")
    roundtrip = subs.add_parser("param-roundtrip", help="参数往返：备份→写测试值→读回→恢复原值→再读回；不保存。"
                                                        "需从站处于失能状态，PDO 映射对象拒绝，任一步失败或 Ctrl+C 都尽力恢复原值")
    roundtrip.add_argument("--object", required=True, help="对象别名或索引，如 ProfileVelocity / 0x6081")
    roundtrip.add_argument("--value", required=True, help="测试值，须与原值不同")
    roundtrip.add_argument("--output", help="把结果 JSON 另存到此文件（已存在则拒绝）")
    job = subs.add_parser("job-result", help="查询 move-wait / sequence / velocity-run / queue / multi-move / observe "
                                             "/ 定时 motion 作业的当前进度或最终结果")
    job.add_argument("job_id")
    cancel = subs.add_parser("job-cancel", help="取消作业：原轮廓作业Halt；cyclic-run撤销使能并确认停稳，"
                            "发送、去使能反馈与停稳分别报告")
    cancel.add_argument("job_id")
    cancel.add_argument("--reason", default="job-cancel 命令", help="写进结果的取消原因")
    capture = subs.add_parser("capture", help="PDO 实时采集；明确选择结束动作。--after stop 需 --stop-window 与 --stop-speed-window，"
                                              "结束时 Halt 并逐台确认停稳，未确认则 ok=false")
    capture.add_argument("--seconds", type=finite, required=True)
    capture.add_argument("--output", required=True, help="CSV 路径（已存在则拒绝）")
    capture.add_argument("--after", choices=["stop", "preserve"], required=True)
    capture.add_argument("--interval-ms", type=finite, default=0)
    capture.add_argument("--slaves", type=slave_list,
                         help="采集的从站列表，如 1,2,3；默认全部从站（给了 --slave 则只采该从站）。CSV 列名加前缀 s{n}_")
    add_stop_arguments(capture, default="--after stop 时必填")
    look = subs.add_parser("dictionary")
    look.add_argument("query", nargs="?", default="")
    look.add_argument("--output", help="导出整理后的 CoE 字典 JSON")
    state = subs.add_parser("state").add_subparsers(dest="state_action", required=True)
    read = state.add_parser("read")
    read.add_argument("refs", nargs="+")
    write = state.add_parser("write")
    write.add_argument("items", nargs="+")
    return root


def job_budget(args, payload):
    """Seconds the client waits for a job when the service did not state max_duration_s."""
    stop = getattr(args, "stop_timeout", None) or 3
    if args.action == "cyclic-run":
        return payload.get("total_timeout", 600)
    if args.action == "move-wait":
        return args.timeout + 5
    if args.action == "sequence":
        points = payload["points"]
        return args.rounds * (len(points) * args.timeout + sum(p["dwell_s"] for p in points)) + 5
    if args.action == "observe":
        return args.seconds + 5
    if args.action == "motion":
        return args.seconds + stop + 5
    if args.action == "velocity-run":
        runs = args.rounds * (2 if args.reverse else 1)
        return runs * (args.duration + stop + args.rest) + stop + 5
    spans = [args.rounds * (len(lane["points"]) * args.timeout + sum(p["dwell_s"] for p in lane["points"]))
             for lane in payload["lanes"]]
    span = sum(spans) if args.action == "queue" else max(spans)
    if args.total_timeout:
        span = min(span, args.total_timeout)
    return span + stop + 5


def check_output_free(path):
    """Evidence files are never overwritten: refuse before anything runs."""
    if path and Path(path).exists():
        raise ValueError(f"输出文件已存在：{Path(path).resolve()}；换一个文件名，不覆盖已有结果")


def save_json(path, result):
    """Exclusive create ('x'): an existing file raises FileExistsError and stays untouched."""
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("x", encoding="utf-8") as file:
        file.write(json.dumps(result, ensure_ascii=False, indent=2) + "\n")
    return str(path.resolve())


def save_output(result, path):
    try:
        result["output"] = save_json(path, result)
    except OSError as exc:
        result["output_error"] = f"{type(exc).__name__}: {exc}"
    return result


def involved_slaves(args, payload):
    if args.action in ("queue", "multi-move"):
        return [lane["slave"] for lane in payload.get("lanes") or []]
    return [args.slave] if args.slave is not None else []


def stop_window_of(args):
    """The job's own standstill criterion: --stop-window, else the stable window, else the position window."""
    for name in ("stop_window", "stable_window", "position_window"):
        value = getattr(args, name, None)
        if value is not None:
            return value
    return None


def check_stop_speed(args):
    """R2-1 decision: a standstill window in force (--stop-window, or a position job's default stable window)
    needs --stop-speed-window too. Checked before anything is sent; stop / stop-all without a window stay Halt only."""
    if not hasattr(args, "stop_speed_window") or args.stop_speed_window is not None:
        return
    if getattr(args, "stop_window", None) is not None:
        raise ValueError(f"{STOP_SPEED_REQUIRED}；{NO_HALT_NOTE}" if args.action in ("stop", "stop-all")
                         else STOP_SPEED_REQUIRED)
    if args.action in WINDOW_JOBS:
        raise ValueError(f"{STOP_SPEED_REQUIRED}；{STOP_SPEED_DEFAULT_HINT}")


def check_speed_threshold(threshold, speed):
    """The standstill speed threshold (count/s) must be below |motion speed|; nothing to compare when either is
    missing (type errors are left to the regular checks)."""
    numbers = [v for v in (threshold, speed) if isinstance(v, (int, float)) and not isinstance(v, bool)]
    # Speed 0 means no motion: there is nothing to compare (refusing would ask for an impossible threshold).
    if len(numbers) == 2 and speed != 0 and threshold >= abs(speed):
        raise ValueError(f"{SPEED_THRESHOLD_INVALID}（--stop-speed-window {threshold:g} count/s，"
                         f"运动速度 --speed {abs(speed):g} count/s）")


def check_motion_speed_threshold(action, fields):
    """Request fields (CLI args, service payload or Client fields) → refuse a threshold ≥ the motion speed; position
    jobs also need a positive profile speed (same rule as CANopen; speed 0 used to enable the axis and time out)."""
    speed = fields.get("speed")
    if action in WINDOW_JOBS and isinstance(speed, (int, float)) and not isinstance(speed, bool) and speed <= 0:
        raise ValueError("--speed（0x6081 轮廓速度 count/s）需为正")
    if action in SPEED_THRESHOLD_ACTIONS or (action == "motion" and fields.get("mode") in ("velocity", "position")):
        check_speed_threshold(fields.get("stop_speed_window"), fields.get("speed"))


def stop_attempt_status(stops):
    """Aggregate only confirmed booleans; a missing reply is unknown, not stopped."""
    def aggregate(key):
        values = [row.get(key) for row in stops]
        if any(value is False for value in values):
            return False
        if not values or any(value is not True for value in values):
            return None
        return True
    keys = ["halt_sent", "stopped"]
    if any("disable_sent" in row or "disable_confirmed" in row for row in stops):
        keys += ["disable_sent", "disable_confirmed"]
    return {key: aggregate(key) for key in keys}


def halt_named(port, args, slaves, reason):
    """A motion start reply is unknown: attempt Halt on every named slave."""
    from ethercat_runtime import request
    stops = []
    for number in slaves:
        speed = getattr(args, "stop_speed_window", None)
        # Never block the Halt: a window goes out only together with its speed threshold.
        window = stop_window_of(args) if speed is not None else None
        payload = {"action": "disable" if args.action == "cyclic-run" else "stop", "slave": number,
                   "stop_window": window, "interface": args.interface}
        if window is not None:
            payload["stop_speed_window"] = speed
        try:
            stops.append(request(port, payload))
        except (Exception, KeyboardInterrupt) as exc:
            stops.append({"ok": False, "slave": number, "halt_sent": None, "stopped": None,
                          "error": f"{type(exc).__name__}: {exc}"})
    result = {"ok": False, "cancelled": None, "cancel_reason": reason, "slaves": slaves, "stops": stops,
              **stop_attempt_status(stops),
              "error": f"启动请求结果不确定（{reason}）：可能已被服务受理，"
                       f"已尝试向 {slaves} 发送停止请求；发送和停稳状态见 stops，用 status 核对"}
    # No job id yet, so no service reply carries the offline marks: put them on the top level here.
    return mark_simulated(result, is_virtual(args.interface) or any(s.get("simulated") for s in stops))


def cancel_job(port, job_id, reason, cause=None):
    """Use the same acknowledged/unknown cancellation handling as the Python client."""
    from ethercat_runtime import Client, Interrupted
    try:
        return Client(port).cancel(job_id, reason, cause)
    except Interrupted as exc:
        return exc.result  # CLI emits the evidence and exits nonzero; Python callers retain Ctrl+C.


def observe_after_reset(port, args, result):
    """fault-reset --observe-seconds: a read-only window right after the reset; enabling there fails the reset."""
    from ethercat_runtime import request, wait_job
    started = request(port, {"action": "observe", "slaves": [args.slave], "seconds": args.observe_seconds,
                             "interface": args.interface})
    observation = started
    if started.get("ok") and "job_id" in started:
        observation = wait_job(port, started["job_id"], started.get("max_duration_s") or args.observe_seconds + 5)
    seen = bool(observation.get("any_enabled") or observation.get("any_became_enabled"))
    result.update(observation=observation, auto_enable_seen=seen,
                  ok=bool(result.get("ok")) and bool(observation.get("ok")) and not seen)
    if seen:
        result["error"] = "复位后的只读观察中出现 Operation enabled"
    elif not observation.get("ok"):
        result.setdefault("error", f"复位后的只读观察失败：{observation.get('error')}")
    return result


def discover_direct(connection, expect_count):
    connection.master.read_state()
    slaves = []
    for i, s in enumerate(connection.master.slaves, 1):
        identity, errors = read_identity(lambda ref: connection.read(i, [ref])[0]["value"])
        entry = {"slave": i, "name": s.name, "vendor_id": hex(s.man), "product_code": hex(s.id),
                 "revision": hex(s.rev), "state": s.state, "state_name": state_name(s.state),
                 "al_status": s.al_status, "identity": identity}
        if errors:
            entry["identity_errors"] = errors
        slaves.append(entry)
    result = {"ok": True, "interface": connection.interface, "slave_count": len(slaves), "slaves": slaves,
              "initialization_performed": True, "initialization_scope": INIT_SCOPE}
    if expect_count is not None and expect_count != len(slaves):
        result.update(ok=False, error=f"发现 {len(slaves)} 个从站，期望 {expect_count} 个")
    return mark_simulated(result, getattr(connection, "simulated", False))


def main(argv=None):
    for stream in (sys.stdout, sys.stderr):
        if hasattr(stream, "reconfigure"):
            stream.reconfigure(encoding="utf-8")  # --help / argparse text; the JSON on stdout is ASCII anyway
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
            emit(mark_simulated({"ok": True, "adapters": [{"name": as_text(a.name), "description": as_text(a.desc)}
                                                          for a in backend(args.interface).find_adapters()]},
                                is_virtual(args.interface)))
            return 0
        from ethercat_runtime import (request, roundtrip, service_available, serve, wait_capture, wait_job,
                                      connect_service)
        if args.action == "connect":
            result = connect_service(args)
            emit(result)
            return 0 if result.get("ok") else 1  # e.g. a running service on another --interface: ok false
        if args.action == "serve":
            if not args.interface:
                raise ValueError("serve 需要 --interface")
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
        if args.action == "motion" and args.after == "stop":
            if args.seconds is None:
                raise ValueError("motion --after stop 需要 --seconds（运行秒数，到时 Halt 并确认停稳）；"
                                 "只想下发后保持运动用 --after preserve")
            if args.stop_window is None:
                raise ValueError("motion --after stop 需要 --stop-window 与 --stop-speed-window"
                                 "（Halt 后停稳判定的位置窗口 count 与速度阈值 count/s）")
        check_stop_speed(args)
        check_motion_speed_threshold(args.action, vars(args))
        if args.action in JOB_COMMANDS + ("param-roundtrip",):
            check_output_free(getattr(args, "output", None))
        if args.action in SERVICE_COMMANDS:
            payload = vars(args).copy()
            if args.action == "cyclic-run":
                from ethercat_runtime import cyclic_settings
                trajectory = Path(args.trajectory)
                if trajectory.stat().st_size > 8 * 1024 * 1024:
                    raise ValueError("trajectory 文件超过8MiB；最多50000样本")
                payload["trajectory"] = json.loads(trajectory.read_text(encoding="utf-8-sig"))
                cyclic_settings(payload)  # reject bad programs before sending a request
            if args.action == "capture":
                payload["output"] = str(Path(args.output).resolve())
            if getattr(args, "record_output", None):
                payload["record_output"] = str(Path(args.record_output).resolve())
            if args.action == "sequence":
                payload["points"] = parse_points(payload.pop("point"))
            if args.action in ("queue", "multi-move"):
                payload["lanes"] = lanes_from(args)
                for name in ("lane", "point", "slaves"):
                    payload.pop(name, None)
            try:
                result = request(args.port, payload)
            except KeyboardInterrupt:
                if args.action not in MOTION_JOBS + ("motion",):
                    raise
                result = halt_named(args.port, args, involved_slaves(args, payload), "Ctrl+C（作业请求发送中）")
            except Exception as exc:
                if args.action not in MOTION_JOBS + ("motion",):
                    raise
                result = halt_named(args.port, args, involved_slaves(args, payload),
                                    f"启动请求失败（{type(exc).__name__}: {exc}）")
            if result.get("ok") and args.action == "capture":
                result = wait_capture(args.port, result["capture_id"], args.seconds)
            elif result.get("ok") and "job_id" in result and args.action in JOB_COMMANDS + ("motion",):
                job_id = result["job_id"]
                try:
                    result = wait_job(args.port, job_id, result.get("max_duration_s") or job_budget(args, payload))
                except KeyboardInterrupt:
                    result = cancel_job(args.port, job_id, "Ctrl+C")
                except TimeoutError:
                    result = cancel_job(args.port, job_id, "客户端等待超时")
                except Exception as exc:
                    result = cancel_job(args.port, job_id, "轮询失败",
                                        f"作业结果轮询失败（{type(exc).__name__}: {exc}）")
            elif result.get("pending") and args.action == "job-cancel":
                result = wait_job(args.port, args.job_id, result.get("remaining_s") or 15)
            if args.action == "fault-reset" and args.observe_seconds and args.slave is not None:
                result = observe_after_reset(args.port, args, result)
            mark_simulated(result, is_virtual(args.interface))  # also results built here (cancel / Halt)
            if args.action in JOB_COMMANDS and args.output:
                save_output(result, args.output)
            emit(result)
            return 0 if result.get("ok") else 1
        if service_available(args.port):
            result = request(args.port, vars(args))
            if args.action == "param-roundtrip" and args.output:
                save_output(result, args.output)
            emit(result)
            return 0 if result.get("ok") else 1
        if not args.interface:
            raise ValueError("请指定 --interface；adapters 列出网卡")
        if args.action in ("state", "param-roundtrip") and (args.slave is None or args.slave < 1):
            raise ValueError(f"{args.action} 需要显式 --slave 拓扑序号")
        require_init_permission(args.interface, args.allow_init)
        with Connection(args.interface, allow_init=args.allow_init) as connection:
            if args.action == "discover":
                result = discover_direct(connection, args.expect_count)
                emit(result)
                return 0 if result["ok"] else 1
            if args.slave > connection.count:
                raise ValueError(f"仅发现 {connection.count} 个从站")
            simulated = getattr(connection, "simulated", False)
            if args.action == "param-roundtrip":
                # No PDO cycle here: the drive cannot be in Operation Enabled.
                try:
                    result = {"slave": args.slave, **roundtrip(
                        lambda ref: connection.read(args.slave, [ref])[0]["value"],
                        lambda ref, value: connection.write(args.slave, ref, value), args.object, args.value)}
                except KeyboardInterrupt as exc:
                    if getattr(exc, "result", None) is None:
                        raise
                    result = {"slave": args.slave, **exc.result}  # Ctrl+C: restore already ran, report it
                mark_simulated(result, simulated)
                result.update(initialization_performed=True, initialization_scope=INIT_SCOPE)
                if args.output:
                    save_output(result, args.output)
                emit(result)
                return 0 if result["ok"] else 1
            if args.state_action == "read":
                emit(mark_simulated({"ok": True, "slave": args.slave, "rows": connection.read(args.slave, args.refs),
                                     "initialization_performed": True, "initialization_scope": INIT_SCOPE},
                                    simulated))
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
                emit(mark_simulated({"ok": True, "slave": args.slave, "rows": rows,
                                     "initialization_performed": True, "initialization_scope": INIT_SCOPE}, simulated))
        return 0
    except Exception as exc:
        try:
            simulated = is_virtual(getattr(args, "interface", None))
        except Exception:
            simulated = False
        emit(mark_simulated({"ok": False, "error": f"{type(exc).__name__}: {exc}"}, simulated))
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
