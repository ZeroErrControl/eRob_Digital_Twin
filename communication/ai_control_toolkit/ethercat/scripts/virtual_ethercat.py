"""离线模拟 EtherCAT 后端：不接网卡、不装 pysoem 的流程演练（J11 无设备、M07 节点丢失与恢复）与回归测试用。

zeroerr_ethercat / ethercat_runtime 在 ``--interface virtual:...`` 时用 :func:`backend` 代替 pysoem。本模块只
实现工具包用到的 pysoem 成员；不打开任何网卡、驱动或 DLL，不启动线程：模拟时间在调用 send_processdata、
sdo_read、sdo_write、read_state、write_state、state_check 等方法时按 time.perf_counter 推进（按调用推进），
close() 之后不留任何资源。每次 open() 都是一组新上电的模拟从站，进程之间不共享状态。

接口语法（--interface）
  virtual:empty            链上没有从站：config_init() 返回 0（“没有发现设备”）。
  virtual:N                N 台模拟从站，拓扑序号 1..N（N 为 1–64，模拟器上限）。
  之后用分号追加选项，同类多条用逗号或重复键，例如 "virtual:3;lost=2@4-9;fault=1:0x2310"：
  lost=K@t1[-t2]           从站 K 自 open 后 t1 秒起失联（PDO、SDO、状态读取都不应答，WKC 变小）；给了 t2
                           则在 t2 秒恢复应答。t1 须大于 0（上电就不在链上请直接减少 N）。
  fault=K:0x2310[:persist] 从站 K 上电即处于 Fault，0x603F=该码；persist 表示故障原因持续，fault-reset 清不掉。
  trip=K:0x2310@秒         从站 K 在 open 后该秒数报故障（只触发一次，不论当时是否使能）。注意：CANopen
                           模拟器的 trip 按“运行使能累计时间”计，这里按 open 后的时间计。
  pos=K:初值               从站 K 的初始位置 0x6064（count）。
  ackdelay=K:秒            从站 K 在控制字 bit4 回 0 后延迟该秒数才把状态字 bit12 回 0（模拟应答慢的从站，
                           用于检查 PP 新设定点握手）；默认 0，即在处理 bit4=0 的那一帧就回 0。
  所有时间都以 open() 之后的单调时钟（time.perf_counter）计。

模拟值，非实物参数
  - 身份：0x1008 DeviceName 与 slave.name 为 "VIRTUAL eRob (simulated)"；0x1009 "SIMH"、0x100A "SIMS"；
    0x1018:2 ProductCode 与 slave.id 为 0x56495254（ASCII "VIRT"）；0x1018:3 与 slave.rev 为 0x53494D31
    （"SIM1"）；0x2422 FirmwareVersion 为 0x53494D31；0x1018:4 SerialNumber 为 0x53494D00 + 拓扑序号
    （"SIM" + 序号）。0x1018:1 VendorId 与 slave.man 取 ESI 的 <Vendor><Id>（零差），使发现流程按零差设备识别；
    ESI 对象 0x1018:1 的 DefaultData（0xE0000002）与 <Vendor><Id> 不一致，模拟器取后者。
  - 其余初值：ESI 有 DefaultData 的对象取 ESI（如 0x1000、0x1C32/0x1C33）；0x6060 取手册默认 8（V1.10
    8.2.75）；手册默认为 0 的 0x6083/0x6084/0x6085 改用模拟值 524288 count/s²，否则轮廓运动无法进行
    （实机取已保存参数）；0x6075 额定电流 1000 mA、0x6079 母线电压 48000 mV 为模拟值；没有出处的其余对象为 0。
  - 0x6502 报告模拟器实际实现的模式 0x0D（PP/PV/PT，位定义见手册 8.2.137），不是实机值。
  - 0x6064、0x2240、0x20A0 都等于模拟位置；0x2241、0x60FD 恒为 0。0x6077/0x6078（‰）按简化模型：力矩模式为
    力矩指令；其它模式为 (速度 + 0.2 s × 加速度) / 100，与 CANopen 模拟器同一系数（模拟值）。
  - 力矩模式：速度按一阶模型趋向 力矩‰ × 100 count/s，时间常数 0.2 s（模拟值）。积分步长 1 ms。
  - 参数保存：写 0x1010:1="save" 后读回 1，0.1 s 后读回 2（模拟耗时），不真正持久化。

协议行为（简化实现）
  - ESM：INIT→PRE-OP→SAFE-OP→OP 逐级上行，任意下行；越级请求置错误位（AL 0x0011），带 ACK（0x10）的请求
    才清错误位。config_init() 置 PRE-OP，config_map() 调 setup_func(从站) 后按 0x1C12/0x1C13 的 PDO 分配
    建立映射并置 SAFE-OP。PDO 分配只能在 PRE-OP 改，且只接受 ESI 中同方向的 PDO；PDO 条目与数据类型全部从
    ESI 读取。没写过分配时用 ESI 默认分配（带 Sm 属性的 0x1600/0x1A00）。
  - 过程数据：每次 send_processdata() 相当于一帧 LRW 经过各从站：先取输入（反映到上一帧为止已处理的输出），
    再交付本帧输出，所以控制字的效果在下一帧的状态字里体现。SAFE-OP（含 ERROR 位）与 OP 都回输入（WKC+1）、
    收输出（WKC+2），但只有 OP 才把输出交给驱动。依据：ESI 中 0x1008 的 DefaultData 为
    "EL9800 | 2Axis CiA402 Sample_V5i11"，固件源自 Beckhoff 从站协议栈样例，该协议栈在 SAFE-OP 已启用输出
    SM，SOEM 示例也在请求 OP 前先发一帧输出；这一点未在实机核对。失联从站 WKC 为 0、输入映像保持上一帧。
    receive_processdata() 返回该帧 WKC，没有未取的帧时返回 -1。
  - SDO：PRE-OP/SAFE-OP/OP 可用；对象/子索引不存在、只读、长度不符、保存签名错误、状态不允许分别返回
    CiA 301 标准 abort code（SdoError）；失联或 INIT 状态抛 WkcError。修改 PDO 映射内容（0x16xx/0x1Axx）
    模拟器不支持，返回 0x06010000。
  - CiA402：控制字 6/7/15 依次转换，bit1=0 回 Switch on disabled 并立即停止；bit2=0 快速停止按 0x6085 减速
    后回 Switch on disabled（0x605A 手册默认 2）；Fault：bit3 与 0x603F，略去 fault reaction 过渡、立即停止；
    bit7 上升沿复位（persist 除外）。Halt（bit8）按 0x6084 减速停止并保持使能（0x605D 手册默认 1，8.2.73），
    撤销 Halt 后继续原指令（手册未写，与 CANopen 模拟器一致的模拟选择）。
  - PP（模式 1）新设定点握手按手册 §5.6.1（V1.10 PDF 第 71 页）：bit4 上升沿时 bit12 为 0 才接收 0x607A，接收后
    bit12=1；bit4 回 0 后 bit12 回 0（见 ackdelay）。bit6（相对）手册写明不支持，模拟器忽略 bit6、一律按绝对
    处理；bit5=0（非立即）未模拟，按立即生效处理。按 0x6081/0x6083/0x6084 梯形曲线积分，bit10 为到位。
  - PV（模式 3）按 0x6083/0x6084 斜坡趋向 0x60FF，bit10 为 |速度-0x60FF| ≤ 0x606D，bit12 为速度为 0；
    PT（模式 4）为上面的简化模型。CSP8直接跟随每帧位置；CSV9直接使用每帧速度，不套PV轮廓；
    CST10采用无阻尼惯性积分的简化模型，零电流后仍可滑动。均只检验通信与软件流程，不代表实机动力学。

失联与恢复
  - 失联期间从站对 PDO、SDO、状态读取都不应答：read_state() 后该从站 state=0（NONE）、al_status=0；其余从站
    照常应答、照常执行输出（帧仍可经过失联从站到达下游；真实线型拓扑断线或掉电会使下游一同失联，本模拟未覆盖，
    需要时用 lost=2@4,3@4 组合）。
  - 失联时若该从站处于 OP，ESC 落到 SAFE-OP+ERROR，AL 状态码 0x001B（SM watchdog）；若驱动处于使能，按手册
    7.2.27 进入 Fault 0xA000（EtherCAT 通信中断）。离开 OP 时驱动仍使能，同样报 0xA000。
  - 恢复后该从站在 SAFE-OP+ERROR 应答：WKC 回到 expected_wkc，但输出不交给驱动，只看 WKC 发现不了；
    read_state() 可见 state=0x14、al_status=0x001B。主站须先对该从站写 SAFEOP_STATE|STATE_ACK
    （slave.state=...; slave.write_state()），再请求 OP；不带 ACK 的广播请求被拒绝。驱动状态保持
    （Fault 0xA000 需 fault-reset，之后仍需 6/7/15 才使能），不会因恢复而自动使能或续跑。
"""
from __future__ import annotations

from dataclasses import dataclass, field
import functools
import math
import time
from types import SimpleNamespace
import xml.etree.ElementTree as ET

# AL states, same numbers as pysoem / SOEM.
NONE_STATE = 0
INIT_STATE = 1
PREOP_STATE = 2
BOOT_STATE = 3
SAFEOP_STATE = 4
OP_STATE = 8
STATE_ERROR = 0x10
STATE_ACK = 0x10

PREFIX = "virtual"
NPF_PREFIX = "\\Device\\NPF_"
MAX_SLAVES = 64
USAGE = ("virtual 接口写成 virtual:N（N 台模拟从站）或 virtual:empty（0 台），选项用分号追加，"
         "如 virtual:3;lost=2@4-9")

# 模拟值，非实物参数（见模块文档）。
SIM_DEVICE_NAME = "VIRTUAL eRob (simulated)"
SIM_HARDWARE_VERSION = b"SIMH"
SIM_SOFTWARE_VERSION = b"SIMS"
SIM_PRODUCT_CODE = 0x56495254  # ASCII "VIRT"
SIM_REVISION = 0x53494D31      # ASCII "SIM1"
SIM_FIRMWARE = 0x53494D31      # ASCII "SIM1"
SIM_SERIAL_BASE = 0x53494D00   # ASCII "SIM" + topology number
SIM_RATED_MA = 1000
SIM_VBUS_MV = 48000
SIM_PROFILE_RATE = 524288      # count/s² for 0x6083/0x6084/0x6085 (manual default 0)
SIM_SUPPORTED_MODES = 0x38D    # 0x6502 bits PP | PV | PT | CSP | CSV | CST: simulated only
SIM_TORQUE_SPEED = 100.0       # count/s per ‰ of rated torque
TORQUE_TAU_S = 0.2
SAVE_SECONDS = 0.1
STEP_S = 0.001
EPS = 1e-9
SAVE_SIGNATURE = 0x65766173    # ASCII "save", little endian

# From the manual (V1.10), not simulated values.
MODE_DEFAULT = 8                       # 0x6060 / 0x6061 default 0x08 (8.2.75 / 8.2.76)
SETTABLE_MODES = (1, 3, 4, 8, 9, 10)   # 8.2.75; 6 and 7 are marked "not supported"
SIMULATED_MODES = (1, 3, 4, 8, 9, 10)
COMM_FAULT = 0xA000                    # 7.2.27 EtherCAT communication abnormal

SOD, RTSO, SO, OE, QSA, FAULT = ("SWITCH ON DISABLED", "READY TO SWITCH ON", "SWITCHED ON",
                                 "OPERATION ENABLED", "QUICK STOP ACTIVE", "FAULT")
STATE_BITS = {SOD: 0x40, RTSO: 0x21, SO: 0x23, OE: 0x27, QSA: 0x07, FAULT: 0x08}
SIGNED = ("SINT", "INT", "DINT", "LINT")

# CiA 301 SDO abort codes.
ABORT_UNSUPPORTED = 0x06010000
ABORT_WRITE_ONLY = 0x06010001
ABORT_READ_ONLY = 0x06010002
ABORT_NO_OBJECT = 0x06020000
ABORT_LENGTH = 0x06070010
ABORT_NO_SUBINDEX = 0x06090011
ABORT_VALUE = 0x06090030
ABORT_STORE = 0x08000020
ABORT_STATE = 0x08000022
ABORT_TEXT = {
    ABORT_UNSUPPORTED: "不支持的访问（模拟器不支持修改 PDO 映射内容或完整访问）",
    ABORT_WRITE_ONLY: "只写对象", ABORT_READ_ONLY: "只读对象", ABORT_NO_OBJECT: "对象不存在",
    ABORT_LENGTH: "数据长度不符", ABORT_NO_SUBINDEX: "子索引不存在", ABORT_VALUE: "取值超出范围",
    ABORT_STORE: "数据无法保存（签名不符）", ABORT_STATE: "当前设备状态不允许",
}

# ETG.1000.6 AL status codes (subset), worded as SOEM reports them.
AL_WATCHDOG = 0x001B
AL_INVALID_CHANGE = 0x0011
AL_UNKNOWN_STATE = 0x0012
AL_NO_BOOTSTRAP = 0x0013
AL_STATUS = {
    0x0000: "No error", 0x0001: "Unspecified error", 0x0002: "No memory",
    0x0011: "Invalid requested state change", 0x0012: "Unknown requested state",
    0x0013: "Bootstrap not supported", 0x0014: "No valid firmware", 0x0015: "Invalid mailbox configuration",
    0x0016: "Invalid mailbox configuration", 0x0017: "Invalid sync manager configuration",
    0x0018: "No valid inputs available", 0x0019: "No valid outputs", 0x001A: "Synchronization error",
    0x001B: "Sync manager watchdog", 0x001C: "Invalid sync Manager types", 0x001D: "Invalid output configuration",
    0x001E: "Invalid input configuration", 0x001F: "Invalid watchdog configuration",
    0x0020: "Slave needs cold start", 0x0021: "Slave needs INIT", 0x0022: "Slave needs PREOP",
    0x0023: "Slave needs SAFEOP", 0x0024: "Invalid input mapping", 0x0025: "Invalid output mapping",
    0x0026: "Inconsistent settings", 0x002C: "Fatal sync error", 0x002D: "No sync error",
    0x0030: "Invalid DC SYNC configuration",
}


class SdoError(Exception):
    """Same attributes as pysoem.SdoError."""

    def __init__(self, slave_pos, abort_code, desc=None):
        self.slave_pos = slave_pos
        self.abort_code = abort_code
        self.desc = desc or ABORT_TEXT.get(abort_code, "SDO abort")
        super().__init__(f"从站 {slave_pos} SDO abort 0x{abort_code:08X}：{self.desc}（模拟）")


class WkcError(Exception):
    """Same attributes as pysoem.WkcError: no slave answered the datagram."""

    def __init__(self, message=None, wkc=0):
        self.wkc = wkc
        super().__init__(message or "无应答（模拟）")


def al_status_code_to_string(code):
    return AL_STATUS.get(code, "Unknown AL status code")


def find_adapters():
    return [SimpleNamespace(name=PREFIX, desc="离线模拟 EtherCAT（不访问网卡）：--interface virtual:N 或 "
                                              "virtual:empty，选项见 virtual_ethercat.py")]


def is_virtual(interface):
    return isinstance(interface, str) and interface.startswith(PREFIX)


@functools.lru_cache(maxsize=1)
def backend():
    """Namespace standing in for the pysoem module."""
    return SimpleNamespace(
        NONE_STATE=NONE_STATE, INIT_STATE=INIT_STATE, PREOP_STATE=PREOP_STATE, BOOT_STATE=BOOT_STATE,
        SAFEOP_STATE=SAFEOP_STATE, OP_STATE=OP_STATE, STATE_ACK=STATE_ACK, STATE_ERROR=STATE_ERROR,
        al_status_code_to_string=al_status_code_to_string, find_adapters=find_adapters, Master=Master,
        SdoError=SdoError, WkcError=WkcError, SIMULATED=True, NAME=PREFIX)


# ---------------------------------------------------------------- interface syntax

@dataclass
class Spec:
    text: str
    count: int
    lost: dict = field(default_factory=dict)        # slave -> (t1, t2 or None), seconds after open
    faults: dict = field(default_factory=dict)      # slave -> (code, persistent)
    trips: dict = field(default_factory=dict)       # slave -> (code, seconds after open)
    positions: dict = field(default_factory=dict)
    ack_delays: dict = field(default_factory=dict)


def _number(text, name, low=None, high=None, kind=int):
    text = text.strip()
    try:
        if kind is int:
            value = int(text, 16) if text.lower().startswith(("0x", "-0x")) else int(text, 10)
        else:
            value = float(text)
    except ValueError:
        raise ValueError(f"virtual 选项 {name} 需要数值：{text}") from None
    if not math.isfinite(value) or (low is not None and value < low) or (high is not None and value > high):
        raise ValueError(f"virtual 选项 {name} 超出范围：{text}")
    return value


def _slave(text, count, name):
    value = _number(text, name)
    if not 1 <= value <= count:
        raise ValueError(f"virtual 选项 {name} 的从站 {value} 不在模拟从站 1..{count} 中")
    return value


def parse_interface(interface):
    """'virtual:N' / 'virtual:empty' plus ';key=value' options -> Spec; raises ValueError in Chinese."""
    text = str(interface).strip()
    if text.startswith(NPF_PREFIX):  # added by zeroerr_ethercat.normalize_interface on Windows
        text = text[len(NPF_PREFIX):]
    if not is_virtual(text):
        raise ValueError(f"不是 virtual 接口：{interface}")
    name, colon, rest = text.partition(":")
    head, *options = [part.strip() for part in rest.split(";")]
    if name != PREFIX or not colon or not head:
        raise ValueError(USAGE)
    if head.lower() == "empty":
        count = 0
    else:
        try:
            count = int(head)
        except ValueError:
            raise ValueError(USAGE) from None
        if not 1 <= count <= MAX_SLAVES:
            raise ValueError(f"virtual 从站数须为 1–{MAX_SLAVES}，没有从站写 virtual:empty")
    spec = Spec(text=text, count=count)
    for option in filter(None, options):
        option_name, sep, value = (s.strip() for s in option.partition("="))
        option_name = option_name.lower()
        if not sep or not value:
            raise ValueError(f"virtual 选项格式为 键=值：{option}")
        for item in (v.strip() for v in value.split(",") if v.strip()):
            if option_name == "lost":
                node, at, window = item.partition("@")
                if not at or not window:
                    raise ValueError("lost 格式为 从站@秒 或 从站@失联秒-恢复秒，例如 lost=2@4 或 lost=2@4-9")
                start, dash, end = window.partition("-")
                t1 = _number(start, option_name, kind=float)
                if t1 <= 0:
                    raise ValueError("lost 的失联时刻须大于 0 秒（上电就不在链上请直接减少从站数）")
                t2 = _number(end, option_name, kind=float) if dash else None
                if t2 is not None and t2 <= t1:
                    raise ValueError(f"lost 的恢复时刻须晚于失联时刻：{item}")
                spec.lost[_slave(node, count, option_name)] = (t1, t2)
            elif option_name == "fault":
                parts = item.split(":")
                if len(parts) not in (2, 3) or len(parts) == 3 and parts[2].lower() != "persist":
                    raise ValueError("fault 格式为 从站:故障码[:persist]，例如 fault=1:0x2310")
                spec.faults[_slave(parts[0], count, option_name)] = (
                    _number(parts[1], option_name, 1, 0xFFFF), len(parts) == 3)
            elif option_name == "trip":
                left, at, delay = item.partition("@")
                node, colon, code = left.partition(":")
                if not at or not colon:
                    raise ValueError("trip 格式为 从站:故障码@秒，例如 trip=1:0x2310@0.8")
                spec.trips[_slave(node, count, option_name)] = (
                    _number(code, option_name, 1, 0xFFFF), _number(delay, option_name, 0, kind=float))
            elif option_name in ("pos", "ackdelay"):
                node, colon, number = item.partition(":")
                if not colon:
                    raise ValueError(f"{option_name} 格式为 从站:数值，例如 {option_name}=1:"
                                     f"{'1000' if option_name == 'pos' else '0.05'}")
                if option_name == "pos":
                    spec.positions[_slave(node, count, option_name)] = _number(number, option_name, -2**31, 2**31 - 1)
                else:
                    spec.ack_delays[_slave(node, count, option_name)] = _number(number, option_name, 0, kind=float)
            else:
                raise ValueError(f"未知的 virtual 选项：{option_name}")
    return spec


# ---------------------------------------------------------------- ESI data

def _toolkit():
    import zeroerr_ethercat  # imported lazily: zeroerr_ethercat may import this module
    return zeroerr_ethercat


@functools.lru_cache(maxsize=1)
def _esi():
    """Vendor id, every PDO's entries (index, sub, bytes, datatype), the default PDO assignment and DefaultData."""
    z = _toolkit()
    root = ET.parse(z.ESI).getroot()
    device = root.find("Descriptions/Devices/Device")
    pdos, assign = {}, {0x1C12: [], 0x1C13: []}
    for tag, manager in (("RxPdo", 0x1C12), ("TxPdo", 0x1C13)):
        for pdo in device.findall(tag):
            index = z.number(pdo.findtext("Index"))
            entries = []
            for entry in pdo.findall("Entry"):
                bits = z.number(entry.findtext("BitLen"))
                if bits % 8:
                    raise ValueError("模拟器只支持按字节对齐的 PDO 条目")
                entries.append((z.number(entry.findtext("Index") or "0"), z.number(entry.findtext("SubIndex") or "0"),
                                bits // 8, (entry.findtext("DataType") or "").strip()))
            pdos[index] = (manager, tuple(entries))
            if pdo.get("Sm") is not None:
                assign[manager].append(index)
    dictionary = z.dictionary()
    by_name = {obj["name"]: (obj["index"], obj["subindex"]) for obj in dictionary.values()}
    defaults = {}
    for obj in device.findall("Profile/Dictionary/Objects/Object"):
        info = obj.find("Info")
        if info is None:
            continue
        index = z.number(obj.findtext("Index"))
        if info.findtext("DefaultData"):
            defaults[(index, 0)] = bytes.fromhex(info.findtext("DefaultData"))
        name = obj.findtext("Name", "").strip()
        for item in info.findall("SubItem"):
            ref = by_name.get(f"{name} / {item.findtext('Name', '').strip()}")
            if item.findtext("Info/DefaultData") and ref:
                defaults[ref] = bytes.fromhex(item.findtext("Info/DefaultData"))
    objects = {(obj["index"], obj["subindex"]): obj for obj in dictionary.values()}
    return SimpleNamespace(vendor=z.number(root.findtext("Vendor/Id")), pdos=pdos, assign=assign,
                           defaults=defaults, objects=objects, indices={i for i, _ in objects})


def _size(obj):
    return (obj["bits"] + 7) // 8


def _to_bytes(value, size):
    return (int(value) & ((1 << (8 * size)) - 1)).to_bytes(size, "little")


def _wrap32(value):
    return ((int(value) + 0x80000000) & 0xFFFFFFFF) - 0x80000000


def _clamp16(value):
    return max(-0x8000, min(0x7FFF, int(round(value))))


def _approach(value, target, rate, dt):
    if value < target:
        return min(target, value + rate * dt)
    return max(target, value - rate * dt)


def _speeding_up(value, target):
    return abs(target) > abs(value) and (value == 0 or (value > 0) == (target > 0))


# ---------------------------------------------------------------- one simulated slave

class VirtualSlave:
    """ESC (AL state machine, PDO image, mailbox) plus one simulated ZeroErr CiA402 drive.
    Public members mirror pysoem's CdefSlave: name, man, id, rev, state, al_status, input, output,
    setup_func, sdo_read, sdo_write, dc_sync, write_state, state_check."""

    def __init__(self, master, position, spec, t, t_open):
        esi = _esi()
        self._master = master
        self.position = position
        self.name = SIM_DEVICE_NAME
        self.man = esi.vendor
        self.id = SIM_PRODUCT_CODE
        self.rev = SIM_REVISION
        self.state = INIT_STATE          # as of the last read_state / state_check, like pysoem
        self.al_status = 0
        self.setup_func = None
        self._al, self._al_code = INIT_STATE, 0
        self._dc = (False, 0)
        self._managers = {sm: {"count": len(pdos), "entries": dict(enumerate(pdos, 1))}
                          for sm, pdos in esi.assign.items()}
        self._rx = self._tx = ()
        self._mapped = False
        self._input = self._output = b""
        self._obytes = self._ibytes = 0
        self._values = {}
        for ref, raw in esi.defaults.items():
            obj = esi.objects.get(ref)
            if obj is None:
                continue
            if obj["datatype"].startswith("STRING"):
                self._values[ref] = raw
            else:
                size = _size(obj)
                self._values[ref] = int.from_bytes(raw[:size].ljust(size, b"\0"), "little",
                                                   signed=obj["datatype"] in SIGNED)
        self._values.update({
            (0x1008, 0): SIM_DEVICE_NAME.encode(), (0x1009, 0): SIM_HARDWARE_VERSION,
            (0x100A, 0): SIM_SOFTWARE_VERSION, (0x2422, 0): SIM_FIRMWARE, (0x1018, 1): esi.vendor,
            (0x1018, 2): SIM_PRODUCT_CODE, (0x1018, 3): SIM_REVISION, (0x1018, 4): SIM_SERIAL_BASE + position,
            (0x6075, 0): SIM_RATED_MA, (0x6083, 0): SIM_PROFILE_RATE, (0x6084, 0): SIM_PROFILE_RATE,
            (0x6085, 0): SIM_PROFILE_RATE, (0x6502, 0): SIM_SUPPORTED_MODES, (0x6060, 0): MODE_DEFAULT,
            (0x6040, 0): 0})
        self._cia = SOD
        self._mode = MODE_DEFAULT
        self._pos = float(spec.positions.get(position, 0))
        self._vel = self._acc = self._torque = 0.0
        self._target, self._active, self._ack, self._ack_clear_at = self._pos, False, False, None
        self._ack_delay = spec.ack_delays.get(position, 0.0)
        self._fault_code, self._persistent = 0, False
        self._save_status, self._save_done = self._values.get((0x1010, 1), 0), None
        self._lost = False
        self._time = t
        events = []
        if position in spec.lost:
            start, end = spec.lost[position]
            events.append((t_open + start, 0, "lost", None))
            if end is not None:
                events.append((t_open + end, 1, "found", None))
        if position in spec.trips:
            code, after = spec.trips[position]
            events.append((t_open + after, 2, "trip", code))
        self._events = sorted(events, key=lambda e: e[:2])
        if position in spec.faults:
            code, persistent = spec.faults[position]
            self._enter_fault(code, persistent)

    # -- pysoem members
    @property
    def input(self):
        return self._input

    @property
    def output(self):
        return self._output

    @output.setter
    def output(self, data):
        data = bytes(data)
        if len(data) != self._obytes:
            raise ValueError(f"从站 {self.position} 输出 {len(data)} 字节，映射为 {self._obytes} 字节（模拟）")
        self._output = data

    def dc_sync(self, act, sync0_cycle_time, sync0_shift_time=0, sync1_cycle_time=None):
        self._dc = (bool(act), sync0_cycle_time)

    def write_state(self):
        t = self._master._advance()
        if self._lost:
            return 0
        self._request(self.state, t)
        return 1

    def state_check(self, expected_state, timeout=2000):
        self._master._advance()
        self._refresh()
        return self.state

    def sdo_read(self, index, subindex, size=0, ca=False):
        t = self._master._advance()
        obj = self._mailbox(index, subindex, ca)
        if obj["access"] == "wo":
            raise SdoError(self.position, ABORT_WRITE_ONLY)
        value = self._get(index, subindex, t)
        return bytes(value) if isinstance(value, (bytes, bytearray)) else _to_bytes(value, _size(obj))

    def sdo_write(self, index, subindex, data, ca=False):
        t = self._master._advance()
        obj = self._mailbox(index, subindex, ca)
        data = bytes(data)
        if obj["access"] == "ro":
            raise SdoError(self.position, ABORT_READ_ONLY)
        if obj["datatype"].startswith("STRING"):
            if len(data) > _size(obj):
                raise SdoError(self.position, ABORT_LENGTH)
            self._values[(index, subindex)] = data
            return
        if len(data) != _size(obj):
            raise SdoError(self.position, ABORT_LENGTH)
        code = self._write(index, subindex, int.from_bytes(data, "little", signed=obj["datatype"] in SIGNED), t)
        if code:
            raise SdoError(self.position, code)

    # -- ESC
    def _mailbox(self, index, subindex, ca):
        if self._lost:
            raise WkcError(f"从站 {self.position} 无应答（模拟失联）", 0)
        if self._al & 0x0F == INIT_STATE:
            raise WkcError(f"从站 {self.position} 处于 INIT，没有邮箱通信（模拟）", 0)
        if ca:
            raise SdoError(self.position, ABORT_UNSUPPORTED)
        esi = _esi()
        obj = esi.objects.get((index, subindex))
        if obj is None and index in esi.pdos and index not in esi.indices:
            # PDO mapping objects are described by the ESI <RxPdo>/<TxPdo> elements, not its dictionary.
            if subindex <= len(esi.pdos[index][1]):
                return {"datatype": "UDINT" if subindex else "USINT", "bits": 32 if subindex else 8, "access": "rw"}
        if obj is None:
            raise SdoError(self.position, ABORT_NO_SUBINDEX if index in esi.indices or index in esi.pdos
                           else ABORT_NO_OBJECT)
        return obj

    def _refresh(self):
        self.state, self.al_status = (NONE_STATE, 0) if self._lost else (self._al, self._al_code)

    def _request(self, requested, t):
        target, ack = requested & 0x0F, requested & STATE_ACK
        current = self._al & 0x0F
        if self._al & STATE_ERROR and not ack:
            return  # error indication must be acknowledged first
        if ack:
            self._al, self._al_code = current, 0
        if target == current:
            return
        if target not in (INIT_STATE, PREOP_STATE, SAFEOP_STATE, OP_STATE):
            self._al = current | STATE_ERROR
            self._al_code = AL_NO_BOOTSTRAP if target == BOOT_STATE else AL_UNKNOWN_STATE
            return
        upward = {(INIT_STATE, PREOP_STATE), (PREOP_STATE, SAFEOP_STATE), (SAFEOP_STATE, OP_STATE)}
        if target > current and ((current, target) not in upward or target == SAFEOP_STATE and not self._mapped):
            self._al, self._al_code = current | STATE_ERROR, AL_INVALID_CHANGE
            return
        if current == OP_STATE and self._cia in (OE, QSA):
            self._enter_fault(COMM_FAULT)  # manual 7.2.27: enabled drive leaves OP
        self._al = target

    def _map(self):
        def layout(manager):
            state = self._managers[manager]
            return tuple(entry for n in range(1, state["count"] + 1)
                         for entry in _esi().pdos[state["entries"][n]][1])
        self._rx, self._tx = layout(0x1C12), layout(0x1C13)
        self._obytes = sum(entry[2] for entry in self._rx)
        self._ibytes = sum(entry[2] for entry in self._tx)
        self._output, self._input = bytes(self._obytes), bytes(self._ibytes)
        self._mapped = True

    def _exchange(self, t):
        """One LRW frame passes this slave: inputs out (state so far), then this frame's outputs in.
        SAFE-OP accepts the outputs (working counter) but only OP hands them to the drive."""
        state, wkc = self._al & 0x0F, 0
        if self._lost or not self._mapped or state not in (SAFEOP_STATE, OP_STATE):
            return 0
        if self._ibytes:
            self._input = b"".join(_to_bytes(self._get(index, sub, t) if index else 0, size)
                                   for index, sub, size, _ in self._tx)
            wkc += 1
        if self._obytes:
            wkc += 2
        if state == OP_STATE and self._obytes:
            offset, control = 0, None
            for index, sub, size, datatype in self._rx:
                value = int.from_bytes(self._output[offset:offset + size], "little", signed=datatype in SIGNED)
                offset += size
                if index == 0x6040:
                    control = value
                elif index:
                    self._write(index, sub, value, t)
            if control is not None:
                self._controlword(control, t)
        return wkc

    # -- object values
    def _get(self, index, sub, t):
        if index == 0x6041:
            return self._statusword(t)
        if index in (0x6064, 0x2240, 0x20A0):
            return _wrap32(round(self._pos))
        if index == 0x606C:
            return _wrap32(round(self._vel))
        if index in (0x6077, 0x6078):
            return self._torque_actual()
        if index == 0x6061:
            return self._mode
        if index == 0x603F:
            return self._fault_code
        if index == 0x1001:
            if not self._fault_code:
                return 0
            return 1 | {2: 0x02, 3: 0x04, 4: 0x08, 8: 0x10}.get(self._fault_code >> 12, 0)
        if index == 0x6062:
            return _wrap32(round(self._target if self._mode == 1 and self._active else self._pos))
        if index in (0x2241, 0x60FD):
            return 0
        if index == 0x6079:
            return SIM_VBUS_MV
        if (index, sub) == (0x1010, 1):
            return 2 if self._save_done is not None and t >= self._save_done else self._save_status
        if index in self._managers:
            manager = self._managers[index]
            return manager["count"] if sub == 0 else manager["entries"].get(sub, 0)
        if (index, sub) not in self._values and index in _esi().pdos:
            entries = _esi().pdos[index][1]
            if sub == 0:
                return len(entries)
            entry_index, entry_sub, size, _ = entries[sub - 1]
            return entry_index << 16 | entry_sub << 8 | size * 8
        return self._values.get((index, sub), 0)

    def _write(self, index, sub, value, t):
        """SDO or RxPDO write; returns an abort code or None."""
        if 0x1600 <= index <= 0x17FF or 0x1A00 <= index <= 0x1BFF:
            return ABORT_UNSUPPORTED
        if index in self._managers:
            if self._al & 0x0F != PREOP_STATE:
                return ABORT_STATE
            manager = self._managers[index]
            if sub == 0:
                if any(manager["entries"].get(n) is None for n in range(1, value + 1)):
                    return ABORT_VALUE
                manager["count"] = value
            else:
                if _esi().pdos.get(value, (None,))[0] != index:
                    return ABORT_VALUE
                manager["entries"][sub] = value
            return None
        if (index, sub) == (0x1010, 1):
            if value != SAVE_SIGNATURE:
                return ABORT_STORE
            self._save_status, self._save_done = 1, t + SAVE_SECONDS
            return None
        if index == 0x6040:
            self._controlword(value, t)
            return None
        self._values[(index, sub)] = value
        if index == 0x6060 and value in SETTABLE_MODES and value != self._mode:
            self._mode = value
            self._active = self._ack = False
            self._ack_clear_at = None
        return None

    def _rate(self, index):
        return max(float(self._values.get((index, 0), 0)), 1.0)

    def _control(self):
        return self._values.get((0x6040, 0), 0)

    def _statusword(self, t):
        self._settle_ack(t)
        word = STATE_BITS[self._cia] | 0x200 | (0x10 if SIM_VBUS_MV > 0 else 0)
        if self._cia == OE:
            mode, halt = self._mode, self._control() & 0x100
            if halt or mode not in SIMULATED_MODES:
                reached = self._vel == 0
            elif mode == 1:
                reached = not self._active and self._vel == 0
            elif mode in (3, 9):
                reached = abs(self._vel - self._values.get((0x60FF, 0), 0)) <= self._values.get((0x606D, 0), 0)
            elif mode == 8:
                reached = round(self._pos) == self._values.get((0x607A, 0), 0)
            else:
                reached = self._torque == self._values.get((0x6071, 0), 0)
            word |= 0x400 if reached else 0
            if mode == 1 and self._ack or mode == 3 and self._vel == 0:
                word |= 0x1000
        elif self._cia == QSA and self._vel == 0:
            word |= 0x400
        return word

    def _torque_actual(self):
        if self._cia not in (OE, QSA):
            return 0
        if self._mode in (4, 10):
            return _clamp16(self._torque)
        return _clamp16((self._vel + TORQUE_TAU_S * self._acc) / SIM_TORQUE_SPEED)

    # -- CiA402
    def _to(self, state):
        self._cia = state
        if state == OE:
            self._target, self._active, self._ack, self._torque = self._pos, False, False, 0.0
            self._ack_clear_at = None
        elif state != QSA:
            self._vel = self._acc = self._torque = 0.0
            self._active = self._ack = False
            self._ack_clear_at = None

    def _enter_fault(self, code, persistent=False):
        self._to(FAULT)
        self._fault_code, self._persistent = code, persistent

    def _settle_ack(self, t):
        if self._ack_clear_at is not None and t >= self._ack_clear_at:
            self._ack, self._ack_clear_at = False, None

    def _controlword(self, new, t):
        old = self._control()
        self._values[(0x6040, 0)] = new
        self._settle_ack(t)
        if self._cia == FAULT:
            if new & 0x80 and not old & 0x80 and not self._persistent:
                self._fault_code = 0
                self._to(SOD)
            return
        if not new & 0x2:                       # disable voltage
            if self._cia != SOD:
                self._to(SOD)
        elif not new & 0x4:                     # quick stop
            if self._cia in (RTSO, SO):
                self._to(SOD)
            elif self._cia == OE:
                self._cia = QSA
        elif self._cia == QSA:
            pass                                # 0x605A = 2: stop first, then switch on disabled
        elif not new & 0x1:                     # shutdown
            if self._cia in (SOD, SO, OE):
                self._to(RTSO)
        elif not new & 0x8:                     # switch on / disable operation
            if self._cia in (RTSO, OE):
                self._to(SO)
        elif self._cia in (RTSO, SO):           # enable operation
            self._to(OE)
        if self._cia == OE and self._mode == 1:
            if new & 0x10 and not old & 0x10:
                if not self._ack:
                    # Manual §5.6.1: accepted only while bit12 = 0. Bit6 (relative) is "not supported": absolute.
                    self._target = float(self._values.get((0x607A, 0), 0))
                    self._active = self._ack = True
            elif not new & 0x10 and self._ack and self._ack_clear_at is None:
                if self._ack_delay > 0:
                    self._ack_clear_at = t + self._ack_delay
                else:
                    self._ack = False

    # -- time
    def _advance(self, t):
        while self._events and self._events[0][0] <= t:
            when, _, kind, data = self._events.pop(0)
            self._integrate(when)
            self._event(kind, data)
        self._integrate(t)
        self._settle_ack(t)

    def _event(self, kind, data):
        if kind == "lost":
            self._lost = True
            if self._al & 0x0F == OP_STATE:
                self._al, self._al_code = SAFEOP_STATE | STATE_ERROR, AL_WATCHDOG
            if self._cia in (OE, QSA):
                self._enter_fault(COMM_FAULT)  # manual 7.2.27: communication interrupted while enabled
        elif kind == "found":
            self._lost = False
        elif kind == "trip" and self._cia != FAULT:
            self._enter_fault(data)

    def _integrate(self, t):
        dt = t - self._time
        if dt <= 0:
            return
        self._time = t
        while dt > EPS:
            h = min(dt, STEP_S) if self._dynamic() else dt
            self._step(h)
            dt -= h

    def _dynamic(self):
        if self._cia == QSA:
            return True
        if self._cia != OE:
            return False
        if self._control() & 0x100 or self._mode not in SIMULATED_MODES:
            return self._vel != 0 or self._torque != 0
        if self._mode == 8:
            return self._pos != self._values.get((0x607A, 0), 0) or self._vel != 0
        if self._mode == 9:
            return self._vel != 0 or self._values.get((0x60FF, 0), 0) != 0
        if self._mode == 10:
            return self._vel != 0 or self._torque != 0 or self._values.get((0x6071, 0), 0) != 0
        if self._mode == 3:
            return self._vel != self._values.get((0x60FF, 0), 0)
        if self._mode == 4:
            demand = self._values.get((0x6071, 0), 0)
            return self._torque != demand or self._vel != demand * SIM_TORQUE_SPEED
        return self._active or self._vel != 0

    def _pp_step(self, h):
        """Trapezoid: speed limited by 0x6081, ramps by 0x6083/0x6084, braking chosen so that the axis can
        still stop at the target after this step (no overshoot from discrete steps)."""
        v0, dec, acc = self._vel, self._rate(0x6084), self._rate(0x6083)
        if not self._active:
            self._vel = _approach(v0, 0.0, dec, h)
            self._pos += (v0 + self._vel) / 2 * h
            return
        d = self._target - self._pos
        direction = 1.0 if d >= 0 else -1.0
        distance, u0 = abs(d), v0 * direction  # distance left, speed towards the target
        small = math.sqrt(2 * dec) + dec * h    # can stop within about one count
        if distance < 0.5 and abs(u0) <= small:
            self._pos, self._vel, self._active = self._target, 0.0, False
            return
        rise = u0 + (dec if u0 < 0 else acc) * h
        room = max(distance - u0 * h / 2, 0.0)
        brake = (-dec * h + math.sqrt((dec * h) ** 2 + 8 * dec * room)) / 2
        nu = max(min(float(self._values.get((0x6081, 0), 0)), rise, brake), u0 - dec * h)
        move = (u0 + nu) / 2 * h
        if move >= distance - 0.5 and abs(nu) <= small:
            self._pos, self._vel, self._active = self._target, 0.0, False
        else:
            self._pos, self._vel = self._pos + direction * move, direction * nu

    def _step(self, h):
        v0 = self._vel
        if self._cia == QSA:
            self._vel = _approach(v0, 0.0, self._rate(0x6085), h)
        elif self._cia == OE:
            mode, slope = self._mode, self._values.get((0x6087, 0), 0)
            if self._control() & 0x100 or mode not in SIMULATED_MODES:
                self._vel = _approach(v0, 0.0, self._rate(0x6084), h)
                self._torque = _approach(self._torque, 0.0, slope, h) if slope else 0.0
            elif mode == 8:
                target = float(self._values.get((0x607A, 0), 0))
                self._vel = (target - self._pos) / h
                self._pos = target
                self._acc = (self._vel - v0) / h
                return
            elif mode == 9:
                self._vel = float(self._values.get((0x60FF, 0), 0))
                self._pos += self._vel * h
                self._acc = (self._vel - v0) / h
                return
            elif mode == 10:
                self._torque = float(self._values.get((0x6071, 0), 0))
                self._vel += self._torque * SIM_TORQUE_SPEED * h
            elif mode == 3:
                target = float(self._values.get((0x60FF, 0), 0))
                self._vel = _approach(v0, target, self._rate(0x6083 if _speeding_up(v0, target) else 0x6084), h)
            elif mode == 4:
                demand = float(self._values.get((0x6071, 0), 0))
                self._torque = _approach(self._torque, demand, slope, h) if slope else demand
                steady = self._torque * SIM_TORQUE_SPEED
                nv = steady + (v0 - steady) * math.exp(-h / TORQUE_TAU_S)
                self._vel = steady if abs(nv - steady) < 0.5 else nv
            else:
                self._pp_step(h)
                self._acc = (self._vel - v0) / h
                return
        else:
            self._vel = 0.0
        self._pos += (v0 + self._vel) / 2 * h
        self._acc = (self._vel - v0) / h
        if self._cia == QSA and self._vel == 0:
            self._to(SOD)


# ---------------------------------------------------------------- master

class Master:
    """Stands in for pysoem.Master on a 'virtual:...' interface. `clock` (seconds, monotonic) is for tests;
    by default time.perf_counter is looked up at every call."""

    def __init__(self, clock=None):
        self._clock = clock
        self._spec = None
        self._t_open = None
        self._opened = self._closed = False
        self._expected_wkc = 0
        self._pending = None
        self._dc_time = 0
        self._dc = False
        self.slaves = []
        self.state = NONE_STATE
        self.simulated = True
        self.interface = None

    def _now(self):
        return self._clock() if self._clock is not None else time.perf_counter()

    def _check(self):
        if not self._opened or self._closed:
            raise RuntimeError("虚拟 EtherCAT 主站未打开或已关闭（模拟）")

    def _advance(self):
        self._check()
        t = self._now()
        for slave in self.slaves:
            slave._advance(t)
        return t

    def _refresh(self):
        for slave in self.slaves:
            slave._refresh()
        self.state = min((slave.state & 0x0F for slave in self.slaves), default=NONE_STATE)
        return self.state

    def open(self, ifname, ifname_red=None):
        if self._opened:
            raise RuntimeError("虚拟 EtherCAT 主站已打开")
        self._spec = parse_interface(ifname)
        self._t_open = self._now()
        self.interface = self._spec.text
        self._opened = True

    def close(self):
        self._closed = True

    def config_init(self, usetable=False, *, validate_esi=False):
        t = self._advance()
        if not self.slaves:
            self.slaves = [VirtualSlave(self, n, self._spec, t, self._t_open) for n in range(1, self._spec.count + 1)]
            for slave in self.slaves:
                slave._advance(t)
        for slave in self.slaves:
            if not slave._lost:
                slave._request(INIT_STATE | STATE_ACK, t)
                slave._request(PREOP_STATE, t)
        self._refresh()
        return len(self.slaves)

    def config_map(self):
        t = self._advance()
        total, expected = 0, 0
        for slave in self.slaves:
            if slave._lost or slave._al & 0x0F != PREOP_STATE:
                continue
            if slave.setup_func is not None:
                slave.setup_func(slave)
            slave._map()
            slave._request(SAFEOP_STATE, t)
            total += slave._obytes + slave._ibytes
            expected += (2 if slave._obytes else 0) + (1 if slave._ibytes else 0)
        self._expected_wkc = expected
        self._refresh()
        return total

    def config_dc(self):
        self._check()
        self._dc = True
        return bool(self.slaves)

    def read_state(self):
        self._advance()
        return self._refresh()

    def write_state(self):
        t = self._advance()
        reached = 0
        for slave in self.slaves:
            if not slave._lost:
                slave._request(self.state, t)
                reached += 1
        return reached

    def state_check(self, expected_state, timeout=50000):
        self._advance()
        return self._refresh()

    def send_processdata(self):
        t = self._advance()
        self._pending = sum(slave._exchange(t) for slave in self.slaves)
        self._dc_time = int(round((t - self._t_open) * 1e9))
        return 1

    def receive_processdata(self, timeout=2000):
        self._check()
        wkc, self._pending = self._pending, None
        return -1 if wkc is None else wkc

    @property
    def expected_wkc(self):
        return self._expected_wkc

    @property
    def dc_time(self):
        return self._dc_time

    def elapsed_s(self):
        """Simulated seconds since open(); the time base of lost/trip options."""
        return None if self._t_open is None else self._now() - self._t_open

    def describe(self):
        """Simulation marker for result JSON: the options in force, all values simulated."""
        spec = self._spec
        return {"simulated": True, "backend": PREFIX, "interface": spec.text if spec else None,
                "slave_count": spec.count if spec else 0, "elapsed_s": self.elapsed_s(),
                "lost": {n: {"at_s": a, "recover_s": b} for n, (a, b) in spec.lost.items()} if spec else {},
                "faults": {n: {"code": f"0x{c:04X}", "persistent": p} for n, (c, p) in spec.faults.items()}
                if spec else {},
                "trips": {n: {"code": f"0x{c:04X}", "at_s": s} for n, (c, s) in spec.trips.items()} if spec else {},
                "ack_delays": dict(spec.ack_delays) if spec else {},
                "note": "离线模拟 EtherCAT：从站、身份与数值均为模拟值，不代表实物"}
