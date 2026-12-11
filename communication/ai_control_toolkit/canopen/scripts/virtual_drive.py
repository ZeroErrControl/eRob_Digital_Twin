"""离线模拟 CANopen 驱动：不接硬件的流程演练、离线用例与回归测试用虚拟总线。

zeroerr_canopen.py 在 ``--interface virtual`` 时调用 :func:`open_virtual_bus`，得到一个
python-can ``BusABC``，交给 ``canopen.Network`` 使用。本模块不打开任何网卡、串口、USB
或 DLL，也不启动后台线程：模拟时间在 send()/recv() 调用时按 perf_counter 推进（按调用推进），
canopen 的 Notifier 停止后 recv() 在 20 ms 内返回，shutdown() 后不留残留线程。

通道语法（--channel）
  empty                  总线上没有任何响应者（“没有发现设备”）。
  1 / 1,2,3 / 1-3        这些 Node ID（1–127）上各有一台模拟驱动。
  之后用分号追加选项，例如 "1,2;lost=2"、"1;fault=1:0x7500"。同类多条用逗号或重复键：
  lost=2[@秒]            节点 2 对任何报文都不响应（丢失）；带 @秒 时在总线打开该秒数后才失联，
                         之后一直失联。
  lost=2@1-6             可恢复的失联时间窗：总线打开后第 1 秒起失联，第 6 秒起重新应答（结束须晚于
                         开始，每个节点一个窗口，同一节点重复写以最后一条为准）。只模拟通讯中断，
                         不是断电：失联期间驱动内部照常运行（运动、Halt 减速、trip 计时都继续，
                         trip 到点照样进入 Fault），但收不到任何帧，也发不出任何帧（SDO 应答、
                         心跳、TPDO、EMCY 都没有）；失联期间主机发来的帧直接丢弃，恢复后不补收、
                         不补发，也不发 boot-up，按恢复时刻的实际状态继续应答。模拟器不实现
                         0x1016 心跳消费者、节点保护等“通讯丢失后的驱动反应”。
  fault=1:0x7500[:persist]
                         节点 1 上电即处于 Fault，0x603F=0x7500；persist 表示故障原因持续，
                         fault-reset 清不掉（只有去掉该选项重新打开才消失）。
  trip=1:0x2310@0.8      节点 1 在“运行使能”累计 0.8 s 后报故障（模拟运动中报警），发 EMCY。
  stall=2@3              节点 2 第 3 次被接收的 PP 设定点只回确认（bit12 照常置位/释放）、轨迹不启动：0x6062 停在
                         原目标、位置不动、bit10 清零，直到下一次被接收的设定点。复现 10-29 实机"接了不走"，
                         用于离线检查作业的启动确认与补发；多条用逗号，如 stall=2@3,2@4。只模拟这一现象，不代表
                         实际固件原因。
  pos=1:1000             节点 1 的初始位置 0x6064（count）。
  vendor=2:0x12345678    覆盖节点 2 的 0x1018:1，用于“非零差设备”的发现用例。
  rated_ma=1000          0x6075 额定电流（mA）。
  vbus_mv=48000          0x6079 母线电压（mV）。
  torque_speed=100       力矩模式稳态速度系数（count/s 每 1‰ 额定力矩）。
  share=名称             同一进程内同名 share 的多次打开共用同一组驱动（模拟主机断开重连：
                         驱动状态、使能与运动保留，不会因重连被使能或停下）。完整通道字符串
                         以首次打开为准，之后必须一致；用 release_shared() 释放。lost 的 @秒
                         与时间窗从首次打开算起。

跨进程不共享状态
  模拟驱动只活在打开它的那个 Python 进程里。命令行每运行一次 zeroerr_canopen.py 就是一个新进程，
  总线从“刚上电”开始，lost/trip 的计时也从这次打开重新算；share= 只在同一进程内有效，不能跨两次
  命令行调用保留驱动状态。因此 M07 这类“节点丢失 → 恢复后只读观察同一组驱动”的离线演练，恢复段
  要在同一个进程里完成：用 Python 接口（motion_jobs.connect(interface="virtual",
  channel="1,2,3;lost=2@1-6") 得到的同一个会话，或同进程内同名 share 的多次打开），失联窗口结束后
  再读，读到的是事故后的同一组驱动。另开一个命令行进程读到的只是新上电的模拟驱动。

模拟标记
  VirtualDriveBus.simulated 恒为 True；bus.describe() 返回 {"simulated": True, "note": "离线模拟，
  数值为模拟值，不代表实物", "channel": 通道字符串}，供输出结果加模拟标记。

模拟值，非实物参数
  以下数值只服务于离线模拟，不代表任何真实 eRob/eDriver：
  - 0x1018:2 ProductCode = 0x56495254（ASCII "VIRT"），0x1018:3 RevisionNumber = 0x53494D31
    （"SIM1"），读身份即可辨认是模拟器；0x1018:1 VendorId 保持公开 EDS 的 0x5A65726F，
    使发现流程按零差设备识别。0x1000 等其余初值取自公开 EDS（canopen/references/eds/
    ZeroErr Driver_V1.5.eds）；EDS 无默认值的对象初值为 0。
  - 0x6075 额定电流默认 1000 mA，0x6079 母线电压默认 48000 mV，力矩模式速度系数默认
    100 count/s/‰、一阶时间常数 0.2 s，参数保存完成耗时 0.1 s，积分步长 1 ms。
  - 0x2240 电机编码器位置直接等于 0x6064（不做任何速比/分辨率换算），0x2241、0x60F4 恒为 0。
  - 0x6077/0x6078：力矩模式为力矩指令经 0x6087 斜坡后的值；其它模式按简化一阶模型
    ‰ = (速度 + 0.2 s × 加速度) / 速度系数；0x6078 与 0x6077 相同。
  - 0x6083/0x6084/0x6085 初值是 EDS 默认 200（单位按通讯参考为 count/s²），运动很慢；
    演练时用 --accel/--decel 传入。值为 0 时按 1 处理以免除零。

协议行为（CiA 301 / CiA 402 的简化实现）
  - SDO 服务端：加速上传；加速与分段下载；对象/子索引不存在、只读、只写、长度、取值范围
    返回标准 abort code。EDS 中对象都不超过 4 字节，故不做分段上传；块传输回 0x05040001。
  - NMT：启动/停止/进入预运行/复位节点/复位通讯；复位后发 boot-up 并回到预运行。
    预运行与运行下应答 SDO，停止态只处理 NMT。0x1017 非 0 时发心跳。
  - TPDO 0x1800–0x1803/0x1A00–0x1A03：只在 Operational 发送；类型 254/255 按 Event Timer 周期
    发送，并在数据变化时发送（间隔不小于 Inhibit Time）；1–240 每 N 个 SYNC、0 在 SYNC 且数据
    变化时；252/253 只应 RTR。映射只能在 PDO 无效（COB-ID bit31=1）且条目数为 0 时修改。
  - RPDO 0x1400–0x1403/0x1600–0x1603：Operational 下接收，254/255 立即生效、0–240 在下个 SYNC。
  - CiA402：控制字 6/7/15 依次转换，失能（bit1=0）回 Switch on disabled 并立即停止（模拟抱闸），
    快速停止按 0x6085 减速后回 Switch on disabled；故障进入 Fault（略去 Fault reaction 过渡），
    bit3 置位并写 0x603F/0x1001/0x1003、发 EMCY；bit7 上升沿复位故障并发 EMCY 0x0000；
    Halt（bit8）按 0x6084 减速停止并保持使能，撤销 Halt 后继续原目标。
  - 运动：模式 1 PP（按手册 V1.10 §5.6.1：bit4 上升沿时 bit12 为 0 才接收 0x607A，接收后 bit12 置 1，
    bit4 回 0 时 bit12 清零；bit4 保持为 1 时改 0x607A 不生效；bit10 到位）。bit6 相对运动手册
    表 5-9 与 §5.6.1 注写明不支持，模拟器忽略 bit6，一律按绝对目标处理。bit5 一律按立即生效处理：
    §5.6.2 非立即更新（bit5=0 时当前段走完才释放 bit12、运行中不接收新设定点）模拟器未实现。
    模式 3 PV（bit10 进入 0x606D 速度窗，bit12 速度为 0）；模式 4 力矩/电流简化模型。
    PP 按 0x6081 规划速度、0x6083/0x6084 梯形曲线积分。
    其它模式（含 EDS 声明的 8/9/10）写入 0x6060 时回 abort 0x06090030，模拟器未实现。
  - 主机端口之间互相能收到对方发出的帧；模拟驱动之间不互相接收（只处理主机发出的帧）。
    bus.snapshot()/shared_snapshot(名称) 返回各节点的 NMT、CiA402 状态、位置、速度、故障码，
    只供测试与离线核对，不经过 CAN。
"""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass, field
import functools
import math
from pathlib import Path
import re
import struct
import threading
import time

import can
import canopen
from canopen.objectdictionary import ODVariable

_LOCAL_EDS = Path(__file__).resolve().parents[1] / "references/eds/ZeroErr Driver_V1.5.eds"
EDS = _LOCAL_EDS if _LOCAL_EDS.is_file() else Path(__file__).resolve().parents[3] / "reference/ZeroErr Driver_V1.5.eds"

# 模拟值，非实物参数（见模块文档）。
SIM_PRODUCT_CODE = 0x56495254  # ASCII "VIRT"
SIM_REVISION = 0x53494D31      # ASCII "SIM1"
SIM_NOTE = "离线模拟，数值为模拟值，不代表实物"
DEFAULT_RATED_MA = 1000
DEFAULT_VBUS_MV = 48000
DEFAULT_TORQUE_SPEED = 100.0
TORQUE_TAU_S = 0.2
SAVE_SECONDS = 0.1
STEP_S = 0.001

WAIT_SLICE_S = 0.02
QUEUE_LIMIT = 4096
EPS = 1e-9
SAVE_SIGNATURE = 0x65766173  # ASCII "save", little endian
SUPPORTED_MODES = (0, 1, 3, 4)

SOD, RTSO, SO, OE, QSA, FAULT = ("SWITCH ON DISABLED", "READY TO SWITCH ON", "SWITCHED ON",
                                 "OPERATION ENABLED", "QUICK STOP ACTIVE", "FAULT")
STATE_BITS = {SOD: 0x40, RTSO: 0x21, SO: 0x23, OE: 0x27, QSA: 0x07, FAULT: 0x08}
HEARTBEAT_CODES = {"PRE-OPERATIONAL": 0x7F, "OPERATIONAL": 0x05, "STOPPED": 0x04}

ABORT_TOGGLE = 0x05030000
ABORT_COMMAND = 0x05040001
ABORT_UNSUPPORTED = 0x06010000
ABORT_WRITE_ONLY = 0x06010001
ABORT_READ_ONLY = 0x06010002
ABORT_NO_OBJECT = 0x06020000
ABORT_NOT_MAPPABLE = 0x06040041
ABORT_PDO_LENGTH = 0x06040042
ABORT_LENGTH = 0x06070010
ABORT_LENGTH_HIGH = 0x06070012
ABORT_LENGTH_LOW = 0x06070013
ABORT_NO_SUBINDEX = 0x06090011
ABORT_VALUE = 0x06090030
ABORT_VALUE_HIGH = 0x06090031
ABORT_VALUE_LOW = 0x06090032
ABORT_STORE = 0x08000020


@functools.lru_cache(maxsize=1)
def _dictionary():
    """Parse the public EDS once; drives share it read-only."""
    od = canopen.import_od(str(EDS))
    entries = {}
    for obj in od.values():
        for var in ([obj] if isinstance(obj, ODVariable) else obj.values()):
            entries[(var.index, var.subindex)] = var
    return od, entries


def _default(var, node_id):
    raw = getattr(var, "default_raw", None)
    if isinstance(raw, str) and "$nodeid" in raw.lower():
        return int(re.sub(r"\+?\$nodeid\+?", "", raw, flags=re.I), 0) + node_id
    return 0 if var.default is None else var.default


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


# ---------------------------------------------------------------- channel syntax

@dataclass
class ChannelSpec:
    text: str
    nodes: list
    lost: dict = field(default_factory=dict)       # node -> seconds after open
    lost_until: dict = field(default_factory=dict) # node -> seconds after open when it answers again
    faults: dict = field(default_factory=dict)     # node -> (code, persistent)
    trips: dict = field(default_factory=dict)      # node -> (code, enabled seconds)
    positions: dict = field(default_factory=dict)
    vendors: dict = field(default_factory=dict)
    stalls: dict = field(default_factory=dict)     # node -> ordinals of accepted PP set-points that never start
    rated_ma: int = DEFAULT_RATED_MA
    vbus_mv: int = DEFAULT_VBUS_MV
    torque_speed: float = DEFAULT_TORQUE_SPEED
    share: str | None = None


def _number(text, key, low=None, high=None, kind=int):
    try:
        value = int(text, 0) if kind is int else float(text)
    except ValueError:
        raise ValueError(f"virtual 选项 {key} 需要数值：{text}") from None
    if not math.isfinite(value) or (low is not None and value < low) or (high is not None and value > high):
        raise ValueError(f"virtual 选项 {key} 超出范围：{text}")
    return value


def _node(text, nodes, key):
    value = _number(text.strip(), key)
    if value not in nodes:
        raise ValueError(f"virtual 选项 {key} 的节点 {value} 不在模拟节点列表 {nodes} 中")
    return value


def _lost_window(text, key):
    """``秒`` or ``起-止`` (seconds after the bus opened) -> (start, end or None)."""
    try:
        float(text)
    except ValueError:
        left, dash, right = text.partition("-")
        if not (dash and left.strip() and right.strip()):
            raise ValueError(f"lost 格式为 节点[@秒] 或 节点@起-止，例如 lost=2@4 或 lost=2@1-6：{text}") from None
        start, end = _number(left, key, 0, kind=float), _number(right, key, 0, kind=float)
        if end <= start:
            raise ValueError(f"lost 时间窗的结束须晚于开始：{text}")
        return start, end
    return _number(text, key, 0, kind=float), None


def parse_channel(channel):
    """Parse ``empty`` / ``1,2`` plus ``;key=value`` options; raises ValueError in Chinese."""
    text = str(channel).strip()
    head, *options = [part.strip() for part in text.split(";")]
    if not head:
        raise ValueError("virtual 通道需要 empty 或 Node ID 列表，例如 1 或 1,2")
    nodes = []
    if head.lower() != "empty":
        for part in head.split(","):
            left, dash, right = part.strip().partition("-")
            try:
                nodes.extend(range(int(left), int(right) + 1) if dash else [int(left)])
            except ValueError:
                raise ValueError(f"virtual 通道的 Node ID 列表无效：{head}") from None
        nodes = list(dict.fromkeys(nodes))
        if not nodes or any(not 1 <= n <= 127 for n in nodes):
            raise ValueError("CANopen Node ID 范围为 1–127")
    spec = ChannelSpec(text=text, nodes=nodes)
    for option in filter(None, options):
        key, sep, value = (s.strip() for s in option.partition("="))
        key = key.lower()
        if not sep or not value:
            raise ValueError(f"virtual 选项格式为 键=值：{option}")
        items = [v.strip() for v in value.split(",") if v.strip()]
        if key == "lost":
            for item in items:
                node, at, delay = item.partition("@")
                node = _node(node, nodes, key)
                spec.lost[node], end = _lost_window(delay, key) if at else (0.0, None)
                if end is None:
                    spec.lost_until.pop(node, None)
                else:
                    spec.lost_until[node] = end
        elif key == "fault":
            for item in items:
                parts = item.split(":")
                if len(parts) not in (2, 3) or len(parts) == 3 and parts[2].lower() != "persist":
                    raise ValueError("fault 格式为 节点:故障码[:persist]，例如 fault=1:0x7500")
                spec.faults[_node(parts[0], nodes, key)] = (_number(parts[1], key, 1, 0xFFFF), len(parts) == 3)
        elif key == "trip":
            for item in items:
                left, at, delay = item.partition("@")
                node, colon, code = left.partition(":")
                if not at or not colon:
                    raise ValueError("trip 格式为 节点:故障码@秒，例如 trip=1:0x2310@0.8")
                spec.trips[_node(node, nodes, key)] = (_number(code, key, 1, 0xFFFF),
                                                       _number(delay, key, 0, kind=float))
        elif key == "stall":
            for item in items:
                node, at, ordinal = item.partition("@")
                if not at:
                    raise ValueError("stall 格式为 节点@第几次被接收的设定点，例如 stall=2@3")
                spec.stalls.setdefault(_node(node, nodes, key), set()).add(_number(ordinal.strip(), key, 1, 10 ** 6))
        elif key in ("pos", "vendor"):
            for item in items:
                node, colon, number = item.partition(":")
                if not colon:
                    raise ValueError(f"{key} 格式为 节点:数值，例如 {key}=1:1000")
                if key == "pos":
                    spec.positions[_node(node, nodes, key)] = _number(number, key, -2**31, 2**31 - 1)
                else:
                    spec.vendors[_node(node, nodes, key)] = _number(number, key, 0, 0xFFFFFFFF)
        elif key == "rated_ma":
            spec.rated_ma = _number(value, key, 1, 0xFFFFFFFF)
        elif key == "vbus_mv":
            spec.vbus_mv = _number(value, key, 0, 0xFFFFFFFF)
        elif key == "torque_speed":
            spec.torque_speed = _number(value, key, kind=float)
            if spec.torque_speed <= 0:
                raise ValueError("virtual 选项 torque_speed 需要正数")
        elif key == "share":
            if not re.fullmatch(r"[A-Za-z0-9_.-]{1,64}", value):
                raise ValueError("share 名称只用字母、数字、_ . -，最长 64")
            spec.share = value
        else:
            raise ValueError(f"未知的 virtual 选项：{key}")
    return spec


# ---------------------------------------------------------------- one simulated drive

@dataclass
class _PdoState:
    last: float | None = None
    payload: bytes | None = None
    syncs: int = 0


class SimDrive:
    """One simulated drive: OD from the public EDS, SDO server, NMT, PDO and CiA402 model."""

    def __init__(self, node_id, spec, t):
        self.id = node_id
        self.od, self.entries = _dictionary()
        self.values = {key: _default(var, node_id) for key, var in self.entries.items()}
        self.values[(0x1018, 1)] = spec.vendors.get(node_id, self.values[(0x1018, 1)])
        self.values[(0x1018, 2)] = SIM_PRODUCT_CODE
        self.values[(0x1018, 3)] = SIM_REVISION
        self.values[(0x6075, 0)] = spec.rated_ma
        self.values[(0x6079, 0)] = spec.vbus_mv
        self.saved = dict(self.values)
        self.k = spec.torque_speed
        self.nmt = "PRE-OPERATIONAL"
        self.state = SOD
        self.pos = float(spec.positions.get(node_id, 0))
        self.vel = self.accel = self.torque = 0.0
        self.target, self.active, self.ack = self.pos, False, False
        self.stall_at, self.accepted, self.stalled = set(spec.stalls.get(node_id, ())), 0, False
        self.fault_code, self.persistent, self.history = 0, False, []
        self.lost_at = t + spec.lost[node_id] if node_id in spec.lost else None
        self.found_at = t + spec.lost_until[node_id] if node_id in spec.lost_until else None
        self.trip = spec.trips.get(node_id)
        self.oe_time = 0.0
        self.save_status, self.save_done = 0, None
        self.transfer = None
        self.tpdo = [_PdoState() for _ in range(4)]
        self.rpdo_pending = {}
        self.heartbeat_last = None
        self.out = []
        if node_id in spec.faults:
            code, persistent = spec.faults[node_id]
            self.enter_fault(code, t, persistent, emit=False)  # powered up before the host listened

    # -- object values
    def mode(self):
        return self.values[(0x6060, 0)]

    def rate(self, index):
        return max(float(self.values[(index, 0)]), 1.0)

    def lost(self, t):
        """Off the bus at time t: from lost_at, until found_at when a window was given."""
        return self.lost_at is not None and self.lost_at <= t and (self.found_at is None or t < self.found_at)

    def error_register(self):
        if not self.fault_code:
            return 0
        return 1 | {2: 0x02, 3: 0x04, 4: 0x08, 8: 0x10}.get(self.fault_code >> 12, 0)

    def statusword(self):
        word = STATE_BITS[self.state] | 0x200 | (0x10 if self.values[(0x6079, 0)] > 0 else 0)
        if self.state == OE:
            mode, halt = self.mode(), self.values[(0x6040, 0)] & 0x100
            if halt or mode not in (1, 3, 4):
                reached = self.vel == 0
            elif mode == 1:
                reached = not self.active and self.vel == 0 and not self.stalled
            elif mode == 3:
                reached = abs(self.vel - self.values[(0x60FF, 0)]) <= self.values[(0x606D, 0)]
            else:
                reached = self.torque == self.values[(0x6071, 0)]
            word |= 0x400 if reached else 0
            if mode == 1 and self.ack or mode == 3 and self.vel == 0:
                word |= 0x1000
        elif self.state == QSA and self.vel == 0:
            word |= 0x400
        return word

    def torque_actual(self):
        if self.state not in (OE, QSA):
            return 0
        if self.mode() == 4:
            return _clamp16(self.torque)
        return _clamp16((self.vel + TORQUE_TAU_S * self.accel) / self.k)

    def get(self, key, t):
        index, sub = key
        if index == 0x6041:
            return self.statusword()
        if index in (0x6064, 0x2240):
            return _wrap32(round(self.pos))
        if index == 0x606C:
            return _wrap32(round(self.vel))
        if index in (0x6077, 0x6078):
            return self.torque_actual()
        if index == 0x6061:
            return self.mode()
        if index == 0x603F:
            return self.fault_code
        if index == 0x1001:
            return self.error_register()
        if index == 0x6062:
            return _wrap32(round(self.target if self.mode() == 1 and (self.active or self.stalled) else self.pos))
        if index in (0x2241, 0x60F4):
            return 0
        if key == (0x1010, 1):
            return 2 if self.save_done is not None and t >= self.save_done else self.save_status
        if index == 0x1003:
            return len(self.history) if sub == 0 else (self.history[sub - 1] if sub <= len(self.history) else 0)
        return self.values.get(key, 0)

    def emit(self, cob, data, t):
        self.out.append((cob & 0x7FF, bytes(data), t))

    def emcy(self, code, t):
        cob = self.values.get((0x1014, 0), 0x80 + self.id)
        if not cob & 0x80000000:
            self.emit(cob, struct.pack("<HB5x", code, self.error_register()), t)

    # -- CiA402
    def to(self, state):
        self.state = state
        self.stalled = False
        if state == OE:
            self.target, self.active, self.ack, self.torque = self.pos, False, False, 0.0
        elif state != QSA:
            self.vel = self.accel = self.torque = 0.0
            self.active = self.ack = False

    def enter_fault(self, code, t, persistent=False, emit=True):
        self.to(FAULT)
        self.fault_code, self.persistent = code, persistent
        self.history = [code, *self.history][:4]
        if emit:
            self.emcy(code, t)

    def controlword(self, old, new, t):
        if self.state == FAULT:
            if new & 0x80 and not old & 0x80 and not self.persistent:
                self.fault_code = 0
                self.to(SOD)
                self.emcy(0, t)
            return
        if not new & 0x2:                       # disable voltage
            if self.state != SOD:
                self.to(SOD)
        elif not new & 0x4:                     # quick stop
            if self.state in (RTSO, SO):
                self.to(SOD)
            elif self.state == OE:
                self.state = QSA
        elif self.state == QSA:
            pass                                # option code 2: stop first, then Switch on disabled
        elif not new & 0x1:                     # shutdown
            if self.state in (SOD, SO, OE):
                self.to(RTSO)
        elif not new & 0x8:                     # switch on / disable operation
            if self.state in (RTSO, OE):
                self.to(SO)
        elif self.state in (RTSO, SO):          # enable operation (RTSO passes Switched on)
            self.to(OE)
        if self.state == OE and self.mode() == 1:
            if new & 0x10 and not old & 0x10 and not self.ack:
                self.accepted += 1
                self.ack = True
                if self.accepted in self.stall_at:
                    # Injected 10-29 signature: acknowledged, trajectory never starts, 0x6062 keeps the old target.
                    self.stalled = True
                else:
                    # bit6 (relative) is "不支持" in manual V1.10 表 5-9 / §5.6.1: ignored, target is absolute.
                    self.target = float(self.values[(0x607A, 0)])
                    self.active, self.stalled = True, False
            elif not new & 0x10:
                self.ack = False

    # -- motion
    def cruise_left(self):
        """Seconds of constant PP cruise before braking must begin (0 if not cruising)."""
        vmax, d = self.rate(0x6081), self.target - self.pos
        if not self.active or abs(self.vel) != vmax or d == 0 or (d > 0) != (self.vel > 0):
            return 0.0
        return (abs(d) - self.vel ** 2 / (2 * self.rate(0x6084))) / vmax - STEP_S

    def dynamic(self):
        if self.state == QSA:
            return True
        if self.state != OE:
            return False
        mode = self.mode()
        if self.values[(0x6040, 0)] & 0x100 or mode not in (1, 3, 4):
            return self.vel != 0 or self.torque != 0
        if mode == 3:
            return self.vel != self.values[(0x60FF, 0)]
        if mode == 4:
            demand = self.values[(0x6071, 0)]
            return self.torque != demand or self.vel != demand * self.k
        return self.vel != 0 if not self.active else self.cruise_left() <= 0

    def horizon(self):
        if self.dynamic():
            return STEP_S
        if self.state == OE and self.mode() == 1 and self.active and not self.values[(0x6040, 0)] & 0x100:
            return max(self.cruise_left(), STEP_S)
        return math.inf

    def integrate(self, dt):
        while dt > EPS:
            step = min(dt, self.horizon())
            self.step(step)
            dt -= step

    def pp_step(self, h):
        v0, dec, acc = self.vel, self.rate(0x6084), self.rate(0x6083)
        if not self.active:
            self.vel = _approach(v0, 0.0, dec, h)
            self.pos += (v0 + self.vel) / 2 * h
            return
        d = self.target - self.pos
        small = math.sqrt(2 * dec) + dec * h    # can stop within about one count
        if abs(d) < 0.5 and abs(v0) <= small:
            self.pos, self.vel, self.active = self.target, 0.0, False
            return
        direction = 1.0 if d > 0 else -1.0
        wanted = direction * min(self.rate(0x6081), math.sqrt(2 * dec * abs(d)))
        nv = _approach(v0, wanted, acc if _speeding_up(v0, wanted) else dec, h)
        move = (v0 + nv) / 2 * h
        if move * direction >= abs(d) and abs(nv) <= small:
            self.pos, self.vel, self.active = self.target, 0.0, False
        else:
            self.pos, self.vel = self.pos + move, nv

    def step(self, h):
        v0 = self.vel
        if self.state == QSA:
            self.vel = _approach(v0, 0.0, self.rate(0x6085), h)
        elif self.state == OE:
            self.oe_time += h
            mode, slope = self.mode(), self.values[(0x6087, 0)]
            if self.values[(0x6040, 0)] & 0x100 or mode not in (1, 3, 4):
                self.vel = _approach(v0, 0.0, self.rate(0x6084), h)
                self.torque = _approach(self.torque, 0.0, slope, h) if slope else 0.0
            elif mode == 3:
                target = float(self.values[(0x60FF, 0)])
                self.vel = _approach(v0, target, self.rate(0x6083 if _speeding_up(v0, target) else 0x6084), h)
            elif mode == 4:
                demand = float(self.values[(0x6071, 0)])
                self.torque = _approach(self.torque, demand, slope, h) if slope else demand
                steady = self.torque * self.k
                nv = steady + (v0 - steady) * math.exp(-h / TORQUE_TAU_S)
                self.vel = steady if abs(nv - steady) < 0.5 else nv
            else:
                self.pp_step(h)
                self.accel = (self.vel - v0) / h
                return
        else:
            self.vel = 0.0
        self.pos += (v0 + self.vel) / 2 * h
        self.accel = (self.vel - v0) / h
        if self.state == QSA and self.vel == 0:
            self.to(SOD)

    # -- writes (SDO or RPDO)
    def check_mapping(self, entry, transmit):
        if entry == 0:
            return True
        index, sub, bits = entry >> 16, (entry >> 8) & 0xFF, entry & 0xFF
        var = self.entries.get((index, sub))
        if var is None or len(var) != bits or bits % 8:
            return False
        if index < 0x1000:
            return not transmit                 # dummy entries pad RPDOs only
        return var.pdo_mappable and ("r" in var.access_type if transmit else "w" in var.access_type)

    def check_comm(self, key, value):
        index, sub = key
        if 0x1400 <= index <= 0x1403 or 0x1800 <= index <= 0x1803:
            current = self.values[(index, 1)]
            valid = not current & 0x80000000
            if sub == 1 and (value & 0x20000000 or valid and not value & 0x80000000
                             and (value ^ current) & 0x7FF):
                return ABORT_VALUE
            if sub == 2 and not (value <= 240 or value >= (252 if index >= 0x1800 else 254)):
                return ABORT_VALUE
            if sub == 3 and valid:
                return ABORT_VALUE
        if 0x1600 <= index <= 0x1603 or 0x1A00 <= index <= 0x1A03:
            transmit = index >= 0x1A00
            if not self.values[(index - 0x200, 1)] & 0x80000000:
                return ABORT_UNSUPPORTED
            if sub == 0:
                entries = [self.values[(index, s)] for s in range(1, min(value, 8) + 1)]
                if value > 8 or not all(self.check_mapping(e, transmit) for e in entries):
                    return ABORT_NOT_MAPPABLE if value <= 8 else ABORT_PDO_LENGTH
                if sum(e & 0xFF for e in entries) > 64:
                    return ABORT_PDO_LENGTH
            elif self.values[(index, 0)]:
                return ABORT_UNSUPPORTED
            elif not self.check_mapping(value, transmit):
                return ABORT_NOT_MAPPABLE
        return None

    def apply(self, key, value, t):
        code = self.check_comm(key, value)
        if code:
            return code
        if key == (0x1010, 1):
            if value != SAVE_SIGNATURE:
                return ABORT_STORE
            self.saved = dict(self.values)
            self.save_status, self.save_done = 1, t + SAVE_SECONDS
            return None
        if key == (0x1003, 0):
            if value:
                return ABORT_VALUE
            self.history.clear()
            return None
        if key == (0x6060, 0) and value not in SUPPORTED_MODES:
            return ABORT_VALUE
        old = self.values.get(key, 0)
        self.values[key] = value
        if key == (0x6040, 0):
            self.controlword(old, value, t)
        elif key == (0x6060, 0) and value != old:
            self.target, self.active, self.ack, self.stalled = self.pos, False, False, False
        elif key == (0x1017, 0):
            self.heartbeat_last = None
        return None

    def write(self, var, raw, t):
        size = len(var) // 8
        if len(raw) != size:
            return ABORT_LENGTH_HIGH if len(raw) > size else ABORT_LENGTH_LOW
        value = var.decode_raw(raw)
        if var.max is not None and value > var.max:
            return ABORT_VALUE_HIGH
        if var.min is not None and value < var.min:
            return ABORT_VALUE_LOW
        return self.apply((var.index, var.subindex), value, t)

    # -- SDO server
    def lookup(self, index, sub, write):
        if index not in self.od:
            return None, ABORT_NO_OBJECT
        var = self.entries.get((index, sub))
        if var is None:
            return None, ABORT_NO_SUBINDEX
        if write and "w" not in var.access_type:
            return None, ABORT_READ_ONLY
        if not write and "r" not in var.access_type and var.access_type != "const":
            return None, ABORT_WRITE_ONLY
        return var, None

    def reply(self, data, t):
        self.emit(0x580 + self.id, data, t)

    def abort(self, index, sub, code, t):
        self.transfer = None
        self.reply(struct.pack("<BHBI", 0x80, index, sub, code), t)

    def sdo(self, data, t):
        if len(data) != 8:
            return                              # CiA 301 SDO frames always carry 8 bytes
        command = data[0]
        if command == 0x80:                     # client abort
            self.transfer = None
            return
        ccs, (index, sub) = command >> 5, struct.unpack_from("<HB", data, 1)
        if ccs == 0:
            return self.download_segment(command, data, t)
        self.transfer = None
        if ccs == 2:                            # initiate upload, expedited reply
            var, code = self.lookup(index, sub, write=False)
            if code:
                return self.abort(index, sub, code, t)
            raw = var.encode_raw(self.get((index, sub), t))
            if len(raw) > 4:
                return self.abort(index, sub, ABORT_COMMAND, t)
            self.reply(struct.pack("<BHB", 0x43 | (4 - len(raw)) << 2, index, sub) + raw.ljust(4, b"\0"), t)
        elif ccs == 1:                          # initiate download
            var, code = self.lookup(index, sub, write=True)
            if code:
                return self.abort(index, sub, code, t)
            size = len(var) // 8
            if command & 0x02:
                count = 4 - (command >> 2 & 3) if command & 0x01 else size
                code = self.write(var, bytes(data[4:4 + count]), t)
                if code:
                    return self.abort(index, sub, code, t)
            else:
                total = struct.unpack_from("<I", data, 4)[0] if command & 0x01 else None
                if total is not None and total != size:
                    return self.abort(index, sub, ABORT_LENGTH_HIGH if total > size else ABORT_LENGTH_LOW, t)
                self.transfer = {"var": var, "data": bytearray(), "toggle": 0, "size": total}
            self.reply(struct.pack("<BHB4x", 0x60, index, sub), t)
        else:                                   # segmented/block upload not offered
            self.abort(index, sub, ABORT_COMMAND, t)

    def download_segment(self, command, data, t):
        transfer = self.transfer
        if transfer is None:
            return self.abort(0, 0, ABORT_COMMAND, t)
        var = transfer["var"]
        if command & 0x10 != transfer["toggle"]:
            return self.abort(var.index, var.subindex, ABORT_TOGGLE, t)
        transfer["data"] += data[1:8 - (command >> 1 & 7)]
        if command & 0x01:
            self.transfer = None
            raw = bytes(transfer["data"])
            code = ABORT_LENGTH if transfer["size"] not in (None, len(raw)) else self.write(var, raw, t)
            if code:
                return self.abort(var.index, var.subindex, code, t)
        transfer["toggle"] ^= 0x10
        self.reply(bytes([0x20 | command & 0x10]) + bytes(7), t)

    # -- NMT, SYNC and PDOs
    def nmt_command(self, command, t):
        if command == 0x01:
            self.nmt = "OPERATIONAL"
        elif command == 0x02:
            self.nmt = "STOPPED"
        elif command == 0x80:
            self.nmt = "PRE-OPERATIONAL"
        elif command in (0x81, 0x82):
            node = command == 0x81
            self.values.update({k: v for k, v in self.saved.items() if node or 0x1000 <= k[0] < 0x2000})
            if node:                            # the drive reboots; a persistent cause faults again
                self.values[(0x6040, 0)] = 0
                self.save_status, self.save_done = 0, None
                if not (self.state == FAULT and self.persistent):
                    self.fault_code = 0
                    self.to(SOD)
            self.transfer, self.rpdo_pending, self.heartbeat_last = None, {}, None
            self.tpdo = [_PdoState() for _ in range(4)]
            self.nmt = "PRE-OPERATIONAL"
            self.emit(0x700 + self.id, b"\x00", t)

    def tpdo_config(self, n):
        cob = self.values[(0x1800 + n, 1)]
        if cob & 0x80000000 or self.nmt != "OPERATIONAL":
            return None
        entries = [self.values[(0x1A00 + n, s)] for s in range(1, self.values[(0x1A00 + n, 0)] + 1)]
        return (cob, self.values[(0x1800 + n, 2)], self.values[(0x1800 + n, 3)] / 10000,
                self.values[(0x1800 + n, 5)] / 1000, entries)

    def payload(self, entries, t):
        data = b""
        for entry in entries:
            key = (entry >> 16, entry >> 8 & 0xFF)
            data += self.entries[key].encode_raw(self.get(key, t))[:(entry & 0xFF) // 8]
        return data

    def send_tpdo(self, n, cob, entries, t):
        state = self.tpdo[n]
        state.last, state.payload = t, self.payload(entries, t)
        self.emit(cob, state.payload, t)

    def has_event_pdo(self):
        return any((cfg := self.tpdo_config(n)) and cfg[1] >= 254 and cfg[4] for n in range(4))

    def periodic(self, t):
        lost = self.lost(t)
        if self.trip and self.state == OE and self.oe_time >= self.trip[1] - EPS:
            code, self.trip = self.trip[0], None
            self.enter_fault(code, t, emit=not lost)   # faults even while off the bus; EMCY cannot go out
        if lost:
            return
        period = self.values[(0x1017, 0)] / 1000
        if period and (self.heartbeat_last is None or t - self.heartbeat_last >= period - EPS):
            self.heartbeat_last = t
            self.emit(0x700 + self.id, bytes([HEARTBEAT_CODES[self.nmt]]), t)
        for n in range(4):
            config, state = self.tpdo_config(n), self.tpdo[n]
            if config is None:
                state.last = state.payload = None
                state.syncs = 0
                continue
            cob, kind, inhibit, timer, entries = config
            if kind < 254 or not entries:
                continue
            since = math.inf if state.last is None else t - state.last
            if since + EPS < inhibit:
                continue
            if (state.last is None or timer and since + EPS >= timer
                    or self.payload(entries, t) != state.payload):
                self.send_tpdo(n, cob, entries, t)

    def next_event(self, t, listening):
        times = [math.inf]
        if self.trip and self.state == OE:
            times.append(t + max(self.trip[1] - self.oe_time, 0.0))
        if self.lost(t):
            if self.found_at is not None:
                times.append(self.found_at)     # back on the bus: heartbeat/TPDO resume on time
        elif listening:
            period = self.values[(0x1017, 0)] / 1000
            if period:
                times.append(t if self.heartbeat_last is None else self.heartbeat_last + period)
            for n in range(4):
                config, state = self.tpdo_config(n), self.tpdo[n]
                if config and config[1] >= 254 and config[4] and config[3]:
                    times.append(t if state.last is None else state.last + max(config[3], config[2]))
        return max(min(times), t + 1e-6)

    def sync(self, t):
        for n, data in sorted(self.rpdo_pending.items()):
            self.apply_rpdo(n, data, t)
        self.rpdo_pending.clear()
        for n in range(4):
            config, state = self.tpdo_config(n), self.tpdo[n]
            if not config or config[1] > 240 or not config[4]:
                continue
            if config[1] == 0:
                if self.payload(config[4], t) != state.payload:
                    self.send_tpdo(n, config[0], config[4], t)
            else:
                state.syncs += 1
                if state.syncs >= config[1]:
                    state.syncs = 0
                    self.send_tpdo(n, config[0], config[4], t)

    def apply_rpdo(self, n, data, t):
        entries = [self.values[(0x1600 + n, s)] for s in range(1, self.values[(0x1600 + n, 0)] + 1)]
        if len(data) < sum(e & 0xFF for e in entries) // 8:
            return self.emcy(0x8210, t)         # PDO not processed due to length error
        offset = 0
        for entry in entries:
            key, size = (entry >> 16, entry >> 8 & 0xFF), (entry & 0xFF) // 8
            chunk, offset = data[offset:offset + size], offset + size
            if key[0] >= 0x1000:
                self.apply(key, self.entries[key].decode_raw(chunk), t)

    def receive(self, msg, t):
        if self.lost(t) or msg.is_extended_id or msg.is_error_frame:
            return
        cob, data = msg.arbitration_id, bytes(msg.data)
        if cob == 0:
            if len(data) >= 2 and data[1] in (0, self.id):
                self.nmt_command(data[0], t)
            return
        if self.nmt == "STOPPED":
            return
        if msg.is_remote_frame:
            for n in range(4):
                config = self.tpdo_config(n)
                if config and config[0] & 0x7FF == cob and not config[0] & 0x40000000 and config[4]:
                    self.send_tpdo(n, config[0], config[4], t)
        elif cob == 0x600 + self.id:
            self.sdo(data, t)
        elif self.nmt == "OPERATIONAL":
            if cob == self.values.get((0x1005, 0), 0x80) & 0x7FF:
                self.sync(t)
                return
            for n in range(4):
                raw = self.values[(0x1400 + n, 1)]
                if not raw & 0x80000000 and raw & 0x7FF == cob:
                    if self.values[(0x1400 + n, 2)] <= 240:
                        self.rpdo_pending[n] = data
                    else:
                        self.apply_rpdo(n, data, t)

    def snapshot(self, t):
        return {"simulated": True, "nmt": self.nmt, "cia402": self.state, "statusword": self.statusword(),
                "mode": self.mode(), "position": _wrap32(round(self.pos)), "velocity": _wrap32(round(self.vel)),
                "torque_permille": self.torque_actual(), "error_code": self.fault_code,
                "halt": bool(self.values[(0x6040, 0)] & 0x100), "lost": self.lost(t)}


# ---------------------------------------------------------------- shared simulated bus

class SimNetwork:
    """Simulated CAN segment: drives plus attached host ports; time advances on each call."""

    def __init__(self, spec):
        self.spec = spec
        self.cond = threading.Condition(threading.RLock())
        self.t = time.perf_counter()
        self.wall0 = time.time() - self.t
        self.drives = {node: SimDrive(node, spec, self.t) for node in spec.nodes}
        self.ports = []

    def message(self, cob, data, t):
        return can.Message(timestamp=self.wall0 + t, arbitration_id=cob, is_extended_id=False,
                           dlc=len(data), data=data, channel=self.spec.text, is_rx=True)

    def flush(self):
        for drive in self.drives.values():
            for cob, data, t in drive.out:
                for port in self.ports:
                    port.push(self.message(cob, data, t))
            drive.out.clear()
        self.cond.notify_all()

    def advance(self, now):
        listening = bool(self.ports)
        while True:
            for drive in self.drives.values():
                drive.periodic(self.t)
            self.flush()
            if self.t >= now:
                return
            end = now
            for drive in self.drives.values():
                limit = drive.horizon()
                if listening and (drive.vel or drive.dynamic()) and drive.has_event_pdo():
                    limit = min(limit, STEP_S)  # change-of-state TPDOs sample every step
                end = min(end, self.t + limit, drive.next_event(self.t, listening))
            end = min(now, max(end, self.t + 1e-6))
            for drive in self.drives.values():
                drive.integrate(end - self.t)
            self.t = end

    def next_wakeup(self):
        wake = math.inf
        for drive in self.drives.values():
            wake = min(wake, drive.next_event(self.t, True))
            if (drive.vel or drive.dynamic()) and drive.has_event_pdo():
                wake = min(wake, self.t + STEP_S)
        return wake

    def attach(self, port):
        with self.cond:
            self.advance(time.perf_counter())
            self.ports.append(port)

    def detach(self, port):
        with self.cond:
            if port in self.ports:
                self.ports.remove(port)
            port.rx.clear()
            self.cond.notify_all()

    def transmit(self, port, msg):
        with self.cond:
            if port.closed:
                raise can.CanOperationError("模拟总线已关闭")
            self.advance(time.perf_counter())
            for other in self.ports:                  # other hosts on the segment see the frame too
                if other is not port:
                    other.push(can.Message(timestamp=self.wall0 + self.t, arbitration_id=msg.arbitration_id,
                                           is_extended_id=msg.is_extended_id, is_remote_frame=msg.is_remote_frame,
                                           dlc=msg.dlc, data=b"" if msg.is_remote_frame else bytes(msg.data),
                                           channel=self.spec.text, is_rx=True))
            for drive in self.drives.values():
                drive.receive(msg, self.t)
                drive.periodic(self.t)
            self.flush()

    def take(self, port, deadline):
        with self.cond:
            while True:
                if port.closed:
                    return None
                now = time.perf_counter()
                self.advance(now)
                if port.rx:
                    return port.rx.popleft()
                if deadline is not None and now >= deadline or port.notifier_stopped():
                    return None
                wake = min(self.next_wakeup(), now + WAIT_SLICE_S, math.inf if deadline is None else deadline)
                self.cond.wait(max(wake - now, 0.0005))

    def snapshot(self):
        with self.cond:
            self.advance(time.perf_counter())
            return {"simulated": True, "channel": self.spec.text,
                    "nodes": {node: drive.snapshot(self.t) for node, drive in self.drives.items()}}


class VirtualDriveBus(can.BusABC):
    """python-can bus whose only peers are simulated drives (模拟值，非实物参数)."""

    simulated = True
    read_only = False

    def __init__(self, network, channel):
        self.network = network
        self.channel = channel
        self.channel_info = f"零差 CANopen 离线模拟：{channel}"
        self.rx = deque()
        self.closed = False
        self.dropped_frames = 0
        super().__init__(channel=channel)
        network.attach(self)

    def push(self, msg):
        if len(self.rx) >= QUEUE_LIMIT:
            self.rx.popleft()
            self.dropped_frames += 1
        self.rx.append(msg)

    def notifier_stopped(self):
        finder = getattr(can.Notifier, "find_instances", None)
        try:
            return finder is not None and any(n.stopped for n in finder(self))
        except Exception:
            return False

    def send(self, msg, timeout=None):
        self.network.transmit(self, msg)

    def recv(self, timeout=None):
        # Returns early once the owning Notifier stops, so canopen disconnects promptly.
        deadline = None if timeout is None else time.perf_counter() + max(0.0, timeout)
        while True:
            msg = self.network.take(self, deadline)
            if msg is None or self._matches_filters(msg):
                return msg

    def _recv_internal(self, timeout):
        deadline = None if timeout is None else time.perf_counter() + max(0.0, timeout)
        return self.network.take(self, deadline), False

    def snapshot(self):
        return self.network.snapshot()

    def describe(self):
        """Simulation mark for results built on this bus; a fresh dict, also valid after shutdown()."""
        return {"simulated": True, "note": SIM_NOTE, "channel": self.channel}

    def shutdown(self):
        if not self.closed:
            self.closed = True
            self.network.detach(self)
        super().shutdown()


_SHARED = {}
_SHARED_LOCK = threading.Lock()


def open_virtual_bus(channel):
    """Entry point used by ``zeroerr_canopen.make_bus`` for ``--interface virtual``."""
    spec = parse_channel(channel)
    if spec.share is None:
        return VirtualDriveBus(SimNetwork(spec), spec.text)
    with _SHARED_LOCK:
        network = _SHARED.get(spec.share)
        if network is None:
            network = _SHARED[spec.share] = SimNetwork(spec)
        elif network.spec.text != spec.text:
            raise ValueError(f"share={spec.share} 已按 {network.spec.text!r} 建立，通道配置必须一致")
    return VirtualDriveBus(network, spec.text)


def shared_snapshot(name):
    """State of a ``share=`` world without opening a bus (for tests and offline checks)."""
    with _SHARED_LOCK:
        network = _SHARED.get(name)
    if network is None:
        raise KeyError(f"没有名为 {name} 的共享模拟总线")
    return network.snapshot()


def release_shared(name=None):
    """Forget one (or every) ``share=`` world; later opens start from power-up again."""
    with _SHARED_LOCK:
        for key in ([name] if name is not None else list(_SHARED)):
            _SHARED.pop(key, None)
