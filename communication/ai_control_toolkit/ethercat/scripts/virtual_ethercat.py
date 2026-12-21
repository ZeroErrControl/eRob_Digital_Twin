"""Offline simulated EtherCAT backend for hardware-free drills (J11 no-device, M07 node loss/recovery) and regression tests without pysoem or a NIC.

zeroerr_ethercat / ethercat_runtime uses :func:`backend` instead of pysoem when ``--interface virtual:...`` is given.
This module implements only the pysoem members used by the toolkit; it opens no NIC, driver, or DLL and starts no threads.
Simulated time advances via time.perf_counter on calls to send_processdata, sdo_read, sdo_write, read_state, write_state,
and state_check, leaving no resources behind after close(). Every open() starts a freshly powered set of simulated slaves
with no cross-process shared state.

Interface syntax (--interface):
  virtual:empty            No slaves on the chain: config_init() returns 0 ("no device found").
  virtual:N                N simulated slaves with topology indices 1..N (N in 1..64, simulator upper bound).
  Append options with semicolons; repeat keys or comma-separate values, e.g. "virtual:3;lost=2@4-9;fault=1:0x2310":
  lost=K@t1[-t2]           Slave K stops responding at t1 s after open (no PDO/SDO/state replies, reduced WKC);
                           if t2 is given, resumes responding at t2 s. t1 must be > 0 (reduce N for absent-at-power-on).
  fault=K:0x2310[:persist] Slave K boots in Fault with 0x603F=code; persist keeps the fault active across fault-reset.
  trip=K:0x2310@sec        Slave K triggers a one-shot fault at sec after open (regardless of enable state). Note: the
                           CANopen simulator measures trip time by accumulated enabled time, whereas here it is since open().
  pos=K:init               Initial position 0x6064 (count) of slave K.
  ackdelay=K:sec           Delay in seconds after Controlword bit4 returns to 0 before Statusword bit12 clears (simulates
                           a slow-acknowledging slave for PP new-setpoint handshake checks); default 0 (clears in the same frame).
  All timestamps use the monotonic clock (time.perf_counter) relative to open().

Simulated values (not physical hardware parameters):
  - Identity: 0x1008 DeviceName and slave.name = "VIRTUAL eRob (simulated)"; 0x1009 "SIMH", 0x100A "SIMS";
    0x1018:2 ProductCode and slave.id = 0x56495254 (ASCII "VIRT"); 0x1018:3 and slave.rev = 0x53494D31 ("SIM1");
    0x2422 FirmwareVersion = 0x53494D31; 0x1018:4 SerialNumber = 0x53494D00 + topology index ("SIM" + index).
    0x1018:1 VendorId and slave.man come from the ESI <Vendor><Id> (ZeroErr) so discovery recognizes ZeroErr devices;
    the ESI 0x1018:1 DefaultData (0xE0000002) differs from <Vendor><Id>, and the simulator uses the latter.
  - Other defaults: objects with ESI DefaultData use the ESI value (e.g. 0x1000, 0x1C32/0x1C33); 0x6060 uses manual
    default 8 (V1.10 8.2.75); 0x6083/0x6084/0x6085 (manual default 0) use simulated 524288 count/s^2 so profile motion
    can run (real hardware uses saved parameters); 0x6075 rated current = 1000 mA and 0x6079 bus voltage = 48000 mV
    are simulated values; all other unspecified objects default to 0.
  - 0x6502 reports the modes implemented by the simulator (see SIM_SUPPORTED_MODES, bit layout in manual 8.2.137), not real hardware.
  - 0x6064, 0x2240, and 0x20A0 all equal the simulated position; 0x2241 and 0x60FD are always 0. 0x6077/0x6078 (per-mille)
    follow a simplified model: torque command in torque mode, and (velocity + 0.2 s * acceleration) / 100 in other modes,
    matching the CANopen simulator coefficient (simulated value).
  - Torque mode: velocity approaches torque_per_mille * 100 count/s with a first-order 0.2 s time constant (simulated value).
    Integration step is 1 ms.
  - Parameter store: writing 0x1010:1="save" reads back 1 immediately and 2 after 0.1 s (simulated delay); not persisted.

Protocol behavior (simplified):
  - ESM: upward transitions follow INIT -> PRE-OP -> SAFE-OP -> OP step by step; downward transitions are unrestricted;
    invalid jumps set the error bit (AL 0x0011) and require ACK (0x10) to clear. config_init() moves to PRE-OP;
    config_map() invokes setup_func(slave), maps PDOs from 0x1C12/0x1C13, and enters SAFE-OP. PDO assignment can only
    be changed in PRE-OP and accepts only matching-direction PDOs from the ESI; PDO entries and types come from the ESI.
    Default ESI assignments (0x1600/0x1A00 with Sm attributes) apply if none were written.
  - Process data: each send_processdata() acts like an LRW frame traversing all slaves: inputs are captured first
    (reflecting outputs processed up to the previous frame), then this frame's outputs are delivered, so Controlword
    effects appear in the next frame's Statusword. SAFE-OP (including ERROR) and OP both return inputs (WKC+1) and
    accept outputs (WKC+2), but only OP applies outputs to the drive. Basis: ESI 0x1008 DefaultData is
    "EL9800 | 2Axis CiA402 Sample_V5i11" (Beckhoff SSC sample stack, which enables the output SM in SAFE-OP, and SOEM
    examples send one output frame before requesting OP; not verified on physical hardware). Lost slaves contribute WKC 0
    and keep their previous input image. receive_processdata() returns the frame WKC, or -1 if no frame is pending.
  - SDO: available in PRE-OP/SAFE-OP/OP; missing object/subindex, read-only, length mismatch, bad save signature, and
    invalid state return standard CiA 301 abort codes (SdoError); lost slaves or INIT state raise WkcError.
    Modifying PDO mapping contents (0x16xx/0x1Axx) is unsupported and returns 0x06010000.
  - CiA402: Controlword 6/7/15 transitions sequentially; bit1=0 returns to Switch on disabled and stops immediately;
    bit2=0 triggers Quick Stop decelerating at 0x6085 then Switch on disabled (0x605A manual default 2); Fault sets
    bit3 and 0x603F and stops immediately (skipping fault-reaction transition); bit7 rising edge resets Fault (unless
    persist). Halt (bit8) decelerates at 0x6084 while staying enabled (0x605D manual default 1, 8.2.73), and clearing
    Halt resumes the previous command (undocumented in manual; simulated to match the CANopen simulator).
  - PP (mode 1) new-setpoint handshake per manual §5.6.1 (V1.10 PDF p.71): rising edge of bit4 latches 0x607A only
    when bit12 is 0, then sets bit12=1; after bit4 returns to 0, bit12 clears (subject to ackdelay). Bit6 (relative) is
    documented unsupported and ignored (always treated as absolute); bit5=0 (non-immediate) is not simulated and treated
    as immediate. Integrated along a trapezoidal profile using 0x6081/0x6083/0x6084; bit10 indicates target reached.
  - PV (mode 3) ramps toward 0x60FF using 0x6083/0x6084; bit10 is |vel - 0x60FF| <= 0x606D and bit12 is zero velocity;
    PT (mode 4) uses the simplified torque model above. CSP(8) follows per-frame position directly; CSV(9) applies
    per-frame velocity directly without a PV profile; CST(10) uses simplified undamped inertial integration so coasting
    continues at zero current. All modes verify communication and software flow only, not physical drive dynamics.

Loss and recovery:
  - While lost, a slave does not answer PDO, SDO, or state reads: read_state() yields state=0 (NONE), al_status=0;
    other slaves continue answering and executing outputs normally (frames still pass downstream; a real daisy-chain
    cable break or power loss drops downstream nodes too, which can be simulated by combining e.g. lost=2@4,3@4).
  - When lost while in OP, the ESC drops to SAFE-OP+ERROR with AL status 0x001B (SM watchdog); if the drive was enabled,
    it enters Fault 0xA000 (EtherCAT communication abnormal, manual 7.2.27). Leaving OP while enabled also raises 0xA000.
  - After recovery the slave answers in SAFE-OP+ERROR: WKC returns to expected_wkc, but outputs are not applied to the
    drive (undetectable by WKC alone); read_state() shows state=0x14, al_status=0x001B. The master must write
    SAFEOP_STATE|STATE_ACK to that slave (slave.state=...; slave.write_state()) before requesting OP; unacknowledged
    broadcast requests are ignored. Drive state is preserved (Fault 0xA000 requires fault-reset followed by 6/7/15);
    recovery never auto-enables or resumes motion.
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
USAGE = ("Format virtual interfaces as virtual:N (N simulated slaves) or virtual:empty (0 slaves), "
         "with semicolon-separated options such as virtual:3;lost=2@4-9")

# Simulated values, not physical hardware parameters (see module docstring).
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
    ABORT_UNSUPPORTED: "Unsupported access (simulator does not support modifying PDO mapping entries or Complete Access)",
    ABORT_WRITE_ONLY: "Write-only object", ABORT_READ_ONLY: "Read-only object", ABORT_NO_OBJECT: "Object does not exist",
    ABORT_LENGTH: "Data length mismatch", ABORT_NO_SUBINDEX: "Subindex does not exist", ABORT_VALUE: "Value out of range",
    ABORT_STORE: "Data cannot be stored (invalid signature)", ABORT_STATE: "Not allowed in current device state",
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
        super().__init__(f"Slave {slave_pos} SDO abort 0x{abort_code:08X}: {self.desc} (simulated)")


class WkcError(Exception):
    """Same attributes as pysoem.WkcError: no slave answered the datagram."""

    def __init__(self, message=None, wkc=0):
        self.wkc = wkc
        super().__init__(message or "No response (simulated)")


def al_status_code_to_string(code):
    return AL_STATUS.get(code, "Unknown AL status code")


def find_adapters():
    return [SimpleNamespace(name=PREFIX, desc="Offline simulated EtherCAT (no NIC access): --interface virtual:N or "
                                              "virtual:empty; see virtual_ethercat.py for options")]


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
        raise ValueError(f"virtual option {name} requires a numeric value: {text}") from None
    if not math.isfinite(value) or (low is not None and value < low) or (high is not None and value > high):
        raise ValueError(f"virtual option {name} out of range: {text}")
    return value


def _slave(text, count, name):
    value = _number(text, name)
    if not 1 <= value <= count:
        raise ValueError(f"Slave {value} in virtual option {name} is outside simulated slaves 1..{count}")
    return value


def parse_interface(interface):
    """'virtual:N' / 'virtual:empty' plus ';key=value' options -> Spec; raises ValueError on invalid syntax."""
    text = str(interface).strip()
    if text.startswith(NPF_PREFIX):  # added by zeroerr_ethercat.normalize_interface on Windows
        text = text[len(NPF_PREFIX):]
    if not is_virtual(text):
        raise ValueError(f"Not a virtual interface: {interface}")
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
            raise ValueError(f"virtual slave count must be 1-{MAX_SLAVES}; use virtual:empty for 0 slaves")
    spec = Spec(text=text, count=count)
    for option in filter(None, options):
        option_name, sep, value = (s.strip() for s in option.partition("="))
        option_name = option_name.lower()
        if not sep or not value:
            raise ValueError(f"virtual option must use key=value format: {option}")
        for item in (v.strip() for v in value.split(",") if v.strip()):
            if option_name == "lost":
                node, at, window = item.partition("@")
                if not at or not window:
                    raise ValueError("lost format must be slave@sec or slave@lost_s-recover_s, e.g. lost=2@4 or lost=2@4-9")
                start, dash, end = window.partition("-")
                t1 = _number(start, option_name, kind=float)
                if t1 <= 0:
                    raise ValueError("lost start time must be greater than 0 s (reduce slave count for absent-at-power-on)")
                t2 = _number(end, option_name, kind=float) if dash else None
                if t2 is not None and t2 <= t1:
                    raise ValueError(f"lost recovery time must be later than loss time: {item}")
                spec.lost[_slave(node, count, option_name)] = (t1, t2)
            elif option_name == "fault":
                parts = item.split(":")
                if len(parts) not in (2, 3) or len(parts) == 3 and parts[2].lower() != "persist":
                    raise ValueError("fault format must be slave:code[:persist], e.g. fault=1:0x2310")
                spec.faults[_slave(parts[0], count, option_name)] = (
                    _number(parts[1], option_name, 1, 0xFFFF), len(parts) == 3)
            elif option_name == "trip":
                left, at, delay = item.partition("@")
                node, colon, code = left.partition(":")
                if not at or not colon:
                    raise ValueError("trip format must be slave:code@sec, e.g. trip=1:0x2310@0.8")
                spec.trips[_slave(node, count, option_name)] = (
                    _number(code, option_name, 1, 0xFFFF), _number(delay, option_name, 0, kind=float))
            elif option_name in ("pos", "ackdelay"):
                node, colon, number = item.partition(":")
                if not colon:
                    raise ValueError(f"{option_name} format must be slave:value, e.g. {option_name}=1:"
                                     f"{'1000' if option_name == 'pos' else '0.05'}")
                if option_name == "pos":
                    spec.positions[_slave(node, count, option_name)] = _number(number, option_name, -2**31, 2**31 - 1)
                else:
                    spec.ack_delays[_slave(node, count, option_name)] = _number(number, option_name, 0, kind=float)
            else:
                raise ValueError(f"Unknown virtual option: {option_name}")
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
                    raise ValueError("Simulator only supports byte-aligned PDO entries")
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
            raise ValueError(f"Slave {self.position} output is {len(data)} bytes, expected {self._obytes} mapped bytes (simulated)")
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
            raise WkcError(f"Slave {self.position} did not respond (simulated link loss)", 0)
        if self._al & 0x0F == INIT_STATE:
            raise WkcError(f"Slave {self.position} is in INIT; mailbox communication unavailable (simulated)", 0)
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
            raise RuntimeError("Virtual EtherCAT master is not open or already closed (simulated)")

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
            raise RuntimeError("Virtual EtherCAT master is already open")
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
                "note": "Offline simulated EtherCAT: slaves, identities, and values are simulated and do not represent physical hardware"}
