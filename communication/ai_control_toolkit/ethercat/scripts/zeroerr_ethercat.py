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
STOP_SPEED_REQUIRED = "Standstill confirmation requires both a position window and a speed threshold (--stop-speed-window)"
STOP_SPEED_DEFAULT_HINT = ("Position jobs default the standstill window to the stable window; the speed threshold "
                           "has no default and --stop-speed-window (count/s) must be specified explicitly")
# stop / stop-all refused for an incomplete criterion: nothing was sent, say so (2026-10-22 release review).
NO_HALT_NOTE = ("Halt not sent; axes remain in their current state (moving axes will not stop). To stop immediately, "
                "first run stop / stop-all without a window (Halt only), then pass both --stop-window and "
                "--stop-speed-window to confirm standstill")
# A speed threshold not below the motion speed passes an axis still moving at full speed (move-wait --speed 3000
# --stop-speed-window 5000 reported stopped:true while moving). Refused before any command (CLI, service, Client).
SPEED_THRESHOLD_INVALID = ("Speed threshold is not below motion speed; standstill criterion is invalid. "
                           "Provide a threshold well below the motion speed")
# Commands whose --stop-speed-window is compared with --speed: position jobs (profile speed; the threshold is the
# arrival and the standstill rule), velocity-run, motion velocity / position (the standstill rule after Halt).
SPEED_THRESHOLD_ACTIONS = ("move-wait", "sequence", "queue", "multi-move", "velocity-run")
# EtherCAT AL states (ETG.1000): low nibble = state, 0x10 = error indication.
AL_STATES = {1: "INIT", 2: "PRE-OP", 3: "BOOT", 4: "SAFE-OP", 8: "OP"}
# Offline backend: interface "virtual..." (virtual:3, virtual:empty, "virtual:3;lost=2@4") -> virtual_ethercat.py.
VIRTUAL_PREFIX = "virtual"
SIMULATION_NOTE = "Offline simulation; values are simulated and do not represent physical hardware"
POINT_FORMAT = "target[:abs|rel|q0][:dwell_s] or q0±N[:abs][:dwell_s]"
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
        raise ValueError(f"Unknown or ambiguous CoE object: {ref}; use dictionary to search")
    return matches[0]


def decode(data, obj):
    if obj["datatype"].startswith("STRING"):
        return data.rstrip(b"\0").decode("utf-8", errors="replace")
    return int.from_bytes(data, "little", signed=obj["datatype"] in ("SINT", "INT", "DINT", "LINT"))


def encode(value, obj):
    if obj["access"] == "ro":
        raise ValueError(f"Read-only object: {obj['name']}")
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
            raise RuntimeError("Offline simulation backend virtual_ethercat.py is unavailable "
                               "(ethercat/scripts/virtual_ethercat.py); virtual interfaces will not fall back "
                               "to a real network adapter") from exc
        return virtual_ethercat.backend()
    try:
        import pysoem
    except ImportError as exc:
        requirement = ("; Windows also requires Npcap (WinPcap API-compatible mode)" if sys.platform == "win32"
                       else "; macOS requires a wired Ethernet interface and BPF access")
        raise RuntimeError("Current Python environment requires pysoem==1.1.13" + requirement) from exc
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


INIT_SCOPE = "Entire EtherCAT chain on the specified interface: slave enumeration/addressing and AL state initialization (not read-only)"
SERVICE_INIT_SCOPE = (INIT_SCOPE + "; starting a new cyclic master also writes PDO/Sync configuration, requests OP, "
                      "and cyclically sends Controlword 0 / Mode 3 / zero velocity and zero torque; "
                      "it does not enable drives or replay old targets, but it changes device communication and control state")


def require_init_permission(interface, allow_init=False):
    """Refuse real-bus initialization before loading/opening a backend. Virtual is offline only."""
    if not is_virtual(interface) and allow_init is not True:
        raise ValueError("EtherCAT not initialized: no reusable connection is available, and this command initializes "
                         "the entire chain (not read-only). Explain the impact and obtain operator authorization for "
                         "this interface/chain first, then pass --allow-init explicitly (before the subcommand). "
                         "If a service is already running, use status/state read directly; never add this flag "
                         "automatically for read-only requests")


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
                raise RuntimeError(f"Failed to open interface {self.interface}: {exc}. Verify the wired Ethernet "
                                   "interface name; if BPF permission is insufficient, run discover/connect with "
                                   "sudo and the absolute path to the current venv Python") from exc
            raise
        try:
            self.count = self.master.config_init()
            if self.count <= 0:
                raise RuntimeError("Found 0 EtherCAT slaves; verify the network adapter and module ECAT IN port")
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
    """Parse point specs 'target[:abs|rel|q0][:dwell_s]' or 'q0±N[:abs][:dwell_s]' into dicts;
    negative targets use --point=-5000:rel:1.
    abs: absolute position; rel: relative to segment start; q0: relative to slave start position at job launch
    (return to q0 via 0:q0 or q0). q0+4369 is equivalent to 4369:q0, matching the CANopen point syntax."""
    points = []
    for item in items or []:
        parts = str(item).strip().split(":")
        if not 1 <= len(parts) <= 3 or not parts[0].strip():
            raise ValueError(f"Point format must be {POINT_FORMAT}, got {item!r}")
        raw = parts[0].strip()
        mode = parts[1].strip().lower() if len(parts) > 1 and parts[1].strip() else None
        if mode not in (None, "abs", "rel", "q0"):
            raise ValueError(f"Point mode must be abs, rel, or q0, got {item!r}")
        try:
            dwell = float(parts[2]) if len(parts) > 2 and parts[2].strip() else 0.0
        except ValueError:
            raise ValueError(f"Dwell seconds must be a number, got {item!r}") from None
        if not math.isfinite(dwell) or dwell < 0:
            raise ValueError(f"Dwell seconds must be a non-negative finite number, got {item!r}")
        match = Q0_TARGET.fullmatch(raw)
        if match:
            if mode == "rel":
                raise ValueError(f"q0±N targets are relative to job start position and cannot use rel: {item!r}")
            target = int(match[2] or 0) * (-1 if match[1] == "-" else 1)
            points.append({"target": target, "relative": False, "dwell_s": dwell, "reference": "q0"})
            continue
        if not re.fullmatch(r"[+-]?\d+", raw):
            raise ValueError(f"Point target must be an integer count or q0±N, got {item!r}; format: {POINT_FORMAT}")
        point = {"target": int(raw), "relative": mode == "rel", "dwell_s": dwell}
        if mode == "q0":
            point["reference"] = "q0"
        points.append(point)
    if not points:
        raise ValueError("At least one point is required")
    return points


def parse_lane(text):
    """Parse --lane 'slave=point,point' into {'slave': n, 'points': [...]}, e.g. 2=3000:q0:1,0:q0:1."""
    slave, sep, rest = str(text).partition("=")
    try:
        value = int(slave)
    except ValueError:
        value = 0
    if not sep or value < 1:
        raise ValueError(f"--lane format: slave=point,point (e.g. 2=3000:q0:1,0:q0:1); got {text!r}")
    return {"slave": value, "points": parse_points([p for p in rest.split(",") if p.strip()])}


def lanes_from(args):
    if args.lane:
        if args.slaves or args.point:
            raise ValueError("Specify either --lane or --slaves/--point, not both")
        lanes = [parse_lane(text) for text in args.lane]
    else:
        if not args.slaves or not args.point:
            raise ValueError(f"{args.action} requires --lane, or --slaves with --point")
        points = parse_points(args.point)
        lanes = [{"slave": n, "points": [dict(p) for p in points]} for n in args.slaves]
    numbers = [lane["slave"] for lane in lanes]
    if len(set(numbers)) != len(numbers):
        raise ValueError("Duplicate slaves are not allowed in the same job")
    return lanes


def slave_list(text):
    """Parse --slaves 1,2,3 -> [1, 2, 3]."""
    try:
        values = [int(part) for part in text.split(",") if part.strip()]
    except ValueError:
        raise argparse.ArgumentTypeError("--slaves format: 1,2,3") from None
    if not values or any(v < 1 for v in values) or len(set(values)) != len(values):
        raise argparse.ArgumentTypeError("--slaves must be unique positive integers, e.g. 1,2,3")
    return values


def finite(text):
    """argparse type: a finite number; nan / inf are refused (they would disable every timeout)."""
    try:
        value = float(text)
    except ValueError:
        raise argparse.ArgumentTypeError(f"Must be a number, got {text!r}") from None
    if not math.isfinite(value):
        raise argparse.ArgumentTypeError(f"Must be a finite number, got {text!r}")
    return value


def source_list(text):
    """Parse --record-sources Pos,SpdActual -> ['Pos', 'SpdActual']."""
    values = [part.strip() for part in str(text).split(",") if part.strip()]
    if not values:
        raise argparse.ArgumentTypeError("--record-sources format: Pos,SpdActual,Statusword")
    return values


def add_stop_arguments(sub, required=False, default="if omitted, sends Halt only without standstill confirmation (ok=false)"):
    sub.add_argument("--stop-window", type=int, required=required,
                     help=f"Standstill check: position spread <= this count after Halt for --stop-seconds to report stopped; {default}")
    sub.add_argument("--stop-speed-window", type=finite,
                     help="Standstill speed threshold in count/s: every frame during hold must satisfy |SpdActual| <= this value. "
                          "Required whenever a standstill window is in force (--stop-window given, or a position job's default stable window); "
                          "has no default and is refused before any command is sent. Must be strictly below motion speed |--speed|")
    sub.add_argument("--stop-seconds", type=finite, help="Standstill hold duration in seconds (default 0.2)")
    sub.add_argument("--stop-timeout", type=finite, help="Standstill confirmation timeout in seconds (default 3, max 10; reports stopped=false on timeout)")


def add_after_argument(sub, help_text):
    sub.add_argument("--after", choices=["stop", "preserve"], required=True, help=help_text)


def add_record_arguments(sub):
    sub.add_argument("--record-output", help="Record per-frame PDO data to this CSV inside the service during the job (refused if file exists); columns are prefixed s{n}_")
    sub.add_argument("--record-sources", type=source_list,
                     help="Fields to record, e.g. Pos,SpdActual,CurrentActual_mA,Statusword; defaults to all PDO fields")
    sub.add_argument("--record-interval-ms", type=finite, default=0,
                     help="Recording interval in ms (0 = every frame); records only slaves participating in the job")


def add_wait_arguments(sub):
    sub.add_argument("--speed", type=int, required=True, help="0x6081 ProfileVelocity, count/s")
    sub.add_argument("--position-window", type=int, required=True, help="Arrival window W: |Pos - target| <= W count")
    sub.add_argument("--stable-seconds", type=finite, required=True,
                     help="Arrival requires holding within window for S consecutive seconds with position spread <= stable window "
                          "and every frame |SpdActual| <= --stop-speed-window; 0 means arrived as soon as in window and frame speed qualifies")
    sub.add_argument("--stable-window", type=int, help="Stability spread threshold in count (defaults to --position-window)")
    sub.add_argument("--timeout", type=finite, required=True,
                     help="Per-segment timeout T in seconds (measured from trigger frame); on timeout returns ok=false and sends Halt to all job slaves")
    sub.add_argument("--accel", type=int)
    sub.add_argument("--decel", type=int)
    sub.add_argument("--others-window", type=int,
                     help="Position-change threshold (count) for non-target slaves; exceeding it fails the job (ok=false) and Halts job slaves without commanding non-target slaves")
    add_after_argument(sub, "Normal completion action (required): stop=Halt all job slaves and confirm standstill; "
                            "preserve=keep target and enable without sending stop. Errors, timeouts, and cancellations always Halt")
    add_stop_arguments(sub, default="defaults to stable window")
    add_record_arguments(sub)


def add_lane_arguments(sub):
    sub.add_argument("--lane", action="append", metavar="SLAVE=POINT,POINT",
                     help="Repeatable, one per slave, e.g. --lane 1=3000:q0:1,0:q0:1 --lane 2=-2000:q0,0:q0")
    sub.add_argument("--slaves", type=slave_list, help="Shorthand when all slaves share the same --point list, e.g. 1,2,3")
    sub.add_argument("--point", action="append", metavar="TARGET[:abs|rel|q0][:DWELL_S]",
                     help="Used with --slaves; also accepts q0±N such as --point q0+3000::1; use '=' for negative targets, e.g. --point=-3000:q0:1")
    sub.add_argument("--rounds", type=int, default=1, help="Number of rounds to repeat the full point list (default 1)")
    add_wait_arguments(sub)


def parser():
    # Called through scripts/zeroerr.py the usage line names that entry, not this internal file.
    root = argparse.ArgumentParser(prog=os.environ.get("ZEROERR_PROG") or None, description="ZeroErr EtherCAT / CoE communication")
    root.add_argument("--interface", help="Windows: NPF name/GUID; macOS: wired Ethernet name such as en0/en5; "
                                          "virtual:N / virtual:empty for offline simulation (results carry simulated=true with simulated values)")
    root.add_argument("--allow-init", action="store_true",
                      help="Operator authorization to initialize the entire EtherCAT chain on the specified interface; place before the subcommand. "
                           "Creating a new connection is not read-only; querying an existing service does not require this flag")
    root.add_argument("--slave", type=int,
                      help="1-based EtherCAT topology index. Required for motion/move-wait/sequence/velocity-run/stop/disable/"
                           "fault-reset/state/save/param-roundtrip; optional for status/capture/observe (all slaves when omitted) "
                           "and serve/connect")
    subs = root.add_subparsers(dest="action", required=True)
    subs.add_parser("adapters")
    discover = subs.add_parser("discover", help="List slaves and identity; initializes the chain if no service is running (real NIC requires --allow-init)")
    discover.add_argument("--expect-count", type=int, help="Expected slave count; returns ok=false on mismatch")
    root.add_argument("--port", type=int, default=8792, help="Local persistent communication service port")
    serve = subs.add_parser("serve", help="Foreground service: maintains cyclic PDO exchange for all slaves on the chain and blocks the terminal until another terminal runs close; "
                                          "use connect for normal background startup")
    serve.add_argument("--period-ms", type=finite, default=2.0)
    serve.add_argument("--sync", choices=("dc", "free", "sm"), default="free")
    connect = subs.add_parser("connect", help="Start the persistent communication service in the background for the entire chain; --slave is optional (validates index only). "
                                              "Starting a new service requires --allow-init and changes communication/control state without enabling drives or replaying old targets")
    connect.add_argument("--period-ms", type=finite, default=2.0)
    connect.add_argument("--sync", choices=("dc", "free", "sm"), default="free")
    status = subs.add_parser("status", help="Return snapshots and identity list for all slaves, or for the specified --slave")
    status.add_argument("--expect-count", type=int, help="Expected slave count; returns ok=false on mismatch")
    stop = subs.add_parser("stop", help="Send Halt to --slave (and cancel jobs using it); "
                                        "with --stop-window and --stop-speed-window confirms standstill and reports stopped; "
                                        "without both, sends Halt only and reports ok=false (unconfirmed)")
    add_stop_arguments(stop)
    stop_all = subs.add_parser("stop-all", help="Send Halt to all slaves; with --stop-window and --stop-speed-window confirms standstill per slave, "
                                                "otherwise reports ok=false")
    add_stop_arguments(stop_all)
    subs.add_parser("disable", help="Disable the drive at --slave")
    subs.add_parser("disable-all", help="Disable all slaves")
    reset = subs.add_parser("fault-reset", help="Reset fault on --slave (0x6040 bit7); does not enable or resume motion; ok=true when fault bit clears")
    reset.add_argument("--reset-timeout", type=finite, help="Seconds to wait for Statusword fault bit3 to clear (default 3, max 10)")
    reset.add_argument("--observe-seconds", type=finite, default=0,
                       help="Read-only observation seconds after reset (0 disables); ok=false if drive becomes enabled during observation")
    subs.add_parser("close", help="Disable all slaves and shut down the service")
    subs.add_parser("save", help="Explicitly save parameters of --slave to non-volatile memory")
    monitor = subs.add_parser("monitor", help="Periodically print PDO status without changing motion")
    monitor.add_argument("--seconds", type=finite, default=5)
    monitor.add_argument("--interval-ms", type=finite, default=100)
    motion = subs.add_parser("motion", help="Single-slave motion command; returns command_time (send timestamp of the command frame). "
                                            "--after is required: preserve=keep moving after issuing (returns immediately without --seconds and requires a separate stop; "
                                            "with --seconds does not send stop when elapsed); stop=run for --seconds then Halt and confirm standstill "
                                            "(requires --seconds, --stop-window, and --stop-speed-window)")
    modes = motion.add_subparsers(dest="mode", required=True)
    velocity = modes.add_parser("velocity")
    velocity.add_argument("--speed", type=int, required=True, help="0x60FF TargetVelocity, count/s")
    position = modes.add_parser("position")
    position.add_argument("--target", type=int, required=True, help="Absolute target position in count (or displacement with --relative)")
    position.add_argument("--relative", action="store_true")
    position.add_argument("--speed", type=int, required=True)
    current = modes.add_parser("current")
    current.add_argument("--ma", type=finite, required=True)
    for mode in (velocity, position, current):
        mode.add_argument("--accel", type=int)
        mode.add_argument("--decel", type=int)
        mode.add_argument("--seconds", type=finite,
                          help="Run duration in seconds from the command frame; required for --after stop, optional for --after preserve")
        mode.add_argument("--after", choices=["stop", "preserve"], required=True,
                          help="Completion action (required): stop=run for --seconds then Halt and confirm standstill "
                               "(requires --seconds, --stop-window, and --stop-speed-window); preserve=keep moving "
                               "(returns immediately without --seconds; stop separately)")
        add_stop_arguments(mode, default="required for --after stop")
    wait = subs.add_parser("move-wait", help="Move in profile position mode and wait for arrival; runs as an async service job polled to completion. "
                                             "On failure (timeout/fault/comm loss) or Ctrl+C, sends Halt and confirms standstill")
    wait.add_argument("--target", type=int, required=True, help="Absolute target position in count (or displacement with --relative)")
    wait.add_argument("--relative", action="store_true")
    add_wait_arguments(wait)
    wait.add_argument("--output", help="Save result JSON to this file (refused if file exists)")
    sequence = subs.add_parser("sequence", help="Multi-point sequence: visit points in order with dwell and optional rounds; "
                                                "runs as an async service job polled to completion. Any segment failure or Ctrl+C stops and Halts the slave")
    sequence.add_argument("--point", action="append", required=True, metavar="TARGET[:abs|rel|q0][:DWELL_S]",
                          help="Repeatable; e.g. --point q0+3000::1 --point q0-3000::1 --point q0::1, "
                               "or --point 3000:q0:1 --point=-3000:q0:1 (use '=' for negative targets)")
    sequence.add_argument("--rounds", type=int, default=1, help="Number of rounds to repeat the full point list (default 1)")
    add_wait_arguments(sequence)
    sequence.add_argument("--output", help="Save per-segment result JSON to this file (refused if file exists)")
    cyclic = subs.add_parser("cyclic-run", help="Single-axis finite cyclic samples: CSP(8)/CSV(9)/CST(10); max 50000 points, 600 s; "
                             "normal completion and cancellation both disable the drive and confirm standstill; first invalid feedback stops sample advancement")
    cyclic.add_argument("--mode", choices=["csp", "csv", "cst"], required=True)
    cyclic.add_argument("--trajectory", required=True, help="JSON file: period_ms must match owner; samples in count offset / count/s / mA. "
                        "CSP requires reference=q0 with first sample 0; CSV/CST require first and last sample 0. Generated externally; no built-in motions")
    cyclic.add_argument("--after", choices=["disable"], required=True)
    cyclic.add_argument("--limit-count", type=finite, required=True, help="Allowed actual excursion from start position in count")
    cyclic.add_argument("--max-step", type=finite, required=True, help="Max step between adjacent external samples (mode units)")
    cyclic.add_argument("--max-target", type=finite, help="Required for CSV/CST: max absolute target value in count/s or mA")
    cyclic.add_argument("--position-window", type=finite, help="Required for CSP: final position error window in count (not a runtime following-error trip)")
    cyclic.add_argument("--max-cycle-ms", type=finite, help="Max send interval in ms, default max(5*owner period, 100 ms); "
                        "explicit value cannot be smaller than owner period. Normal timing jitter is recorded without catch-up bursts")
    cyclic.add_argument("--total-timeout", type=finite, default=600, help="Total time budget including startup/run/cleanup, max 600 s")
    cyclic.add_argument("--stop-window", type=finite, required=True, help="Max position spread during standstill check in count")
    cyclic.add_argument("--stop-speed-window", type=finite, required=True, help="Max per-frame actual speed during standstill check in count/s")
    cyclic.add_argument("--stop-seconds", type=finite, help="Consecutive standstill duration in seconds (default 0.2, must be positive)")
    cyclic.add_argument("--stop-timeout", type=finite, help="Standstill confirmation timeout in seconds (default 3, max 10)")
    add_record_arguments(cyclic)
    cyclic.add_argument("--output", help="Result JSON file (refused if file exists); use --record-output for per-frame recording")
    run = subs.add_parser("velocity-run", help="Segmented velocity run: t0 is the frame carrying the speed command; runs for --duration s (including acceleration), "
                                               "then Halts, confirms standstill, and rests for --rest s; --reverse runs forward then reverse each round. "
                                               "Monitors excursion within +/- --limit from start; exceeding it Halts immediately with ok=false. Async service job polled automatically")
    run.add_argument("--speed", type=int, required=True, help="0x60FF TargetVelocity, count/s; negated for reverse segments")
    run.add_argument("--duration", type=finite, required=True, help="Run duration per segment from t0 in seconds before Halt")
    run.add_argument("--rest", type=finite, default=0.0, help="Rest duration after standstill confirmation in seconds (default 0; skipped after the last segment)")
    run.add_argument("--reverse", action="store_true", help="Run forward then reverse in each round")
    run.add_argument("--rounds", type=int, default=1)
    run.add_argument("--limit", type=int, required=True, help="Position supervision: +/- count relative to start; Halts immediately if exceeded")
    run.add_argument("--measure-start", type=finite, help="Mean-speed measurement window start relative to t0 in seconds (default 0.75 * duration)")
    run.add_argument("--measure-end", type=finite, help="Mean-speed measurement window end relative to t0 in seconds (default duration)")
    run.add_argument("--accel", type=int)
    run.add_argument("--decel", type=int)
    add_after_argument(run, "Normal completion action (required): stop=Halt and confirm standstill on the last segment too; "
                            "preserve=do not Halt at end of the last segment and keep speed (position limit supervision ends with the job). "
                            "Errors, limit crossings, and cancellations always Halt")
    add_stop_arguments(run, required=True, default="required")
    add_record_arguments(run)
    run.add_argument("--output", help="Save result JSON to this file (refused if file exists)")
    queue = subs.add_parser("queue", help="Cross-slave sequential queue: executes lanes in --lane order each round, issuing the next slave's target only after "
                                          "the previous slave arrives, stabilizes, and completes dwell; monitors all queued slaves every cycle and Halts all of them "
                                          "if any slave faults/disables/loses comms or any segment fails")
    add_lane_arguments(queue)
    queue.add_argument("--total-timeout", type=finite, help="Optional total timeout for the entire queue in seconds")
    queue.add_argument("--output", help="Save result JSON to this file (refused if file exists)")
    multi = subs.add_parser("multi-move", help="Concurrent multi-axis move in one job: each axis moves to its own points and confirms arrival independently, "
                                               "with targets issued in the same cycle; not synchronized interpolated control. Any axis error (including finished ones), "
                                               "segment timeout, or --total-timeout Halts all participating slaves")
    add_lane_arguments(multi)
    multi.add_argument("--total-timeout", type=finite, required=True, help="Overall maximum duration in seconds")
    multi.add_argument("--output", help="Save result JSON to this file (refused if file exists)")
    observe = subs.add_parser("observe", help="Read-only observation: sends no commands; reports start/end snapshots (with identity) plus enable, fault, "
                                              "position change, and output-change statistics")
    observe.add_argument("--seconds", type=finite, required=True)
    observe.add_argument("--slaves", type=slave_list, help="Slaves to observe, e.g. 1,2; defaults to all slaves (or only --slave if specified)")
    observe.add_argument("--output", help="Save result JSON to this file (refused if file exists)")
    roundtrip = subs.add_parser("param-roundtrip", help="Parameter round-trip: backup -> write test value -> readback -> restore original -> verify readback (never saves). "
                                                        "Requires disabled slave, rejects PDO-mapped objects, and attempts restore on any failure or Ctrl+C")
    roundtrip.add_argument("--object", required=True, help="Object alias or index, e.g. ProfileVelocity / 0x6081")
    roundtrip.add_argument("--value", required=True, help="Test value (must differ from the original value)")
    roundtrip.add_argument("--output", help="Save result JSON to this file (refused if file exists)")
    job = subs.add_parser("job-result", help="Query current progress or final result of a move-wait / sequence / velocity-run / queue / multi-move / observe "
                                             "/ timed motion job")
    job.add_argument("job_id")
    cancel = subs.add_parser("job-cancel", help="Cancel a job: profile jobs Halt; cyclic-run disables the drive and confirms standstill, "
                             "reporting send, disable feedback, and standstill separately")
    cancel.add_argument("job_id")
    cancel.add_argument("--reason", default="job-cancel command", help="Cancellation reason recorded in the result")
    capture = subs.add_parser("capture", help="Real-time PDO capture with explicit completion action. --after stop requires --stop-window and --stop-speed-window "
                                              "to Halt and confirm standstill per slave (ok=false if unconfirmed)")
    capture.add_argument("--seconds", type=finite, required=True)
    capture.add_argument("--output", required=True, help="CSV output path (refused if file exists)")
    capture.add_argument("--after", choices=["stop", "preserve"], required=True)
    capture.add_argument("--interval-ms", type=finite, default=0)
    capture.add_argument("--slaves", type=slave_list,
                         help="Slaves to capture, e.g. 1,2,3; defaults to all slaves (or only --slave if specified). CSV columns are prefixed s{n}_")
    add_stop_arguments(capture, default="required for --after stop")
    look = subs.add_parser("dictionary")
    look.add_argument("query", nargs="?", default="")
    look.add_argument("--output", help="Export parsed CoE dictionary JSON")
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
        raise ValueError(f"Output file already exists: {Path(path).resolve()}; choose another filename instead of overwriting existing results")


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
        raise ValueError(f"{STOP_SPEED_REQUIRED}; {NO_HALT_NOTE}" if args.action in ("stop", "stop-all")
                         else STOP_SPEED_REQUIRED)
    if args.action in WINDOW_JOBS:
        raise ValueError(f"{STOP_SPEED_REQUIRED}; {STOP_SPEED_DEFAULT_HINT}")


def check_speed_threshold(threshold, speed):
    """The standstill speed threshold (count/s) must be below |motion speed|; nothing to compare when either is
    missing (type errors are left to the regular checks)."""
    numbers = [v for v in (threshold, speed) if isinstance(v, (int, float)) and not isinstance(v, bool)]
    # Speed 0 means no motion: there is nothing to compare (refusing would ask for an impossible threshold).
    if len(numbers) == 2 and speed != 0 and threshold >= abs(speed):
        raise ValueError(f"{SPEED_THRESHOLD_INVALID} (--stop-speed-window {threshold:g} count/s, "
                         f"motion --speed {abs(speed):g} count/s)")


def check_motion_speed_threshold(action, fields):
    """Request fields (CLI args, service payload or Client fields) -> refuse a threshold >= the motion speed; position
    jobs also need a positive profile speed (same rule as CANopen; speed 0 used to enable the axis and time out)."""
    speed = fields.get("speed")
    if action in WINDOW_JOBS and isinstance(speed, (int, float)) and not isinstance(speed, bool) and speed <= 0:
        raise ValueError("--speed (0x6081 ProfileVelocity, count/s) must be positive")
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
              "error": f"Start request outcome uncertain ({reason}): the service may have accepted it; "
                       f"attempted to send stop requests to {slaves}; see stops for send/standstill status "
                       "and verify with status"}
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
        result["error"] = "Operation Enabled observed during post-reset read-only observation"
    elif not observation.get("ok"):
        result.setdefault("error", f"Post-reset read-only observation failed: {observation.get('error')}")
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
        result.update(ok=False, error=f"Found {len(slaves)} slaves, expected {expect_count}")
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
                raise ValueError("serve requires --interface")
            serve(args)
            return 0
        if args.action == "monitor":
            import time
            if args.seconds <= 0 or args.interval_ms <= 0:
                raise ValueError("Duration and display interval must be greater than 0")
            end = time.monotonic() + args.seconds
            while time.monotonic() < end:
                emit(request(args.port, {"action": "status", "slave": args.slave}))
                time.sleep(args.interval_ms / 1000)
            return 0
        if args.action == "motion" and args.after == "stop":
            if args.seconds is None:
                raise ValueError("motion --after stop requires --seconds (run duration before Halt and standstill check); "
                                 "use --after preserve to keep moving after issuing")
            if args.stop_window is None:
                raise ValueError("motion --after stop requires --stop-window and --stop-speed-window "
                                 "(position window in count and speed threshold in count/s for standstill check after Halt)")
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
                    raise ValueError("trajectory file exceeds 8 MiB; max 50000 samples")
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
                result = halt_named(args.port, args, involved_slaves(args, payload), "Ctrl+C (while sending job request)")
            except Exception as exc:
                if args.action not in MOTION_JOBS + ("motion",):
                    raise
                result = halt_named(args.port, args, involved_slaves(args, payload),
                                    f"start request failed ({type(exc).__name__}: {exc})")
            if result.get("ok") and args.action == "capture":
                result = wait_capture(args.port, result["capture_id"], args.seconds)
            elif result.get("ok") and "job_id" in result and args.action in JOB_COMMANDS + ("motion",):
                job_id = result["job_id"]
                try:
                    result = wait_job(args.port, job_id, result.get("max_duration_s") or job_budget(args, payload))
                except KeyboardInterrupt:
                    result = cancel_job(args.port, job_id, "Ctrl+C")
                except TimeoutError:
                    result = cancel_job(args.port, job_id, "client wait timeout")
                except Exception as exc:
                    result = cancel_job(args.port, job_id, "poll failed",
                                        f"Job result polling failed ({type(exc).__name__}: {exc})")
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
            raise ValueError("Specify --interface; use adapters to list network interfaces")
        if args.action in ("state", "param-roundtrip") and (args.slave is None or args.slave < 1):
            raise ValueError(f"{args.action} requires an explicit --slave topology index")
        require_init_permission(args.interface, args.allow_init)
        with Connection(args.interface, allow_init=args.allow_init) as connection:
            if args.action == "discover":
                result = discover_direct(connection, args.expect_count)
                emit(result)
                return 0 if result["ok"] else 1
            if args.slave > connection.count:
                raise ValueError(f"Only {connection.count} slave(s) found")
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
                        raise ValueError("Write format: object=value")
                    obj = resolve(ref)
                    data = encode(value, obj)
                    before = connection.read(args.slave, [ref])[0]
                    device.sdo_write(obj["index"], obj["subindex"], data)
                    after = connection.read(args.slave, [ref])[0]
                    rows.append({"ref": ref, "before": before["value"], "after": after["value"]})
                    if after["raw_hex"] != data.hex():
                        raise RuntimeError(f"Readback mismatch after write: {rows[-1]}")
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
