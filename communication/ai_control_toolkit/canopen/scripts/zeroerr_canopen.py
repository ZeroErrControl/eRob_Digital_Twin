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
from datetime import datetime

import can
import canopen
from canopen.objectdictionary import ODRecord, ODVariable
from canopen.sdo.exceptions import SdoAbortedError, SdoCommunicationError
from capture_data import CaptureData
import pp_diagnostics

# Run as a script, this module is "__main__"; register it under its import name so
# motion_jobs (which imports zeroerr_canopen) shares this module instead of a copy.
sys.modules.setdefault("zeroerr_canopen", sys.modules[__name__])

ROOT = Path(__file__).resolve().parents[1]
_LOCAL_EDS = ROOT / "references/eds/ZeroErr Driver_V1.5.eds"
EDS = _LOCAL_EDS if _LOCAL_EDS.is_file() else ROOT.parents[1] / "reference/ZeroErr Driver_V1.5.eds"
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
SIMULATION_NOTE = ("Offline simulation (--interface virtual): all values are simulated and do not represent any "
                   "physical joint or drive, and must not be treated as hardware records; each CLI command runs "
                   "in a new process with freshly powered-up simulated drives (starting from power-on state and "
                   "initial position) and does not share state across commands; use each command's own output "
                   "for motion results rather than reading them back in a subsequent command")
# Tool policy, not drive data: standstill speed tolerance (count/s) when --stop-speed-tolerance is not given;
# also the speed limit of the arrival hold of position jobs.
STOP_SPEED_TOLERANCE = 10
# A tolerance not below the motion speed passes an axis still moving at full speed: refused before the adapter is
# opened (CLI) or any command is sent (public API). Same rule and wording as EtherCAT --stop-speed-window.
SPEED_THRESHOLD_INVALID = ("Speed tolerance is not below motion speed, making standstill detection invalid; "
                           "specify a threshold significantly smaller than motion speed")


def check_speed_threshold(tolerance, speed):
    """--stop-speed-tolerance (count/s, standstill and arrival hold) must be below |motion speed|."""
    numbers = [v for v in (tolerance, speed) if isinstance(v, (int, float)) and not isinstance(v, bool)]
    # Speed 0 means no motion: there is nothing to compare (refusing would ask for an impossible threshold).
    if len(numbers) == 2 and speed != 0 and tolerance >= abs(speed):
        raise ValueError(f"{SPEED_THRESHOLD_INVALID} (--stop-speed-tolerance {tolerance:g} count/s, "
                         f"motion speed --speed {abs(speed):g} count/s)")


class PositionGuardError(RuntimeError):
    """Position left the caller's guard band around the start position."""


class DriveAlarmError(RuntimeError):
    """A current alarm observation; no reset or clearing is performed."""

    def __init__(self, values):
        self.details = dict(values)
        super().__init__(
            f"Drive alarm: Statusword 0x{values['Statusword']:04X}, "
            f"ErrorCode 0x{values['ErrorCode']:04X}, "
            f"ErrorRegister 0x{values['ErrorRegister']:02X}; inspect and resolve per manual first, no automatic reset")


class StaleTargetError(RuntimeError):
    """Halt is set and the pending target is away from Pos: clearing Halt would resume it."""

    def __init__(self, message, details):
        super().__init__(message)
        self.details = details


def is_simulated(session=None, interface=None):
    """True for the offline simulator: the bus says so, or the interface is 'virtual'."""
    bus = getattr(getattr(session, "network", None), "bus", None)
    if getattr(bus, "simulated", False) is True:
        return True
    return (interface or getattr(getattr(session, "args", None), "interface", None)) == "virtual"


def mark_simulated(result, session=None, interface=None):
    """Top-level simulation marks on a result produced by the offline simulator; real results unchanged."""
    if isinstance(result, dict) and is_simulated(session, interface):
        result.update(simulated=True, interface="virtual", simulation_note=SIMULATION_NOTE)
    return result


def stamp():
    """Host time of an event. monotonic_s is time.perf_counter() (monotonic, high resolution;
    time.monotonic() ticks at ~15.6 ms on Windows); wall time is for logs and cross-referencing."""
    mono, wall = time.perf_counter(), time.time()
    return {"monotonic_s": mono, "wall_time_s": wall,
            "wall_time": datetime.fromtimestamp(wall).astimezone().isoformat(timespec="milliseconds")}


def error_details(exc, session=None):
    return {"error": f"{type(exc).__name__}: {exc}",
            **getattr(exc, "context", session.error_context() if session else {})}


class SdoResponseMismatchError(RuntimeError):
    """Fail this transaction without retrying a write on a mismatched reply."""


class ReceivedSdo(bytes):
    def __new__(cls, data, metadata):
        value = super().__new__(cls, data)
        value.metadata = metadata
        return value


class SafeWritableStream(canopen.sdo.client.WritableStream):
    """A failed transfer must not emit a trailing segment during close/GC."""
    def __init__(self, *args, **kwargs):
        try:
            super().__init__(*args, **kwargs)
        except BaseException:
            self._done = True
            raise

    def write(self, data):
        try:
            return super().write(data)
        except BaseException:
            self._done = True
            raise

    def close(self):
        try:
            return super().close()
        except BaseException:
            self._done = True
            raise


class ContextSdoClient(canopen.sdo.SdoClient):
    def __init__(self, rx, tx, od, session, node_id):
        super().__init__(rx, tx, od)
        self.session, self.node_id = session, node_id
        self.last_response = None
        self.last_received_response = None
        self._active_request = None
        self._transaction_address = None

    def on_response(self, can_id, data, timestamp):
        metadata = {"can_id": can_id, "length": len(data), "hex": bytes(data).hex(),
                    "transport_timestamp": timestamp, "received": stamp()}
        self.last_received_response = metadata
        # Metadata travels with the queued bytes, not with an asynchronous
        # "last callback" slot that a later frame can overwrite.
        self.responses.put(ReceivedSdo(data, metadata))

    def record_consumed_response(self, response):
        self.last_response = dict(getattr(response, "metadata", {
            "can_id": None, "length": len(response), "hex": bytes(response).hex(),
            "received": None}), consumed=stamp())
        recorder = getattr(self.session, "pp_diagnostics", None)
        if recorder is not None:
            recorder.event("sdo_consumed", can_id=self.node_id, frame=self.last_response)

    def read_response(self):
        try:
            response = self.responses.get(block=True, timeout=self.RESPONSE_TIMEOUT)
        except queue.Empty:
            raise SdoCommunicationError("No SDO response received")
        self.record_consumed_response(response)
        if len(response) != 8:
            raise ValueError(f"SDO response length {len(response)}, expected 8")
        if response[0] == 0x80:
            address = self._transaction_address
            request = self._active_request
            if address is None and request is not None and request[0] & 0xE0 in (0x20, 0x40):
                address = struct.unpack_from("<HB", request, 1)
            if address is not None and response[1:4] != struct.pack("<HB", *address):
                raise SdoResponseMismatchError("SDO abort index/subindex does not match transaction")
            raise SdoAbortedError(struct.unpack_from("<L", response, 4)[0])
        return bytes(response)

    def request_response(self, sdo_request):
        previous = self._active_request
        self._active_request = bytes(sdo_request)
        try:
            response = super().request_response(sdo_request)
            if sdo_request[0] & 0xE0 == 0x20:  # initiate download, expedited or segmented
                if response[0] != 0x60 or response[1:4] != sdo_request[1:4]:
                    raise SdoResponseMismatchError(
                        "SDO download acknowledgement command/index/subindex does not match request")
            return response
        finally:
            self._active_request = previous

    @contextmanager
    def transaction(self, index, subindex, operation):
        previous_address = self._transaction_address
        self._transaction_address = (index, subindex)
        self.last_response = None
        self.last_received_response = None
        self.session.current_object = f"0x{index:04X}:{subindex}"
        self.session.operation = operation
        try:
            yield
        except Exception as exc:
            exc.context = {**self.session.error_context(), "can_id": self.node_id,
                           "last_sdo_response": self.last_response}
            raise
        finally:
            self._transaction_address = previous_address

    def upload(self, index, subindex):
        with self.transaction(index, subindex, "sdo_upload"):
            from identity_info import TEXT_OBJECTS, upload_text
            if (index, subindex) in TEXT_OBJECTS:
                return upload_text(self, index, subindex)
            if self.session.read_only:
                from gcan212_bus import READ_OBJECTS
                if (index, subindex) not in READ_OBJECTS:
                    raise ValueError("GCAN-212 read-only mode only permits reading designated identity and status objects")
                response = self.request_response(struct.pack("<BHB4x", 0x40, index, subindex))
                command, actual_index, actual_sub = struct.unpack_from("<BHB", response)
                if command not in (0x42, 0x43, 0x47, 0x4B, 0x4F):
                    raise ValueError("Read-only entry requires a valid fixed-size expedited SDO response")
                if (actual_index, actual_sub) != (index, subindex):
                    raise ValueError("SDO response index/subindex does not match request")
                if command & 1:
                    size = 4 - ((command >> 2) & 3)
                else:
                    # 0x42 is expedited with no size indication. Its four data
                    # bytes include padding; use the fixed public OD type only.
                    bits = len(resolve(self.od, f"0x{index:04X}:{subindex}"))
                    if bits not in (8, 16, 24, 32):
                        raise ValueError("Unsized expedited SDO response requires a known 1-4 byte EDS object")
                    size = bits // 8
                return bytes(response[4:4 + size])
            return super().upload(index, subindex)

    def abort(self, abort_code=0x08000000):
        if self.session.read_only:
            self.session.network.bus.note_suppressed_abort(abort_code)
            return
        return super().abort(abort_code)

    def download(self, index, subindex, data, force_segment=False):
        if self.session.read_only:
            raise ValueError("GCAN-212 read-only mode: SDO download is forbidden")
        with self.transaction(index, subindex, "sdo_download"):
            sent, key = stamp(), f"0x{index:04X}:{subindex}"
            log = getattr(self.session, "command_log", None)
            record = {"can_id": self.node_id, "kind": "sdo_download", "object": key,
                      "monotonic_s": sent["monotonic_s"], "data_hex": bytes(data).hex(), "status": "attempted"}
            if log is not None:  # Every attempted write, per node: proves which nodes were addressed.
                log.append(record)
            try:
                # The library's default BufferedWriter/WritableStream may send
                # an empty final segment while unwinding a failed transfer.
                # Use the same raw stream protocol with failure-local close.
                with SafeWritableStream(self, index, subindex, len(data), force_segment) as stream:
                    payload, offset = memoryview(data), 0
                    while offset < len(payload):
                        offset += stream.write(payload[offset:])
                result = None
            except BaseException as exc:
                record.update(status="failed_or_unknown", error=f"{type(exc).__name__}: {exc}",
                              raw_response=self.last_response)
                raise
            record.update(status="sdo_acknowledged", acknowledged=stamp(), raw_response=self.last_response)
            self.session.last_download = {"can_id": self.node_id, "object": key,
                                          "sent": sent, "acknowledged": stamp(), "raw_response": self.last_response}
            return result


def load_object_dictionary():
    """Load the public EDS and merge mass-production X5072917X objects from shared canopen.json when present."""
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
    # ASCII only (Chinese as \uXXXX): any console code page or decoder reads the same JSON (2026-10-22 release
    # review: PowerShell 5.1 / default subprocess on code page 936 broke the UTF-8 JSON); --output files stay UTF-8.
    print(json.dumps(value, ensure_ascii=True), flush=True)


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
                raise ValueError("Scalar object subindex must be 0")
            return obj
        return obj[sub]
    matches = [v for v in variables(od) if v.name.lower() == ref.lower()]
    if len(matches) != 1:
        raise ValueError(f"No unique object {ref} in public EDS; use 'dictionary' to inspect")
    return matches[0]


def metadata(variable):
    return {"object": object_key(variable), "name": variable.name, "type": variable.data_type,
            "bits": len(variable), "access": variable.access_type, "pdo": variable.pdo_mappable,
            "min": variable.min, "max": variable.max}


def check_value(variable, value):
    if "w" not in variable.access_type:
        raise ValueError(f"Read-only object: {object_key(variable)}")
    if variable.min is not None and value < variable.min or variable.max is not None and value > variable.max:
        raise ValueError(f"{variable.name} is outside public EDS range")
    return variable.encode_raw(value)


def positive(value):
    number = float(value)
    if not math.isfinite(number) or number <= 0:
        raise argparse.ArgumentTypeError("Finite positive number required")
    return number


def candidates(text):
    result = []
    for part in text.split(","):
        left, dash, right = part.partition("-")
        result.extend(range(int(left), int(right) + 1) if dash else [int(left)])
    if not result or any(n < 1 or n > 127 for n in result):
        raise ValueError("CANopen Node ID range is 1-127")
    return list(dict.fromkeys(result))


def load_netcheck():
    """Import scripts/netcheck.py (toolkit root) with that folder on sys.path only for the import."""
    folder = str(ROOT.parent / "scripts")
    added = folder not in sys.path
    if added:
        sys.path.insert(0, folder)
    try:
        import netcheck
    except ImportError as exc:
        raise ValueError(f"Cannot import scripts/netcheck.py for automatic NIC selection ({exc}); "
                         "specify --local-address and --interface-index explicitly") from exc
    finally:
        if added and folder in sys.path:
            sys.path.remove(folder)
    return netcheck


def gcan_binding(args, channel):
    """Source NIC for the GCAN-212 TCP link: explicit --local-address/--interface-index, or
    'auto' (also when --local-address is omitted) via netcheck.resolve_binding(gateway IP).
    Read-only lookup; gcan212_bus still verifies the address belongs to the NIC before connecting.
    Resolved once per gateway and kept on args (args.gcan_bindings) for reuse and reporting."""
    from gcan212_bus import endpoint
    host, _ = endpoint(channel)
    cache = getattr(args, "gcan_bindings", None)
    if cache is None:
        cache = {}
        args.gcan_bindings = cache
    if host in cache:
        return cache[host]
    local = getattr(args, "local_address", None)
    index = getattr(args, "interface_index", None)
    requested = {"local_address": local, "interface_index": index}
    if local is not None and str(local).strip().lower() != "auto":
        binding = {"local_address": local, "interface_index": index, "method": "explicit", "requested": requested}
    else:
        try:
            found = load_netcheck().resolve_binding(host)
            address, number = found["local_address"], found["interface_index"]
        except (KeyError, TypeError) as exc:
            raise ValueError(f"Binding returned by netcheck is missing local_address/interface_index ({exc!r}); "
                             "specify --local-address and --interface-index explicitly") from None
        if index is not None and number != index:
            raise ValueError(f"Auto-selected NIC index {number} ({found.get('interface_name')}, {address}) "
                             f"conflicts with --interface-index {index}; not connected; verify cable and NIC then specify explicitly")
        binding = {"local_address": address, "interface_index": number,
                   "interface_name": found.get("interface_name"), "method": found.get("method"),
                   "candidates": found.get("candidates"), "requested": requested}
        if found.get("warnings"):
            binding["warnings"] = found["warnings"]
    binding["gateway_ip"] = host
    cache[host] = binding
    return binding


def binding_report(args, channel=None):
    """The GCAN-212 binding actually used for this channel (None before resolution)."""
    cache = getattr(args, "gcan_bindings", None) or {}
    channel = channel if channel is not None else getattr(args, "channel", None)
    host = str(channel).rpartition(":")[0] if channel is not None else None
    if host in cache:
        return cache[host]
    return next(iter(cache.values())) if len(cache) == 1 else None


def bus_options(args):
    interface = args.interface or os.environ.get("ZEROERR_CAN_INTERFACE")
    channel = args.channel if args.channel is not None else os.environ.get("ZEROERR_CAN_CHANNEL")
    if sys.platform == "win32" and not interface and channel is None:
        interface, channel = "ecan", "0"
    if not interface or channel is None:
        raise ValueError("Specify --interface and --channel, or set ZEROERR_CAN_INTERFACE/CHANNEL")
    opts = {"interface": interface, "channel": channel, "bitrate": args.bitrate}
    if interface == "gcan212":
        opts.pop("bitrate")  # A TCP connection neither sets nor verifies CAN bitrate.
        binding = gcan_binding(args, channel)
        opts.update(local_address=binding["local_address"],
                    interface_index=binding["interface_index"],
                    gateway_channel=getattr(args, "gateway_channel", 1),
                    allow_control=getattr(args, "gcan_allow_control", False) is True)
    if interface in ("gs_usb", "canalystii", "ecan"):
        opts["channel"] = int(channel)
    if interface == "slcan":
        opts["tty_baudrate"] = args.serial_baud
    return opts


def make_bus(args):
    opts = bus_options(args)
    if opts["interface"] == "gcan212":
        from gcan212_bus import GCan212Bus
        opts.pop("interface")
        return GCan212Bus(**opts)
    if opts["interface"] == "ecan":
        from ecan_bus import ECanBus, resolve_dll
        dll = resolve_dll(args.dll)
        opts.pop("interface")
        return ECanBus(**opts, dll=dll, device_type=args.device_type, device_index=args.device_index)
    if opts["interface"] == "virtual":
        # Offline simulated drives; never touches hardware. Channel: "empty" or node list "1,2".
        from virtual_drive import open_virtual_bus
        return open_virtual_bus(str(opts["channel"]))
    return can.Bus(**opts, ignore_config=True)


class Session:
    def __init__(self, args, bus=None):
        self.args = args
        self.stage, self.current_object, self.operation = "connect", None, None
        self.observed = {}
        self.observed_by_node = {}
        self.nmt_requested = None
        self.pdo_prepared = False
        self.command_log = []  # SDO downloads and NMT commands actually attempted, per node.
        self.api_log = []  # Public-API calls (motion_jobs.connect/read_state/move_to/stop_axes), J12.
        self.last_download = None
        self.last_halt = None
        self.last_halt_by_node = {}
        self.motion_command = None
        output = getattr(args, "pp_diagnostics_output", None)
        self.pp_diagnostics = pp_diagnostics.Recorder(output) if output else None
        network_args = dict(bus=bus if bus is not None else make_bus(args))
        self.network = (pp_diagnostics.DiagnosticNetwork(self.pp_diagnostics, **network_args)
                        if self.pp_diagnostics is not None else canopen.Network(**network_args))
        self.read_only = getattr(self.network.bus, "read_only", False) is True
        try:
            self.network.connect()
        except BaseException:
            self.network.bus.shutdown()
            raise
        self.nodes = {}
        self.node = self.get_node(args.can_id) if getattr(args, "can_id", None) else None
        if self.node is not None:
            self.observed = self.observed_by_node.setdefault(self.node.id, self.observed)

    def get_node(self, node_id):
        if node_id not in self.nodes:
            node = self.network.add_node(ContextNode(node_id, self))
            node.sdo.RESPONSE_TIMEOUT = self.args.timeout
            node.sdo.MAX_RETRIES = 1
            self.nodes[node_id] = node
        return self.nodes[node_id]

    @contextmanager
    def focus(self, node_id):
        """Direct read/write/stop/enable at one node; no other node is addressed meanwhile."""
        previous = self.node, self.observed
        self.node = self.get_node(node_id)
        self.observed = self.observed_by_node.setdefault(node_id, {})
        try:
            yield self.node
        finally:
            self.node, self.observed = previous

    @property
    def od(self):
        return self.node.object_dictionary

    def error_context(self):
        node = getattr(self, "node", None)
        can_id = node.id if node is not None else getattr(self.args, "can_id", None)
        return {"stage": self.stage, "can_id": can_id, "object": self.current_object,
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
        except BaseException as exc:
            if not hasattr(exc, "context"):
                exc.context = self.error_context()
            raise
        finally:
            self.stage = previous

    def set_nmt(self, state):
        if self.read_only:
            raise ValueError("GCAN-212 read-only mode: NMT state change is forbidden")
        self.current_object, self.operation = None, "nmt"
        self.command_log.append({"can_id": self.node.id, "kind": "nmt", "object": state,
                                 "monotonic_s": time.perf_counter()})
        self.node.nmt.state = state
        self.nmt_requested = state

    def final_state(self):
        with self.phase("final_state"):
            return {ref: self.read(ref) for ref in ("Statusword", "ErrorCode", "ModeDisplay", "Pos", "SpdActual")}

    def read(self, ref):
        obj = resolve(self.od, ref)
        raw = self.node.sdo.upload(obj.index, obj.subindex)
        if self.read_only and len(raw) * 8 != len(obj):
            raise ValueError(f"{object_key(obj)} returned {len(raw)} bytes, which does not match the public EDS")
        value = obj.decode_raw(raw)
        if getattr(self, "pp_diagnostics", None) is not None:
            self.pp_diagnostics.event("sdo_value", can_id=self.node.id, object=object_key(obj),
                                      ref=ref, value=value, raw_response=self.node.sdo.last_response)
        if obj.index in (0x6040, 0x6041, 0x603F, 0x6061, 0x6064, 0x606C):
            self.observed[object_key(obj)] = (value, time.monotonic())
        return value

    def write(self, ref, value, verify=True):
        if self.read_only:
            raise ValueError("GCAN-212 read-only mode: parameter write is forbidden")
        obj = resolve(self.od, ref)
        payload = check_value(obj, value)
        if obj.index == 0x6040 and (value & 0x100 or value & 0xf != 0xf):
            self.cancel_pp_handoff(self.node.id, "stop_or_disable_controlword")
        self.node.sdo.download(obj.index, obj.subindex, payload)
        if verify:
            actual = self.read(ref)
            if actual != value:
                raise RuntimeError(f"Readback mismatch for {ref}: wrote {value}, read {actual}")
            return actual

    def fault_check(self):
        self.network.check()
        values = {ref: self.read(ref) for ref in ("Statusword", "ErrorCode", "ErrorRegister")}
        if values["Statusword"] & 8 or values["ErrorCode"] or values["ErrorRegister"]:
            raise DriveAlarmError(values)
        return values

    def motion_readiness_check(self):
        """All three fields must be readable and clear before motion preparation."""
        return self.fault_check()

    def wait_for(self, predicate, label, seconds=3, *, check_alarm=True):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            if check_alarm:
                self.fault_check()
            else:
                self.network.check()
            if predicate():
                return
            time.sleep(.01)
        raise TimeoutError(label)

    def disable(self):
        self.cancel_pp_handoff(self.node.id, "disable")
        was_enabled = self.read("Statusword") & 0x6f == 0x27
        self.write("Controlword", 0, False)
        # An existing alarm must never prevent an attempt to disable.
        self.wait_for(lambda: self.read("Statusword") & 0x6f == 0x40, "Timed out waiting for disable",
                      check_alarm=False)
        if was_enabled:
            time.sleep(.31)  # Public manual: >300 ms between servo off/on.

    def stop(self):
        """Halt, then confirm standstill; raises on failure. The exception carries halt_sent:
        False when the Halt itself failed, True when only the confirmation failed."""
        try:
            self.send_halt()
        except Exception as exc:
            exc.halt_sent = False
            raise
        try:
            return self.confirm_stop()
        except Exception as exc:
            exc.halt_sent = True
            raise

    def send_halt(self):
        """Set Controlword bit8 (Halt) on the focused node; returns the command's host timestamps."""
        self.cancel_pp_handoff(self.node.id, "halt")
        self.last_halt_by_node.pop(self.node.id, None)
        with self.phase("stop_command"):
            control = self.read("Controlword")
            self.write("Controlword", control | 0x100, False)
        self.last_halt = dict(self.last_download or {}, can_id=self.node.id, value=control | 0x100)
        self.last_halt_by_node[self.node.id] = self.last_halt
        return self.last_halt

    def confirm_stop(self, poll=None):
        """Confirm standstill by SpdActual and Pos only; Halt delivery is reported separately.
        poll (e.g. a job's recorder) is called once per confirmation cycle."""
        timeout = getattr(self.args, "stop_timeout", 5.0)
        speed_limit = getattr(self.args, "stop_speed_tolerance", STOP_SPEED_TOLERANCE)
        pos_limit = getattr(self.args, "stop_position_tolerance", 2)
        stable_for = getattr(self.args, "stop_stable_seconds", .2)
        start, stable_start, positions = time.perf_counter(), None, []
        stopped = fault_seen = False
        with self.phase("stop_confirmation"):
            while time.perf_counter() - start < timeout:
                speed, pos = self.read("SpdActual"), self.read("Pos")
                now = time.perf_counter()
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
                # A drive fault does not end the confirmation: standstill is still measured.
                self.network.check()
                fault_seen = fault_seen or bool(self.read("Statusword") & 8)
                if poll:
                    poll()
                time.sleep(.02)
            state = self.final_state()
        halt_command = self.last_halt_by_node.get(self.node.id)
        return {"action": "halt", "halt_sent": halt_command is not None, "stopped": stopped,
                "verification_elapsed_s": time.perf_counter() - start, "final_state": state,
                "halt_command": halt_command, "drive_fault_seen": fault_seen or bool(state["Statusword"] & 8),
                "criteria": {"speed_tolerance_count_s": speed_limit, "position_tolerance_count": pos_limit,
                             "stable_seconds": stable_for, "timeout_s": timeout}}

    def stale_target(self, window):
        """Halt (bit8) set and the pending 0x607A more than window count away from Pos: clearing
        Halt would first resume that old target. Returns the finding, or None when safe."""
        if not self.read("Controlword") & 0x100:
            return None
        pending, position = self.read("TargetPosition"), self.read("Pos")
        if abs(pending - position) <= window:
            return None
        return {"pending_target": pending, "position": position, "window_count": window}

    @pp_diagnostics.trace_pp
    def pp_setpoint(self, target, position_window=None, *, immediate=True, deadline=None):
        """Default: immediate-update PP, including active target redirection.
        immediate=False (bit5=0) is kept for diagnosis only; jobs no longer use it (V2.1.0-rc4).
        ACK high confirms acceptance, never motion or arrival.
        deadline (time.perf_counter() seconds, optional): bit4 is never raised after it, so a resend cannot
        start motion after the caller's original segment deadline (TimeoutError, no motion edge written).
        """
        self.cancel_pp_handoff(self.node.id, "new_setpoint")
        pp_diagnostics.mark(self, "pp_preparation")
        self.fault_check()
        window = (getattr(self.args, "stop_position_tolerance", 2)
                  if position_window is None else position_window)
        if not math.isfinite(window) or window < 0:
            raise ValueError("PP position window must be a finite non-negative count")
        preparation = {ref: self.read(ref) for ref in
                       ("Controlword", "Statusword", "TargetPosition", "Pos")}
        preparation["window_count"] = window
        preparation["at"] = stamp()
        if (preparation["Controlword"] & 0x100 and
                abs(preparation["TargetPosition"] - preparation["Pos"]) > window):
            raise StaleTargetError("Detected Halt with an unfinished previous target before PP preparation; did not clear Halt or write new target",
                                   dict(preparation, pending_target=preparation["TargetPosition"],
                                        position=preparation["Pos"]))
        base, trigger = (0x2f, 0x3f) if immediate else (0x0f, 0x1f)
        pp_diagnostics.mark(self, "pp_arm_bit5_clear_bit4" if immediate else "pp_arm_discrete")
        self.write("Controlword", base, False)
        pp_diagnostics.mark(self, "pp_wait_ack_low")
        self.wait_for(lambda: not (self.read("Statusword") & 0x1000), "PP set-point trigger bit did not clear")
        pp_diagnostics.mark(self, "pp_write_target_and_readback")
        self.write("TargetPosition", target)
        if deadline is not None and time.perf_counter() > deadline:
            raise TimeoutError("PP set-point preparation exceeded caller deadline; bit4 was not raised and no motion edge was issued")
        pp_diagnostics.mark(self, "pp_raise_bit4")
        self.write("Controlword", trigger, False)
        sent = self.last_download["sent"]
        pp_diagnostics.mark(self, "pp_wait_ack_high")
        self.wait_for(lambda: bool(self.read("Statusword") & 0x1000), "PP set-point was not acknowledged")
        result = {"can_id": self.node.id, "object": "TargetPosition", "value": target,
                  "setpoint_sent": sent, "setpoint_acknowledged": stamp(),
                  "handshake_complete": None, "handshake_controlwords": [base, trigger],
                  "arrival_confirmed": False, "preparation": preparation,
                  "update_mode": "immediate" if immediate else "non_immediate"}
        if immediate:
            pp_diagnostics.mark(self, "pp_clear_bit4")
            self.write("Controlword", base, False)
            result["handshake_controlwords"].append(base)
            pp_diagnostics.mark(self, "pp_wait_ack_release")
            self.wait_for(lambda: not (self.read("Statusword") & 0x1000), "PP acknowledgement bit was not released")
            result.update(handshake_complete=stamp(), ack_pending=False)
            return result
        # Manual 5.6.2: clear bit4 after ACK high; ACK low can wait until positioning ends.
        result.update(ack_pending=True, handoff_stage="ack_low")
        pending = self._pending_pp[self.node.id] = (result, target)
        recorder = getattr(self, "pp_diagnostics", None)
        if recorder is not None:
            result["diagnostic_pp_id"] = recorder.pp_id
        try:
            control, status = self.read("Controlword"), self.read("Statusword")
            if control & 0x13f != trigger or status & 0x6f != 0x27:
                raise RuntimeError("Detected Halt, disable, or control state change after PP acknowledgement; bit4 not cleared")
            if self._pending_pp.get(self.node.id) is not pending:
                raise RuntimeError("PP transaction aborted during read; bit4 not cleared")
            pp_diagnostics.mark(self, "pp_clear_bit4")
            self.write("Controlword", control & ~0x10, False)
            result["handshake_controlwords"].append(control & ~0x10)
            pp_diagnostics.mark(self, "pp_wait_ack_release")
            return result
        except BaseException:
            self.cancel_pp_handoff(self.node.id, "release_failure")
            raise

    def cancel_pp_handoff(self, node_id, reason):
        if not hasattr(self, "_pending_pp"):
            self._pending_pp = {}
        pending = self._pending_pp.pop(node_id, None)
        if pending is not None:
            pending[0].update(handoff_stage="aborted", handoff_abort_reason=reason)

    def poll_pp_handoff(self, command, *, arrival_confirmed=False, deadline=None):
        """Poll ACK; a settled discrete mover may rearm bit5 once within its deadline."""
        node_id = command["can_id"]
        if node_id != self.node.id:
            raise ValueError("PP transaction does not belong to the current node")
        if command.get("handoff_stage") == "aborted":
            raise RuntimeError("PP transaction was aborted")
        if not command.get("ack_pending"):
            return True
        pending = getattr(self, "_pending_pp", {}).get(node_id)
        if pending is None or pending[0] is not command or pending[1] != command["value"]:
            raise RuntimeError("PP transaction is no longer valid")
        recorder = getattr(self, "pp_diagnostics", None)
        previous = (recorder.pp_id, recorder.phase) if recorder is not None else None
        if recorder is not None:
            recorder.pp_id = command["diagnostic_pp_id"]
        try:
            pp_diagnostics.mark(self, "pp_wait_ack_release")
            status = self.read("Statusword")
            if command.get("handoff_stage") == "aborted" or self._pending_pp.get(node_id) is not pending:
                raise RuntimeError("PP transaction was aborted or replaced while reading acknowledgement")
            if status & 0x6f != 0x27:
                raise RuntimeError("Exited Operation enabled while waiting for PP acknowledgement release")
            if (status & 0x1000 and status & 0x400 and arrival_confirmed
                    and command.get("update_mode") == "non_immediate"
                    and not command.get("ack_rearm")):
                # Firmware compatibility: only rearm ACK after measured arrival, never retrigger PP.
                control = self.read("Controlword")
                target = self.read("TargetPosition")
                status = self.read("Statusword")
                if command.get("handoff_stage") == "aborted" or self._pending_pp.get(node_id) is not pending:
                    raise RuntimeError("PP transaction was aborted or replaced while reading rearm state")
                if control & 0x11f != 0x0f or status & 0x6f != 0x27 or target != command["value"]:
                    raise RuntimeError("Detected Halt, disable, bit4, or target change before PP rearm; Controlword not written")
                if status & 0x1000 and status & 0x400:
                    # Reads may cross the deadline. Leave timeout handling to the mover, without a write.
                    if deadline is None or time.perf_counter() > deadline:
                        return False
                    command["ack_rearm"] = stamp()
                    pp_diagnostics.mark(self, "ack_rearm")
                    self.write("Controlword", control | 0x20, False)
                    command["handshake_controlwords"].append(control | 0x20)
            if status & 0x1000:
                return False
            command.update(handshake_complete=stamp(), ack_pending=False, handoff_stage="complete")
            self._pending_pp.pop(node_id)
            if recorder is not None:
                recorder.event("pp_handshake_complete", arrival_confirmed=False,
                               handshake_complete=command["handshake_complete"])
            return True
        except BaseException:
            if self._pending_pp.get(node_id) is pending:
                self.cancel_pp_handoff(node_id, "poll_failure")
            raise
        finally:
            if recorder is not None:
                recorder.pp_id, recorder.phase = previous

    def enable(self, mode):
        self.motion_readiness_check()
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
        self.wait_for(lambda: self.read("ModeDisplay") == mode, "Operation mode did not switch")
        self.set_nmt("OPERATIONAL")
        for command, state in ((6, 0x21), (7, 0x23), (15, 0x27)):
            self.write("Controlword", command, False)
            self.wait_for(lambda: self.read("Statusword") & 0x6f == state, "CiA402 state transition timed out")
        time.sleep(.5)  # Public manual: wait 500 ms after servo on before motion.

    def motion(self, args):
        from identity_binding import ensure_identity_binding
        ensure_identity_binding(self, args, [self.node.id])
        self.motion_readiness_check()
        for key, alias in (("accel", "Accel"), ("decel", "Decel")):
            if getattr(args, key, None) is not None:
                self.write(alias, getattr(args, key))
        modes = {"position": 1, "velocity": 3, "current": 4}
        with self.phase("enable"):
            self.enable(modes[args.mode])
        if args.mode == "velocity":
            halted = bool(self.read("Controlword") & 0x100)
            self.write("Speed", args.speed)
            speed_write = self.last_download
            self.write("Controlword", 15, False)
            release = self.last_download
            # With Halt active the new speed only takes effect when bit8 is cleared.
            self.motion_command = {"object": "Speed", "value": args.speed, "speed_write": speed_write,
                                   "controlword_write": release,
                                   "t0": (release if halted else speed_write)["sent"],
                                   "t0_source": "controlword_clears_halt" if halted else "speed_write"}
        elif args.mode == "position":
            # Same stale_target rule as the motion jobs; motion has no position window, so the
            # threshold is the caller's --stop-position-tolerance (count).
            with self.phase("stale_target_check"):
                stale = self.stale_target(getattr(self.args, "stop_position_tolerance", 2))
            if stale:
                raise StaleTargetError(
                    f"Node {self.node.id} is in Halt and previous target {stale['pending_target']} differs from current position {stale['position']}; "
                    "clearing Halt would resume the previous target; refused. Disable first then re-run", stale)
            self.write("ProfileVelocity", args.speed)
            target = args.target + self.read("Pos") if args.relative else args.target
            command = self.pp_setpoint(target)
            self.motion_command = dict(command, t0=command["setpoint_sent"], t0_source="pp_setpoint")
        else:
            rated = self.read("RatedCurrent")
            if rated <= 0 or not math.isfinite(args.ma):
                raise ValueError("Rated current must be positive and target current must be finite")
            self.write("TargetTorque", round(args.ma * 1000 / rated))
            torque_write = self.last_download
            self.write("Controlword", 15, False)
            self.motion_command = {"object": "TargetTorque", "value": round(args.ma * 1000 / rated),
                                   "torque_write": torque_write, "controlword_write": self.last_download,
                                   "t0": torque_write["sent"], "t0_source": "torque_write"}

    def configure_pdo(self, refs, period_ms):
        if not 1 <= period_ms <= 6553:
            raise ValueError("PDO interval-ms must be in 1-6553: Inhibit Time is uint16 x 100 us")
        layout = pdo_layout(self.od, refs)
        if self.read("Statusword") & 0x6f == 0x27:
            raise ValueError("PDO mapping must be configured while disabled; while moving, use existing PDOs or SDO capture")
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
        for node_id in list(getattr(self, "_pending_pp", {})):
            self.cancel_pp_handoff(node_id, "close")
        try:
            self.network.disconnect()
        finally:
            if getattr(self, "pp_diagnostics", None) is not None:
                try:
                    self.pp_diagnostics.save()
                except Exception as exc:
                    self.pp_diagnostics.io_error = f"{type(exc).__name__}: {exc}"
                    print(f"PP diagnostic evidence save failed: {exc}", file=sys.stderr)

    def pp_diagnostic_snapshot(self, label):
        return pp_diagnostics.snapshot(self, label)

    def save_pp_diagnostics(self, path=None):
        if self.pp_diagnostics is None:
            raise ValueError("PP diagnostic capture is not enabled")
        return self.pp_diagnostics.save(path)


def pdo_layout(od, refs):
    groups, group, bits = [], [], 0
    for ref in refs:
        obj = resolve(od, ref)
        if not obj.pdo_mappable or "r" not in obj.access_type or not 0 < len(obj) <= 64:
            raise ValueError(f"{ref} does not support TxPDO mapping")
        if bits + len(obj) > 64:
            groups.append(group)
            group, bits = [], 0
        group.append(obj)
        bits += len(obj)
    if group:
        groups.append(group)
    if len(groups) > 4:
        raise ValueError("Public EDS provides 4 TxPDOs of at most 8 bytes each; reduce channels")
    return groups


class Capture:
    """Host times come from time.perf_counter() (the stamp() clock); time.monotonic() ticks at
    ~15.6 ms on Windows and would quantise host_elapsed_s / read_duration_s."""

    def __init__(self, session, refs, method, path=None, interval_ms=10):
        self.session, self.refs, self.method = session, refs, method
        self.node_id = session.node.id
        self.events = queue.Queue()
        self.callbacks = []
        self.start = time.perf_counter()
        self.end = None
        self.active = False
        self.lock = threading.Lock()
        self.closed = False
        self.targets = {object_key(resolve(session.od, ref)): ref for ref in refs}
        self.intervals = {key: interval_ms / 1000 for key in self.targets}
        if not self.targets or len(self.targets) != len(refs):
            raise ValueError("sources must contain unique public objects")
        rated = session.read("RatedCurrent")
        if rated <= 0 and any(key in self.targets for key in ("0x6077:0", "0x6078:0")):
            raise ValueError("Rated current must be positive to convert current")
        self.initial_settings = {ref: session.read(ref) for ref in
                                 ("ModeDisplay", "Speed", "TargetPosition", "TargetTorque", "Accel", "Decel")}
        self.data = CaptureData(self.targets, rated, path, emit)

    def begin(self, seconds):
        with self.lock:
            self.start = time.perf_counter()
            self.end = self.start + seconds
            self.active = True

    def end_window(self):
        with self.lock:
            self.active = False

    def subscribe(self):
        seen = set()
        for number, pdo in self.session.node.tpdo.items():
            if getattr(self, "pdo_numbers", None) is not None and number not in self.pdo_numbers:
                continue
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
                    now = time.perf_counter()
                    if not self.active or now > self.end:
                        return
                    try:
                        rows = [{"host_elapsed_s": now - self.start, "receive_timestamp_s": received.timestamp,
                                 "method": "pdo", "pdo": received.cob_id, "object": object_key(var.od),
                                 "name": ref, "value": var.raw, "read_duration_s": ""} for var, ref in matches]
                        self.events.put(rows)
                    except Exception as exc:
                        exc.context = {"stage": "pdo_decode", "can_id": self.node_id,
                                       "pdo": received.cob_id, "objects": [object_key(v.od) for v, _ in matches]}
                        self.events.put(exc)
            pdo.add_callback(callback)
            self.callbacks.append((pdo, callback))
        missing = set(self.targets) - seen
        if missing:
            raise ValueError(f"Current TxPDO does not map {sorted(missing)}; run pdo-config while disabled, or use --method sdo")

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
                    start = time.perf_counter()
                    if self.end is not None and start >= self.end:
                        break
                    value = self.session.read(ref)
                    end = time.perf_counter()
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


def mean_speed(samples, start, end, target):
    """Mean of (seconds after t0, SpdActual) samples inside [start, end]; no interpolation."""
    values = [v for t, v in samples if start <= t <= end]
    result = {"start_s": start, "end_s": end, "samples": len(values), "target_speed": target,
              "mean_speed": sum(values) / len(values) if values else None}
    if values and target:
        result["difference"] = result["mean_speed"] - target
        result["relative_error"] = result["difference"] / target
    if not values:
        result["note"] = "No velocity samples in window"
    return result


def stop_report(session):
    """session.stop() that reports instead of raising: halt_sent and stopped stay separate, and a
    failed step is kept as halt_error (Halt not delivered) or confirm_error (confirmation failed)."""
    try:
        return session.stop()
    except Exception as exc:
        sent = getattr(exc, "halt_sent", None) is True
        report = {"action": "halt", "halt_sent": sent, "stopped": False,
                  ("confirm_error" if sent else "halt_error"): error_details(exc, session)}
        if sent:
            report["halt_command"] = getattr(session, "last_halt", None)
        return report


def stop_failure_text(stop, can_id=None):
    """Error text for a Halt that was not delivered or a standstill not confirmed; None when every
    node is confirmed stopped. One wording for motion/capture --after stop, stop, stop-all and jobs.
    stop: one node's stop result, or a multi-node one with axes[]."""
    if not isinstance(stop, dict):
        return None
    rows = stop["axes"] if isinstance(stop.get("axes"), list) else [dict(stop, can_id=stop.get("can_id", can_id))]
    texts = []
    for row in rows:
        node = row.get("can_id")
        if row.get("halt_sent") is False:
            cause = (row.get("halt_error") or {}).get("error")
            texts.append(f"Halt was not delivered to node {node}" + (f" ({cause})" if cause else ""))
        elif row.get("stopped") is not True:
            timeout = (row.get("criteria") or {}).get("timeout_s")
            if row.get("confirm_interrupted"):
                texts.append(f"Halt sent, but standstill confirmation for node {node} was interrupted (Ctrl+C); standstill not confirmed")
            elif row.get("confirm_error"):
                texts.append(f"Halt sent, but standstill confirmation read failed for node {node}; standstill not confirmed "
                             f"({row['confirm_error'].get('error')})")
            elif timeout is not None:
                texts.append(f"Halt sent, but node {node} was not confirmed stationary within {timeout:g} s")
            else:
                texts.append(f"Halt sent, but node {node} was not confirmed stationary")
    return "; ".join(texts) or None


def timed_run(session, args, motion=False):
    binding = None
    if motion:
        from identity_binding import ensure_identity_binding
        binding = ensure_identity_binding(session, args, [session.node.id])
        session.motion_readiness_check()
    refs = [v.strip() for v in args.sources.split(",") if v.strip()]
    capture = None
    temporary_pdo = None
    motion_attempted = False
    capture_started = False
    completed = False
    result = {"ok": True, "completion_action": args.after, "requested_seconds": args.seconds,
              "final_state": None,
              "can_id": session.args.can_id, "protocol": "canopen", "dictionary_source": CANOPEN_DICTIONARY.name if CANOPEN_DICTIONARY.is_file() else EDS.name,
              "condition": {k: getattr(args, k, None) for k in
                            ("mode", "speed", "target", "relative", "ma", "accel", "decel", "method", "interval_ms", "sources")},
              "connection": {k: getattr(session.args, k, None) for k in
                             ("interface", "channel", "bitrate", "device_type", "device_index")}}
    start = None
    if binding:
        result["identity_binding"] = binding
    stop_attempted = False
    guard = getattr(args, "position_guard", None) if motion else None
    window = (getattr(args, "mean_window_start", None), getattr(args, "mean_window_end", None)) if motion else (None, None)
    guard_origin, speed_samples = None, []
    try:
        if getattr(args, "temporary_pdo", False):
            from temporary_pdo import TemporaryPdo
            temporary_pdo = TemporaryPdo(session, [session.node.id], refs, args.interval_ms,
                                         getattr(args, "pdo_evidence", None), args.pdo_restore_contract,
                                         exclusive_bus=args.exclusive_pdo_bus)
            if not temporary_pdo.prepare():
                raise ValueError(temporary_pdo.result.get("error", "Temporary PDO preparation failed"))
        elif motion and args.method == "pdo":
            with session.phase("capture_prepare"):
                session.disable()
                session.set_nmt("PRE-OPERATIONAL")
                if args.configure_pdo:
                    with session.phase("pdo_mapping"):
                        result["pdo_configuration"] = session.configure_pdo(refs, args.interval_ms)
        if args.output or not motion:
            with session.phase("capture_initialize"):
                capture = Capture(session, refs, args.method, args.output, args.interval_ms)
                if temporary_pdo:
                    capture.pdo_numbers = temporary_pdo.result["selected_pdos"][str(session.node.id)]
            if args.method == "pdo":
                with session.phase("pdo_subscription"):
                    capture.subscribe()
        if temporary_pdo:
            temporary_pdo.activate()
        if motion:
            if args.method == "pdo":
                with session.phase("nmt_operational"):
                    session.set_nmt("OPERATIONAL")
            if guard is not None:
                with session.phase("position_guard"):
                    guard_origin = session.read("Pos")
                result["position_guard"] = {"origin": guard_origin, "limit_count": guard, "violated": False}
            motion_attempted = True
            with session.phase("motion_start"):
                session.motion(args)
            if getattr(session, "motion_command", None):
                result["command_timestamps"] = {"motion": session.motion_command}
        start = time.perf_counter()
        if capture:
            capture.begin(args.seconds)
            start = capture.start
            capture_started = True
        # One clock for capture, commands and this time base: perf_counter (see stamp()).
        result["time_base"] = {"monotonic_s": start, "wall_time_s": time.time() - (time.perf_counter() - start),
                               "note": "host_elapsed_s starts at 0 here; monotonic_s shares perf_counter with command timestamps; "
                                       "sampling runs on a fixed grid start + k*interval, skipping missed slots without bursting"}
        interval = args.interval_ms / 1000
        next_sample, next_health = start, start
        while time.perf_counter() - start < args.seconds:
            now = time.perf_counter()
            if now >= next_health:
                with session.phase("run_monitor"):
                    session.fault_check()
                next_health = now + .2
            if capture and now >= next_sample:
                with session.phase("sampling"):
                    capture.sample()
                next_sample += interval  # Fixed grid: no drift from loop latency.
                behind = time.perf_counter() - next_sample
                if behind > 0:  # Missed slots are skipped (grid phase kept), never sampled in a burst.
                    next_sample += math.ceil(behind / interval) * interval
            if guard is not None or window[0] is not None:
                with session.phase("position_guard"):
                    pos = session.read("Pos") if guard is not None else None
                    if window[0] is not None:
                        speed_samples.append((session.read("SpdActual"), time.perf_counter()))
                if guard is not None and abs(pos - guard_origin) > guard:
                    result["position_guard"].update(violated=True, position=pos,
                                                    excursion=pos - guard_origin, at=stamp())
                    raise PositionGuardError(f"Position guard limit exceeded: excursion {pos - guard_origin} count from origin, limit +/-{guard} count")
            time.sleep(min(.005, args.interval_ms / 1000))
        completed = True
        result["observed_window_s"] = time.perf_counter() - start
        if capture:
            capture.close()
        if args.after == "stop":
            stop_attempted = True
            result["stop"] = stop_report(session)
            result["ok"] = result["stop"]["halt_sent"] is True and result["stop"]["stopped"] is True
            result["final_state"] = result["stop"].get("final_state")
            text = stop_failure_text(result["stop"], session.args.can_id)
            if text:
                result["error"] = text
        else:
            result["final_state"] = session.final_state()
    except BaseException as exc:
        result.update(ok=False, **error_details(exc, session))
        if isinstance(exc, StaleTargetError):
            result["stale_target"] = exc.details
        result.setdefault("observed_window_s", time.perf_counter() - start if start else 0)
        if capture:
            capture.end_window()
        if not stop_attempted and (motion_attempted or (capture_started and args.after == "stop")):
            stop = result["stop"] = stop_report(session)
            failed = stop.get("halt_error") or stop.get("confirm_error")
            if failed:  # The Halt or its confirmation raised: fall back to disable.
                result["stop_error"] = failed
                try:
                    session.disable()
                except Exception as disable_exc:
                    result["disable_error"] = error_details(disable_exc, session)
            else:
                result["final_state"] = stop["final_state"]
            text = stop_failure_text(stop, session.args.can_id)
            if text:
                result["error"] = f"{result['error']}; {text}"
    finally:
        if "command_timestamps" in result and isinstance(result.get("stop"), dict):
            result["command_timestamps"]["halt"] = result["stop"].get("halt_command")
        if window[0] is not None:
            command = getattr(session, "motion_command", None) or {}
            t0 = (command.get("t0") or {}).get("monotonic_s")
            result["mean_window"] = mean_speed(
                [(t - t0, v) for v, t in speed_samples] if t0 is not None else [],
                window[0], window[1], getattr(args, "speed", None))
        if capture:
            try:
                capture.close()
            except BaseException as exc:
                result.update(ok=False, capture_close_error=error_details(exc, session))
            result["acquisition_completed"] = completed
            result["initial_drive_settings"] = capture.initial_settings
        if temporary_pdo:
            if not completed:
                temporary_pdo.result["body_error"] = result.get("error", "Capture did not complete")
            result["temporary_pdo"] = temporary_pdo.close()
            result["ok"] = result["ok"] and result["temporary_pdo"]["ok"]
        if capture:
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
                    raise ValueError(f"VendorId length is {len(raw)}, expected 4 bytes")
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
        raise ValueError("device-indices is only valid for non-negative ECanVCI device indices")
    node_ids = candidates(args.candidates)
    probes = []
    for index in dict.fromkeys(indices):
        for channel in dict.fromkeys(channels):
            flags = ["--interface", opts["interface"], "--channel", channel]
            if opts["interface"] != "gcan212":
                flags += ["--bitrate", str(args.bitrate)]
            if opts["interface"] == "ecan":
                flags += ["--device-index", str(index), "--device-type", str(args.device_type)]
                if args.dll:
                    flags += ["--dll", args.dll]
            elif opts["interface"] == "slcan":
                flags += ["--serial-baud", str(args.serial_baud)]
            binding, binding_error = None, None
            if opts["interface"] == "gcan212":
                try:  # Per gateway: an explicit or auto-resolved source NIC (see gcan_binding).
                    binding = gcan_binding(args, channel)
                except ValueError as exc:
                    binding_error = exc
                    binding = {"local_address": args.local_address, "interface_index": args.interface_index}
                flags += ["--local-address", str(binding["local_address"]),
                          "--interface-index", str(binding["interface_index"]),
                          "--gateway-channel", str(args.gateway_channel)]
            scope = {"interface": opts["interface"], "device_index": index if opts["interface"] == "ecan" else None,
                     "channel": channel, "bitrate": None if opts["interface"] == "gcan212" else args.bitrate,
                     "requested_ids": node_ids}
            if opts["interface"] == "gcan212":
                scope.update(local_address=binding["local_address"], interface_index=binding["interface_index"],
                             binding_method=binding.get("method"), interface_name=binding.get("interface_name"),
                             gateway_channel=args.gateway_channel, bitrate_source="not_read_from_gateway")
            selected = argparse.Namespace(**{**vars(args), "interface": opts["interface"],
                                             "channel": channel, "device_index": index, "can_id": None})
            session = None
            try:
                if binding_error:
                    raise binding_error
                session = Session(selected)
                timeout = max(.25, args.probe_timeout) if session.read_only is True else args.probe_timeout
                probe = scan_nodes(session, node_ids, timeout)
                if session.read_only is True:
                    probe.update(probe_timeout_s=timeout, gateway=session.network.bus.diagnostics(),
                                 joint_responded=bool(probe["nodes"]))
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
    if opts["interface"] == "gcan212" and binding_report(args):
        result["gcan_binding"] = binding_report(args)
    return mark_simulated(result, interface=opts["interface"])


def identity_state(session):
    from identity_info import read_optional_identity
    refs = ("DeviceType", "VendorId", "ProductCode", "RevisionNumber",
            "Statusword", "ErrorRegister", "ErrorCode", "ModeDisplay", "Pos", "SpdActual")
    rows = []
    for ref in refs:
        try:
            value = session.read(ref)
            rows.append({"ref": ref, "ok": True, "value": value,
                         "raw_sdo_response": session.node.sdo.last_response})
        except Exception as exc:
            rows.append({"ref": ref, "ok": False, **error_details(exc, session)})
            if getattr(session.network.bus, "_fault", None):
                break
    optional = read_optional_identity(session, session.node.id)
    return {**optional, "ok": len(rows) == len(refs) and all(row["ok"] for row in rows),
            "can_id": session.args.can_id, "rows": rows,
            "gateway": session.network.bus.diagnostics()}


def validate_gcan_action(args):
    if (args.interface or os.environ.get("ZEROERR_CAN_INTERFACE")) != "gcan212":
        if args.action in ("gateway-probe", "identity-state"):
            raise ValueError("This command is only for --interface gcan212")
        return
    if getattr(args, "gcan_allow_control", False):
        return  # Explicit, per-command opt-in after identity and setup were confirmed.
    # monitor and identity are pure reads (0x40 SDO uploads); every object they read is
    # checked against READ_OBJECTS below, so the read-only boundary is unchanged.
    permitted = args.action in ("dictionary", "adapters", "discover", "gateway-probe", "identity-state",
                                "monitor", "identity", "inspect")
    permitted = permitted or (args.action == "state" and args.state_action == "read")
    if not permitted:
        raise ValueError("GCAN-212 is read-only by default and rejects before connecting: writes, motion, stop, disable, "
                         "reset, save, PDO config, and capture; add --gcan-allow-control only after identity and wiring "
                         "are verified and confirmed by the operator")
    if args.action in ("state", "monitor", "identity"):
        from gcan212_bus import READ_OBJECTS
        od = load_object_dictionary()
        if args.action == "state":
            items = args.items
        elif args.action == "monitor":
            items = [v.strip() for v in args.sources.split(",") if v.strip()]
        else:
            import motion_jobs
            items = list(motion_jobs.IDENTITY_REFS + motion_jobs.STATE_REFS)
            if (getattr(args, "observe_seconds", 0) or 0) > 0:
                items += motion_jobs.MONITOR_SOURCES.split(",")
        for ref in items:
            obj = resolve(od, ref)
            if (obj.index, obj.subindex) not in READ_OBJECTS:
                raise ValueError(f"{ref} is outside the GCAN-212 read-only identity/status scope")


def parser():
    # Called through scripts/zeroerr.py the usage line names that entry, not this internal file.
    root = argparse.ArgumentParser(prog=os.environ.get("ZEROERR_PROG") or None, description="ZeroErr CANopen (official EDS)")
    root.add_argument("--interface", help="ecan / gcan212 (read-only by default) / gs_usb / slcan / pcan / kvaser / socketcan / "
                                          "virtual (offline simulation; results carry simulated)")
    root.add_argument("--channel",
                      help="ecan: channel number, e.g. 0; gcan212: gateway IP:port, e.g. 192.168.1.10:4001; "
                           "virtual: simulated nodes, 'empty' (no devices on bus) or 1, 1,2, 1-3, followed by semicolon options such as "
                           "1,2;lost=2@3 (link loss; 2@1-6 for a recoverable window) 1;fault=1:0x7500[:persist] "
                           "1;trip=1:0x2310@0.8 1;pos=1:1000; see canopen/scripts/virtual_drive.py docstring for full syntax")
    root.add_argument("--local-address",
                      help="GCAN-212: local IPv4 on wired NIC; when 'auto' (or omitted with --interface-index), "
                           "scripts/netcheck.py performs a read-only lookup to auto-select the unique wired NIC reaching the gateway (reported in gcan_binding)")
    root.add_argument("--interface-index", type=int,
                      help="GCAN-212: wired NIC index; when combined with --local-address auto, must match the auto-selected NIC")
    root.add_argument("--gateway-channel", type=int, choices=(1, 2), default=1,
                      help="GCAN-212: physical CAN channel, 1 or 2; not equivalent to USB-CAN channel 0")
    root.add_argument("--gcan-allow-control", action="store_true",
                      help="GCAN-212 control mode: add explicitly per command after identity and wiring are confirmed by the operator; "
                           "omitting it allows only gateway-probe, discover, and identity/status reads")
    root.add_argument("--can-id", type=int, help="Node ID for single-node commands")
    root.add_argument("--pp-diagnostics-output", help="Optional: save raw SDO and PP stage evidence without adding motion commands; not a hardware root-cause conclusion")
    root.add_argument("--identity-record", help="Full identity JSON; re-read and verified against per-axis identity and scale on the current connection before motion")
    root.add_argument("--isolated-identity-bus", action="store_true", help="Confirm that the complete isolated bus scope in the identity record still applies to this connection")
    root.add_argument("--can-ids", help="Node list for multi-node commands, e.g. 1,2,3 or 1-4; only for monitor/identity/"
                                        "stop-all/disable-all/axis-move/queue/multi-move")
    root.add_argument("--bitrate", type=int, default=1000000)
    root.add_argument("--serial-baud", type=int, default=115200)
    root.add_argument("--dll", help="Optional GCAN DLL path; defaults to the bundled architecture-matching DLL")
    root.add_argument("--device-type", type=int, default=4)
    root.add_argument("--device-index", type=int, default=0)
    root.add_argument("--timeout", type=positive, default=.5)
    actions = root.add_subparsers(dest="action", required=True)
    look = actions.add_parser("dictionary")
    look.add_argument("query", nargs="?", default="")
    look.add_argument("--output")
    actions.add_parser("adapters")
    actions.add_parser("gateway-probe", help="Receive gateway status notifications/CAN records only; sends no CAN frames")
    actions.add_parser("identity-state", help="Read identity and status item by item, preserving both succeeded items and failure causes")
    snapshot = actions.add_parser("inspect", help="Read-only acquisition of identity and bundled official EDS parameter inventory; no enable or reset")
    snapshot.add_argument("--output", help="Save full device readout as UTF-8 JSON")
    snapshot.add_argument("--single-joint", action="store_true",
                          help="When confirmed that only a single joint is attached, append legacy eTuner vendor model/serial read-only query")
    scan = actions.add_parser("discover")
    scan.add_argument("--candidates", default="1-64")
    scan.add_argument("--probe-timeout", type=positive, default=.06)
    scan.add_argument("--device-indices", help="GCAN device index list, e.g. 0,1; defaults to device-index only")
    scan.add_argument("--channels", help="Channel list to scan sequentially, e.g. 0,1; defaults to channel only")
    state = actions.add_parser("state").add_subparsers(dest="state_action", required=True)
    state.add_parser("read").add_argument("items", nargs="+")
    state.add_parser("write").add_argument("items", nargs="+")
    stop = actions.add_parser("stop")
    for action in ("disable", "save"):
        actions.add_parser(action)
    reset = actions.add_parser("fault-reset", help="Read ErrorCode and Statusword before and after reset; resets only without enabling or resuming")
    reset.add_argument("--reset-timeout", type=positive, default=3, help="Seconds to wait for fault bit to clear")
    reset.add_argument("--observe-seconds", type=float, default=0,
                       help="Read-only observation seconds after reset (Statusword/ErrorCode/Pos/SpdActual); 0 skips observation")
    reset.add_argument("--interval-ms", type=int, default=100, help="Observation read interval in ms")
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
    motion.add_argument("--position-guard", type=int,
                        help="Optional: position guard +/-count relative to start position; Halts immediately and reports excursion if exceeded")
    motion.add_argument("--mean-window-start", type=float,
                        help="velocity: start of mean-velocity window in seconds relative to actual velocity command time t0")
    motion.add_argument("--mean-window-end", type=float, help="velocity: end of mean-velocity window in seconds relative to t0")
    for item in (capture, motion):
        item.add_argument("--temporary-pdo", action="store_true", help="Temporary PDO transaction; requires disabled drive, stops/disables and restores per contract on exit")
        item.add_argument("--exclusive-pdo-bus", action="store_true", help="Confirm exclusive, complete physical bus scope for this run")
        item.add_argument("--pdo-restore-contract", choices=("exact", "effective"), default="exact")
        item.add_argument("--pdo-evidence", help="New directory for before-image snapshot, plan, write journal, and restoration result")
        item.add_argument("--seconds", type=positive, required=True)
        item.add_argument("--after", choices=["stop", "preserve"], required=True,
                          help="Explicit end action: stop=Halt to stop; preserve=keep motion running")
        item.add_argument("--method", choices=["sdo", "pdo"], default="sdo")
        item.add_argument("--interval-ms", type=int, default=10)
        item.add_argument("--sources", default=DEFAULT_SOURCES)
        item.add_argument("--output", help="CSV path; if omitted in capture, emits JSONL")
    for item in (stop, capture, motion):
        add_stop_arguments(item)
    import motion_jobs
    motion_jobs.add_parsers(actions)
    return root


def add_stop_arguments(item):
    item.add_argument("--stop-timeout", type=positive, default=5)
    item.add_argument("--stop-speed-tolerance", type=positive, default=STOP_SPEED_TOLERANCE,
                      help="count/s, default 10 (tool policy); every sample during standstill confirmation and position-job "
                           "arrival hold must satisfy |SpdActual| <= this value. Must be strictly below motion speed |--speed| "
                           "(position jobs, velocity-run, motion --after stop), otherwise rejected before any command is sent")
    item.add_argument("--stop-position-tolerance", type=positive, default=2, help="count, max position spread during confirmation window")
    item.add_argument("--stop-stable-seconds", type=positive, default=.2)


def main(argv=None):
    for stream in (sys.stdout, sys.stderr):
        if hasattr(stream, "reconfigure"):
            stream.reconfigure(encoding="utf-8")  # --help / argparse text; the JSON on stdout is ASCII anyway
    args = parser().parse_args(argv)
    session = None
    stage = "arguments"
    try:
        validate_gcan_action(args)
        if args.action == "inspect" and args.output and Path(args.output).exists():
            raise ValueError(f"Output file already exists; refusing to overwrite: {args.output}")
        if args.action == "dictionary":
            od = load_object_dictionary()
            rows = [metadata(v) for v in variables(od)]
            query = ALIASES.get(args.query, args.query).lower()
            rows = [v for v in rows if query in (v["object"] + " " + v["name"]).lower()]
            result = {"ok": True, "source": CANOPEN_DICTIONARY.name if CANOPEN_DICTIONARY.is_file() else EDS.name, "objects": rows}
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
        if args.action == "gateway-probe":
            stage = "adapter_open"
            bus = make_bus(args)
            try:
                emit({"ok": True, "joint_read_attempted": False, "gateway": bus.diagnostics(),
                      "gcan_binding": binding_report(args)})
            finally:
                bus.shutdown()
            return 0
        if args.action == "discover":
            result = discover(args)
            emit(result)
            return 0 if result["ok"] else 1
        import motion_jobs
        if bool(args.identity_record) != bool(args.isolated_identity_bus):
            raise ValueError("--identity-record and --isolated-identity-bus must be used together")
        if args.identity_record and args.action not in (*motion_jobs.POINT_JOBS, "motion", "velocity-run"):
            raise ValueError("Identity binding options are only valid for motion jobs")
        multi_capable = args.action in motion_jobs.MULTI_ACTIONS or args.action == "monitor"
        if args.can_ids and not multi_capable:
            raise ValueError("--can-ids is only for multi-node commands (monitor/identity/stop-all/disable-all/axis-move/"
                             "queue/multi-move); use --can-id for single-axis commands")
        multi = args.action in motion_jobs.MULTI_ACTIONS or (args.action == "monitor" and args.can_ids)
        if not multi and (args.can_id is None or not 1 <= args.can_id <= 127):
            raise ValueError("Specify --can-id 1-127")
        if getattr(args, "interval_ms", 10) not in range(1, 65536):
            raise ValueError("interval-ms must be in 1-65535 ms")
        if args.action in motion_jobs.ACTIONS or args.action == "fault-reset":
            motion_jobs.validate(args)
        if args.action in ("capture", "motion") and getattr(args, "temporary_pdo", False):
            if args.method != "pdo" or args.after != "stop" or not args.exclusive_pdo_bus:
                raise ValueError("temporary-pdo requires --method pdo, --after stop, and confirmed --exclusive-pdo-bus")
            if getattr(args, "configure_pdo", False):
                raise ValueError("temporary-pdo cannot be combined with legacy configure-pdo")
        if args.action == "motion":
            if args.position_guard is not None and args.position_guard <= 0:
                raise ValueError("--position-guard requires a positive integer count")
            if (args.mean_window_start is None) != (args.mean_window_end is None):
                raise ValueError("--mean-window-start and --mean-window-end must be given as a pair")
            if args.mean_window_start is not None and (
                    args.mode != "velocity" or not 0 <= args.mean_window_start < args.mean_window_end):
                raise ValueError("Mean velocity window is only for velocity mode with 0 <= start < end")
            if args.configure_pdo and args.method != "pdo":
                raise ValueError("configure-pdo must be used with --method pdo")
            if args.method == "pdo" and args.configure_pdo and args.interval_ms > 6553:
                raise ValueError("PDO interval-ms maximum is 6553 ms")
            if args.mode in ("velocity", "position") and args.speed is None:
                raise ValueError("Position/velocity motion requires --speed")
            if args.mode == "position" and (args.target is None or args.speed <= 0):
                raise ValueError("Position motion requires --target and a positive --speed")
            if args.mode == "current" and (args.ma is None or not math.isfinite(args.ma)):
                raise ValueError("Current motion requires a finite --ma")
            if args.after == "stop" and args.mode in ("velocity", "position"):
                check_speed_threshold(args.stop_speed_tolerance, args.speed)
        stage = "adapter_open"
        session = Session(args)
        result = {"ok": True, "can_id": args.can_id}
        session.stage = args.action
        if args.action == "state":
            rows = []
            for ref in args.items:
                if args.state_action == "read":
                    row = {"ref": ref, "value": session.read(ref)}
                    if session.read_only:
                        row["raw_sdo_response"] = session.node.sdo.last_response
                    rows.append(row)
                else:
                    name, sep, value = ref.partition("=")
                    if not sep:
                        raise ValueError("Use NAME=integer")
                    value = int(value, 0)
                    obj = resolve(session.od, name)
                    if obj.index == 0x1010:
                        raise ValueError("Use the 'save' command to store parameters")
                    before = session.read(name)
                    after = session.write(name, value) if before != value else before
                    rows.append({"ref": name, "before": before, "after": after})
            result["rows"] = rows
            if session.read_only:
                result["gateway"] = session.network.bus.diagnostics()
        elif args.action == "identity-state":
            result = identity_state(session)
        elif args.action == "inspect":
            from parameter_snapshot import snapshot
            result = snapshot(session, args.can_id, single_joint=args.single_joint)
            result = mark_simulated(result, session, args.interface or os.environ.get("ZEROERR_CAN_INTERFACE"))
            if args.output:
                output = Path(args.output)
                output.parent.mkdir(parents=True, exist_ok=True)
                output.write_text(json.dumps(result, ensure_ascii=False, indent=2), encoding="utf-8")
                result = {key: value for key, value in result.items() if key != "parameters"}
                result["output"] = str(output.resolve())
        elif args.action == "stop":
            result.update(stop_report(session))
            result["ok"] = result["halt_sent"] is True and result["stopped"] is True
            text = stop_failure_text(result, args.can_id)
            if text:
                result["error"] = text
        elif args.action == "disable":
            session.disable()
        elif args.action == "fault-reset":
            result = motion_jobs.fault_reset(session, args.can_id, args)
        elif args.action in motion_jobs.ACTIONS:
            result = motion_jobs.run(session, args)
        elif args.action == "save":
            session.write("StoreParameters", 0x65766173, False)
            session.wait_for(lambda: session.read("StoreParameters") == 2, "StoreParameters status did not reach 2", 8)
            result["saved"] = True
        elif args.action == "pdo-config":
            with session.phase("pdo_mapping"):
                result["pdo"] = session.configure_pdo(args.sources.split(","), args.interval_ms)
            session.set_nmt("OPERATIONAL")
            result["nmt_requested"] = "OPERATIONAL"
        else:
            result.update(timed_run(session, args, motion=args.action == "motion"))
        if binding_report(args):
            result.setdefault("gcan_binding", binding_report(args))
        emit(mark_simulated(result, session, args.interface or os.environ.get("ZEROERR_CAN_INTERFACE")))
        return 0 if result["ok"] else 1
    except (Exception, KeyboardInterrupt) as exc:
        failure = {"ok": False, "stage": stage, "can_id": args.can_id, "object": None,
                   "current_state": None, **error_details(exc, session)}
        if session and getattr(session, "identity_binding", None):
            failure["identity_binding"] = session.identity_binding
        if binding_report(args):
            failure["gcan_binding"] = binding_report(args)
        emit(mark_simulated(failure, session, args.interface or os.environ.get("ZEROERR_CAN_INTERFACE")))
        return 1
    finally:
        if session:
            session.close()


if __name__ == "__main__":
    raise SystemExit(main())
