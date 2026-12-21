"""GCAN-212 TCP client: Classic CAN over the gateway's 13-byte TCP records.

Wire format: manufacturer GCAN-212 manual V3.11, section 5.5 and Appendix A.
This backend never configures the gateway or its CAN bitrate. By default it
is read-only: it only sends fixed-size SDO identity/status uploads. Only when
the caller passes ``allow_control=True`` (CLI ``--gcan-allow-control``, given
after identity and wiring were confirmed) does it carry other Classic CAN
frames, so the regular CANopen commands (motion, parameters, PDO capture,
stop) work over it.
"""
from __future__ import annotations

from collections import deque
import ipaddress
import json
import math
import os
import re
import select
import socket
import struct
import subprocess
import sys
import threading
import time

import can


from parameter_snapshot import readable_addresses

READ_OBJECTS = readable_addresses() | frozenset({
    (0x1000, 0), (0x1001, 0),
    (0x1008, 0), (0x1009, 0), (0x100A, 0),
    (0x1018, 0), (0x1018, 1), (0x1018, 2), (0x1018, 3),
    (0x603F, 0), (0x6041, 0), (0x6061, 0), (0x6064, 0), (0x606C, 0),
})

# The CoE-anchored auxiliary reader has its own fixed, smaller read sequence.
AUXILIARY_IDENTITY_PAYLOADS = tuple(bytes.fromhex(value) for value in
                                   ("00010003", "00010004", "02010001", "02010002", "02010005", "0082"))


def ipv4(value):
    address = ipaddress.IPv4Address(value)
    if address.is_multicast or address.is_unspecified or int(address) == 0xFFFFFFFF:
        raise ValueError("Explicit unicast IPv4 address required")
    return str(address)


def endpoint(value):
    host, sep, port = str(value).rpartition(":")
    if not sep or not port.isdecimal() or not 1 <= int(port) <= 65535:
        raise ValueError("GCAN-212 --channel format must be IPv4:port, e.g. 192.168.1.10:4001")
    return ipv4(host), int(port)


def validate_binding(local_address, interface_index):
    """Verify source membership without changing any network configuration."""
    address = ipv4(local_address)
    if isinstance(interface_index, bool) or not isinstance(interface_index, int) or interface_index < 1:
        raise ValueError("Positive integer --interface-index must be specified explicitly")
    if sys.platform == "win32":
        exe = os.path.join(os.environ.get("SystemRoot", r"C:\Windows"),
                           "System32", "WindowsPowerShell", "v1.0", "powershell.exe")
        command = (
            "$ErrorActionPreference='Stop'; "
            f"@(Get-NetIPAddress -AddressFamily IPv4 -InterfaceIndex {interface_index} "
            f"| Where-Object {{ $_.IPAddress -eq '{address}' -and $_.AddressState -eq 'Preferred' }} "
            "| Select-Object -ExpandProperty InterfaceIndex) | ConvertTo-Json -Compress"
        )
        run = subprocess.run([exe, "-NoProfile", "-NonInteractive", "-Command", command],
                             capture_output=True, text=True, timeout=10,
                             creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0))
        if run.returncode:
            raise ValueError("Unable to verify IPv4 address on the specified NIC; TCP connection not established")
        indices = json.loads(run.stdout.strip() or "[]")
        if not isinstance(indices, list):
            indices = [indices]
        if interface_index not in indices:
            raise ValueError("local-address is not a valid Preferred address on the specified NIC; TCP connection not established")
    elif sys.platform == "darwin":
        name = socket.if_indextoname(interface_index)
        run = subprocess.run(["/sbin/ifconfig", name], capture_output=True, text=True, timeout=10)
        if run.returncode or not re.search(r"\binet\s+" + re.escape(address) + r"\s", run.stdout):
            raise ValueError("local-address does not belong to the specified macOS NIC; TCP connection not established")
    else:
        raise ValueError("GCAN-212 NIC binding in this version is only implemented for Windows and macOS")
    return address


def open_bound_socket(host, port, local_address, interface_index, timeout):
    address = validate_binding(local_address, interface_index)
    sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    try:
        if sys.platform == "win32":
            # IP_UNICAST_IF: Windows expects a network-byte-order DWORD.
            sock.setsockopt(socket.IPPROTO_IP, 31, struct.pack("!I", interface_index))
        elif sys.platform == "darwin":
            # IP_BOUND_IF in Apple's netinet/in.h; native integer interface index.
            sock.setsockopt(socket.IPPROTO_IP, 25, interface_index)
        sock.bind((address, 0))
        sock.settimeout(timeout)
        sock.connect((host, port))
        sock.setblocking(False)
        return sock
    except BaseException:
        sock.close()
        raise


def encode_frame(message):
    if (message.is_fd or message.is_error_frame or message.bitrate_switch
            or message.error_state_indicator):
        raise ValueError("This GCAN-212 entry supports Classic CAN only")
    limit = 0x1FFFFFFF if message.is_extended_id else 0x7FF
    if not 0 <= message.arbitration_id <= limit or not 0 <= message.dlc <= 8:
        raise ValueError("CAN ID or DLC out of protocol range")
    if not message.is_remote_frame and len(message.data) != message.dlc:
        raise ValueError("CAN DLC does not match data length")
    flags = message.dlc | (0x80 if message.is_extended_id else 0) | (0x40 if message.is_remote_frame else 0)
    data = b"" if message.is_remote_frame else bytes(message.data)
    return bytes([flags]) + struct.pack("!I", message.arbitration_id) + data.ljust(8, b"\0")


def decode_record(record):
    if len(record) != 13:
        raise ValueError("GCAN-212 record must be 13 bytes")
    if record[:4] == b"\xaa\x00\xff\x00":
        if record[4] not in (0x31, 0x32) or not record[5:].isdigit():
            raise ValueError("Invalid GCAN-212 status notification")
        return {"gateway_channel": record[4] - 0x30, "serial_suffix": record[5:].decode("ascii")}
    flags, = record[:1]
    dlc = flags & 0x0F
    extended, remote = bool(flags & 0x80), bool(flags & 0x40)
    identifier = struct.unpack("!I", record[1:5])[0]
    if flags & 0x30 or dlc > 8 or identifier > (0x1FFFFFFF if extended else 0x7FF):
        raise ValueError("Invalid GCAN-212 TCP CAN record; no byte-level resynchronization guessed")
    return can.Message(timestamp=time.time(), arbitration_id=identifier,
                       is_extended_id=extended, is_remote_frame=remote, dlc=dlc,
                       data=b"" if remote else record[5:5 + dlc], check=True)


def require_read_request(message):
    encode_frame(message)  # Also rejects malformed Classic CAN frames.
    data = bytes(message.data)
    if (message.is_extended_id or message.is_remote_frame
            or not 0x601 <= message.arbitration_id <= 0x67F
            or message.dlc != 8 or len(data) != 8
            or data[0] != 0x40 or data[4:] != bytes(4)):
        raise can.CanOperationError("GCAN-212 read-only access: this CAN transmit command is forbidden")
    index, sub = int.from_bytes(data[1:3], "little"), data[3]
    if (index, sub) not in READ_OBJECTS:
        raise can.CanOperationError(f"GCAN-212 read-only scope does not include 0x{index:04X}:{sub}")


def is_sdo_request(message):
    """CANopen SDO client request: standard ID 0x601-0x67F, 8 data bytes, client command
    specifier (byte 0 bits 7-5) other than 4 (abort transfer, CiA 301)."""
    data = bytes(message.data)
    return (not message.is_extended_id and not message.is_remote_frame
            and 0x601 <= message.arbitration_id <= 0x67F and len(data) == 8 and data[0] >> 5 != 4)


class GCan212Bus(can.BusABC):
    """One TCP connection, no reconnect/replay, no raw write escape hatch."""
    read_only = True

    def __init__(self, channel, local_address, interface_index, gateway_channel=1,
                 connect_timeout=3.0, handshake_timeout=5.0, allow_control=False):
        # Read-only stays the default; only an explicit caller opt-in lifts it.
        self.read_only = allow_control is not True
        if gateway_channel not in (1, 2):
            raise ValueError("gateway-channel must be 1 or 2")
        if any(not math.isfinite(t) or t <= 0 for t in (connect_timeout, handshake_timeout)):
            raise ValueError("Connection and handshake timeouts must be finite positive numbers")
        self.host, self.port = endpoint(channel)
        self.local_address, self.interface_index = local_address, interface_index
        self.gateway_channel = gateway_channel
        self.channel_info = (f"GCAN-212 TCP {self.host}:{self.port}, NIC {interface_index}, "
                             + ("read-only" if self.read_only else "control enabled"))
        self._sock = None
        self._buffer = bytearray()
        self._pending = deque()
        self._send_lock = threading.Lock()
        self._identity_uploads = {}
        self._fault = None
        self._closed = False
        self._trace = deque(maxlen=2048)
        self._stats = {"tcp_connected": False, "protocol_record_seen": False,
                       "heartbeat_count": 0, "received_can_frames": 0,
                       "sent_frames": 0, "sent_sdo_requests": 0, "suppressed_sdo_aborts": 0,
                       "heartbeat": None, "can_bitrate": None}
        # CANopen only uses standard 11-bit identifiers; extended IDs must not
        # masquerade as the same numeric ID in canopen's dispatcher. Read-only
        # mode additionally keeps the SDO-response-only filter; full mode must
        # deliver TxPDO, EMCY, heartbeat and NMT traffic to the CANopen stack.
        if self.read_only:
            filters = [{"can_id": 0x580, "can_mask": 0x780, "extended": False}]
        else:
            filters = [{"can_id": 0, "can_mask": 0, "extended": False}]
        super().__init__(channel=channel, can_filters=filters)
        try:
            self._sock = open_bound_socket(self.host, self.port, local_address, interface_index, connect_timeout)
            self._stats["tcp_connected"] = True
            deadline = time.monotonic() + handshake_timeout
            while not self._stats["protocol_record_seen"]:
                message = self._read_message(max(0, deadline - time.monotonic()), handshake=True)
                if message is not None:
                    self._pending.append(message)
                if not self._stats["protocol_record_seen"]:
                    raise can.CanInitializationError(
                        "TCP connected, but no valid GCAN status notification or CAN record was received; "
                        "no CAN command sent. Verify TCP Server mode, port, and status notification settings.")
        except BaseException as exc:
            exc.context = {"gateway": self.diagnostics()}
            self.shutdown()
            raise

    def diagnostics(self):
        return {**self._stats, "host": self.host, "port": self.port,
                "local_address": self.local_address, "interface_index": self.interface_index,
                "expected_gateway_channel": self.gateway_channel,
                "read_only": self.read_only, "fault": self._fault,
                "timestamp_source": "host_receive_time",
                "trace": list(self._trace)}

    def _fail(self, text):
        self._fault = text
        raise can.CanOperationError(text)

    def _read_message(self, timeout, handshake=False):
        deadline = None if timeout is None else time.monotonic() + max(0, timeout)
        while not self._closed:
            if self._fault:
                raise can.CanOperationError(self._fault)
            if len(self._buffer) >= 13:
                record = bytes(self._buffer[:13])
                del self._buffer[:13]
                try:
                    decoded = decode_record(record)
                except ValueError as exc:
                    self._fail(str(exc))
                self._trace.append({"direction": "rx", "time": time.time(), "hex": record.hex()})
                if isinstance(decoded, dict):
                    if decoded["gateway_channel"] != self.gateway_channel:
                        self._fail("Gateway notification channel does not match the specified gateway-channel")
                    self._stats["heartbeat_count"] += 1
                    self._stats["heartbeat"] = decoded
                    self._stats["protocol_record_seen"] = True
                    if handshake:
                        return None
                else:
                    self._stats["received_can_frames"] += 1
                    self._stats["protocol_record_seen"] = True
                    return decoded
            remaining = None if deadline is None else deadline - time.monotonic()
            if remaining is not None and remaining <= 0:
                return None
            # Process all coalesced records before waiting for more TCP bytes.
            if len(self._buffer) >= 13:
                continue
            try:
                ready, _, _ = select.select([self._sock], [], [], remaining)
                if not ready:
                    return None
                chunk = self._sock.recv(4096)
            except (OSError, ValueError) as exc:
                if self._closed:
                    return None
                self._fail(f"GCAN TCP receive failed: {exc}")
            if not chunk:
                self._fail(f"GCAN TCP peer closed; incomplete_record_bytes={len(self._buffer)}")
            self._buffer.extend(chunk)
        return None

    def _recv_internal(self, timeout):
        if self._pending:
            return self._pending.popleft(), False
        return self._read_message(timeout), False

    def send(self, msg, timeout=None):
        record = encode_frame(msg)  # Rejects FD/error frames and malformed Classic CAN.
        if self._closed or self._fault or not self._stats["protocol_record_seen"]:
            raise can.CanOperationError(self._fault or "GCAN connection not ready or already closed")
        duration = 1.0 if timeout is None else timeout
        if not math.isfinite(duration) or duration < 0:
            raise ValueError("Send timeout must be a finite non-negative number")
        deadline = time.monotonic() + duration
        with self._send_lock:
            if self.read_only:
                self._require_readonly_upload(msg)
            # Another writer may have faulted while this caller waited for the lock.
            if self._closed or self._fault or not self._stats["protocol_record_seen"]:
                raise can.CanOperationError(self._fault or "GCAN connection not ready or already closed")
            sent = 0
            try:
                while sent < len(record):
                    remaining = deadline - time.monotonic()
                    if remaining < 0 or not select.select([], [self._sock], [], max(0, remaining))[1]:
                        raise TimeoutError("TCP send timeout")
                    count = self._sock.send(record[sent:])
                    if not count:
                        raise ConnectionError("TCP send returned 0")
                    sent += count
            except (OSError, ValueError) as exc:
                self._fail(f"GCAN TCP send failed after handing {sent}/13 bytes to socket; not replayed: {exc}")
            except BaseException as exc:
                # Even Ctrl+C can arrive after a partial write (or before send()
                # reports its byte count). Never append another frame to that stream.
                self._fault = (f"GCAN TCP send interrupted after handing {sent}/13 bytes to socket; "
                               f"actual wire state uncertain, further sends forbidden: {type(exc).__name__}: {exc}")
                raise
            # Counted only after all 13 bytes were handed to the socket.
            self._stats["sent_frames"] += 1
            if is_sdo_request(msg):
                self._stats["sent_sdo_requests"] += 1
            self._trace.append({"direction": "tx", "time": time.time(), "hex": record.hex()})

    def begin_vendor_identity(self, node_id, payloads=None):
        from vendor_identity import PAYLOADS
        if isinstance(node_id, bool) or not isinstance(node_id, int) or not 1 <= node_id <= 63:
            raise ValueError("Legacy vendor identity protocol supports node range 1..63; this window queries one node at a time")
        payloads = tuple(PAYLOADS if payloads is None else payloads)
        if len(payloads) != len(PAYLOADS) or set(payloads) != set(PAYLOADS):
            raise ValueError("Vendor identity window allows only a permutation of the full read-only allowlist")
        with self._send_lock:
            if getattr(self, "_vendor_identity", None) is not None:
                raise can.CanOperationError("A vendor identity read session is already active")
            self._vendor_identity = {"request_id": 0x640 + node_id,
                                      "remaining": deque(payloads),
                                     "deadline": time.monotonic() + 30}

    def finish_vendor_identity(self):
        with self._send_lock:
            self._vendor_identity = None

    def begin_auxiliary_identity(self, node_id):
        """Six fixed reads for the single-joint CoE-anchored helper; never enables control."""
        if isinstance(node_id, bool) or not isinstance(node_id, int) or not 1 <= node_id <= 63:
            raise ValueError("Auxiliary identity read requires a 1..63 candidate node from live CoE")
        with self._send_lock:
            if getattr(self, "_vendor_identity", None) is not None:
                raise can.CanOperationError("A vendor identity read session is already active")
            self._vendor_identity = {"request_id": 0x640 + node_id,
                                     "remaining": deque(AUXILIARY_IDENTITY_PAYLOADS),
                                     "deadline": time.monotonic() + 30}

    def _require_readonly_upload(self, msg):
        """Only a bounded continuation of an allowlisted string upload may use 0x60/70."""
        vendor = getattr(self, "_vendor_identity", None)
        if vendor is not None:
            if (time.monotonic() > vendor["deadline"] or msg.is_extended_id or msg.is_remote_frame
                    or msg.arbitration_id != vendor["request_id"] or len(msg.data) not in (2, 4)
                    or not vendor["remaining"] or bytes(msg.data) != vendor["remaining"][0]):
                raise can.CanOperationError("Vendor identity read order, deadline, or frame format mismatch")
            vendor["remaining"].popleft()
            return
        if not hasattr(self, "_identity_uploads"):
            self._identity_uploads = {}
        data = bytes(msg.data)
        node = msg.arbitration_id - 0x600
        if (not msg.is_extended_id and not msg.is_remote_frame and 1 <= node <= 127
                and msg.dlc == 8 and len(data) == 8 and data[0] in (0x60, 0x70)
                and data[1:] == bytes(7)):
            state = self._identity_uploads.get(node)
            if (state is None or time.monotonic() > state["deadline"] or state["remaining"] <= 0
                    or data[0] != 0x60 | (state["toggle"] << 4)):
                self._identity_uploads.pop(node, None)
                raise can.CanOperationError("GCAN-212 rejected segmented request with no matching identity read or timeout/length/order violation")
            state["toggle"] ^= 1
            state["remaining"] -= 1
            return
        require_read_request(msg)
        self._identity_uploads.pop(node, None)
        if (int.from_bytes(data[1:3], "little"), data[3]) in ((0x1008, 0), (0x1009, 0), (0x100A, 0)):
            self._identity_uploads[node] = {"toggle": 0, "remaining": 19, "deadline": time.monotonic()+5}

    def finish_identity_upload(self, node):
        with self._send_lock:
            self._identity_uploads.pop(node, None)

    def note_suppressed_abort(self, code):
        self._stats["suppressed_sdo_aborts"] += 1
        self._trace.append({"direction": "local_only", "time": time.time(),
                            "event": "sdo_abort_suppressed", "code": code})

    def shutdown(self):
        if self._closed:
            return
        self._closed = True
        if self._sock is not None:
            try:
                self._sock.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
            self._sock.close()
        super().shutdown()
