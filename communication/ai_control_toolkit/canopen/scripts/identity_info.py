"""Bounded, optional CANopen identity reads. No writes or NMT commands."""
from datetime import datetime
import struct
import queue
from canopen.sdo.exceptions import SdoAbortedError, SdoCommunicationError

TEXT_OBJECTS = frozenset((index, 0) for index in (0x1008, 0x1009, 0x100A))
MAX_BYTES = 128

def request_identity(client, payload, index, subindex):
    """One upload request, no automatic retry/abort, and correlated remote errors."""
    if not client.responses.empty():
        raise ValueError("Unexpected queued SDO reply before identity read")
    client.network.send_message(client.rx_cobid, payload)
    try:
        response = client.responses.get(timeout=client.RESPONSE_TIMEOUT)
    except queue.Empty as exc:
        raise SdoCommunicationError("Identity read timeout; no retry or abort sent") from exc
    record_consumed = getattr(client, "record_consumed_response", None)
    if callable(record_consumed):
        record_consumed(response)
    if len(response) != 8:
        raise ValueError("Identity reply length is not 8")
    if response[0] == 0x80:
        if response[1:4] != struct.pack("<HB", index, subindex):
            raise ValueError("SDO abort belongs to another object")
        raise SdoAbortedError(int.from_bytes(response[4:], "little"))
    return response

def upload_text(client, index, subindex=0):
    if (index, subindex) not in TEXT_OBJECTS:
        raise ValueError("Not a supported optional identity string")
    bus = client.session.network.bus
    try:
        response = request_identity(client, struct.pack("<BHB4x", 0x40, index, subindex), index, subindex)
        if len(response) != 8 or response[1:4] != struct.pack("<HB", index, subindex):
            raise ValueError("Identity upload index or length mismatch")
        cs = response[0]
        if cs in (0x43, 0x47, 0x4B, 0x4F):
            return bytes(response[4:4+4-((cs >> 2) & 3)])
        if cs not in (0x40, 0x41):
            raise ValueError("Unsupported identity upload response")
        size = int.from_bytes(response[4:], "little") if cs == 0x41 else None
        if size is not None and not 0 <= size <= MAX_BYTES:
            raise ValueError("Identity exceeds 128-byte limit")
        collected, toggle = bytearray(), 0
        for _ in range(19):
            response = request_identity(client, bytes([0x60 | (toggle << 4), 0, 0, 0, 0, 0, 0, 0]), index, subindex)
            if len(response) != 8 or response[0] & 0xE0 or (response[0] >> 4) & 1 != toggle:
                raise ValueError("Invalid identity segment command, toggle or length")
            last, unused = bool(response[0] & 1), (response[0] >> 1) & 7
            if not last and unused:
                raise ValueError("Non-final segment has unused bytes")
            collected.extend(response[1:8-unused])
            if len(collected) > MAX_BYTES or (size is not None and len(collected) > size):
                raise ValueError("Identity exceeds declared or bounded size")
            if last:
                if size is not None and len(collected) != size:
                    raise ValueError("Identity length differs from declared size")
                return bytes(collected)
            toggle ^= 1
        raise ValueError("Identity upload did not finish within 19 segments")
    finally:
        finish = getattr(bus, "finish_identity_upload", None)
        if callable(finish):
            finish(client.node_id)

def firmware_details(text):
    result = {"raw": text, "decoded": False, "full_model_read_gate": None}
    if not isinstance(text, str) or len(text) != 9 or not text.isascii() or not text.isdecimal():
        return result
    if text[0] not in "15" or text[-1] not in "01":
        return result
    try:
        date = datetime(2020+int(text[1]), int(text[2:4]), int(text[4:6]), int(text[6:8]))
    except ValueError:
        return result
    result.update(decoded=True, build_time=date.isoformat(timespec="hours"),
                  protocol="CANopen" if text[-1] == "1" else "EtherCAT",
                  full_model_read_gate=date >= datetime(2025, 6, 17, 15),
                  source="eRob User Manual V3.44 Fig. 19-1; eRunner Ver1.7 p. 50")
    return result

def read_optional_identity(session, node_id):
    values, reads, continue_reads = {}, [], True
    with session.focus(node_id):
        for key, index in (("device_name", 0x1008), ("hardware_version", 0x1009), ("firmware_version", 0x100A)):
            row = {"field": key, "index": f"0x{index:04X}:0"}
            if not continue_reads:
                reads.append({**row, "status": "not_attempted", "reason": "previous_optional_read_failed"})
                continue
            try:
                raw = session.node.sdo.upload(index, 0)
                text = raw.rstrip(b"\0").decode("ascii")
                if not text or any(ord(char) < 32 or ord(char) > 126 for char in text):
                    raise ValueError("Empty or non-printable identity text")
                values[key] = text
                reads.append({**row, "status": "read", "value": text, "raw_hex": raw.hex()})
            except SdoAbortedError as exc:
                reads.append({**row, "status": "unsupported" if exc.code in (0x06020000, 0x06090011)
                              else "aborted", "abort_code": f"0x{exc.code:08X}", "error": str(exc)})
            except Exception as exc:
                reads.append({**row, "status": "failed", "error": f"{type(exc).__name__}: {exc}"})
                continue_reads = False
    details = firmware_details(values.get("firmware_version"))
    note = ("Full joint model has not been read yet; DeviceName and ProductCode do not substitute for the full model. "
            "This entry did not perform vendor 0x0232 reads, nor did it fill from EDS defaults or external labels.")
    if details["full_model_read_gate"] is False:
        note += " This drive's firmware predates the manual's 0x0232 model-info read support date (2025-06-17 15:00)."
    return {**values, "optional_identity_reads": reads,
            "optional_identity_complete": all(r["status"] == "read" for r in reads),
            "firmware_details": details, "full_joint_model": None, "model_note": note}
