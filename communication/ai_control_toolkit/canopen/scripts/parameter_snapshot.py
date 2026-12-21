"""Read the public EDS parameter inventory using uploads only.

No default values from the EDS are used as device values. A timeout or
uncorrelated reply stops the batch; an explicit device abort is recorded.
"""
from collections import Counter
from datetime import datetime
from pathlib import Path
import struct
import time

import canopen
from canopen.sdo.exceptions import SdoAbortedError
from identity_info import request_identity, read_optional_identity

_LOCAL_EDS = Path(__file__).resolve().parents[1] / "references/eds/ZeroErr Driver_V1.5.eds"
EDS = _LOCAL_EDS if _LOCAL_EDS.is_file() else Path(__file__).resolve().parents[3] / "reference/ZeroErr Driver_V1.5.eds"
READ_ACCESS = frozenset(("ro", "rw", "rww", "const"))
INTEGER_TYPES = frozenset((2, 3, 4, 5, 6, 7))


def catalog():
    od = canopen.import_od(str(EDS))
    result = []
    for entry in od.values():
        for obj in ([entry] if hasattr(entry, "data_type") else entry.values()):
            if obj.index >= 0x1000 and obj.access_type in READ_ACCESS and obj.data_type in INTEGER_TYPES:
                result.append(obj)
    return sorted(result, key=lambda obj: (obj.index, obj.subindex))


def readable_addresses():
    return frozenset((obj.index, obj.subindex) for obj in catalog())


def read_scalar(client, obj):
    """Return only a correlated, correctly sized expedited upload."""
    reply = request_identity(client, struct.pack("<BHB4x", 0x40, obj.index, obj.subindex),
                             obj.index, obj.subindex)
    if reply[1:4] != struct.pack("<HB", obj.index, obj.subindex):
        raise ValueError("Parameter upload belongs to another object")
    if reply[0] not in (0x42, 0x43, 0x47, 0x4B, 0x4F):
        raise ValueError("Expected an expedited scalar upload")
    size = len(obj) // 8 if reply[0] == 0x42 else 4 - ((reply[0] >> 2) & 3)
    raw = bytes(reply[4:4+size])
    if len(raw) * 8 != len(obj):
        return {"status": "type_mismatch", "raw_hex": raw.hex(),
                "expected_bytes": len(obj) // 8, "actual_bytes": len(raw)}
    return {"status": "read", "raw_hex": raw.hex(), "value": obj.decode_raw(raw),
            "size_source": "EDS" if reply[0] == 0x42 else "device"}


def readiness(rows):
    values = {(int(row["index"], 16), row["subindex"]): row["value"]
              for row in rows if row["status"] == "read"}
    status, error = values.get((0x6041, 0)), values.get((0x603F, 0))
    register = values.get((0x1001, 0))
    reasons = []
    if status is None or error is None or register is None:
        reasons.append("Statusword, ErrorCode, or ErrorRegister was not read completely")
    if error:
        reasons.append(f"ErrorCode is 0x{error:04X}; troubleshoot per manual first")
    if register:
        reasons.append(f"ErrorRegister is 0x{register:02X}; troubleshoot per manual first")
    if status is not None and status & 8:
        reasons.append("Statusword fault bit is set")
    return {"assessment": "blocked" if reasons else "not_motion_verified",
            "statusword": status, "error_code": error, "error_register": register,
            "operation_enabled": None if status is None else (status & 0x6F) == 0x27,
            "reasons": reasons, "motion_tested": False,
            "note": "This command performs reads only; no active fault does not mean motion is verified."}


def snapshot(session, node_id, progress=None, single_joint=False):
    started = datetime.now().astimezone().isoformat()
    rows, stopped = [], None
    with session.focus(node_id):
        for obj in catalog():
            row = {"index": f"0x{obj.index:04X}", "subindex": obj.subindex,
                   "name": obj.name, "access": obj.access_type, "data_type": obj.data_type}
            if stopped:
                row.update(status="not_attempted", reason="previous_transport_or_protocol_error")
            else:
                try:
                    row.update(read_scalar(session.node.sdo, obj))
                except SdoAbortedError as exc:
                    row.update(status="unsupported" if exc.code in (0x06020000, 0x06090011)
                               else "aborted", abort_code=f"0x{exc.code:08X}", error=str(exc))
                except Exception as exc:
                    stopped = f"{type(exc).__name__}: {exc}"
                    row.update(status="failed", error=stopped)
                # Keep this inventory acquisition slow and predictable.
                time.sleep(0.01)
            rows.append(row)
            if progress is not None:
                progress(row)
    identity = (read_optional_identity(session, node_id) if not stopped else
                {"full_joint_model": None, "model_note": "Communication error during parameter read; identity read skipped"})
    if any(row["status"] in ("failed", "not_attempted") for row in identity.get("optional_identity_reads", [])):
        stopped = "standard_identity_read_failed"
    if not stopped and single_joint:
        from vendor_identity import read_vendor_identity
        vendor = read_vendor_identity(session, node_id, identity, single_joint=True)
        identity["vendor_identity"] = vendor
        if vendor.get("identity_decoded"):
            identity["full_joint_model"] = vendor.get("full_joint_model")
            identity["serial_number"] = vendor.get("serial_number")
            identity["model_note"] = "Read via legacy eTuner 0x0201 and decoded using vendor rules; not filled from nameplate or historical values."
        else:
            identity["model_note"] = vendor.get("reason", "Vendor identity was not completely read or decoded")
    counts = dict(Counter(row["status"] for row in rows))
    return {"ok": not stopped, "ok_scope": "parameter_acquisition", "identity_complete": False,
            "can_id": node_id, "read_only": True,
            "started_at": started, "finished_at": datetime.now().astimezone().isoformat(),
            "source": EDS.name, "coverage": counts, "inventory_total": len(rows),
            "all_documented_parameters_read": counts.get("read", 0) == len(rows),
            "stopped_reason": stopped, "identity": identity, "parameters": rows,
            "control_readiness": readiness(rows),
            "scope_note": "Scope is readable integer objects in the bundled official EDS; does not represent all internal vendor parameters."}
