"""Revalidate an exported full identity record in the current motion connection."""
import hashlib
import json
from pathlib import Path
from types import SimpleNamespace

from vendor_identity import validate_bus_scope

FINGERPRINT_FIELDS = ("vendor_id", "product_code", "revision_number", "hardware_version",
                      "firmware_version", "full_joint_model", "serial_number", "load_encoder_counts_per_rev")


def fingerprints(record):
    if not record.get("ok") or not record.get("full_identity", {}).get("ok"):
        raise ValueError("Identity record did not succeed completely and cannot be used for motion scale binding")
    ids = validate_bus_scope(record.get("can_ids", []))
    rows = record.get("nodes", [])
    if len(rows) != len(ids) or {row.get("can_id") for row in rows} != set(ids):
        raise ValueError("Identity record node list is incomplete or contains duplicates")
    values = {}
    for row in rows:
        if (row.get("identity_complete") is not True or
                any(row.get(field) is None for field in FINGERPRINT_FIELDS) or
                type(row.get("load_encoder_counts_per_rev")) is not int or row["load_encoder_counts_per_rev"] <= 0):
            raise ValueError("Identity record is missing complete model, serial number, standard identity, or positive integer per-axis scale")
        values[row["can_id"]] = tuple(row[field] for field in FINGERPRINT_FIELDS)
    if len({row["serial_number"] for row in rows}) != len(ids):
        raise ValueError("Duplicate serial numbers in identity record")
    if not record["full_identity"].get("acquisition_id"):
        raise ValueError("Identity record is missing acquisition_id")
    return ids, values


def ensure_identity_binding(session, args, motion_ids):
    """No record means legacy raw-count operation; it does not authorize a scale.

    An exported record is evidence, not a cache trusted on another connection.
    The complete declared bus is read again, with no writes, before motion.
    """
    path = getattr(args, "identity_record", None)
    if not path:
        return None
    if not getattr(args, "isolated_identity_bus", False):
        raise ValueError("Identity binding requires confirming that the current connection is still the complete exclusive isolated bus from that record")
    raw = Path(path).read_bytes()
    source = json.loads(raw)
    ids, expected = fingerprints(source)
    if not set(motion_ids).issubset(ids):
        raise ValueError("Motion nodes are not within the full identity record")
    if getattr(session, "_vendor_identity_taint", {}):
        raise ValueError("Current connection has a tainted identity transaction; scale binding is not allowed")
    digest = hashlib.sha256(raw).hexdigest()
    binding = getattr(session, "identity_binding", None)
    if binding and binding.get("ok") is True and binding["source_sha256"] == digest:
        return binding
    import motion_jobs
    fresh = motion_jobs.identity(session, ids, SimpleNamespace(expect_count=len(ids), labels=None,
        full_identity=True, isolated_low_id_bus=True, observe_seconds=0, interval_ms=100))
    binding = {"ok": False, "source_sha256": digest,
               "source_acquisition_id": source["full_identity"]["acquisition_id"],
               "current_acquisition_id": fresh.get("full_identity", {}).get("acquisition_id"),
               "fresh_identity": fresh, "can_ids": ids}
    session.identity_binding = binding  # retain failure evidence for the caller
    _, actual = fingerprints(fresh)
    if actual != expected or bool(source.get("simulated")) != bool(fresh.get("simulated")):
        raise ValueError("Current connection identity/serial/LoadEncRes does not match the source record; motion refused")
    binding["ok"] = True
    return binding
