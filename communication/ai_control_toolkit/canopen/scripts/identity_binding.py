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
        raise ValueError("身份记录未完整成功，不能用于运动刻度绑定")
    ids = validate_bus_scope(record.get("can_ids", []))
    rows = record.get("nodes", [])
    if len(rows) != len(ids) or {row.get("can_id") for row in rows} != set(ids):
        raise ValueError("身份记录节点清单不完整或重复")
    values = {}
    for row in rows:
        if (row.get("identity_complete") is not True or
                any(row.get(field) is None for field in FINGERPRINT_FIELDS) or
                type(row.get("load_encoder_counts_per_rev")) is not int or row["load_encoder_counts_per_rev"] <= 0):
            raise ValueError("身份记录缺少完整型号、序列号、标准身份或本轴正整数刻度")
        values[row["can_id"]] = tuple(row[field] for field in FINGERPRINT_FIELDS)
    if len({row["serial_number"] for row in rows}) != len(ids):
        raise ValueError("身份记录序列号重复")
    if not record["full_identity"].get("acquisition_id"):
        raise ValueError("身份记录缺少acquisition_id")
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
        raise ValueError("身份绑定需确认当前连接仍为该记录的完整独占隔离总线")
    raw = Path(path).read_bytes()
    source = json.loads(raw)
    ids, expected = fingerprints(source)
    if not set(motion_ids).issubset(ids):
        raise ValueError("运动节点不在完整身份记录内")
    if getattr(session, "_vendor_identity_taint", {}):
        raise ValueError("当前连接有受污染的身份事务，不允许使用刻度绑定")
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
        raise ValueError("当前连接的身份/序列号/LoadEncRes与来源记录不一致，拒绝运动")
    binding["ok"] = True
    return binding
