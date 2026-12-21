"""Full identity acquisition for an explicitly declared, isolated low-ID CAN bus.

No discovery, NMT, parameter write, retry, or transport creation occurs here.
The caller must have accounted for every physical participant, custom COB-ID,
and other master. A finite observation cannot prove absence of a silent device.
"""
from datetime import datetime
import time
from uuid import uuid4

from vendor_identity import QUERIES, read_vendor_identity, validate_bus_scope

# Start each independent pass with the known hardware/firmware anchors. Reverse
# all remaining fields, so adjacent-field stale replies face a different order.
VERIFICATION_QUERIES = QUERIES[:2] + tuple(reversed(QUERIES[2:]))


def read_full_identities(session, nodes, *, isolated_low_id_bus=False):
    ids = [row["can_id"] for row in nodes]
    acquisition_id = uuid4().hex
    result = {"ok": False, "read_only": True, "acquisition_id": acquisition_id,
              "started_at": datetime.now().astimezone().isoformat(), "nodes": [],
              "declared_bus_ids": ids, "pdo_channel_checks": [], "observed_frames": [], "unexpected_frames": [],
              "scope_basis": "caller_declared_complete_isolated_bus_not_automatic_physical_count",
              "limitations": ["No echoed index or transaction ID; arbitrary late frames cannot be distinguished with certainty",
                              "Does not automatically prove the absence of silent duplicate-ID devices, high-ID nodes, or other masters"]}
    active = {"node": None}
    subscriptions = []
    network = session.network
    try:
        if not isolated_low_id_bus:
            raise ValueError("Full identity acquisition requires an explicit complete isolated bus list; do not treat a software-selected subset as the physical bus population")
        validate_bus_scope(ids)
        if any(not row.get("identified") or not row.get("optional_identity_complete") for row in nodes):
            raise ValueError("All declared nodes must complete standard identity reads first")
        # Check enabled PDOs of all declared nodes before the first vendor frame.
        reserved = {base + n for n in ids for base in (0x640, 0x5C0)}
        for node_id in ids:
            with session.focus(node_id):
                for base in (0x1400, 0x1800):
                    for slot in range(4):
                        ref = f"0x{base + slot:04X}:1"
                        value = session.read(ref)
                        if isinstance(value, bool) or not isinstance(value, int) or not 0 <= value <= 0xFFFFFFFF:
                            raise ValueError(f"Node {node_id} {ref} did not return a valid COB-ID")
                        conflict = not value & 0x80000000 and (value & 0x1FFFFFFF) in reserved
                        result["pdo_channel_checks"].append({"can_id": node_id, "object": ref,
                                                              "raw_value": value, "conflict": conflict})
                        if conflict:
                            raise ValueError(f"Node {node_id} {ref} conflicts with vendor query channels")

        def watch(can_id, data, timestamp):
            row = {"can_id": can_id, "raw_hex": bytes(data).hex(), "bus_timestamp": timestamp,
                   "monotonic_s": time.perf_counter(), "active_vendor_node": active["node"]}
            result["observed_frames"].append(row)
            if active["node"] is None or can_id != 0x5C0 + active["node"]:
                result["unexpected_frames"].append(row)

        def set_window(node_id):
            active["node"] = node_id

        def guard():
            if result["unexpected_frames"]:
                raise ValueError("Data appeared on a reply channel outside the vendor request window or from a non-active node; stopping entire batch")

        for node_id in ids:
            can_id = 0x5C0 + node_id
            network.subscribe(can_id, watch)
            subscriptions.append(can_id)
        serials = {}
        for node in nodes:
            guard()
            node_id = node["can_id"]
            vendor = read_vendor_identity(session, node_id, node, isolated_nodes=ids,
                                           require_scale=True, guard=guard, on_window=set_window)
            verification = None
            if vendor["ok"]:
                verification = read_vendor_identity(session, node_id, node, isolated_nodes=ids,
                                                      require_scale=True, guard=guard,
                                                      query_order=VERIFICATION_QUERIES, on_window=set_window)
                first = {row["name"]: (row["status"], row.get("value")) for row in vendor["rows"]}
                second = {row["name"]: (row["status"], row.get("value")) for row in verification["rows"]}
                consistent = verification["ok"] and first == second
                vendor["cross_order_consistent"] = bool(consistent)
                vendor["identity_complete"] = bool(consistent)
                if not consistent:
                    vendor.update(ok=False, identity_complete=False, reason_code="cross_order_mismatch",
                                  reason="Second-pass cross-order field verification failed")
                    taint = getattr(session, "_vendor_identity_taint", {})
                    taint[node_id] = acquisition_id
                    session._vendor_identity_taint = taint
            active["node"] = None
            row = {"can_id": node_id, "acquisition_id": acquisition_id,
                   "completed_at": datetime.now().astimezone().isoformat(),
                   "identity_complete": bool(vendor["ok"]), "vendor_identity": vendor,
                   "verification": verification}
            result["nodes"].append(row)
            if vendor.get("cancelled") or (verification or {}).get("cancelled"):
                result["cancelled"] = True
            if not vendor["ok"]:
                raise ValueError(f"Full identity read incomplete for node {node_id}: {vendor.get('reason')}")
            serial = vendor["serial_number"]
            if serial in serials:
                row["identity_complete"] = serials[serial]["identity_complete"] = False
                raise ValueError(f"Duplicate serial number read from different declared nodes: {serial}")
            serials[serial] = row
            guard()
        result["ok"] = len(result["nodes"]) == len(ids)
    except KeyboardInterrupt:
        result.update(cancelled=True, error="Full identity batch interrupted")
    except Exception as exc:
        result["error"] = f"{type(exc).__name__}: {exc}"
    finally:
        active["node"] = None
        for can_id in subscriptions:
            try:
                network.unsubscribe(can_id, watch)
            except Exception as exc:
                result["ok"] = False
                result.setdefault("cleanup_errors", []).append(f"0x{can_id:X}: {type(exc).__name__}: {exc}")
        if result["unexpected_frames"]:
            result["ok"] = False
            result.setdefault("error", "Reply appeared outside vendor request window; batch attribution cannot be confirmed")
            for row in result["nodes"]:
                row.update(identity_complete=False, invalidation_reason="Unsolicited reply observed in this batch; evidence retained but full identity not adopted")
                row["vendor_identity"].update(ok=False, identity_complete=False)
            session._vendor_identity_taint = dict.fromkeys(ids, acquisition_id)
        attempted = {row["can_id"] for row in result["nodes"]}
        result["not_attempted_ids"] = [node_id for node_id in ids if node_id not in attempted]
        result["finished_at"] = datetime.now().astimezone().isoformat()
    return result


def merge_full_identities(identity_result, batch):
    """Attach values only to their own current acquisition record; no shared value cache."""
    identity_result["standard_identity_ok"] = identity_result["ok"]
    identity_result["ok_scope"] = "standard_identity_count_and_full_per_node_identity"
    identity_result["full_identity"] = batch
    identity_result["ok"] = bool(identity_result["ok"] and batch["ok"])
    by_id = {row["can_id"]: row for row in batch["nodes"]}
    for node in identity_result["nodes"]:
        row = by_id.get(node["can_id"])
        vendor = row["vendor_identity"] if row else {}
        complete = bool(row and row["identity_complete"])
        node.update(identity_complete=complete, acquisition_id=batch["acquisition_id"],
                    vendor_identity=vendor or None,
                    full_joint_model=vendor.get("full_joint_model") if complete else None,
                    serial_number=vendor.get("serial_number") if complete else None,
                    load_encoder_counts_per_rev=vendor.get("load_encoder_counts_per_rev") if complete else None,
                    model_note="Per-axis vendor read in this acquisition; incomplete nodes left unset" if complete else batch.get("error"))
    for row in identity_result["mapping"]:
        node = next(node for node in identity_result["nodes"] if node["can_id"] == row["can_id"])
        row.update({key: node[key] for key in ("identity_complete", "acquisition_id", "full_joint_model",
                                              "serial_number", "load_encoder_counts_per_rev")})
    identity_result["full_identity_count"] = sum(row["identity_complete"] for row in identity_result["nodes"])
    identity_result["model_note"] = "Full model, serial number, and LoadEncRes are listed per node; top-level fields do not represent any single axis"
    if not batch["ok"]:
        identity_result["error"] = batch.get("error", "Full identity batch failed")
    return identity_result
