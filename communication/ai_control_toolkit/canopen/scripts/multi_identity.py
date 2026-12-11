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
              "limitations": ["无回显索引或事务号，不能绝对识别任意迟到帧",
                              "未自动证明安静的同号设备、高节点或其他主站不存在"]}
    active = {"node": None}
    subscriptions = []
    network = session.network
    try:
        if not isolated_low_id_bus:
            raise ValueError("完整身份读取须明确完整隔离总线清单；不能把软件选择子集当作物理数量")
        validate_bus_scope(ids)
        if any(not row.get("identified") or not row.get("optional_identity_complete") for row in nodes):
            raise ValueError("所有声明节点必须先完成标准身份读取")
        # Check enabled PDOs of all declared nodes before the first vendor frame.
        reserved = {base + n for n in ids for base in (0x640, 0x5C0)}
        for node_id in ids:
            with session.focus(node_id):
                for base in (0x1400, 0x1800):
                    for slot in range(4):
                        ref = f"0x{base + slot:04X}:1"
                        value = session.read(ref)
                        if isinstance(value, bool) or not isinstance(value, int) or not 0 <= value <= 0xFFFFFFFF:
                            raise ValueError(f"节点{node_id}的{ref}未返回有效COB-ID")
                        conflict = not value & 0x80000000 and (value & 0x1FFFFFFF) in reserved
                        result["pdo_channel_checks"].append({"can_id": node_id, "object": ref,
                                                              "raw_value": value, "conflict": conflict})
                        if conflict:
                            raise ValueError(f"节点{node_id}的{ref}与厂家查询通道冲突")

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
                raise ValueError("厂家请求窗口以外或非当前节点的回复通道出现数据，停止整个批次")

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
                                  reason="不同顺序的第二遍字段核对失败")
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
                raise ValueError(f"节点{node_id}完整身份读取未完成：{vendor.get('reason')}")
            serial = vendor["serial_number"]
            if serial in serials:
                row["identity_complete"] = serials[serial]["identity_complete"] = False
                raise ValueError(f"声明的不同节点读出重复序列号：{serial}")
            serials[serial] = row
            guard()
        result["ok"] = len(result["nodes"]) == len(ids)
    except KeyboardInterrupt:
        result.update(cancelled=True, error="完整身份批次被中断")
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
            result.setdefault("error", "厂家请求窗口以外出现回复，批次归属不能确认")
            for row in result["nodes"]:
                row.update(identity_complete=False, invalidation_reason="本批观察到非请求回复，保留证据但不采用完整身份")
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
                    model_note="本次逐轴厂家读取；未完成节点不填充" if complete else batch.get("error"))
    for row in identity_result["mapping"]:
        node = next(node for node in identity_result["nodes"] if node["can_id"] == row["can_id"])
        row.update({key: node[key] for key in ("identity_complete", "acquisition_id", "full_joint_model",
                                              "serial_number", "load_encoder_counts_per_rev")})
    identity_result["full_identity_count"] = sum(row["identity_complete"] for row in identity_result["nodes"])
    identity_result["model_note"] = "完整型号、序列号和LoadEncRes按节点列出；顶层不代表某一轴"
    if not batch["ok"]:
        identity_result["error"] = batch.get("error", "完整身份批次失败")
    return identity_result
