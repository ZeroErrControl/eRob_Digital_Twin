"""Bounded legacy eTuner identity reads within an explicitly isolated bus scope.

The vendor COB-IDs overlap CANopen node IDs offset by 64. This path therefore
requires a known single joint or a validated low-ID bus scope. The 1..63 limit
belongs to this legacy protocol, not CANopen's standard 1..127 node-ID range.
"""
from queue import Queue, Empty
import time
from uuid import uuid4

from identity_info import request_identity
from legacy_identity_decoder import decode_identity

ZEROERR_VENDOR = 0x5A65726F
QUERIES = (
    ("zeIdentity[3]", "00010003"), ("zeIdentity[4]", "00010004"),
    ("IDsave[2]", "002a0002"),
    *((f"ModuleVersion[{i}]", f"020800{i:02x}") for i in (2, 3, 4, 5)),
    *((f"CustomArray[{i}]", f"020100{i:02x}") for i in (1, 2, 5, 6, 7, 8, 9)),
    ("ContCL", "0033"), ("PeakCL", "0034"),
    ("PolePrs", "0036"), ("EncRes", "0038"), ("LoadEncRes", "0082"),
    ("UseLoadMultiT", "0113"), ("GearRatio", "0116"), ("MaxTorque", "0129"),
)
PAYLOADS = tuple(bytes.fromhex(payload) for _, payload in QUERIES)


def parse_reply(raw):
    if raw == b"\x80":
        return {"status": "unsupported_or_error", "raw_hex": raw.hex()}
    if len(raw) != 5 or raw[-1] != 0x3E:
        raise ValueError("厂家身份回复格式不符；停止本次读取，不重试")
    return {"status": "read", "value": int.from_bytes(raw[:4], "big"), "raw_hex": raw.hex()}


def validate_bus_scope(nodes):
    """Validate a caller-declared complete isolated bus inventory, not discover it."""
    ids = list(nodes)
    if (not ids or any(isinstance(n, bool) or not isinstance(n, int) or not 1 <= n <= 63 for n in ids)
            or len(set(ids)) != len(ids)):
        raise ValueError("旧厂家身份协议的隔离总线清单须为不重复的1..63节点；CANopen标准节点范围仍为1..127")
    return ids


def read_vendor_identity(session, node_id, identity, single_joint=False, *,
                         isolated_nodes=None, require_scale=False, guard=None, query_order=None,
                         on_window=None):
    result = {"ok": False, "read_only": True, "transaction_id": uuid4().hex,
              "ok_scope": "model_serial_and_scale" if require_scale else "legacy_model_and_serial",
              "identity_complete": False, "identity_fields_complete": False, "identity_decoded": False,
              "scale_read": False, "rows": [], "full_joint_model": None,
              "serial_number": None, "can_id": node_id, "frames": [],
              "source": "eTuner V13.80 main table, CustomArray 0x0201",
              "correlation": "addressed_serial_query_without_echoed_index",
              "correlation_limit": "回复不回显对象或事务号；静默边界不能绝对识别任意迟到帧"}
    taint = getattr(session, "_vendor_identity_taint", {})
    if node_id in taint:
        result.update(reason="本连接此前身份事务失败或受污染，拒绝在同连接自动重采",
                      reason_code="connection_tainted", prior_failure=taint[node_id])
        return result
    scoped = False
    if isolated_nodes is not None:
        try:
            scoped = node_id in validate_bus_scope(isolated_nodes)
        except (ValueError, TypeError) as exc:
            result["reason"] = str(exc)
            return result
    if ((not single_joint and not scoped) or isinstance(node_id, bool)
            or not isinstance(node_id, int) or not 1 <= node_id <= 63):
        result["reason"] = "厂家路径须确认单关节或完整隔离总线清单，兼容节点范围1..63"
        return result
    if identity.get("hardware_version") != "1005":
        result["reason"] = "本路径当前只核对了1005硬件命令表；其他版本保留标准读取结果"
        return result
    if not identity.get("optional_identity_complete"):
        result["reason"] = "前序标准身份读取未完整完成，不继续厂家查询"
        return result
    queries = tuple(QUERIES if query_order is None else query_order)
    if len(queries) != len(QUERIES) or set(queries) != set(QUERIES):
        result["reason"] = "厂家查询只接受完整白名单的排列"
        return result
    try:
        if guard:
            guard()
        with session.focus(node_id):
            raw = request_identity(session.node.sdo, b"\x40\x18\x10\x01\0\0\0\0", 0x1018, 1)
            if (raw[0] not in (0x42, 0x43) or raw[1:4] != b"\x18\x10\x01"
                    or int.from_bytes(raw[4:], "little") != ZEROERR_VENDOR):
                raise ValueError("设备厂商身份不匹配")
        if guard:
            guard()
    except KeyboardInterrupt:
        result.update(cancelled=True, reason="标准厂商锚点读取被中断")
        return result
    except Exception as exc:
        result["reason"] = f"{type(exc).__name__}: {exc}"
        return result
    network, replies = session.network, Queue()
    reply_id, request_id = 0x5C0 + node_id, 0x640 + node_id

    def receive(can_id, data, timestamp):
        packet = {"can_id": can_id, "data": bytes(data), "bus_timestamp": timestamp,
                  "received_monotonic_s": time.perf_counter()}
        result["frames"].append({"direction": "rx", "can_id": can_id, "raw_hex": bytes(data).hex(),
                                  "bus_timestamp": timestamp,
                                  "monotonic_s": packet["received_monotonic_s"]})
        replies.put(packet)

    bus = network.bus
    begin, finish = getattr(bus, "begin_vendor_identity", None), getattr(bus, "finish_vendor_identity", None)
    network.subscribe(reply_id, receive)
    values = {}
    owns_window = False
    try:
        if on_window:
            on_window(node_id)
        if guard:
            guard()
        if callable(begin):
            if query_order is None:
                begin(node_id)
            else:
                begin(node_id, payloads=tuple(bytes.fromhex(payload) for _, payload in queries))
            owns_window = True
        for name, payload in queries:
            # Responses have no echoed index: require a quiet boundary, one request
            # at a time, exact format, and stop the batch after any timeout.
            if guard:
                guard()
            try:
                replies.get(timeout=0.1)
            except Empty:
                pass
            else:
                raise ValueError("厂家回复通道出现非请求数据，停止读取")
            sent_at = time.perf_counter()
            result["frames"].append({"direction": "tx_attempt", "can_id": request_id,
                                      "name": name, "raw_hex": payload, "monotonic_s": sent_at})
            network.send_message(request_id, bytes.fromhex(payload))
            try:
                packet = replies.get(timeout=max(0.1, session.args.timeout))
            except Empty as exc:
                raise TimeoutError("厂家身份读取超时，已停止，不发送后续请求") from exc
            if guard:
                guard()
            if packet["can_id"] != reply_id or packet["received_monotonic_s"] < sent_at:
                raise ValueError("厂家回复地址或本机接收边界不符")
            row = {"name": name, "request_can_id": request_id, "reply_can_id": packet["can_id"],
                   "request_hex": payload, "sent_monotonic_s": sent_at,
                   "received_monotonic_s": packet["received_monotonic_s"], **parse_reply(packet["data"])}
            result["rows"].append(row)
            if row["status"] == "read":
                values[name] = row["value"]
                if name in ("ContCL", "PeakCL", "PolePrs", "EncRes", "LoadEncRes", "UseLoadMultiT", "GearRatio", "MaxTorque"):
                    result.setdefault("vendor_parameters", {})[name] = row["value"]
                if name == "LoadEncRes" and row["value"] > 0:
                    result.update(scale_read=True, load_encoder_counts_per_rev=row["value"])
            if require_scale and name in ("CustomArray[1]", "CustomArray[2]", "CustomArray[5]") and (
                    row["status"] != "read" or row["value"] == 0):
                raise ValueError(f"完整身份必要字段{name}不可用，停止批次")
            if require_scale and name == "LoadEncRes" and (
                    row["status"] != "read" or not 0 < row["value"] <= 0xFFFFFFFF):
                raise ValueError("本节点LoadEncRes未读得有效正整数，停止完整身份批次")
            if name in ("zeIdentity[3]", "zeIdentity[4]"):
                if row["status"] != "read":
                    result["reason_code"] = "anchor_unavailable"
                    raise ValueError("厂家硬件/固件锚点未能读取；不是已读值不匹配")
                expected = identity.get("hardware_version" if name.endswith("[3]") else "firmware_version")
                if str(row.get("value")) != expected:
                    result["reason_code"] = "anchor_mismatch"
                    raise ValueError("厂家身份字段与本节点的标准CANopen身份不一致")
        try:
            replies.get(timeout=0.1)
        except Empty:
            pass
        else:
            raise ValueError("最后一项读取后有额外回复，不采用本次解码结果")
        if guard:
            guard()
        decoded = decode_identity({i: values.get(f"CustomArray[{i}]") for i in (1, 2, 5, 6, 7, 8, 9)},
                                  legacy_idsave=values.get("IDsave[2]"),
                                  legacy_module_version=[values.get(f"ModuleVersion[{i}]") for i in (2, 3, 4, 5)])
        complete = bool(decoded["model"]["value"] and decoded["serial_number"]["value"])
        scale = values.get("LoadEncRes")
        scale_read = isinstance(scale, int) and not isinstance(scale, bool) and 0 < scale <= 0xFFFFFFFF
        result.update(ok=complete and (scale_read or not require_scale), decoded=decoded, identity_decoded=complete,
                      identity_fields_complete=complete and scale_read,
                      scale_read=scale_read, load_encoder_counts_per_rev=scale if scale_read else None,
                      query_sequence_complete=True, all_queries_read=all(row["status"] == "read" for row in result["rows"]),
                      full_joint_model=decoded["model"]["value"],
                      serial_number=decoded["serial_number"]["value"],
                      vendor_parameters={name: values[name] for name in
                                         ("ContCL", "PeakCL", "PolePrs", "EncRes", "LoadEncRes",
                                          "UseLoadMultiT", "GearRatio", "MaxTorque") if name in values})
        if not complete:
            result["reason"] = "已完成查询，但型号或序列号字段不足，未解码为完整身份"
        elif require_scale and not scale_read:
            result["reason"] = "型号和序列号已读得，但本节点LoadEncRes未读得有效正整数"
    except KeyboardInterrupt:
        result.update(cancelled=True, reason="厂家身份读取被中断，未发送后续请求")
    except Exception as exc:
        result["reason"] = f"{type(exc).__name__}: {exc}"
    finally:
        try:
            if owns_window and callable(finish):
                finish()
        except Exception as exc:
            result.update(ok=False, cleanup_error=f"{type(exc).__name__}: {exc}",
                          reason="厂家查询窗口关闭失败")
        finally:
            if on_window:
                on_window(None)
            try:
                network.unsubscribe(reply_id, receive)
            except Exception as exc:
                result.update(ok=False, unsubscribe_error=f"{type(exc).__name__}: {exc}",
                              reason="厂家回复订阅清理失败")
        if not result["ok"]:
            result["identity_complete"] = False
            result.setdefault("reason_code", "transaction_failed")
            if result["frames"]:
                taint[node_id] = result["transaction_id"]
                session._vendor_identity_taint = taint
    return result
