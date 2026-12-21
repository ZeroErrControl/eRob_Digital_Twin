"""Full-identity regressions on a synchronous in-memory bus only.

Fixture values are fabricated. No constructor for CAN, sockets or hardware is
called. The stale reply test delivers an old EncRes value during LoadEncRes's
response window, the attribution failure exhibited by the frozen old reader.
"""
from collections import defaultdict, deque
from contextlib import contextmanager
from pathlib import Path
from queue import Empty
import sys
import threading
from types import SimpleNamespace
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import can
import vendor_identity as vi
import multi_identity as mi
import motion_jobs as jobs
import zeroerr_canopen as co
from gcan212_bus import GCan212Bus

IDS = [3, 4, 10, 11]
SCALES = {3: 131072, 4: 262144, 10: 524288, 11: 1048576}


class FastQueue:
    def __init__(self):
        self.items = deque()
    def put(self, item):
        self.items.append(item)
    def get(self, timeout=None):
        if not self.items:
            raise Empty
        return self.items.popleft()


def fixture(node):
    size, ratio = {3: (4, 3), 4: (2, 2), 10: (7, 3), 11: (7, 3)}[node]
    config = (size << 16) | (ratio << 12) | 0x51
    model = (1 << 24) | ((2 if node in (3, 4) else 1) << 20) | (2 << 16) | (1 << 12) | (2 << 8)
    model |= (2 << 4) | 4 if node == 3 else (1 << 4) | 2
    rows = {payload: 0 for payload in vi.PAYLOADS}
    named = dict(vi.QUERIES)
    for name, value in {"zeIdentity[3]": 1005, "zeIdentity[4]": 550403171,
                        "CustomArray[1]": 1000 + node, "CustomArray[2]": config,
                        "CustomArray[5]": model, "EncRes": 131072,
                        "LoadEncRes": SCALES[node]}.items():
        rows[bytes.fromhex(named[name])] = value
    return rows


class MemoryNetwork:
    def __init__(self, mode=None, affected=4):
        self.mode, self.affected = mode, affected
        self.sent, self.callbacks = [], defaultdict(list)
        self.bus = SimpleNamespace()
        self.answers = {node: fixture(node) for node in IDS}
        self.counts = defaultdict(int)
    def subscribe(self, cob, callback):
        self.callbacks[cob].append(callback)
    def unsubscribe(self, cob, callback):
        self.callbacks[cob].remove(callback)
        if not self.callbacks[cob]:
            self.callbacks.pop(cob)
    def emit(self, cob, data):
        for callback in tuple(self.callbacks[cob]):
            callback(cob, data, 123.0)
    def send_message(self, cob, payload):
        node = cob - 0x640
        self.sent.append((node, payload.hex()))
        self.counts[node, payload] += 1
        value = self.answers[node][payload]
        data = value.to_bytes(4, "big") + b"\x3e"
        if node == self.affected:
            if self.mode == "cross_node":
                self.emit(0x5C3, data)
            if payload == bytes.fromhex("0082"):
                if self.mode == "missing_load":
                    data = b"\x80"
                if self.mode == "zero_load":
                    data = bytes(4) + b"\x3e"
                if self.mode == "late_encres_once" and self.counts[node, payload] == 1:
                    data = (131072).to_bytes(4, "big") + b"\x3e"
                if self.mode == "timeout":
                    return
                if self.mode == "interrupt":
                    raise KeyboardInterrupt
            if payload == bytes.fromhex("02010001") and self.mode == "missing_serial":
                data = b"\x80"
        self.emit(0x5C0 + node, data)
        if node == self.affected and self.mode == "extra_reply":
            self.emit(0x5C0 + node, data)


class MemorySession:
    def __init__(self, **kwargs):
        self.network = MemoryNetwork(**kwargs)
        self.args = SimpleNamespace(timeout=.5)
        self.node = None
        self.reads, self.pdo_values = [], {}
    @contextmanager
    def focus(self, node_id):
        previous = self.node
        self.node = SimpleNamespace(id=node_id, sdo=object())
        try:
            yield self.node
        finally:
            self.node = previous
    def read(self, ref):
        self.reads.append((self.node.id, ref))
        return self.pdo_values.get((self.node.id, ref), 0x80000180 + self.node.id)


def identity_nodes():
    return [{"can_id": node, "identified": True, "hardware_version": "1005",
             "firmware_version": "550403171", "optional_identity_complete": True} for node in IDS]


class MultiIdentityTests(unittest.TestCase):
    def read_batch(self, session, nodes=None, **kwargs):
        with patch.object(vi, "Queue", FastQueue), patch.object(vi, "request_identity", return_value=
                b"\x43\x18\x10\x01" + vi.ZEROERR_VENDOR.to_bytes(4, "little")):
            return mi.read_full_identities(session, nodes or identity_nodes(), **kwargs)
    def test_four_nodes_per_node_model_serial_scale_and_two_orders(self):
        session = MemorySession()
        result = self.read_batch(session, isolated_low_id_bus=True)
        self.assertTrue(result["ok"], result.get("error"))
        self.assertEqual(len(session.reads), 32)
        self.assertEqual([r["can_id"] for r in result["nodes"]], IDS)
        expected_models = ["eRob110H100I-BHM-18CT", "eRob80H80I-BM-18CN",
                           "eRob70F100I-BM-18CN", "eRob70F100I-BM-18CN"]
        self.assertEqual([r["vendor_identity"]["full_joint_model"] for r in result["nodes"]], expected_models)
        for row in result["nodes"]:
            node = row["can_id"]
            vendor = row["vendor_identity"]
            self.assertEqual(vendor["load_encoder_counts_per_rev"], SCALES[node])
            self.assertTrue(vendor["serial_number"].endswith(str(1000 + node)))
            self.assertTrue(vendor["cross_order_consistent"])
            self.assertEqual(len(vendor["frames"]), 2 * len(vi.QUERIES))
            self.assertEqual([p for n, p in session.network.sent if n == node],
                             [p for _, p in vi.QUERIES] + [p for _, p in mi.VERIFICATION_QUERIES])
        self.assertEqual(session.network.callbacks, {})
    def test_scope_must_be_declared_before_any_sdo_or_vendor_frame(self):
        session = MemorySession()
        self.assertFalse(self.read_batch(session)["ok"])
        self.assertFalse(session.network.sent or session.reads)
    def test_scope_duplicate_high_or_missing_node_prevents_vendor_query(self):
        for ids in ([3, 3], [3, 67], [0], [128]):
            session = MemorySession()
            nodes = [{**identity_nodes()[0], "can_id": n} for n in ids]
            self.assertFalse(self.read_batch(session, nodes, isolated_low_id_bus=True)["ok"])
            self.assertFalse(session.network.sent or session.reads)
    def test_partial_standard_identity_prevents_vendor_query(self):
        session = MemorySession()
        nodes = identity_nodes()
        nodes[2]["optional_identity_complete"] = False
        self.assertFalse(self.read_batch(session, nodes, isolated_low_id_bus=True)["ok"])
        self.assertFalse(session.network.sent or session.reads)
    def test_enabled_pdo_on_vendor_channel_blocks_before_first_query(self):
        session = MemorySession()
        session.pdo_values[11, "0x1401:1"] = 0x643
        result = self.read_batch(session, isolated_low_id_bus=True)
        self.assertFalse(result["ok"])
        self.assertTrue(result["pdo_channel_checks"][-1]["conflict"])
        self.assertFalse(session.network.sent)
    def test_missing_or_zero_load_stops_and_never_promotes_full_identity(self):
        for mode in ("missing_load", "zero_load", "timeout", "interrupt"):
            session = MemorySession(mode=mode)
            result = self.read_batch(session, isolated_low_id_bus=True)
            self.assertFalse(result["ok"], mode)
            self.assertFalse(result["nodes"][-1]["identity_complete"])
            self.assertEqual(result["not_attempted_ids"], [10, 11])
            self.assertEqual(session.network.sent[-1], (4, "0082"))
            self.assertEqual(session.network.callbacks, {})
            self.assertTrue(result["nodes"][-1]["vendor_identity"]["frames"])
    def test_missing_serial_stops_at_required_field(self):
        session = MemorySession(mode="missing_serial")
        result = self.read_batch(session, isolated_low_id_bus=True)
        self.assertFalse(result["ok"])
        self.assertEqual(session.network.sent[-1], (4, "02010001"))
        self.assertEqual(result["not_attempted_ids"], [10, 11])
    def test_vendor_frame_during_second_standard_anchor_is_rejected_and_saved(self):
        session = MemorySession()
        anchors = []
        def anchor(*args):
            anchors.append(session.node.id)
            if len(anchors) == 2:
                session.network.emit(0x5C3, b"\x00\x02\x00\x00\x3e")
            return b"\x43\x18\x10\x01" + vi.ZEROERR_VENDOR.to_bytes(4, "little")
        with patch.object(vi, "Queue", FastQueue), patch.object(vi, "request_identity", side_effect=anchor):
            result = mi.read_full_identities(session, identity_nodes(), isolated_low_id_bus=True)
        self.assertFalse(result["ok"])
        self.assertEqual(len(session.network.sent), len(vi.QUERIES))
        self.assertEqual(result["unexpected_frames"][0]["raw_hex"], "000200003e")
        self.assertIsNone(result["unexpected_frames"][0]["active_vendor_node"])
        self.assertTrue(all(not row["identity_complete"] for row in result["nodes"]))
    def test_old_encres_in_load_window_is_detected_by_reverse_order(self):
        session = MemorySession(mode="late_encres_once")
        result = self.read_batch(session, isolated_low_id_bus=True)
        self.assertFalse(result["ok"])
        row = result["nodes"][-1]
        self.assertFalse(row["vendor_identity"]["cross_order_consistent"])
        self.assertEqual(row["vendor_identity"]["load_encoder_counts_per_rev"], 131072)
        self.assertEqual(row["verification"]["load_encoder_counts_per_rev"], 262144)
        self.assertEqual(result["not_attempted_ids"], [10, 11])
    def test_unexpected_other_node_reply_stops_whole_batch(self):
        session = MemorySession(mode="cross_node")
        result = self.read_batch(session, isolated_low_id_bus=True)
        self.assertFalse(result["ok"])
        self.assertEqual(result["unexpected_frames"][0]["can_id"], 0x5C3)
        self.assertEqual(session.network.sent[-1], (4, vi.QUERIES[0][1]))
    def test_extra_current_reply_fails_at_next_quiet_boundary(self):
        session = MemorySession(mode="extra_reply")
        result = self.read_batch(session, isolated_low_id_bus=True)
        self.assertFalse(result["ok"])
        self.assertEqual(session.network.sent[-1], (4, vi.QUERIES[0][1]))
    def test_duplicate_serial_marks_both_nodes_incomplete(self):
        session = MemorySession()
        session.network.answers[11][bytes.fromhex("02010001")] = 1010
        result = self.read_batch(session, isolated_low_id_bus=True)
        self.assertFalse(result["ok"])
        self.assertFalse(result["nodes"][-1]["identity_complete"])
        self.assertFalse(result["nodes"][-2]["identity_complete"])
    def test_timeout_taints_connection_and_no_late_reply_retry_is_sent(self):
        session = MemorySession(mode="timeout", affected=3)
        first = self.read_batch(session, isolated_low_id_bus=True)
        self.assertFalse(first["ok"])
        count = len(session.network.sent)
        session.network.mode = None
        second = self.read_batch(session, isolated_low_id_bus=True)
        self.assertFalse(second["ok"])
        self.assertEqual(second["nodes"][0]["vendor_identity"]["reason_code"], "connection_tainted")
        self.assertEqual(len(session.network.sent), count)
    def test_late_same_node_frame_at_second_pass_anchor_is_rejected(self):
        session = MemorySession()
        original = session.network.send_message
        def inject(cob, payload):
            node = cob - 0x640
            if node == 3 and payload == vi.PAYLOADS[0] and session.network.counts[node, payload] == 1:
                session.network.sent.append((node, payload.hex()))
                session.network.emit(0x5C3, (131072).to_bytes(4, "big") + b"\x3e")
            else:
                original(cob, payload)
        session.network.send_message = inject
        result = self.read_batch(session, isolated_low_id_bus=True)
        self.assertFalse(result["ok"])
        self.assertFalse(result["nodes"][0]["identity_complete"])
        self.assertEqual(len(session.network.sent), len(vi.QUERIES) + 1)
    def test_noncritical_field_difference_also_invalidates_transaction(self):
        session = MemorySession()
        original = session.network.send_message
        def inject(cob, payload):
            node = cob - 0x640
            if node == 3 and payload == bytes.fromhex("0033") and session.network.counts[node, payload] == 1:
                session.network.answers[node][payload] = 10
            original(cob, payload)
        session.network.send_message = inject
        result = self.read_batch(session, isolated_low_id_bus=True)
        self.assertFalse(result["ok"])
        self.assertFalse(result["nodes"][0]["vendor_identity"]["cross_order_consistent"])
    def test_merge_retains_partial_raw_but_no_false_fields(self):
        batch = self.read_batch(MemorySession(mode="late_encres_once"), isolated_low_id_bus=True)
        result = {"ok": True, "nodes": identity_nodes(), "mapping": [{"can_id": n} for n in IDS]}
        mi.merge_full_identities(result, batch)
        self.assertFalse(result["ok"])
        self.assertTrue(result["standard_identity_ok"])
        self.assertEqual(result["full_identity_count"], 1)
        for row in result["nodes"][1:]:
            self.assertIsNone(row["full_joint_model"])
            self.assertIsNone(row["serial_number"])
            self.assertIsNone(row["load_encoder_counts_per_rev"])
    def test_gcan_gate_accepts_only_complete_reordered_read_whitelist(self):
        bus = object.__new__(GCan212Bus)
        bus._send_lock = threading.Lock()
        with self.assertRaises(ValueError):
            bus.begin_vendor_identity(4, payloads=vi.PAYLOADS[:-1])
        bus.begin_vendor_identity(4, payloads=tuple(reversed(vi.PAYLOADS)))
        for data in reversed(vi.PAYLOADS):
            bus._require_readonly_upload(can.Message(arbitration_id=0x644, is_extended_id=False, data=data))
        bus.finish_vendor_identity()
    def test_cli_full_scope_requires_matching_count(self):
        def parse(*extras):
            return co.parser().parse_args(["--can-ids", "3,4,10,11", "identity", "--expect-count", "4", *extras])
        args = parse("--full-identity", "--isolated-low-id-bus")
        jobs.validate(args)
        args.expect_count = 3
        with self.assertRaisesRegex(ValueError, "node list length"):
            jobs.validate(args)
        for extras in (("--full-identity",), ("--isolated-low-id-bus",)):
            with self.assertRaises(ValueError):
                jobs.validate(parse(*extras))
    def test_identity_entry_merges_nodes_and_skips_observe_after_failure(self):
        import identity_info
        def snap(session, node, refs):
            return {"values": {**dict.fromkeys(refs, 0), "VendorId": vi.ZEROERR_VENDOR},
                    "responded": True, "state": "switch_on_disabled", "enabled": False,
                    "fault": False, "errors": [], "time": {}}
        args = SimpleNamespace(expect_count=4, labels="3=A,4=B,10=C,11=D", full_identity=True,
                               isolated_low_id_bus=True, observe_seconds=1, interval_ms=100)
        session = MemorySession(mode="missing_load")
        with patch.object(jobs, "snapshot", side_effect=snap), patch.object(identity_info, "read_optional_identity",
                side_effect=lambda s, n: {k: v for k, v in identity_nodes()[0].items()
                                         if k not in ("can_id", "identified")}), patch.object(jobs, "monitor") as monitor, \
                patch.object(vi, "Queue", FastQueue), patch.object(vi, "request_identity", return_value=
                    b"\x43\x18\x10\x01" + vi.ZEROERR_VENDOR.to_bytes(4, "little")):
            result = jobs.identity(session, IDS, args)
        self.assertFalse(result["ok"])
        self.assertEqual(result["full_identity_count"], 1)
        self.assertEqual(result["mapping"][0]["label"], "A")
        self.assertEqual(result["mapping"][0]["load_encoder_counts_per_rev"], SCALES[3])
        monitor.assert_not_called()


if __name__ == "__main__":
    unittest.main()
