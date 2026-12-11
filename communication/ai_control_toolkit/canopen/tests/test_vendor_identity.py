import contextlib
from collections import deque
from queue import Empty
from pathlib import Path
from types import SimpleNamespace
import sys
import threading
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import can
import vendor_identity as vi
from gcan212_bus import GCan212Bus
import zeroerr_canopen as co


class FastQueue:
    def __init__(self):
        self.items = deque()
    def put(self, value):
        self.items.append(value)
    def get(self, timeout=None):
        if not self.items:
            raise Empty
        return self.items.popleft()


class Network:
    def __init__(self, bad=None, silent=None):
        self.sent, self.callbacks = [], {}
        self.bus = SimpleNamespace()
        self.bad, self.silent = bad, silent
        values = [1005, 550403171, 0, 2, 0, 11, 4, 70930, 471121, 17961490, 5, 1, 0, 0]
        self.answers = dict(zip(vi.PAYLOADS, values))
        for payload in vi.PAYLOADS:
            self.answers.setdefault(payload, 0)
    def subscribe(self, cob, callback):
        self.callbacks[cob] = callback
    def unsubscribe(self, cob, callback):
        self.callbacks.pop(cob)
    def send_message(self, cob, payload):
        self.sent.append((cob, payload))
        if payload == self.silent:
            return
        answer = (self.bad if payload == vi.PAYLOADS[0] and self.bad is not None
                  else self.answers[payload].to_bytes(4, "big") + b"\x3e")
        self.callbacks[0x5ca](0x5ca, answer, 0)


class Session:
    def __init__(self, **kwargs):
        self.network = Network(**kwargs)
        self.args = SimpleNamespace(timeout=.5)
        self.node = SimpleNamespace(sdo=object())
    @contextlib.contextmanager
    def focus(self, node):
        yield
    def read(self, ref):
        assert ref == "VendorId"
        return vi.ZEROERR_VENDOR


class VendorIdentityTests(unittest.TestCase):
    IDENTITY = {"hardware_version":"1005", "firmware_version":"550403171", "optional_identity_complete":True}
    def run_read(self, session, **kwargs):
        with patch.object(vi, "Queue", FastQueue), patch.object(vi, "request_identity",
                return_value=b"\x43\x18\x10\x01" + vi.ZEROERR_VENDOR.to_bytes(4,"little")):
            return vi.read_vendor_identity(session, 10, self.IDENTITY, **kwargs)
    def test_captured_values_and_only_literal_uploads(self):
        session = Session()
        result = self.run_read(session, single_joint=True)
        self.assertTrue(result["ok"])
        self.assertEqual(result["full_joint_model"], "eRob70F100I-BM-18CN")
        self.assertEqual(result["serial_number"], "07000070930")
        self.assertEqual(session.network.sent, [(0x64a, data) for data in vi.PAYLOADS])
        self.assertEqual(session.network.callbacks, {})
        self.assertEqual(result["ok_scope"], "legacy_model_and_serial")
        self.assertFalse(result["identity_complete"])
        self.assertFalse(result["scale_read"])
    def test_unavailable_anchor_is_not_reported_as_mismatched_value(self):
        result = self.run_read(Session(bad=b"\x80"), single_joint=True)
        self.assertFalse(result["ok"])
        self.assertEqual(result["reason_code"], "anchor_unavailable")
    def test_decode_failure_retains_actual_parameter_value(self):
        session = Session()
        session.network.answers[bytes.fromhex("0082")] = 524288
        with patch.object(vi, "decode_identity", side_effect=ValueError("injected decode failure")):
            result = self.run_read(session, single_joint=True)
        self.assertFalse(result["ok"])
        self.assertFalse(result["identity_complete"])
        self.assertTrue(result["scale_read"])
        self.assertEqual(result["vendor_parameters"]["LoadEncRes"], 524288)
    def test_no_single_joint_context_sends_nothing(self):
        session = Session()
        self.assertFalse(self.run_read(session)["ok"])
        self.assertEqual(session.network.sent, [])
    def test_identity_anchor_mismatch_sends_no_next_request(self):
        session = Session(bad=(3001).to_bytes(4, "big") + b"\x3e")
        self.assertFalse(self.run_read(session, single_joint=True)["ok"])
        self.assertEqual(len(session.network.sent), 1)
    def test_standard_sdo_reply_not_misidentified(self):
        session = Session(bad=b"\x80\x01\x20\0\0\0\x02\x06")
        self.assertFalse(self.run_read(session, single_joint=True)["ok"])
        self.assertEqual(len(session.network.sent), 1)
    def test_timeout_no_retry_or_following_command(self):
        session = Session(silent=vi.PAYLOADS[1])
        result = self.run_read(session, single_joint=True)
        self.assertFalse(result["ok"])
        self.assertEqual(len(session.network.sent), 2)
        self.assertEqual(session.network.callbacks, {})
    def test_unknown_hardware_sends_nothing(self):
        session = Session()
        result = vi.read_vendor_identity(session, 10, {"hardware_version":"3001"}, single_joint=True)
        self.assertFalse(result["ok"])
        self.assertFalse(session.network.sent)
    def test_partial_standard_identity_sends_nothing(self):
        session = Session()
        result = vi.read_vendor_identity(session, 10, {"hardware_version":"1005",
                                         "optional_identity_complete":False}, single_joint=True)
        self.assertFalse(result["ok"])
        self.assertFalse(session.network.sent)
    def test_vendor_anchor_timeout_is_structured_and_no_custom_request(self):
        session = Session()
        with patch.object(vi, "request_identity", side_effect=TimeoutError("test")) as query:
            result = vi.read_vendor_identity(session,10,self.IDENTITY,single_joint=True)
        self.assertFalse(result["ok"])
        self.assertEqual(query.call_count, 1)
        self.assertFalse(session.network.sent)
    def test_motion_readiness_blocks_alarm_without_fault_bit(self):
        session = co.Session.__new__(co.Session)
        session.network = SimpleNamespace(check=lambda:None)
        session.read = lambda ref: {"Statusword":576,"ErrorCode":0x7314,"ErrorRegister":0}[ref]
        with self.assertRaisesRegex(RuntimeError, "7314"):
            co.Session.motion_readiness_check(session)
    def test_gcan_gate_only_in_order_no_write(self):
        bus = object.__new__(GCan212Bus)
        bus._send_lock = threading.Lock()
        bus.begin_vendor_identity(10)
        with self.assertRaises(can.CanOperationError):
            bus._require_readonly_upload(can.Message(arbitration_id=0x64a, is_extended_id=False,
                                                     data=vi.PAYLOADS[1]))
        for data in vi.PAYLOADS:
            bus._require_readonly_upload(can.Message(arbitration_id=0x64a, is_extended_id=False, data=data))
        with self.assertRaises(can.CanOperationError):
            bus._require_readonly_upload(can.Message(arbitration_id=0x64a, is_extended_id=False, data=vi.PAYLOADS[0]))
        bus.finish_vendor_identity()
        with self.assertRaises(can.CanOperationError):
            bus._require_readonly_upload(can.Message(arbitration_id=0x64a, is_extended_id=False, data=vi.PAYLOADS[0]))
    def test_gcan_gate_rejects_controlword_write_and_wrong_node(self):
        bus = object.__new__(GCan212Bus)
        bus._send_lock = threading.Lock()
        bus.begin_vendor_identity(10)
        for cob, data in ((0x60a,b"\x2b\x40\x60\0\x0f\0\0\0"),(0x64b,vi.PAYLOADS[0])):
            with self.assertRaises(can.CanOperationError):
                bus._require_readonly_upload(can.Message(arbitration_id=cob,is_extended_id=False,data=data))

if __name__ == "__main__":
    unittest.main()
