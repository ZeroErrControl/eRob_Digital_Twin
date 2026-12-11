"""GCAN auxiliary identity on loopback only; fabricated CoE and identity values."""
import builtins
import contextlib
import io
import importlib.util
import json
from pathlib import Path
import socket
import struct
import sys
import tempfile
import threading
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

ROOT = Path(__file__).resolve().parents[2]
for folder in (ROOT / "ethercat/scripts", ROOT / "canopen/scripts"):
    sys.path.insert(0, str(folder))
import can
import gcan212_bus as gc
import identity_debug_can as reader
import test_identity_debug_can as identity_fixtures
# Load the existing loopback fixture without adding CAN tests to sys.path:
# both protocol suites contain a test_release_fixes module.
spec = importlib.util.spec_from_file_location("gcan_loopback_fixtures", ROOT / "canopen/tests/test_gcan212.py")
gateway_fixtures = importlib.util.module_from_spec(spec)
spec.loader.exec_module(gateway_fixtures)
Gateway = gateway_fixtures.Gateway

VALUES = (1005, 600000001, 4321, (4 << 16) | (2 << 12),
          (1 << 24) | (2 << 20) | (1 << 16) | (1 << 12) | (1 << 8) | (1 << 4) | 1, 131072)


class AuxiliaryGateTests(unittest.TestCase):
    def test_fixed_six_reads_keep_control_blocked_and_old_window_strict(self):
        bus = object.__new__(gc.GCan212Bus)
        bus._send_lock = threading.Lock()
        bus._closed = True  # no transport was constructed
        payloads = tuple(bytes.fromhex(data) for _, data in reader.QUERIES)
        self.assertEqual(payloads, gc.AUXILIARY_IDENTITY_PAYLOADS)
        with self.assertRaises(ValueError):
            bus.begin_vendor_identity(5, payloads=payloads)
        for node in (0, 64, True, None):
            with self.assertRaises(ValueError):
                bus.begin_auxiliary_identity(node)
        bus.begin_auxiliary_identity(5)
        for msg in (can.Message(arbitration_id=0x645, is_extended_id=False, data=payloads[1]),
                    can.Message(arbitration_id=0x646, is_extended_id=False, data=payloads[0]),
                    can.Message(arbitration_id=0x605, is_extended_id=False, data=b"\x2b\x40\x60\0\x0f\0\0\0")):
            with self.assertRaises(can.CanOperationError):
                bus._require_readonly_upload(msg)
        with self.assertRaises(can.CanOperationError):
            bus.begin_vendor_identity(5)
        for data in payloads:
            bus._require_readonly_upload(can.Message(arbitration_id=0x645, is_extended_id=False, data=data))
        with self.assertRaises(can.CanOperationError):
            bus._require_readonly_upload(can.Message(arbitration_id=0x645, is_extended_id=False, data=payloads[0]))
        bus.finish_vendor_identity()
        self.assertIsNone(bus._vendor_identity)
        with self.assertRaises(can.CanOperationError):
            bus._require_readonly_upload(can.Message(arbitration_id=0x645, is_extended_id=False, data=payloads[0]))
        bus.begin_auxiliary_identity(5)
        with patch.object(gc.time, "monotonic", return_value=bus._vendor_identity["deadline"] + 1), \
                self.assertRaises(can.CanOperationError):
            bus._require_readonly_upload(can.Message(arbitration_id=0x645, is_extended_id=False, data=payloads[0]))
        bus.finish_vendor_identity()


class AuxiliaryEntryTests(unittest.TestCase):
    def run_entry(self, *, failure=None, mac=False, auto=False):
        values = dict(zip((data for _, data in reader.QUERIES), VALUES))
        calls, buses = [], []
        connection = identity_fixtures.PublicEntryTests().make_connection(calls)
        actual_bus = gc.GCan212Bus
        actual_import = builtins.__import__

        def no_windows_import(name, *args, **kwargs):
            if name == "ecan_bus":
                raise AssertionError("GCAN branch imported Windows driver")
            return actual_import(name, *args, **kwargs)

        def construct(*args, **kwargs):
            self.assertIs(kwargs["allow_control"], False)
            bus = actual_bus(*args, **kwargs)
            buses.append(bus)
            return bus

        with tempfile.TemporaryDirectory() as directory, Gateway() as gateway:
            def respond(record):
                request = gc.decode_record(record)
                data = bytes(request.data).hex()
                if failure == "disconnect":
                    gateway.client.shutdown(socket.SHUT_RDWR)
                    return None
                if failure == "timeout":
                    return None
                if failure == "malformed":
                    return b"\x28" + bytes(12)
                value = values[data]
                if failure == "hardware" and data == "00010003":
                    value += 1
                if failure == "firmware" and data == "00010004":
                    value += 1
                return gc.encode_frame(can.Message(arbitration_id=0x5C5, is_extended_id=False,
                                                   data=value.to_bytes(4, "big") + b">"))

            gateway.responder = respond
            output = Path(directory) / "result.json"
            endpoint = f"{gateway.address[0]}:{gateway.address[1]}"
            argv = ["reader", "--can-interface", "gcan212", "--gateway", endpoint,
                    "--interface", "fake-ethercat", "--allow-init", "--unique-same-joint-confirmed",
                    "--output", str(output), "--gateway-channel", "2" if failure == "channel" else "1"]
            if not auto:
                argv += ["--local-address", "127.0.0.1", "--interface-index", "1"]
            modules = {"zeroerr_ethercat": SimpleNamespace(Connection=connection),
                       "ethercat_runtime": SimpleNamespace(service_available=Mock(return_value=False))}
            # Bind/resolver calls are replaced so even the simulated Mac run touches loopback only.
            resolver = Mock(return_value=dict(local_address="127.0.0.1", interface_index=1,
                                              interface_name="fake-wired", method="auto_same_subnet", candidates=[]))
            import zeroerr_canopen as co
            with patch.dict(sys.modules, modules), patch.object(sys, "argv", argv), \
                    patch.object(sys, "path", list(sys.path)), \
                    patch.object(sys, "platform", "darwin" if mac else sys.platform), \
                    patch.object(builtins, "__import__", side_effect=no_windows_import), \
                    patch.object(gc, "open_bound_socket", side_effect=gateway.open_socket), \
                    patch.object(gc, "GCan212Bus", side_effect=construct), \
                    patch.object(co, "load_netcheck", return_value=SimpleNamespace(resolve_binding=resolver)), \
                    contextlib.redirect_stdout(io.StringIO()):
                code = reader.main()
            result = json.loads(output.read_text(encoding="utf-8"))
            records = list(gateway.records)
            for bus in buses:
                self.assertTrue(bus.read_only)
                self.assertTrue(bus._closed)
                self.assertIsNone(getattr(bus, "_vendor_identity", None))
            if auto and failure != "channel":
                resolver.assert_called_once_with("127.0.0.1")
            elif not auto:
                resolver.assert_not_called()
            return code, result, records, calls

    def test_six_13byte_requests_real_decoder_and_unknown_gateway_bitrate(self):
        code, result, records, calls = self.run_entry()
        self.assertEqual(code, 0, result)
        self.assertEqual(calls, [("fake-ethercat", True)])
        expected = [bytes([len(data)]) + struct.pack("!I", 0x645) + data.ljust(8, b"\0")
                    for data in gc.AUXILIARY_IDENTITY_PAYLOADS]
        self.assertEqual(records, expected)
        self.assertEqual(records[0].hex(), "04000006450001000300000000")
        self.assertEqual(result["full_joint_model"], "eRob110H80I-FS-18EN")
        self.assertEqual(result["serial_number"], "11000004321")
        self.assertEqual(result["load_encoder_counts_per_rev"], 131072)
        self.assertIsNone(result["CanSource"]["bitrate"])
        self.assertFalse(result["CanSource"]["bitrate_written"])
        self.assertFalse(result["CanSource"]["gateway_configuration_changed"])
        self.assertTrue(result["gateway"]["read_only"])
        self.assertEqual(result["gateway"]["sent_frames"], 6)
        self.assertIsNone(result["gateway"]["can_bitrate"])
        self.assertEqual([row["hex"] for row in result["gateway"]["trace"] if row["direction"] == "tx"],
                         [record.hex() for record in records])
        self.assertEqual(result["motion_commands_sent"], 0)

    def test_mac_auto_binding_branch_never_imports_ecan(self):
        code, result, records, _ = self.run_entry(mac=True, auto=True)
        self.assertEqual(code, 0, result)
        self.assertEqual(len(records), 6)
        self.assertEqual(result["CanSource"]["binding"]["interface_name"], "fake-wired")

    def test_protocol_failures_stop_and_cleanup_without_retry(self):
        for failure, sent in (("hardware", 1), ("firmware", 2), ("malformed", 1),
                              ("timeout", 1), ("disconnect", 1), ("channel", 0)):
            with self.subTest(failure=failure):
                code, result, records, _ = self.run_entry(failure=failure)
                self.assertEqual(code, 1)
                self.assertFalse(result["ok"])
                self.assertIn("error", result)
                self.assertEqual(len(records), sent)
                self.assertNotIn("full_joint_model", result)
                if failure == "channel":
                    self.assertIn("transport_error_context", result)
                else:
                    self.assertTrue(result["gateway"]["read_only"])
                    self.assertEqual(result["gateway"]["sent_frames"], sent)


if __name__ == "__main__":
    unittest.main()
