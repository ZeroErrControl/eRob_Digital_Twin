"""Loopback/fake-socket tests only. No physical network adapter is opened."""
import contextlib
import io
import json
from pathlib import Path
import socket
import struct
import sys
import threading
import time
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import can
import canopen

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import gcan212_bus as gc
import zeroerr_canopen as co

HEARTBEAT = bytes.fromhex("aa00ff00313231303631323430")


def request(index=0x1018, sub=1, node=1):
    return can.Message(arbitration_id=0x600 + node, is_extended_id=False,
                       data=struct.pack("<BHB4x", 0x40, index, sub))


class Gateway:
    """A local TCP stream emulator which records every transmitted CAN record."""
    def __init__(self, responder=None, initial=HEARTBEAT):
        self.responder = responder or self.respond
        self.initial = initial
        self.records = []
        self.errors = []
        self.stop = threading.Event()
        self.client = None
        self.listener = socket.socket()
        self.listener.bind(("127.0.0.1", 0))
        self.listener.listen()
        self.listener.settimeout(2)
        self.address = self.listener.getsockname()
        self.thread = threading.Thread(target=self.run, daemon=True)

    def __enter__(self):
        self.thread.start()
        return self

    def run(self):
        try:
            self.client, _ = self.listener.accept()
            self.client.settimeout(.1)
            # Deliberately split a heartbeat over three socket writes.
            for chunk in (self.initial[:3], self.initial[3:8], self.initial[8:]):
                if chunk:
                    self.client.sendall(chunk)
                    time.sleep(.002)
            buf = bytearray()
            while not self.stop.is_set():
                try:
                    data = self.client.recv(4096)
                except socket.timeout:
                    continue
                if not data:
                    break
                buf.extend(data)
                while len(buf) >= 13:
                    record = bytes(buf[:13])
                    del buf[:13]
                    self.records.append(record)
                    reply = self.responder(record)
                    if reply:
                        # Coalesce heartbeat+response, then split across TCP packets.
                        reply = HEARTBEAT + reply
                        self.client.sendall(reply[:19])
                        self.client.sendall(reply[19:])
        except OSError as exc:
            if not self.stop.is_set():
                self.errors.append(str(exc))

    @staticmethod
    def respond(record):
        msg = gc.decode_record(record)
        idx = int.from_bytes(msg.data[1:3], "little")
        sub = msg.data[3]
        values = {(0x1018, 1): (0x5A65726F, 4), (0x1018, 2): (0x12345678, 4),
                  (0x1018, 3): (0x01020304, 4), (0x6041, 0): (0x40, 2),
                  (0x1001, 0): (0, 1), (0x603F, 0): (0, 2), (0x6061, 0): (1, 1)}
        value, length = values.get((idx, sub), (123, 4))
        payload = struct.pack("<BHB", 0x43 | ((4 - length) << 2), idx, sub)
        payload += value.to_bytes(length, "little").ljust(4, b"\0")
        return gc.encode_frame(can.Message(arbitration_id=msg.arbitration_id - 0x80,
                                          is_extended_id=False, data=payload))

    def open_socket(self, *args):
        sock = socket.create_connection(self.address, timeout=1)
        sock.setblocking(False)
        return sock

    def bus(self, **kwargs):
        with patch.object(gc, "open_bound_socket", side_effect=self.open_socket):
            return gc.GCan212Bus("192.168.1.10:4001", "192.168.1.20", 16,
                                handshake_timeout=.2, **kwargs)

    def __exit__(self, *args):
        self.stop.set()
        if self.client:
            with contextlib.suppress(OSError):
                self.client.shutdown(socket.SHUT_RDWR)
            self.client.close()
        self.listener.close()
        self.thread.join(2)
        assert not self.thread.is_alive()


class CodecTests(unittest.TestCase):
    def test_manufacturer_extended_vector_and_sdo_request(self):
        msg = can.Message(arbitration_id=0x12345678, is_extended_id=True,
                          data=bytes.fromhex("1122334455667788"))
        raw = bytes.fromhex("88123456781122334455667788")
        self.assertEqual(gc.encode_frame(msg), raw)
        self.assertEqual(gc.decode_record(raw).data, msg.data)
        self.assertEqual(gc.encode_frame(request(0x1018, 2)).hex(), "08000006014018100200000000")

    def test_heartbeat_is_not_can(self):
        self.assertEqual(gc.decode_record(HEARTBEAT),
                         {"gateway_channel": 1, "serial_suffix": "21061240"})

    def test_padding_and_remote_frame(self):
        raw = gc.encode_frame(can.Message(arbitration_id=0x123, is_extended_id=False, data=b"\x11"))
        self.assertEqual(raw[5:], b"\x11" + bytes(7))
        self.assertEqual(gc.decode_record(raw).dlc, 1)
        msg = can.Message(arbitration_id=1, is_extended_id=False, is_remote_frame=True, dlc=8)
        self.assertTrue(gc.decode_record(gc.encode_frame(msg)).is_remote_frame)

    def test_reject_bad_records(self):
        records = [b"short", b"\x28" + bytes(12), b"\x18" + bytes(12),
                   b"\x09" + bytes(12), b"\x08\x00\x00\x08\x00" + bytes(8),
                   b"\x88\x20\x00\x00\x00" + bytes(8),
                   HEARTBEAT[:4] + b"3" + HEARTBEAT[5:],
                   HEARTBEAT[:5] + b"ABCDEFGH"]
        for record in records:
            with self.subTest(record=record), self.assertRaises(ValueError):
                gc.decode_record(record)

    def test_only_exact_identity_status_uploads(self):
        gc.require_read_request(request())
        for msg in [can.Message(arbitration_id=0, is_extended_id=False, data=b"\x01\x00"),
                    can.Message(arbitration_id=0x601, is_extended_id=False, data=b"\x80" + bytes(7)),
                    can.Message(arbitration_id=0x601, is_extended_id=False, data=b"\x2b\x40\x60" + bytes(5)),
                    request(0x6040), request(0x1018, 4),
                    can.Message(arbitration_id=0x601, is_extended_id=True, data=request().data)]:
            with self.subTest(msg=msg), self.assertRaises(can.CanError):
                gc.require_read_request(msg)


class SocketBindingTests(unittest.TestCase):
    def test_windows_binds_interface_and_verified_source(self):
        sock = Mock()
        with patch.object(gc.sys, "platform", "win32"), \
                patch.object(gc.subprocess, "run", return_value=SimpleNamespace(returncode=0, stdout="[16]")), \
                patch.object(gc.socket, "socket", return_value=sock):
            self.assertIs(gc.open_bound_socket("192.168.1.10", 4001, "192.168.1.20", 16, 1), sock)
        sock.setsockopt.assert_called_once_with(socket.IPPROTO_IP, 31, b"\0\0\0\x10")
        sock.bind.assert_called_once_with(("192.168.1.20", 0))

    def test_bad_source_rejected_before_socket_creation(self):
        with patch.object(gc.sys, "platform", "win32"), \
                patch.object(gc.subprocess, "run", return_value=SimpleNamespace(returncode=0, stdout="[]")), \
                patch.object(gc.socket, "socket") as sock, self.assertRaises(ValueError):
            gc.open_bound_socket("192.168.1.10", 4001, "192.168.1.142", 16, 1)
        sock.assert_not_called()

    def test_binding_error_has_no_route_fallback(self):
        sock = Mock()
        sock.setsockopt.side_effect = OSError("option failed")
        with patch.object(gc, "validate_binding", return_value="192.168.1.20"), \
                patch.object(gc.sys, "platform", "win32"), \
                patch.object(gc.socket, "socket", return_value=sock), self.assertRaises(OSError):
            gc.open_bound_socket("192.168.1.10", 4001, "192.168.1.20", 16, 1)
        sock.connect.assert_not_called()
        sock.close.assert_called_once()

    def test_mac_binding_branch_offline_only(self):
        sock = Mock()
        with patch.object(gc.sys, "platform", "darwin"), \
                patch.object(gc.socket, "if_indextoname", return_value="en5"), \
                patch.object(gc.subprocess, "run", return_value=SimpleNamespace(returncode=0, stdout=" inet 192.168.1.20 netmask 0xffffff00")), \
                patch.object(gc.socket, "socket", return_value=sock):
            gc.open_bound_socket("192.168.1.10", 4001, "192.168.1.20", 6, 1)
        sock.setsockopt.assert_called_once_with(socket.IPPROTO_IP, 25, 6)


class StreamAndSessionTests(unittest.TestCase):
    def test_heartbeats_do_not_extend_receive_deadline(self):
        with Gateway() as gateway:
            bus = gateway.bus()
            def heartbeats():
                for _ in range(20):
                    with contextlib.suppress(OSError):
                        gateway.client.sendall(HEARTBEAT)
                    time.sleep(.01)
            sender = threading.Thread(target=heartbeats)
            sender.start()
            start = time.monotonic()
            self.assertIsNone(bus.recv(.07))
            self.assertLess(time.monotonic() - start, .2)
            sender.join()
            bus.shutdown()

    def test_extended_sdo_id_not_delivered_as_canopen(self):
        with Gateway() as gateway:
            bus = gateway.bus()
            payload = struct.pack("<BHB", 0x43, 0x1018, 1) + b"\x6f\x72\x65\x5a"
            gateway.client.sendall(gc.encode_frame(can.Message(arbitration_id=0x581,
                                                               is_extended_id=True, data=payload)))
            self.assertIsNone(bus.recv(.05))
            bus.shutdown()

    def test_fragmented_heartbeat_and_coalesced_sdo(self):
        with Gateway() as gateway:
            bus = gateway.bus()
            session = co.Session(SimpleNamespace(can_id=1, timeout=.2), bus=bus)
            try:
                self.assertEqual(session.read("VendorId"), 0x5A65726F)
                self.assertEqual(session.read("Statusword"), 0x40)
                self.assertIsNone(bus.diagnostics()["can_bitrate"])
                self.assertGreaterEqual(bus.diagnostics()["heartbeat_count"], 3)
                with self.assertRaises(ValueError):
                    session.write("Controlword", 15)
                with self.assertRaises(ValueError):
                    session.set_nmt("OPERATIONAL")
            finally:
                session.close()
            self.assertEqual(len(gateway.records), 2)
            self.assertTrue(all(gc.decode_record(r).data[0] == 0x40 for r in gateway.records))

    def test_timeout_abort_suppressed_scan_continues(self):
        def respond(record):
            return None if gc.decode_record(record).arbitration_id == 0x601 else Gateway.respond(record)
        with Gateway(respond) as gateway:
            bus = gateway.bus()
            session = co.Session(SimpleNamespace(can_id=None, timeout=.08), bus=bus)
            try:
                result = co.scan_nodes(session, [1, 2], .08)
                self.assertTrue(result["scan_complete"])
                self.assertEqual(result["responding_ids"], [2])
                self.assertEqual(result["unresponsive_ids"], [1])
                self.assertEqual(bus.diagnostics()["suppressed_sdo_aborts"], 1)
            finally:
                session.close()
            self.assertEqual(len(gateway.records), 2)
            self.assertTrue(all(gc.decode_record(r).data[0] == 0x40 for r in gateway.records))

    def test_snapshot_actual_values_not_eds_defaults(self):
        with Gateway() as gateway:
            session = co.Session(SimpleNamespace(can_id=1, timeout=.2), bus=gateway.bus())
            try:
                result = co.identity_state(session)
                self.assertTrue(result["ok"], result)
                self.assertEqual(next(r["value"] for r in result["rows"] if r["ref"] == "ProductCode"), 0x12345678)
                self.assertIsNone(result["full_joint_model"])
                self.assertTrue(all(r["raw_sdo_response"] for r in result["rows"]))
            finally:
                session.close()

    def test_expedited_unsized_response_uses_fixed_eds_width(self):
        for ref, value, raw in (
                ("ModeDisplay", -3, b"\xfd"),
                ("Statusword", 0x40, b"\x40\x00"),
                ("VendorId", 0x5A65726F, bytes.fromhex("6f72655a"))):
            def respond(record, raw=raw):
                msg = gc.decode_record(record)
                payload = b"\x42" + bytes(msg.data[1:4]) + raw.ljust(4, b"\xa5")
                return gc.encode_frame(can.Message(
                    arbitration_id=0x581, is_extended_id=False, data=payload))
            with self.subTest(ref=ref), Gateway(respond) as gateway:
                session = co.Session(SimpleNamespace(can_id=1, timeout=.2), bus=gateway.bus())
                try:
                    self.assertEqual(session.read(ref), value)
                    self.assertTrue(session.node.sdo.last_response["hex"].startswith("42"))
                finally:
                    session.close()
                self.assertEqual(len(gateway.records), 1)

    def test_explicit_response_width_must_still_match_eds(self):
        def respond(record):
            return gc.encode_frame(can.Message(
                arbitration_id=0x581, is_extended_id=False,
                data=bytes.fromhex("4341600040000000")))
        with Gateway(respond) as gateway:
            session = co.Session(SimpleNamespace(can_id=1, timeout=.2), bus=gateway.bus())
            try:
                with self.assertRaisesRegex(ValueError, "returned 4 bytes"):
                    session.read("Statusword")
            finally:
                session.close()
            self.assertEqual(len(gateway.records), 1)

    def test_mismatched_short_and_segmented_responses(self):
        for payload in (b"\x43\x18\x10\x02" + bytes(4), b"\x43\x18", b"\x41\x18\x10\x01" + bytes(4),
                        b"\x4f\x18\x10\x01" + bytes(4)):
            def respond(record, payload=payload):
                return gc.encode_frame(can.Message(arbitration_id=0x581, is_extended_id=False, data=payload))
            with self.subTest(payload=payload), Gateway(respond) as gateway:
                session = co.Session(SimpleNamespace(can_id=1, timeout=.2), bus=gateway.bus())
                try:
                    with self.assertRaises(ValueError):
                        session.read("VendorId")
                finally:
                    session.close()
                self.assertEqual(len(gateway.records), 1)

    def test_closed_or_truncated_stream_is_error(self):
        with Gateway() as gateway:
            bus = gateway.bus()
            gateway.client.sendall(b"\x08\x00")
            gateway.client.shutdown(socket.SHUT_WR)
            with self.assertRaisesRegex(can.CanError, "incomplete_record_bytes=2"):
                bus.recv(.3)
            bus.shutdown()
            bus.shutdown()

    def test_no_protocol_record_no_can_transmission(self):
        with Gateway(initial=b"") as gateway:
            with self.assertRaises(can.CanInitializationError):
                gateway.bus()
            self.assertEqual(gateway.records, [])

    def test_wrong_gateway_channel_rejected(self):
        with Gateway() as gateway:
            with self.assertRaisesRegex(can.CanError, "gateway-channel"):
                gateway.bus(gateway_channel=2)
            self.assertEqual(gateway.records, [])

    def test_partial_send_not_replayed(self):
        with Gateway() as gateway:
            bus = gateway.bus()
            original = bus._sock
            fake = Mock()
            fake.send.side_effect = [5, OSError("lost")]
            bus._sock = fake
            try:
                with patch.object(gc.select, "select", return_value=([], [fake], [])), \
                        self.assertRaisesRegex(can.CanError, "5/13"):
                    bus.send(request())
                with self.assertRaises(can.CanError):
                    bus.send(request())
                self.assertEqual(fake.send.call_count, 2)
                self.assertEqual(fake.send.call_args_list[1].args[0], gc.encode_frame(request())[5:])
            finally:
                bus._sock = original
                bus.shutdown()


class CliTests(unittest.TestCase):
    def test_write_actions_rejected_before_connection(self):
        actions = [["state", "write", "Controlword=15"], ["stop"], ["disable"], ["fault-reset"],
                   ["save"], ["pdo-config"], ["motion", "velocity", "--speed", "10", "--seconds", "1", "--after", "stop"],
                   ["capture", "--seconds", "1", "--after", "stop"],
                   ["capture", "--seconds", "1", "--after", "preserve"]]
        for action in actions:
            with self.subTest(action=action), patch.object(co, "make_bus") as bus, \
                    contextlib.redirect_stdout(io.StringIO()) as output:
                code = co.main(["--interface", "gcan212", "--channel", "192.168.1.10:4001",
                                "--can-id", "1", *action])
                self.assertEqual(code, 1)
                self.assertFalse(json.loads(output.getvalue())["ok"])
                bus.assert_not_called()

    def test_gateway_bitrate_not_invented(self):
        args = co.parser().parse_args(["--interface", "gcan212", "--channel", "192.168.1.10:4001",
                                      "--local-address", "192.168.1.20", "--interface-index", "16",
                                      "discover", "--candidates", "1"])
        opts = co.bus_options(args)
        self.assertNotIn("bitrate", opts)
        self.assertEqual(opts["interface_index"], 16)


def sdo_only(record):
    """Gateway responder that answers SDO uploads and ignores every other frame."""
    msg = gc.decode_record(record)
    if not 0x601 <= msg.arbitration_id <= 0x67F or len(msg.data) != 8:
        return None
    return Gateway.respond(record)


class ReadOnlyIdentityTests(unittest.TestCase):
    """S11/F3/G1: identity is a pure read and runs in GCAN-212's default read-only mode."""

    def test_identity_read_only_sends_only_whitelisted_uploads(self):
        import motion_jobs as jobs
        with Gateway() as gateway:
            bus = gateway.bus()
            self.assertTrue(bus.read_only)
            session = co.Session(SimpleNamespace(can_id=None, timeout=.2), bus=bus)
            try:
                args = SimpleNamespace(labels="1=J1", expect_count=1, observe_seconds=.1, interval_ms=20)
                result = jobs.identity(session, [1], args)
                diagnostics = bus.diagnostics()
            finally:
                session.close()
            self.assertTrue(result["ok"], result)
            self.assertEqual(result["mapping"][0]["product_code_hex"], "0x12345678")
            self.assertEqual(result["observation"]["commands_sent"], 0)
            self.assertTrue(gateway.records)
            for record in gateway.records:
                msg = gc.decode_record(record)
                index, sub = int.from_bytes(msg.data[1:3], "little"), msg.data[3]
                self.assertEqual((msg.arbitration_id, msg.data[0]), (0x601, 0x40))
                self.assertIn((index, sub), gc.READ_OBJECTS)
            self.assertEqual(diagnostics["sent_frames"], len(gateway.records))
            self.assertEqual(diagnostics["sent_sdo_requests"], len(gateway.records))

    def test_cli_identity_allowed_read_only_but_writes_still_refused(self):
        with Gateway() as gateway:
            bus = gateway.bus()
            with patch.object(co, "make_bus", return_value=bus) as make, \
                    contextlib.redirect_stdout(io.StringIO()) as output:
                code = co.main(["--interface", "gcan212", "--channel", "192.168.1.10:4001", "--timeout", "0.2",
                                "--can-ids", "1", "identity", "--expect-count", "1"])
            result = json.loads(output.getvalue())
            self.assertEqual(code, 0, result)
            make.assert_called_once()
            self.assertEqual(result["identified_ids"], [1])
            self.assertTrue(all(gc.decode_record(r).data[0] == 0x40 for r in gateway.records))
        for action in (["--can-ids", "1", "stop-all"], ["--can-ids", "1", "disable-all"],
                       ["--can-id", "1", "param-roundtrip", "--object", "ProfileVelocity", "--value", "1"]):
            with self.subTest(action=action), patch.object(co, "make_bus") as make, \
                    contextlib.redirect_stdout(io.StringIO()) as output:
                code = co.main(["--interface", "gcan212", "--channel", "192.168.1.10:4001", *action])
                self.assertEqual(code, 1)
                self.assertFalse(json.loads(output.getvalue())["ok"])
                make.assert_not_called()


class SendCounterTests(unittest.TestCase):
    """S12: sent_frames counts every frame on the wire; sent_sdo_requests only SDO client requests."""

    def test_control_mode_counts_frames_and_sdo_requests_separately(self):
        with Gateway(sdo_only) as gateway:
            bus = gateway.bus(allow_control=True)
            try:
                bus.send(can.Message(arbitration_id=0, is_extended_id=False, data=b"\x01\x00"))  # NMT start
                bus.send(request())
                bus.send(can.Message(arbitration_id=0x601, is_extended_id=False,
                                     data=b"\x2b\x40\x60\x00\x0f\x00\x00\x00"))  # SDO download request
                bus.send(can.Message(arbitration_id=0x601, is_extended_id=False,
                                     data=b"\x80\x18\x10\x01\x00\x00\x04\x05"))  # SDO abort: not a request
                stats = bus.diagnostics()
            finally:
                bus.shutdown()
        self.assertEqual(stats["sent_frames"], 4)
        self.assertEqual(stats["sent_sdo_requests"], 2)

    def test_read_only_counts_and_failed_send_not_counted(self):
        with Gateway() as gateway:
            bus = gateway.bus()
            try:
                bus.send(request())
                with self.assertRaises(can.CanError):
                    bus.send(can.Message(arbitration_id=0, is_extended_id=False, data=b"\x01\x00"))
                stats = bus.diagnostics()
                self.assertEqual((stats["sent_frames"], stats["sent_sdo_requests"]), (1, 1))
                original, fake = bus._sock, Mock()
                fake.send.side_effect = OSError("lost")
                bus._sock = fake
                try:
                    with patch.object(gc.select, "select", return_value=([], [fake], [])), \
                            self.assertRaises(can.CanError):
                        bus.send(request())
                finally:
                    bus._sock = original
                stats = bus.diagnostics()
                self.assertEqual((stats["sent_frames"], stats["sent_sdo_requests"]), (1, 1))
            finally:
                bus.shutdown()


BINDING = {"local_address": "192.168.1.20", "interface_index": 16, "interface_name": "Ethernet 2",
           "method": "route_to_gateway", "candidates": [{"local_address": "192.168.1.20", "interface_index": 16}]}


class AutoBindingTests(unittest.TestCase):
    """--local-address auto (or both binding options omitted) asks scripts/netcheck.py; a Mock stands in."""

    def args(self, *extra, action=("discover", "--candidates", "1")):
        return co.parser().parse_args(["--interface", "gcan212", "--channel", "192.168.1.10:4001", *extra, *action])

    def fake(self, **kwargs):
        return SimpleNamespace(resolve_binding=Mock(**(kwargs or {"return_value": dict(BINDING)})))

    def test_auto_and_omitted_resolve_through_netcheck(self):
        for extra in (["--local-address", "auto"], [], ["--local-address", "AUTO", "--interface-index", "16"]):
            with self.subTest(extra=extra):
                netcheck = self.fake()
                args = self.args(*extra)
                with patch.dict(sys.modules, {"netcheck": netcheck}):
                    opts = co.bus_options(args)
                    co.bus_options(args)  # resolved once per gateway, then reused
                netcheck.resolve_binding.assert_called_once_with("192.168.1.10")
                self.assertEqual((opts["local_address"], opts["interface_index"]), ("192.168.1.20", 16))
                self.assertFalse(opts["allow_control"])
                binding = co.binding_report(args)
                self.assertEqual((binding["method"], binding["interface_name"]), ("route_to_gateway", "Ethernet 2"))
                self.assertEqual(binding["candidates"], BINDING["candidates"])

    def test_explicit_binding_never_calls_netcheck(self):
        netcheck = self.fake()
        args = self.args("--local-address", "192.168.1.20", "--interface-index", "16")
        with patch.dict(sys.modules, {"netcheck": netcheck}):
            opts = co.bus_options(args)
        netcheck.resolve_binding.assert_not_called()
        self.assertEqual((opts["local_address"], opts["interface_index"]), ("192.168.1.20", 16))
        self.assertEqual(co.binding_report(args)["method"], "explicit")

    def test_auto_failure_and_index_conflict_are_refused(self):
        failing = self.fake(side_effect=ValueError("No unique wired NIC address can reach the gateway; specify explicitly"))
        with patch.dict(sys.modules, {"netcheck": failing}), self.assertRaisesRegex(ValueError, "unique"):
            co.bus_options(self.args("--local-address", "auto"))
        with patch.dict(sys.modules, {"netcheck": self.fake()}), self.assertRaisesRegex(ValueError, "16"):
            co.bus_options(self.args("--local-address", "auto", "--interface-index", "7"))
        with patch.dict(sys.modules, {"netcheck": self.fake(return_value={"method": "x"})}), \
                self.assertRaisesRegex(ValueError, "netcheck"):
            co.bus_options(self.args())

    def test_netcheck_imported_from_toolkit_scripts_and_path_restored(self):
        scripts = str(co.ROOT.parent / "scripts")
        seen = []

        def fake_import(name, *rest, **kwargs):
            if name == "netcheck":
                seen.append(scripts in sys.path)
                return self.fake()
            return real_import(name, *rest, **kwargs)
        import builtins
        real_import = builtins.__import__
        before = list(sys.path)
        with patch.dict(sys.modules), patch.object(builtins, "__import__", side_effect=fake_import):
            sys.modules.pop("netcheck", None)
            co.bus_options(self.args())
        self.assertEqual(seen, [True])
        self.assertEqual(sys.path, before)

    def test_main_reports_binding_and_bus_gets_resolved_values(self):
        fake_bus = Mock()
        fake_bus.diagnostics.return_value = {"read_only": True}
        with patch.dict(sys.modules, {"netcheck": self.fake()}), \
                patch.object(gc, "GCan212Bus", return_value=fake_bus) as bus_class, \
                contextlib.redirect_stdout(io.StringIO()) as output:
            code = co.main(["--interface", "gcan212", "--channel", "192.168.1.10:4001", "gateway-probe"])
        result = json.loads(output.getvalue())
        self.assertEqual(code, 0, result)
        kwargs = bus_class.call_args.kwargs
        self.assertEqual((kwargs["local_address"], kwargs["interface_index"]), ("192.168.1.20", 16))
        self.assertFalse(kwargs["allow_control"])
        self.assertEqual(result["gcan_binding"]["method"], "route_to_gateway")
        self.assertEqual(result["gcan_binding"]["local_address"], "192.168.1.20")

    def test_main_auto_failure_reported_without_connecting(self):
        failing = self.fake(side_effect=ValueError("No wired NIC found that can reach the gateway; check cable or specify explicitly"))
        with patch.dict(sys.modules, {"netcheck": failing}), patch.object(gc, "GCan212Bus") as bus_class, \
                contextlib.redirect_stdout(io.StringIO()) as output:
            code = co.main(["--interface", "gcan212", "--channel", "192.168.1.10:4001",
                            "--can-ids", "1", "identity", "--expect-count", "1"])
        result = json.loads(output.getvalue())
        self.assertEqual(code, 1)
        self.assertIn("wired NIC", result["error"])
        bus_class.assert_not_called()

    def test_discover_backend_args_carry_resolved_binding(self):
        args = self.args()
        session = Mock(read_only=False)
        with patch.dict(sys.modules, {"netcheck": self.fake()}), \
                patch.object(co, "Session", return_value=session), \
                patch.object(co, "scan_nodes", return_value={"ok": True, "scan_complete": True,
                                                              "responding_ids": [1]}):
            result = co.discover(args)
        flags = result["probes"][0]["backend_args"]
        self.assertEqual(flags[flags.index("--local-address") + 1], "192.168.1.20")
        self.assertEqual(flags[flags.index("--interface-index") + 1], "16")
        self.assertEqual(result["scope"]["binding_method"], "route_to_gateway")
        self.assertEqual(result["gcan_binding"]["interface_index"], 16)


if __name__ == "__main__":
    unittest.main()
