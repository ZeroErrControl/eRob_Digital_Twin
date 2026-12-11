"""Fabricated protocol/CLI fixtures; one closed-listener check uses loopback only, no real adapters."""
import contextlib
import io
import json
import socket
import unittest
import sys
import tempfile
from pathlib import Path
from unittest.mock import Mock, patch
from types import SimpleNamespace
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "canopen/scripts"))
import identity_debug_can as p
from legacy_identity_decoder import decode_identity


def message(**values):
    defaults = dict(is_extended_id=False, is_remote_frame=False, is_error_frame=False, is_fd=False)
    defaults.update(values)
    defaults.setdefault("dlc", len(defaults.get("data", b"")))
    return SimpleNamespace(**defaults)


class Bus:
    def __init__(self, replies):
        self.now = 0.0
        self.replies = list(replies)
        self.pending = []
        self.sent = []

    def send(self, msg):
        self.sent.append(msg)
        reply = self.replies.pop(0) if self.replies else None
        if reply is not None:
            self.pending.append(reply)

    def recv(self, wait):
        self.now += wait
        return self.pending.pop(0) if self.pending else None


class ProtocolTests(unittest.TestCase):
    anchor = dict(vendor=p.VENDOR, hardware=1005, firmware=600000001, candidate_node=5)

    def reply(self, value):
        return message(arbitration_id=0x5C5, data=value.to_bytes(4, "big") + b">" )

    def run_reader(self, bus, anchor=None, **extra):
        return p.read_queries(bus, message, anchor or self.anchor, clock=lambda: bus.now, **extra)

    def test_six_exact_reads_and_source_anchors(self):
        bus = Bus([self.reply(v) for v in [1005, 600000001, 1, 2, 5, 131072]])
        out = self.run_reader(bus)
        self.assertEqual(out["confirmed_can_node"], 5)
        self.assertEqual([bytes(m.data).hex() for m in bus.sent], [q[1] for q in p.QUERIES])
        self.assertTrue(all(m.arbitration_id == 0x645 and not m.is_extended_id for m in bus.sent))
        self.assertEqual(out["values"]["LoadEncRes"], 131072)

    def test_hardware_mismatch_sends_no_remaining_requests(self):
        bus = Bus([self.reply(3001)])
        with self.assertRaisesRegex(ValueError, "hardware anchor"):
            self.run_reader(bus)
        self.assertEqual(len(bus.sent), 1)

    def test_firmware_mismatch_stops_after_two(self):
        bus = Bus([self.reply(1005), self.reply(1)])
        with self.assertRaisesRegex(ValueError, "firmware anchor"):
            self.run_reader(bus)
        self.assertEqual(len(bus.sent), 2)

    def test_timeout_keeps_attempted_frame_evidence(self):
        bus = Bus([])
        evidence = {}
        with self.assertRaises(TimeoutError):
            self.run_reader(bus, evidence=evidence)
        self.assertEqual(len(bus.sent), 1)
        self.assertEqual(evidence["frames"][0]["raw_hex"], "00010003")
        self.assertTrue(evidence["frames"][0]["sent"])
        self.assertNotIn("confirmed_can_node", evidence)

    def test_invalid_frame_flags_or_format_stop_batch(self):
        for change in [dict(data=b"\x80"), dict(is_extended_id=True), dict(is_fd=True),
                       dict(is_remote_frame=True), dict(is_error_frame=True), dict(dlc=4)]:
            with self.subTest(change=change):
                msg = self.reply(1005)
                for key, val in change.items():
                    setattr(msg, key, val)
                bus = Bus([msg])
                with self.assertRaises(ValueError):
                    self.run_reader(bus)
                self.assertEqual(len(bus.sent), 1)

    def test_unsolicited_private_frame_rejects_without_transmitting(self):
        bus = Bus([])
        bus.pending = [self.reply(1005)]
        with self.assertRaisesRegex(ValueError, "stale private"):
            self.run_reader(bus)
        self.assertEqual(bus.sent, [])

    def test_invalid_candidate_is_not_replaced_by_default_or_scan(self):
        for node in [0, 64, True, None]:
            bus = Bus([])
            with self.assertRaises(ValueError):
                self.run_reader(bus, {**self.anchor, "candidate_node": node})
            self.assertEqual(bus.sent, [])

    def test_wrong_coe_vendor_rejects_before_transmitting(self):
        bus = Bus([])
        with self.assertRaises(ValueError):
            self.run_reader(bus, {**self.anchor, "vendor": 1})
        self.assertEqual(bus.sent, [])

    def test_zero_scale_is_unknown(self):
        bus = Bus([self.reply(v) for v in [1005, 600000001, 1, 2, 5, 0]])
        with self.assertRaisesRegex(ValueError, "zero/unknown"):
            self.run_reader(bus)
        self.assertEqual(len(bus.sent), 6)

    def test_main_refuses_old_evidence_before_importing_or_opening_hardware(self):
        with tempfile.TemporaryDirectory() as directory:
            old = Path(directory) / "result.json"
            old.write_bytes(b"original evidence")
            argv = ["reader", "--toolkit", "does-not-exist", "--interface", "unused", "--allow-init",
                    "--unique-same-joint-confirmed", "--ready", str(Path(directory) / "ready.json"),
                    "--continue-file", str(Path(directory) / "continue"), "--output", str(old)]
            with patch.object(sys, "argv", argv), self.assertRaisesRegex(ValueError, "already exist"):
                p.main()
            self.assertEqual(old.read_bytes(), b"original evidence")


class PublicEntryTests(unittest.TestCase):
    def test_real_service_available_import_on_unlistened_loopback_port(self):
        # The same real import used inside identity_debug_can.main; no mocked runtime module.
        from ethercat_runtime import service_available
        self.assertTrue(callable(service_available))
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as reserved:
            reserved.bind(("127.0.0.1", 0))
            self.assertFalse(service_available(reserved.getsockname()[1]))

    def make_connection(self, calls, statusword=0x40):
        values = {(0x1018, 1): p.VENDOR.to_bytes(4, "little"), (0x1009, 0): b"1005",
                  (0x2422, 0): (600000001).to_bytes(4, "little"), (0x100B, 0): b"\x05",
                  (0x6041, 0): statusword.to_bytes(2, "little"), (0x6040, 0): b"\0\0",
                  (0x603F, 0): b"\0\0", (0x22A2, 0): b"\0\0"}

        class Connection:
            def __init__(self, interface, *, allow_init):
                calls.append((interface, allow_init))

            def __enter__(self):
                device = SimpleNamespace(sdo_read=lambda index, sub: values[(index, sub)])
                return SimpleNamespace(count=1, master=SimpleNamespace(slaves=[device]))

            def __exit__(self, *args):
                pass

        return Connection

    def run_main(self, directory, *, armed=False, owner=None, port=None):
        directory = Path(directory)
        output, ready, trigger = (directory / name for name in ("result.json", "ready.json", "continue"))
        # Valid but fabricated layout, not a copy of a connected joint's identity.
        config = (4 << 16) | (2 << 12)
        model = (1 << 24) | (2 << 20) | (1 << 16) | (1 << 12) | (1 << 8) | (1 << 4) | 1
        replies = [message(arbitration_id=0x5C5, data=v.to_bytes(4, "big") + b">")
                   for v in (1005, 600000001, 4321, config, model, 131072)]
        bus = Bus(replies)
        bus.shutdown = Mock()
        connection_calls = []
        connect = self.make_connection(connection_calls)
        bus_factory = Mock(return_value=bus)
        service = Mock(side_effect=owner or [False, False])
        argv = ["reader", "--interface", "fake-interface", "--allow-init",
                "--unique-same-joint-confirmed", "--output", str(output)]
        if port is not None:
            argv += ["--service-port", str(port)]
        if armed:
            argv += ["--ready", str(ready), "--continue-file", str(trigger)]
            original_recv = bus.recv

            def recv(wait):
                if not trigger.exists():
                    self.assertTrue(ready.is_file())
                    self.assertEqual(bus.sent, [])
                    trigger.write_text("operator confirmed power", encoding="utf-8")
                return original_recv(wait)

            bus.recv = recv
        raw_reader = p.read_queries
        modules = {"can": SimpleNamespace(Message=message),
                   "ecan_bus": SimpleNamespace(ECanBus=bus_factory),
                   "legacy_identity_decoder": SimpleNamespace(decode_identity=decode_identity),
                   "zeroerr_ethercat": SimpleNamespace(Connection=connect),
                   "ethercat_runtime": SimpleNamespace(service_available=service)}
        with patch.dict(sys.modules, modules), patch.object(sys, "argv", argv), \
                patch.object(sys, "path", list(sys.path)), contextlib.redirect_stdout(io.StringIO()), \
                patch.object(p.time, "monotonic", side_effect=lambda: bus.now), \
                patch.object(p, "read_queries", side_effect=lambda *a, **kw: raw_reader(*a, clock=lambda: bus.now, **kw)):
            code = p.main()
            loaded_paths = sys.path[:2]
        result = json.loads(output.read_text(encoding="utf-8"))
        return SimpleNamespace(code=code, result=result, bus=bus, bus_factory=bus_factory,
                               service=service, connection_calls=connection_calls, loaded_paths=loaded_paths,
                               ready=ready, trigger=trigger)

    def test_read_coe_forwards_permission_and_does_not_disable_enabled_joint(self):
        calls = []
        for permission in (False, True):
            anchor = p.read_coe("fake", self.make_connection(calls), allow_init=permission)
            self.assertEqual(anchor["candidate_node"], 5)
            self.assertEqual(calls[-1], ("fake", permission))
        with self.assertRaisesRegex(ValueError, "enabled"):
            p.read_coe("fake", self.make_connection(calls, statusword=0x27), allow_init=True)

    def test_missing_permission_or_unpaired_arm_rejected_before_transport_import(self):
        with tempfile.TemporaryDirectory() as directory:
            base = ["reader", "--interface", "fake", "--unique-same-joint-confirmed",
                    "--output", str(Path(directory) / "result.json")]
            for extra in ([], ["--allow-init", "--ready", "unused"],
                          ["--allow-init", "--continue-file", "unused"]):
                with self.subTest(extra=extra), patch.object(sys, "argv", base + extra), \
                        contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit) as raised:
                    p.main()
                self.assertEqual(raised.exception.code, 2)
            self.assertFalse((Path(directory) / "result.json").exists())

    def test_immediate_read_uses_package_root_default_port_and_records_sources(self):
        with tempfile.TemporaryDirectory() as directory:
            run = self.run_main(directory)
            self.assertEqual(run.code, 0)
            self.assertTrue(run.result["ok"])
            self.assertEqual(run.connection_calls, [("fake-interface", True)])
            self.assertEqual([call.args[0] for call in run.service.call_args_list], [8792, 8792])
            self.assertEqual(run.loaded_paths, [str(p.DEFAULT_TOOLKIT / "canopen/scripts"),
                                                str(p.DEFAULT_TOOLKIT / "ethercat/scripts")])
            self.assertFalse(run.ready.exists())
            self.assertFalse(run.trigger.exists())
            self.assertEqual(len(run.bus.sent), 6)
            self.assertEqual(len(run.result["frames"]), 12)
            self.assertEqual(run.result["CanSource"]["confirmed_node"], 5)
            self.assertEqual(run.result["parameter_sources"]["load_encoder_counts_per_rev"]["request_hex"], "0082")
            self.assertEqual(run.result["coe_anchor"]["hardware"], 1005)
            self.assertEqual(run.result["load_encoder_counts_per_rev"], 131072)
            self.assertEqual(run.result["motion_commands_sent"], 0)
            run.bus.shutdown.assert_called_once_with()

    def test_armed_read_waits_and_rechecks_the_same_custom_port(self):
        for owner_started in (False, True):
            with self.subTest(owner_started=owner_started), tempfile.TemporaryDirectory() as directory:
                run = self.run_main(directory, armed=True, owner=[False, owner_started], port=18892)
                self.assertEqual([call.args[0] for call in run.service.call_args_list], [18892, 18892])
                self.assertTrue(run.ready.is_file())
                self.assertTrue(run.trigger.is_file())
                if owner_started:
                    self.assertEqual(run.code, 1)
                    self.assertIn("owner started", run.result["error"])
                    self.assertEqual(run.connection_calls, [])
                    self.assertEqual(run.bus.sent, [])
                else:
                    self.assertEqual(run.code, 0)
                    self.assertEqual(len(run.bus.sent), 6)
                run.bus.shutdown.assert_called_once_with()

    def test_existing_owner_rejected_before_opening_can(self):
        with tempfile.TemporaryDirectory() as directory:
            run = self.run_main(directory, owner=[True])
            self.assertEqual(run.code, 1)
            self.assertIn("owner is still running", run.result["error"])
            run.bus_factory.assert_not_called()
            self.assertEqual(run.connection_calls, [])


if __name__ == "__main__":
    unittest.main()
