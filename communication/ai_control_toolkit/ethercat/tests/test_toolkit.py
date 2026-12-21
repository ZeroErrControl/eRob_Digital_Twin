import contextlib
import io
import json
import sys
import unittest
from unittest.mock import patch, Mock
from pathlib import Path
from types import SimpleNamespace

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import zeroerr_ethercat as cli
from zeroerr_ethercat import dictionary, resolve, encode, decode, parser, as_text, normalize_interface, Connection
from ethercat_runtime import Axis, Runtime, pdo_layout, position_target
import ethercat_runtime as runtime


class ToolkitTests(unittest.TestCase):
    def test_connect_reuses_service_without_opening_adapter(self):
        args = SimpleNamespace(interface="en5", slave=1, port=8792)
        status = {"ok": True, "interface": "en5", "slave": 1}
        with patch.object(runtime, "service_available", return_value=True), \
                patch.object(runtime, "request", return_value=status) as request, \
                patch.object(runtime.subprocess, "Popen") as start:
            self.assertEqual(runtime.connect_service(args), status)
        start.assert_not_called()
        request.assert_called_once_with(8792, {"action": "status", "interface": "en5", "slave": 1})

    def test_mac_background_service_uses_same_python_and_detaches(self):
        args = SimpleNamespace(interface="en5", slave=1, port=8792, period_ms=2, sync="free", allow_init=True)
        process = Mock(pid=123)
        process.stdout.readline.return_value = '{"ok": true}\n'
        with patch.object(runtime.sys, "platform", "darwin"), \
                patch.object(runtime.sys, "executable", "/Users/operator/Module Tools/.venv/bin/python"), \
                patch.object(runtime, "service_available", return_value=False), \
                patch.object(runtime.subprocess, "Popen", return_value=process) as start:
            result = runtime.connect_service(args)
        command = start.call_args.args[0]
        self.assertEqual(command[0], "/Users/operator/Module Tools/.venv/bin/python")
        self.assertEqual(command[command.index("--interface") + 1], "en5")
        self.assertTrue(start.call_args.kwargs["start_new_session"])
        self.assertEqual(start.call_args.kwargs["stdin"], runtime.subprocess.DEVNULL)
        self.assertEqual(result["pid"], 123)

    def test_macos_interface_unchanged(self):
        with patch.object(cli.sys, "platform", "darwin"):
            self.assertEqual(normalize_interface("en5"), "en5")

    def test_windows_interface(self):
        with patch.object(cli.sys, "platform", "win32"):
            self.assertEqual(normalize_interface("{abc}"), "\\Device\\NPF_{abc}")
            self.assertEqual(normalize_interface("\\Device\\NPF_{abc}"), "\\Device\\NPF_{abc}")

    def test_mac_master_open_uses_en_name(self):
        backend = Mock()
        backend.Master.return_value.config_init.return_value = 1
        with patch.object(cli.sys, "platform", "darwin"), patch.object(cli, "backend", return_value=backend):
            with Connection("en5", allow_init=True):
                pass
        backend.Master.return_value.open.assert_called_once_with("en5")
        backend.Master.return_value.close.assert_called_once()

    def test_mac_permission_error(self):
        backend = Mock()
        backend.Master.return_value.open.side_effect = OSError("permission denied")
        with patch.object(cli.sys, "platform", "darwin"), patch.object(cli, "backend", return_value=backend):
            with self.assertRaisesRegex(RuntimeError, "sudo"):
                with Connection("en5", allow_init=True):
                    pass

    def test_signed_velocity(self):
        obj = resolve("Speed")
        self.assertEqual(decode(encode(-10000, obj), obj), -10000)

    def test_current_signed(self):
        obj = resolve("TargetTorque")
        self.assertEqual(encode(-20, obj), b"\xec\xff")

    def test_alias_and_index(self):
        self.assertEqual(resolve("Pos"), resolve("0x6064:0"))
        self.assertEqual(resolve("speed"), resolve("60FF"))

    def test_assignment_array(self):
        self.assertEqual(resolve("1C12:0")["bits"], 8)
        self.assertEqual(resolve("1C12:1")["bits"], 16)
        self.assertEqual(resolve("1C13:31")["datatype"], "UINT")

    def test_readonly(self):
        with self.assertRaises(ValueError):
            encode(2, resolve("Pos"))

    def test_capture_preserves_motion(self):
        args = parser().parse_args(["capture", "--seconds", "5", "--output", "out.csv", "--after", "preserve"])
        self.assertEqual(args.after, "preserve")

    def test_explicit_stop_capture(self):
        args = parser().parse_args(["capture", "--seconds", "5", "--output", "out.csv", "--after", "stop"])
        self.assertEqual(args.after, "stop")

    def test_relative_position(self):
        self.assertEqual(position_target(98784, 10000, True), 108784)
        self.assertEqual(position_target(98784, 10000, False), 10000)

    def test_default_free_run(self):
        self.assertEqual(parser().parse_args(["connect"]).sync, "free")

    def test_disable_waits_manual_interval(self):
        axis = Axis.__new__(Axis)
        axis.number = 1
        axis.enabled = True
        axis.outputs = {0x60FF: 10000, 0x6071: 0, 0x6040: 15}
        axis.snapshot = {"Statusword": 0x40}
        values = iter([0, 1])
        reads, delays = [], []
        def read(ref):
            reads.append(ref)
            return next(values)
        axis.read_value = read
        obj = Runtime.__new__(Runtime)
        obj.axes = [axis]
        obj.pump_for = delays.append
        obj.pump_until = lambda predicate, seconds, label: self.assertTrue(predicate())
        obj.disable_drive(axis)
        self.assertEqual(reads, [])
        self.assertEqual(delays, [0.31])
        self.assertEqual(axis.outputs[0x6040], 0)
        self.assertFalse(axis.enabled)

    def test_pdo_sizes(self):
        self.assertEqual(sum(x[2] for x in pdo_layout((0x1605,))), 16)
        self.assertEqual(sum(x[2] for x in pdo_layout((0x1A06, 0x1A1F, 0x1A07))), 22)

    def test_position_overflow_does_not_poison_pdo(self):
        axis = Axis.__new__(Axis)
        axis.number = 1
        axis.outputs = {0x607A: 0, 0x60FF: 0, 0x6071: 0, 0x6072: 0, 0x6040: 0, 0x6060: 1}
        axis.snapshot = {"Pos": 2**31 - 1}
        axis.rx = pdo_layout((0x1605,))
        axis.write_value = Mock()
        obj = Runtime.__new__(Runtime)
        obj.axes = [axis]
        obj.jobs = {}
        obj.connection = SimpleNamespace(interface="en5")
        obj.enable = Mock()
        with self.assertRaises(OverflowError):
            obj.handle({"action": "motion", "slave": 1, "mode": "position", "target": 1, "relative": True,
                        "speed": 1000, "after": "preserve"})
        self.assertEqual(axis.outputs[0x607A], 0)
        self.assertEqual(len(axis.encode_outputs()), 16)

    def test_dc_sync_selection(self):
        obj = Runtime.__new__(Runtime)
        obj.sync = "dc"
        device = Mock()
        obj.configure(device)
        device.sdo_write.assert_any_call(0x1C32, 1, b"\x02\x00")
        device.sdo_write.assert_any_call(0x1C33, 1, b"\x02\x00")

    def test_adapter_text(self):
        self.assertEqual(as_text(b"test"), "test")
        self.assertEqual(as_text("test"), "test")

    def test_integer_range(self):
        with self.assertRaises(OverflowError):
            encode(2 ** 31, resolve("Speed"))

    def test_dictionary_unique(self):
        values = list(dictionary().values())
        self.assertEqual(len(values), len({(x["index"], x["subindex"]) for x in values}))

    def test_offline_no_device_is_reported(self):
        backend = Mock()
        backend.Master.return_value.config_init.return_value = 0
        with patch.object(runtime, "service_available", return_value=False), \
                patch.object(cli, "backend", return_value=backend), contextlib.redirect_stdout(io.StringIO()) as out:
            code = cli.main(["--interface", "en5", "--allow-init", "discover"])
        result = json.loads(out.getvalue().strip().splitlines()[-1])
        self.assertEqual(code, 1)
        self.assertFalse(result["ok"])
        self.assertIn("0 EtherCAT slaves", result["error"])
        backend.Master.return_value.close.assert_called_once()

    def test_offline_ambiguous_motion_sends_nothing(self):
        backend = Mock()
        with patch.object(runtime, "request", side_effect=RuntimeError("Persistent communication service unavailable")) as request, \
                patch.object(cli, "backend", return_value=backend), contextlib.redirect_stdout(io.StringIO()) as out:
            code = cli.main(["--interface", "en5", "motion", "velocity", "--speed", "1000", "--after", "preserve"])
        self.assertEqual(code, 1)
        self.assertIsNone(request.call_args.args[1]["slave"])
        backend.Master.assert_not_called()  # no direct master is opened for a motion command
        self.assertIn("Persistent communication service unavailable", json.loads(out.getvalue())["error"])

    def test_roundtrip_refuses_rx_pdo_objects(self):
        for ref in ("TargetPosition", "Speed", "TargetTorque", "Controlword", "OperationMode", "0x6072"):
            with self.assertRaisesRegex(ValueError, "cyclic PDO"):
                runtime.roundtrip(Mock(), Mock(), ref, 1)


if __name__ == "__main__":
    unittest.main()
