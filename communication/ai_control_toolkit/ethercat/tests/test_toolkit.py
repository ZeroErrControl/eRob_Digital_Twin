import sys
import unittest
from unittest.mock import patch, Mock
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import zeroerr_ethercat as cli
from zeroerr_ethercat import dictionary, resolve, encode, decode, parser, as_text, normalize_interface, Connection
from ethercat_runtime import Runtime, position_target


class ToolkitTests(unittest.TestCase):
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
            with Connection("en5"):
                pass
        backend.Master.return_value.open.assert_called_once_with("en5")
        backend.Master.return_value.close.assert_called_once()

    def test_mac_permission_error(self):
        backend = Mock()
        backend.Master.return_value.open.side_effect = OSError("permission denied")
        with patch.object(cli.sys, "platform", "darwin"), patch.object(cli, "backend", return_value=backend):
            with self.assertRaisesRegex(RuntimeError, "sudo"):
                with Connection("en5"):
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
        args = parser().parse_args(["capture", "--seconds", "5", "--output", "out.csv"])
        self.assertFalse(args.stop_after_capture)

    def test_explicit_stop_capture(self):
        args = parser().parse_args(["capture", "--seconds", "5", "--output", "out.csv", "--stop-after-capture"])
        self.assertTrue(args.stop_after_capture)

    def test_relative_position(self):
        self.assertEqual(position_target(98784, 10000, True), 108784)
        self.assertEqual(position_target(98784, 10000, False), 10000)

    def test_default_free_run(self):
        self.assertEqual(parser().parse_args(["connect"]).sync, "free")

    def test_disable_waits_for_brake_output(self):
        obj = Runtime.__new__(Runtime)
        obj.enabled = True
        obj.outputs = {0x60FF: 10000, 0x6071: 0, 0x6040: 15}
        obj.snapshot = {"Statusword": 0x40}
        values = iter([0, 1])
        reads, delays = [], []
        def read(ref):
            reads.append(ref)
            return next(values)
        obj.read_value = read
        obj.pump_for = delays.append
        obj.pump_until = lambda predicate, seconds, label: self.assertTrue(predicate())
        obj.disable_drive()
        self.assertEqual(reads, ["0x60FE", "0x60FE"])
        self.assertEqual(delays, [0.01, 0.31])
        self.assertEqual(obj.outputs[0x6040], 0)
        self.assertFalse(obj.enabled)

    def test_pdo_sizes(self):
        obj = Runtime.__new__(Runtime)
        self.assertEqual(sum(x[2] for x in obj.pdo_layout([0x1605])), 16)
        self.assertEqual(sum(x[2] for x in obj.pdo_layout([0x1A06, 0x1A1F, 0x1A07])), 22)

    def test_adapter_text(self):
        self.assertEqual(as_text(b"test"), "test")
        self.assertEqual(as_text("test"), "test")

    def test_integer_range(self):
        with self.assertRaises(OverflowError):
            encode(2 ** 31, resolve("Speed"))

    def test_dictionary_unique(self):
        values = list(dictionary().values())
        self.assertEqual(len(values), len({(x["index"], x["subindex"]) for x in values}))


if __name__ == "__main__":
    unittest.main()
