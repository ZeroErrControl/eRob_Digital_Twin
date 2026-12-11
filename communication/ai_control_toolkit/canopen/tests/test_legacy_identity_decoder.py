import unittest
import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))

from legacy_identity_decoder import decode_identity, decode_model, decode_serial_number


class DecoderTests(unittest.TestCase):
    def test_captured_values_independent_label_comparison(self):
        result = decode_identity({1: 70930, 2: 471121, 5: 17961490, 6: 5, 7: 1, 8: 0, 9: 0},
                                 legacy_idsave=0, legacy_module_version=[2, 0, 11, 4])
        self.assertEqual(result["serial_number"]["value"], "07000070930")
        self.assertEqual(result["model"]["value"], "eRob70F100I-BM-18CN")
        self.assertEqual(result["model"]["components"]["family"], "70F")
        self.assertEqual(result["model"]["components"]["reduction_ratio"], 100)
        self.assertIsNone(result["module_version"]["value"])
        self.assertEqual(result["module_version"]["reason"], "missing_or_zero_version_fields")
        self.assertIsNone(result["legacy_idsave"]["value"])
        self.assertEqual(result["legacy_module_version"]["etuner_concatenation"], "20114")

    def test_synthetic_other_configuration(self):
        self.assertEqual(decode_model(0x23021, 0x2221121)["value"], "eRob80H100T-BS-18ET")

    def test_extended_serial_branch(self):
        self.assertEqual(decode_serial_number(1234, 0x13121)["value"], "eRob070I1A00001234")

    def test_zero_fields_do_not_create_identity(self):
        result = decode_identity({1: 0, 2: 0, 5: 0, 8: 0, 9: 0})
        self.assertIsNone(result["model"]["value"])
        self.assertIsNone(result["serial_number"]["value"])

    def test_missing_model_preserves_available_serial(self):
        result = decode_identity({1: 12, 2: 0x73051})
        self.assertEqual(result["serial_number"]["value"], "07000000012")
        self.assertIsNone(result["model"]["value"])

    def test_unknown_install_enum_prevents_full_model(self):
        result = decode_model(0x73051, 0xF121212)
        self.assertIsNone(result["value"])
        self.assertIn("installation", result["unknown_fields"])

    def test_unknown_brake_enum_prevents_full_model(self):
        result = decode_model(0x73051, 0x1101212)
        self.assertIsNone(result["value"])
        self.assertIn("brake", result["unknown_fields"])

    def test_unknown_serial_enum(self):
        self.assertIsNone(decode_serial_number(12, 0xF3051)["value"])

    def test_negative_rejected(self):
        with self.assertRaises(ValueError):
            decode_model(-1, 0x1121212)

    def test_reserved_high_bits_rejected(self):
        with self.assertRaises(ValueError):
            decode_model(0x173051, 0x1121212)

    def test_boolean_rejected(self):
        with self.assertRaises(TypeError):
            decode_serial_number(True, 0x73051)

    def test_oversize_sequence_not_silently_truncated(self):
        self.assertIsNone(decode_serial_number(100000000, 0x73051)["value"])

    def test_new_nonzero_version_not_guessed_from_legacy(self):
        result = decode_identity({8: 1, 9: 0}, legacy_module_version=[2, 0, 11, 4])
        self.assertIsNone(result["module_version"]["value"])
        self.assertEqual(result["module_version"]["reason"], "version_decoder_not_implemented")


if __name__ == "__main__":
    unittest.main(verbosity=2)
