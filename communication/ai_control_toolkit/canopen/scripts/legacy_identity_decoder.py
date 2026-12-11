"""Offline decoder derived from eTuner V13.80 managed IL.

Source methods: DataRefresh.GetModuleSerialNumber (638) and GetModuleModel
(639). This module never opens a device or imports a transport. It is stricter
than the UI: unrecognised enum fields produce no complete identity string.
"""

from __future__ import annotations

from collections.abc import Mapping, Sequence


_SIZE = {1: "70", 2: "80", 3: "90", 4: "110", 5: "142", 6: "170", 7: "70", 8: "70", 9: "80"}
_FAMILY = {**_SIZE, 7: "70F", 8: "70S", 9: "80F"}
_SERIAL_SIZE = {1: "070", 2: "080", 3: "090", 4: "110", 5: "142", 6: "170", 7: "070", 8: "070", 9: "080"}
# The extended serial branch in eTuner omits the leading zero for size 80/90.
_EXTENDED_SERIAL_SIZE = {**_SERIAL_SIZE, 2: "80", 3: "90"}
_RATIO = {1: 50, 2: 80, 3: 100, 4: 120, 5: 160}
_INSTALL = {1: "I", 2: "T", 3: "BI", 4: "BT", 5: "L"}


def _word(value: int | None, name: str, bits: int = 32) -> int | None:
    if value is None:
        return None
    if isinstance(value, bool) or not isinstance(value, int):
        raise TypeError(f"{name} must be an integer or None")
    if not 0 <= value < 1 << bits:
        raise ValueError(f"{name} must fit an unsigned {bits}-bit field")
    return value


def decode_serial_number(sequence: int | None, configuration: int | None) -> dict:
    """Decode CustomArray[1] and [2]; zero/missing values remain unknown."""
    sequence = _word(sequence, "CustomArray[1]")
    configuration = _word(configuration, "CustomArray[2]", 20)
    if not sequence or not configuration:
        return {"value": None, "status": "unavailable", "reason": "missing_or_zero_serial_fields"}
    if sequence > 99_999_999:
        return {"value": None, "status": "invalid", "reason": "sequence_exceeds_eight_decimal_digits"}
    size_code = configuration >> 16 & 0xF
    install_code = configuration >> 8 & 0xF
    suffix = str(sequence).zfill(8)
    if install_code == 0:
        prefix = _SERIAL_SIZE.get(size_code)
        return {
            "value": prefix + suffix if prefix else None,
            "status": "decoded" if prefix else "unknown_enum",
            "format": "legacy_numeric",
        }
    prefix = _EXTENDED_SERIAL_SIZE.get(size_code)
    install = {k: v for k, v in _INSTALL.items() if k <= 4}.get(install_code)
    variant = {1: "A", 2: "B"}.get(configuration & 0xF)
    valid = all((prefix, install, variant))
    return {
        "value": f"eRob{prefix}{install}1{variant}{suffix}" if valid else None,
        "status": "decoded" if valid else "unknown_enum",
        "format": "extended",
    }


def decode_model(configuration: int | None, model_configuration: int | None) -> dict:
    """Decode CustomArray[2] and [5] into components and a complete model."""
    configuration = _word(configuration, "CustomArray[2]", 20)
    model_configuration = _word(model_configuration, "CustomArray[5]", 28)
    if not configuration or not model_configuration:
        return {"value": None, "status": "unavailable", "reason": "missing_or_zero_model_fields", "components": {}}
    size_code = configuration >> 16 & 0xF
    components = {
        "joint_size": _SIZE.get(size_code),
        "family": _FAMILY.get(size_code),
        "gearbox": {1: "F", 2: "H"}.get(model_configuration >> 20 & 0xF),
        "reduction_ratio": _RATIO.get(configuration >> 12 & 0xF),
        "installation": _INSTALL.get(model_configuration >> 24 & 0xF),
        "brake": {1: "F", 2: "B"}.get(model_configuration >> 16 & 0xF),
        "output_encoder": {1: "S", 2: "M", 3: "HS", 4: "HM"}.get(model_configuration & 0xF),
        "bore_code": {1: "18"}.get(model_configuration >> 12 & 0xF),
        "communication": {1: "E", 2: "C"}.get(model_configuration >> 8 & 0xF),
        "torque_sensor": {1: "N", 2: "T"}.get(model_configuration >> 4 & 0xF),
    }
    unknown = [name for name, value in components.items() if value is None]
    value = None
    if not unknown:
        c = components
        value = (f"eRob{c['joint_size']}{c['gearbox']}{c['reduction_ratio']}{c['installation']}"
                 f"-{c['brake']}{c['output_encoder']}-{c['bore_code']}{c['communication']}{c['torque_sensor']}")
    return {"value": value, "status": "decoded" if value else "unknown_enum", "components": components, "unknown_fields": unknown}


def decode_identity(custom_array: Mapping[int, int | None], *, legacy_idsave: int | None = None,
                    legacy_module_version: Sequence[int] = ()) -> dict:
    """Pure integration entry point; unavailable version fields are not guessed."""
    words = {i: _word(custom_array.get(i), f"CustomArray[{i}]") for i in (1, 2, 5, 6, 7, 8, 9)}
    _word(legacy_idsave, "IDsave[2]")
    legacy_parts = [_word(v, "ModuleVersion component") for v in legacy_module_version]
    version_words = [words[8], words[9]]
    # The present research covers model/SN decoding. Nonzero new version words
    # require a separately verified decoder; zero must never mean a known v0.
    version_reason = "missing_or_zero_version_fields" if not any(version_words) else "version_decoder_not_implemented"
    return {
        "provenance": "decoded_from_vendor_read_values_using_etuner_v13_80_layout",
        "serial_number": decode_serial_number(words[1], words[2]),
        "model": decode_model(words[2], words[5]),
        "module_version": {"value": None, "status": "unavailable", "reason": version_reason, "raw_words": version_words},
        "legacy_idsave": {"value": legacy_idsave or None, "raw": legacy_idsave},
        "legacy_module_version": {"raw_components": legacy_parts, "etuner_concatenation": "".join(map(str, legacy_parts)) if legacy_parts and all(v is not None for v in legacy_parts) else None,
                                  "meaning": "legacy_UI_field_only_not_a_replacement_for_module_version"},
        "raw_custom_array": words,
    }
