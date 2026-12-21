"""Look up an eRob drive or communication code in its reporting register or protocol."""
from functools import lru_cache
import json
from pathlib import Path


# Display name, dictionary group, hexadecimal width (zero for decimal), example.
CODE_SOURCES = {
    "Drive ErrorCode (hex)": ("codes", 4, "0x8500"),
    "Controller ConFlt (dec)": ("controller_codes", 0, "1020"),
    "Drive WarnCode (hex)": ("firmware_warning_codes", 4, "0xFF00"),
    "CANopen EMCY (hex)": ("canopen_emcy", 4, "0x8130"),
    "EtherCAT AL (hex)": ("ethercat_al_status", 4, "0x001B"),
    "SDO Abort Code (hex)": ("sdo_abort", 8, "0x06020000"),
}


@lru_cache(maxsize=1)
def _dictionary():
    path = Path(__file__).parent / "reference" / "faults.json"
    return json.loads(path.read_text(encoding="utf-8"))


def explain(group, code, width):
    key = f"0x{code:0{width}X}" if width else str(code)
    records = _dictionary()[group].get(key)
    if not records:
        return f"Undefined in this dictionary: {key}"
    meanings = []
    for record in records:
        text = record.get("description") or record.get("description_zh", "")
        if group == "sdo_abort" and len(records) > 1:
            text = f"{record['protocol']} · {text}"
        details = []
        if len(records) > 1 and "controller_code" in record:
            details.append(f"ConFlt={record['controller_code']}")
        if record.get("discrimination"):
            details.append(record["discrimination"])
        if details:
            text += " (" + ", ".join(details) + ")"
        if text not in meanings:
            meanings.append(text)
    return " / ".join(meanings)


def explain_drive(code):
    return explain("codes", code, 4)
