"""Look up an eRob drive or communication code in its reporting register or protocol."""
from functools import lru_cache
import json
from pathlib import Path


# Display name, dictionary group, hexadecimal width (zero for decimal), example.
CODE_SOURCES = {
    "驱动 ErrorCode（十六进制）": ("codes", 4, "0x8500"),
    "控制器 ConFlt（十进制）": ("controller_codes", 0, "1020"),
    "驱动 WarnCode（十六进制）": ("firmware_warning_codes", 4, "0xFF00"),
    "CANopen EMCY（十六进制）": ("canopen_emcy", 4, "0x8130"),
    "EtherCAT AL（十六进制）": ("ethercat_al_status", 4, "0x001B"),
    "SDO 中止码（十六进制）": ("sdo_abort", 8, "0x06020000"),
}


@lru_cache(maxsize=1)
def _dictionary():
    path = Path(__file__).parent / "reference" / "faults.json"
    return json.loads(path.read_text(encoding="utf-8"))


def explain(group, code, width):
    key = f"0x{code:0{width}X}" if width else str(code)
    records = _dictionary()[group].get(key)
    if not records:
        return f"本版字典未定义 {key}"
    meanings = []
    for record in records:
        text = record["description_zh"]
        if group == "sdo_abort" and len(records) > 1:
            text = f"{record['protocol']} · {text}"
        details = []
        if len(records) > 1 and "controller_code" in record:
            details.append(f"ConFlt={record['controller_code']}")
        if record.get("discrimination"):
            details.append(record["discrimination"])
        if details:
            text += "（" + "，".join(details) + "）"
        if text not in meanings:
            meanings.append(text)
    return " / ".join(meanings)


def explain_drive(code):
    return explain("codes", code, 4)
