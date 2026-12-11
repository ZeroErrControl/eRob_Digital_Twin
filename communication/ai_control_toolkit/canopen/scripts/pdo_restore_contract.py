"""Pure offline TPDO restoration classification; does not read or write a drive.

Scope: the four TPDOs used by Session.configure_pdo, their communication
subindices 1/2/3/5 and mapping subindices 0..8. This is not an automatic restore
feature or a claim about all device memory, NMT state, or persistent storage.
"""


def _ref(index, sub):
    return f"0x{index:04X}:{sub}"


def required_refs():
    return tuple(ref for slot in range(4) for ref in (
        *(_ref(0x1800 + slot, sub) for sub in (1, 2, 3, 5)),
        *(_ref(0x1A00 + slot, sub) for sub in range(9))))


def classify_pdo_restore(before, after):
    """Require independent raw readbacks, including inactive mapping slots.

    A missing or failed read is unknown, never evidence of equality. Effective
    equality means communication values, mapping counts and active entries are
    equal within the stated scope. Inactive slot residue prevents exact equality.
    """
    required = required_refs()
    invalid = {name: [ref for ref in required if isinstance(values.get(ref), bool)
                     or not isinstance(values.get(ref), int)
                     or not 0 <= values[ref] <= 0xFFFFFFFF]
               for name, values in (("before", before), ("after", after))}
    for name, values in (("before", before), ("after", after)):
        invalid[name].extend(_ref(0x1A00 + slot, 0) for slot in range(4)
                             if _ref(0x1A00 + slot, 0) not in invalid[name]
                             and values[_ref(0x1A00 + slot, 0)] > 8)
    result = {"scope": "four_TPDOs_comm_1_2_3_5_mapping_0_to_8",
              "effective_restored": None, "exact_restored": None,
              "unverified_fields": invalid, "differences": [], "inactive_residue": []}
    if any(invalid.values()):
        result["status"] = "unknown_incomplete_snapshot"
        return result
    effective_refs = set()
    for slot in range(4):
        effective_refs.update(_ref(0x1800 + slot, sub) for sub in (1, 2, 3, 5))
        count_ref = _ref(0x1A00 + slot, 0)
        effective_refs.add(count_ref)
        effective_refs.update(_ref(0x1A00 + slot, sub) for sub in range(1, before[count_ref] + 1))
    for ref in required:
        if before[ref] != after[ref]:
            row = {"object": ref, "before": before[ref], "after": after[ref],
                   "affects_effective_mapping": ref in effective_refs}
            result["differences"].append(row)
            if ref not in effective_refs:
                result["inactive_residue"].append(row)
    result["effective_restored"] = not any(r["affects_effective_mapping"] for r in result["differences"])
    result["exact_restored"] = not result["differences"]
    result["status"] = ("exact_in_scope" if result["exact_restored"] else
                        "effective_with_residue" if result["effective_restored"] else "restore_failed")
    return result
