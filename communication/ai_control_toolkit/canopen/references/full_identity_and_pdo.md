# Multi-Joint Full Identity & Temporary PDO

This page applies to V2.1.0-rc1. New capabilities require on-hardware verification; offline simulation cannot prove actual return-stroke behavior or firmware restoration behavior.

## Entry Point for AI Agents

When a user asks to "identify connected joints", the agent should inspect the environment within existing authorization, discover nodes, and read the full model, serial number (SN), and `LoadEncRes` of every unit — without asking the user to supply technical flags, node lists, or model tables. Node IDs come from standard read-only CANopen discovery; physical unit count, bus isolation, and whether other masters exist come from user context or verified wiring facts. If any physical fact is missing, ask only for the missing item while still completing standard read-only status reads.

Full identity requires a verified exclusive, isolated bus where the node list covers all physical participants, all nodes are in `1..63`, and hardware matches the current command table (`HW 1005`). Discovery results must be grouped by adapter/channel; multiple nodes on the same bus are not an ambiguity requiring the user to pick one. Use `detect --can-candidates 1-63` or `discover --candidates 1-63` with the original connection flags to obtain responding nodes. Do not proactively scan high addresses to "prove" absence of conflicts; scan range cannot replace physical scope verification and cannot detect silent duplicate-ID devices.

Populate the command below from actual responses and physical unit count (the example `3,4,10,11` illustrates one existing setup and is not a default node set):

```text
python scripts/zeroerr.py canopen <connection_args> --can-ids 3,4,10,11 identity --expect-count 4 --full-identity --isolated-low-id-bus --output identity.json
```

On GCAN-212, this identity command remains read-only and does not take `--gcan-allow-control`. High Node IDs overlap vendor channels: for example, `0x640+3` equals the SDO request address of Node 67. If any node is out of range or physical isolation is unverified, retain the standard read result and report that full identity was not read — never auto-reassign Node IDs or guess models or encoder scales.

Each axis undergoes two sequential passes. Pass 2 first re-verifies the standard hardware/firmware anchor, then reads the remaining fields in reverse order; every field's status and value must match across both passes. The tool observes vendor reply channels for declared nodes and also checks whether their enabled PDOs occupy vendor channels. This observation does not cover the entire bus and cannot prove the absence of other masters. Because the vendor protocol does not echo indices or transaction IDs, software cannot mathematically prove attribution of arbitrary late replies; consistent two-pass results still rely on the physical isolation premise.

Any timeout, unexpected extra reply, format error, or two-pass mismatch immediately aborts subsequent requests in the batch; affected nodes are invalidated on the current connection, blocking re-acquisition on that same connection. Any reply outside the expected window or from another node invalidates the entire batch's full identity. Raw frames, request sequences, both pass results, and failure reasons are preserved. Because maximum vendor reply latency has not been characterized, the toolkit makes no "wait N seconds and safely retry" guarantee; determine the root cause and re-verify physical bus scope before starting a new connection.

## Status Contracts & Scale Binding

| Output Field | Exact Meaning |
|---|---|
| Legacy `identity.ok` / `ok_scope=standard_identity_count` | Number of standard-identified nodes matches expected count; does not prove full model or encoder scale was read |
| Legacy `inspect --single-joint` `vendor_identity.ok` / `ok_scope=legacy_model_and_serial` | Legacy compatibility: model and SN decoded cleanly; `LoadEncRes` may be missing |
| `scale_read` | Current vendor transaction actually read a positive integer `LoadEncRes`; not a license to reuse across connections |
| `vendor_identity.identity_fields_complete` | Single-pass model, SN, and `LoadEncRes` are complete; does not mean two-pass verification succeeded |
| `vendor_identity.identity_complete` | Set by the new batch entry only after two matching passes; always `false` on the legacy single-pass interface |
| Legacy `inspect.ok` / `ok_scope=parameter_acquisition` | Parameter scan was not aborted by transport errors; does not prove all parameters were readable or full identity succeeded |
| New `identity --full-identity` top-level `ok` | Standard identity count matched AND every declared node passed two-pass full identity verification |
| `nodes[].identity_complete` / `full_identity_count` | Per-axis full-identity status and total count; failed nodes expose `null` for public model/SN/scale while preserving raw evidence |
| `standard_identity_ok` | Preserves the legacy standard count result separately inside the new full-identity output |

Never infer an axis's `LoadEncRes` from another axis, a nameplate, `ProductCode`, or sibling units of the same model. `units --counts-per-rev N` is an explicit numeric calculator: it neither validates device identity nor applies mechanical reduction ratios.

For CANopen motion converted from angles using an identity record, convert each axis individually using its own `LoadEncRes` and prepend `--identity-record identity.json --isolated-identity-bus` before the motion subcommand. Prior to any enable or temporary PDO configuration, the motion connection re-reads the complete physical roster from that record, verifies per-axis CAN ID, supported standard `0x1018` identity fields, hardware/firmware versions, full model, SN, and `LoadEncRes`, and records both the source and current `acquisition_id` in the output. Any mismatch blocks motion. `0x1018:4` is not yet part of the public interface; SN comes from the adapted vendor field.

Within the same Python `Session`, call `identity_binding.ensure_identity_binding(session, args, motion_ids)` to reuse an already bound record on that connection only; any new connection must re-read. Legacy motion entry points without this option still accept raw counts without claiming angle-identity binding. This implementation provides no cross-protocol EtherCAT/CANopen scale cache.

## Temporary TPDO Entry Points

Prefer `monitor` for read-only observation. When temporary PDO capture is required and configuration/stop/disable authorization has been granted, run it only when all target axes are already disabled and complete physical bus exclusivity is verified:

```text
python scripts/zeroerr.py canopen <connection_and_control_args> --can-ids 3,4,10,11 capture-many --seconds 5 --interval-ms 100 --sources Pos,SpdActual --exclusive-pdo-bus --after stop --output-directory capture_run_01
```

Existing single-axis `capture` and `motion --method pdo` accept `--temporary-pdo --exclusive-pdo-bus --pdo-evidence <new_dir>` with `--after stop`. Single-axis entry points apply only to a verified single-axis exclusive physical bus; use `capture-many` for multi-axis buses. The Python public API is `temporary_pdo.TemporaryPdo(session, ids, fields, period_ms, evidence_directory, restore_contract="exact", exclusive_bus=True)` — invoke `prepare()`, `activate()`, and `close()` inside `finally` (or use it as a context manager). Existing `pdo-config` / `--configure-pdo` retain their explicit persistent-RAM configuration behavior — they **do not auto-restore** and must not be used as temporary transactions.

The executor first reads all four TPDOs per axis — communication subindices `1/2/3/5`, mapping count, and all 8 mapping slots (52 items total) — plus the four RPDO COB-IDs and `Statusword`; any incomplete snapshot results in zero configuration writes. Before writing, it saves `before.json` and `plan.json`, then re-reads to verify original values and disabled state. It reuses existing valid mappings or non-zero contiguous slots first, modifying only what is necessary. Allocated COB-IDs are standard 11-bit IDs in `0x181..0x57F`, avoiding default PDOs and in-use channels across the batch to ensure intra-group uniqueness; unknown bus participants remain covered by the physical scope premise.

The default `exact` contract requires all 52 items to match bit-for-bit after restoration. Because some firmware rejects writing zero back into a slot that was previously zero before receiving a non-zero mapping, the default mode rejects such plans prior to writing — it will not attempt reset, parameter save, or silent downgrade to `effective`. Only when the user explicitly accepts inactive-slot residue may `--pdo-restore-contract effective` be selected: communication parameters, mapping counts, and active mappings must match exactly, while any non-zero residue in disabled slots is enumerated item by item. Unsupported zero-slot restoration capabilities are reported transparently as unsupported.

Before every write, the object is marked `touched` and logged with object address, bytes, timestamp, and attempt status; exceptions occurring after transmission are treated as potentially written. On completion, exception, or cancellation, Halt is attempted per touched axis, followed by per-axis disable and standstill confirmation; failure on one axis never skips the remaining axes. Only axes confirmed safe proceed to restoration. Restoration order: disable PDO, zero mapping count if mappings changed, restore non-zero original slots, restore original count, restore communication parameters, verify effective configuration, and finally restore original COB-ID (including bit31). Every field is read back and classified; read failure is recorded as `unknown` (never as restored). Failed PDOs are left disabled where possible while bounded cleanup continues for remaining PDOs/axes.

Results report `prepare_ok`, `cleanup_ok`, `restoration[].exact_restored`, `effective_restored`, `inactive_residue`, and `restore_contract_met` independently. If sampling fails while restoration succeeds, top-level status still fails. `exact` covers only the 52 items listed above; cleanup leaves axes disabled in PRE-OP and does not restore prior operational state or un-snapshotted objects. Under power loss, forced process termination, loss of communication, or unconfirmed standstill, software cannot guarantee restoration; persisted snapshots and logs support manual audit without auto-reconnecting or replaying.

## Node ID Recommendations

Valid CANopen Node IDs span `1..127`; every device on the same bus must have a unique ID, even for identical models. Manuals do not require contiguous numbering, so existing IDs like `3/4/10/11` can be kept (`1/2/3/4` on new systems is purely for convenience). The `1..63` range is solely a compatibility recommendation for this toolkit's legacy vendor identity channel. If duplicate IDs are discovered, connect each module individually to reassign IDs per the manual before re-assembling the bus — this toolkit never auto-changes Node IDs. References: User Manual V3.44 §6.2, §26.1.2 and CANopen Manual V1.10 §8.2.10.
