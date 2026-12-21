"""Bounded temporary TPDO configuration with persisted before-images and cleanup.

This module never opens a transport. Callers supply one exclusive, already
disabled session. Unknown zero-entry restore capability is treated as unsupported.
Configuration writes affect only TPDO records; cleanup also sends Halt, disable
and per-node NMT. There is no reset or persistent save.
"""
from collections import Counter
from datetime import datetime, timezone
import json
from pathlib import Path
import time
from uuid import uuid4

from pdo_restore_contract import classify_pdo_restore, required_refs


def ref(index, sub):
    return f"0x{index:04X}:{sub}"


def error(exc):
    return f"{type(exc).__name__}: {exc}"


def read_pdo_snapshot(session, node_ids):
    """Read all before-images before any write; failures remain explicit."""
    ids = list(node_ids)
    if not ids or len(ids) != len(set(ids)) or any(type(n) is not int or not 1 <= n <= 127 for n in ids):
        raise ValueError("Temporary PDO requires a unique list of valid node IDs")
    result = {"nodes": [], "node_ids": ids, "captured_at": datetime.now(timezone.utc).isoformat()}
    for node in ids:
        row = {"can_id": node, "values": {}, "rpdo_cobids": {}, "errors": {}}
        with session.focus(node):
            for key in (*required_refs(), *(ref(0x1400 + slot, 1) for slot in range(4)), "Statusword"):
                try:
                    value = session.read(key)
                    if type(value) is not int or not 0 <= value <= 0xFFFFFFFF:
                        raise ValueError("Did not return a valid unsigned integer")
                    if key == "Statusword":
                        row["statusword"] = value
                    elif key.startswith("0x14"):
                        row["rpdo_cobids"][key] = value
                    else:
                        row["values"][key] = value
                except Exception as exc:
                    row["errors"][key] = error(exc)
        result["nodes"].append(row)
    result["ok"] = all(not row["errors"] for row in result["nodes"])
    return result


def plan_pdo_capture(snapshot, entries, period_ms, restore_contract="exact"):
    """Pure planner. entries are validated OD mapping words in requested order."""
    if restore_contract not in ("exact", "effective"):
        raise ValueError("PDO restore contract must be 'exact' or 'effective'")
    if type(period_ms) is not int or not 1 <= period_ms <= 6553:
        raise ValueError("PDO period must be 1..6553 ms")
    entries = list(entries)
    if not entries or len(entries) != len(set(entries)) or any(type(v) is not int or not 0 < (v & 255) <= 64 for v in entries):
        raise ValueError("PDO mapping list is invalid or contains duplicates")
    if not snapshot.get("ok"):
        raise ValueError("PDO before-image snapshot is incomplete; configuration skipped")
    planned = []
    active_producers = []
    for row in snapshot["nodes"]:
        for slot in range(4):
            cob = row["values"][ref(0x1800 + slot, 1)]
            if not cob & 0x80000000:
                active_producers.append(cob & 0x1FFFFFFF)
    if len(active_producers) != len(set(active_producers)):
        raise ValueError("Original configuration already has duplicate active TPDO COB-IDs; refusing temporary modification and restoration of a conflicting configuration")
    for row in snapshot["nodes"]:
        original = row["values"]
        if row.get("statusword", 0) & 0x6F != 0x40:
            raise ValueError(f"Node {row['can_id']} is not confirmed disabled; temporary PDO configuration skipped")
        if classify_pdo_restore(original, original)["exact_restored"] is not True:
            raise ValueError("Original PDO snapshot contains invalid values")
        desired, selected, remaining = dict(original), {}, list(entries)
        # Prefer the already active map, or an existing nonzero prefix when inactive.
        for slot in range(4):
            count = original[ref(0x1A00 + slot, 0)]
            words = [original[ref(0x1A00 + slot, sub)] for sub in range(1, 9)]
            if count:
                words = words[:count]
            else:
                words = words[:next((i for i, value in enumerate(words) if value == 0), 8)]
            valid = words and all(0 < (v & 255) <= 64 for v in words) and sum(v & 255 for v in words) <= 64
            if valid and any(word in remaining for word in words):
                selected[slot] = words
                remaining = [word for word in remaining if word not in words]
        # Fill unused PDOs. Exact mode never writes a nonzero value over an original zero.
        while remaining:
            group, bits = [], 0
            for word in remaining:
                if bits + (word & 255) > 64:
                    break
                group.append(word)
                bits += word & 255
            candidates = [slot for slot in range(4) if slot not in selected and
                          (restore_contract == "effective" or all(
                              original[ref(0x1A00 + slot, sub)] != 0 for sub in range(1, len(group) + 1)))]
            if not candidates:
                raise ValueError(f"Node {row['can_id']} cannot satisfy the {restore_contract} restore contract; refusing to write new mapping into originally zero slots")
            selected[candidates[0]] = group
            remaining = remaining[len(group):]
        for slot, words in selected.items():
            for sub, word in enumerate(words, 1):
                desired[ref(0x1A00 + slot, sub)] = word
            desired[ref(0x1A00 + slot, 0)] = len(words)
            com = 0x1800 + slot
            if not (original[ref(com, 2)] in (254, 255) and original[ref(com, 5)] == period_ms
                    and original[ref(com, 3)] <= period_ms * 10):
                desired.update({ref(com, 2): 255, ref(com, 3): period_ms * 10, ref(com, 5): period_ms})
        planned.append({"can_id": row["can_id"], "original": original, "desired": desired,
                        "selected_pdos": [slot + 1 for slot in selected], "selected_slots": list(selected)})

    # A disabled common factory COB-ID is not safe to activate on several nodes.
    ids = snapshot["node_ids"]
    blocked = {0, 0x80, 0x100}
    blocked.update(base + n for n in ids for base in (0x80, 0x580, 0x600, 0x700, 0x5C0, 0x640))
    for row, plan in zip(snapshot["nodes"], planned):
        for cob in row["rpdo_cobids"].values():
            if not cob & 0x80000000:
                blocked.add(cob & 0x1FFFFFFF)
        for slot in range(4):
            cob = row["values"][ref(0x1800 + slot, 1)]
            if slot not in plan["selected_slots"] and not cob & 0x80000000:
                blocked.add(cob & 0x1FFFFFFF)
    claims = Counter(plan["original"][ref(0x1800 + slot, 1)] & 0x1FFFFFFF
                     for plan in planned for slot in plan["selected_slots"])
    default_owners = {base + n: (n, slot, kind) for n in ids for slot in range(4)
                      for kind, base in (("tpdo", 0x180 + 0x100 * slot), ("rpdo", 0x200 + 0x100 * slot))}
    for plan in planned:
        for slot in plan["selected_slots"]:
            key = ref(0x1800 + slot, 1)
            old = plan["original"][key]
            identifier = old & 0x1FFFFFFF
            owner = (plan["can_id"], slot, "tpdo")
            default_conflict = identifier in default_owners and default_owners[identifier] != owner
            if (not 0x181 <= identifier <= 0x57F or old & 0x20000000 or
                    claims[identifier] > 1 or identifier in blocked or default_conflict):
                identifier = 0x180 + slot * 0x100 + plan["can_id"]
            if identifier in blocked or not 0x181 <= identifier <= 0x57F:
                raise ValueError(f"No verified conflict-free temporary TPDO{slot + 1} COB-ID available for node {plan['can_id']}")
            blocked.add(identifier)
            plan["desired"][key] = (old & 0x40000000) | identifier
        plan["changes"] = {key: {"before": value, "after": plan["desired"][key]}
                           for key, value in plan["original"].items() if value != plan["desired"][key]}
        plan["expected_inactive_residue"] = [key for key, delta in plan["changes"].items()
            if key.startswith("0x1A") and not key.endswith(":0") and delta["before"] == 0]
    return {"node_ids": ids, "nodes": planned, "restore_contract": restore_contract,
            "period_ms": period_ms, "zero_mapping_entry_restore_supported": False,
            "scope_assumption": "exclusive_declared_bus; does_not_prove_absence_of_unknown_participants"}


class TemporaryPdo:
    """One-session lease. prepare failures clean touched nodes before returning false.

    Caller must close after the body (or use a context manager). close always
    attempts Halt/disable, then restores only individually verified safe nodes.
    """
    def __init__(self, session, node_ids, fields, period_ms, evidence_directory=None, restore_contract="exact", *, exclusive_bus=False):
        self.session, self.ids, self.fields = session, list(node_ids), list(fields)
        self.period_ms, self.contract = period_ms, restore_contract
        self.directory = Path(evidence_directory) if evidence_directory else Path.cwd() / ("pdo-evidence-" + uuid4().hex)
        self.snapshot = self.plan = None
        self.touched, self.started = {}, set()
        self.closed = False
        self.exclusive_bus, self._owns_directory = exclusive_bus is True, False
        self.result = {"prepare_ok": False, "restore_contract": restore_contract,
                       "evidence_directory": str(self.directory.resolve()), "writes": [], "evidence_errors": []}

    def _save(self, name, value):
        with (self.directory / name).open("x", encoding="utf-8") as output:
            json.dump(value, output, ensure_ascii=False, indent=2)

    def _record(self, row, *, cleanup=False):
        self.result["writes"].append(row)
        try:
            with (self.directory / "journal.jsonl").open("a", encoding="utf-8") as output:
                output.write(json.dumps(row, ensure_ascii=False) + "\n")
                output.flush()
        except OSError as exc:
            self.result["evidence_errors"].append(error(exc))
            if not cleanup:
                raise

    def _write(self, node, key, value, *, cleanup=False):
        import zeroerr_canopen as co
        if key not in required_refs():
            raise ValueError("Temporary PDO write out of allowed object scope")
        index = int(key.split(":")[0], 16)
        slot = index - (0x1A00 if index >= 0x1A00 else 0x1800)
        self.touched.setdefault(node, set()).add(slot)
        row = {"phase": "restore" if cleanup else "apply", "can_id": node,
               "object": key, "value": value, "attempted_at": time.perf_counter(), "status": "attempt"}
        with self.session.focus(node):
            try:
                row["data_hex"] = co.check_value(co.resolve(self.session.od, key), value).hex()
                self._record(dict(row), cleanup=cleanup)  # before the device write
                actual = self.session.write(key, value)
                if actual != value:
                    raise ValueError(f"PDO readback mismatch: expected {value}, got {actual}")
                row.update(status="readback_verified", actual=actual,
                           download_evidence=self.session.last_download)
            except BaseException as exc:
                row.update(status="failed_or_unknown", error=error(exc),
                           error_details=co.error_details(exc, self.session))
                self._record(row, cleanup=True)
                raise
        self._record(row, cleanup=cleanup)

    def _nmt(self, node, state, *, cleanup=False):
        self.started.add(node)
        self._record({"phase": "restore" if cleanup else "apply", "can_id": node,
                      "kind": "nmt_request", "state": state, "at": time.perf_counter()}, cleanup=cleanup)
        with self.session.focus(node):
            self.session.set_nmt(state)

    def prepare(self):
        if self.closed or self.snapshot is not None:
            raise ValueError("TemporaryPdo instance cannot call prepare() more than once")
        try:
            if getattr(self.session, "read_only", False):
                raise ValueError("Temporary PDO configuration and NMT are forbidden on a read-only session")
            if not self.exclusive_bus:
                raise ValueError("Temporary PDO requires confirming exclusive and complete physical bus scope first")
            if getattr(self.session, "_temporary_pdo_owner", None) is not None:
                raise ValueError("This session already has an active temporary PDO transaction")
            self.snapshot = read_pdo_snapshot(self.session, self.ids)
            with self.session.focus(self.ids[0]):
                import zeroerr_canopen as co
                groups = co.pdo_layout(self.session.od, self.fields)
                entries = [obj.index << 16 | obj.subindex << 8 | len(obj) for group in groups for obj in group]
            self.plan = plan_pdo_capture(self.snapshot, entries, self.period_ms, self.contract)
            self.directory.mkdir(parents=True, exist_ok=False)
            self._owns_directory = True
            self._save("before.json", self.snapshot)
            self._save("plan.json", self.plan)
            fresh = read_pdo_snapshot(self.session, self.ids)
            if any(a != b for a, b in zip(self.snapshot["nodes"], fresh["nodes"])):
                raise ValueError("Original values or disabled state changed before configuration; no PDO written")
            self.session._temporary_pdo_owner = self
            for plan in self.plan["nodes"]:
                node = plan["can_id"]
                self._nmt(node, "PRE-OPERATIONAL")
                for slot in plan["selected_slots"]:
                    self._apply_pdo(node, slot, plan)
            self.session.pdo_prepared = False  # each Capture must read its own node's map
            self.result.update(prepare_ok=True, selected_pdos={str(p["can_id"]): p["selected_pdos"] for p in self.plan["nodes"]})
            return True
        except BaseException as exc:
            self.result.update(error=error(exc), cancelled=isinstance(exc, KeyboardInterrupt))
            self.close()
            return False

    def _apply_pdo(self, node, slot, plan):
        before, after = plan["original"], plan["desired"]
        com, mapping = 0x1800 + slot, 0x1A00 + slot
        keys = [ref(com, sub) for sub in (1, 2, 3, 5)] + [ref(mapping, sub) for sub in range(9)]
        if all(before[key] == after[key] for key in keys):
            return
        self._write(node, ref(com, 1), before[ref(com, 1)] | 0x80000000)
        map_changed = any(before[ref(mapping, sub)] != after[ref(mapping, sub)] for sub in range(9))
        if map_changed:
            self._write(node, ref(mapping, 0), 0)
            for sub in range(1, 9):
                key = ref(mapping, sub)
                if before[key] != after[key]:
                    if after[key] == 0:
                        raise ValueError("Writing zero mapping entries is forbidden")
                    self._write(node, key, after[key])
            self._write(node, ref(mapping, 0), after[ref(mapping, 0)])
        for sub in (2, 3, 5):
            key = ref(com, sub)
            if before[key] != after[key]:
                self._write(node, key, after[key])
        self._write(node, ref(com, 1), after[ref(com, 1)])

    def activate(self):
        if not self.result["prepare_ok"] or self.closed:
            raise ValueError("Temporary PDO is not prepared")
        for node in self.ids:
            self._nmt(node, "OPERATIONAL")

    def _readback(self, node):
        values, errors = {}, {}
        with self.session.focus(node):
            for key in required_refs():
                try:
                    values[key] = self.session.read(key)
                except BaseException as exc:
                    errors[key] = error(exc)
        return values, errors

    def _restore_pdo(self, node, slot, original):
        com, mapping = 0x1800 + slot, 0x1A00 + slot
        self._write(node, ref(com, 1), original[ref(com, 1)] | 0x80000000, cleanup=True)
        with self.session.focus(node):
            current = {ref(mapping, sub): self.session.read(ref(mapping, sub)) for sub in range(9)}
        if any(current[key] != original[key] for key in current):
            self._write(node, ref(mapping, 0), 0, cleanup=True)
            for sub in range(1, 9):
                key = ref(mapping, sub)
                # Never use a reset or a zero-entry write to hide inactive residue.
                if original[key] != 0 and current[key] != original[key]:
                    self._write(node, key, original[key], cleanup=True)
            self._write(node, ref(mapping, 0), original[ref(mapping, 0)], cleanup=True)
        for sub in (2, 3, 5):
            key = ref(com, sub)
            with self.session.focus(node):
                current_value = self.session.read(key)
            if current_value != original[key]:
                self._write(node, key, original[key], cleanup=True)
        # Check effective mapping before restoring a potentially enabled COB-ID.
        with self.session.focus(node):
            keys = [ref(com, sub) for sub in (2, 3, 5)] + [ref(mapping, sub) for sub in range(original[ref(mapping, 0)] + 1)]
            if any(self.session.read(key) != original[key] for key in keys):
                raise ValueError("Effective PDO configuration was not restored; refusing to re-enable this PDO")
        self._write(node, ref(com, 1), original[ref(com, 1)], cleanup=True)

    def close(self):
        if self.closed:
            return self.result
        self.closed = True
        restore_rows, shutdown = [], {"stop": None, "nodes": []}
        if self.started:
            import motion_jobs as jobs
            try:
                shutdown["stop"] = jobs.halt_axes(self.session, [n for n in self.ids if n in self.started])
            except BaseException as exc:
                shutdown["stop_error"] = error(exc)
        safe = set()
        for node in self.ids:
            if node not in self.started:
                continue
            row = {"can_id": node, "disabled": False, "standstill_confirmed": False}
            try:
                with self.session.focus(node):
                    self.session.disable()
                    row["disabled"] = self.session.read("Statusword") & 0x6F == 0x40
                    row["post_disable_stop"] = self.session.confirm_stop()
                    row["standstill_confirmed"] = row["post_disable_stop"].get("stopped") is True
                if row["disabled"] and row["standstill_confirmed"]:
                    self._nmt(node, "PRE-OPERATIONAL", cleanup=True)
                    safe.add(node)
            except BaseException as exc:
                row["error"] = error(exc)
            shutdown["nodes"].append(row)
        original_by_id = {r["can_id"]: r["values"] for r in (self.snapshot or {}).get("nodes", [])}
        for node in self.ids:
            if node not in self.started:
                continue
            row = {"can_id": node, "touched_pdos": sorted(slot + 1 for slot in self.touched.get(node, set())), "errors": []}
            if node in self.touched and node not in safe:
                row.update(status="not_attempted_unsafe_or_unknown", exact_restored=None, effective_restored=None)
            else:
                for slot in sorted(self.touched.get(node, set())):
                    try:
                        self._restore_pdo(node, slot, original_by_id[node])
                    except BaseException as exc:
                        row["errors"].append({"pdo": slot + 1, "error": error(exc)})
                        try:
                            self._write(node, ref(0x1800 + slot, 1), original_by_id[node][ref(0x1800 + slot, 1)] | 0x80000000, cleanup=True)
                        except BaseException as quarantine:
                            row["errors"].append({"pdo": slot + 1, "disable_unknown": error(quarantine)})
                actual, read_errors = self._readback(node)
                row.update(classify_pdo_restore(original_by_id[node], actual), readback=actual, read_errors=read_errors)
            row["restore_contract_met"] = not row["errors"] and row.get(self.contract + "_restored") is True
            restore_rows.append(row)
        cleanup_ok = (not self.started or (len(safe) == len(self.started) and
                      all(row["restore_contract_met"] for row in restore_rows)))
        self.session.pdo_prepared = False
        stop_result = shutdown.get("stop") or {}
        shutdown_ok = not self.started or (not shutdown.get("stop_error") and
                      stop_result.get("halt_sent") is True and stop_result.get("stopped") is True
                      and not stop_result.get("interrupted") and len(safe) == len(self.started))
        if stop_result.get("interrupted"):
            self.result["cancelled"] = True
        self.result.update(shutdown=shutdown, shutdown_ok=shutdown_ok, restoration=restore_rows, cleanup_ok=cleanup_ok,
                           touched_nodes=[n for n in self.ids if n in self.touched], closed=True,
                           ok=self.result["prepare_ok"] and cleanup_ok and shutdown_ok and not self.result.get("body_error")
                           and not self.result["evidence_errors"])
        if getattr(self.session, "_temporary_pdo_owner", None) is self:
            self.session._temporary_pdo_owner = None
        if self._owns_directory:
            try:
                self._save("result.json", self.result)
            except OSError as exc:
                self.result["evidence_errors"].append(error(exc))
                self.result["ok"] = False
        return self.result

    def __enter__(self):
        if not self.prepare():
            raise RuntimeError(self.result.get("error", "Temporary PDO preparation failed"))
        return self

    def __exit__(self, exc_type, exc, traceback):
        if exc is not None:
            self.result["body_error"] = error(exc)
        self.close()
        return False


def capture_many(session, ids, args):
    """Real group capture entry; temporary configuration is always restored on exit."""
    import zeroerr_canopen as co
    directory = Path(args.output_directory)
    directory.mkdir(parents=True, exist_ok=False)
    fields = [item.strip() for item in args.sources.split(",") if item.strip()]
    lease = TemporaryPdo(session, ids, fields, args.interval_ms, directory / "pdo-evidence",
                         args.pdo_restore_contract, exclusive_bus=args.exclusive_pdo_bus)
    result, captures = {"ok": False, "action": "capture-many", "can_ids": list(ids), "nodes": []}, []
    completed = False
    try:
        if not lease.prepare():
            raise ValueError(lease.result.get("error", "Temporary PDO preparation failed"))
        for node in ids:
            with session.focus(node):
                capture = co.Capture(session, fields, "pdo", directory / f"node_{node}.csv", args.interval_ms)
                captures.append((node, capture))
                capture.pdo_numbers = lease.result["selected_pdos"][str(node)]
                capture.subscribe()
        lease.activate()
        for node, capture in captures:
            capture.begin(args.seconds)
        end, health = time.perf_counter() + args.seconds, time.perf_counter()
        while time.perf_counter() < end:
            for node, capture in captures:
                capture.sample()
            now = time.perf_counter()
            if now >= health:
                for node in ids:
                    with session.focus(node):
                        session.fault_check()
                health = now + .2
            time.sleep(min(.005, args.interval_ms / 1000))
        completed = True
    except BaseException as exc:
        result.update(error=error(exc), cancelled=isinstance(exc, KeyboardInterrupt))
        lease.result["body_error"] = error(exc)
    finally:
        for node, capture in captures:
            try:
                capture.close()
            except BaseException as exc:
                result.setdefault("capture_close_errors", []).append({"can_id": node, "error": error(exc)})
        result["temporary_pdo"] = lease.close()
        for node, capture in captures:
            try:
                row = capture.data.finish({"can_id": node, "requested_seconds": args.seconds,
                                           "acquisition_completed": completed, "method": "pdo",
                                           "timestamp_note": "host receive timestamps; not synchronized device time"}, capture.intervals)
                result["nodes"].append(row)
            except BaseException as exc:
                result["nodes"].append({"can_id": node, "capture_complete": False, "error": error(exc)})
        result["ok"] = (completed and len(result["nodes"]) == len(ids)
                        and all(row["capture_complete"] for row in result["nodes"])
                        and result["temporary_pdo"]["ok"] and not result.get("capture_close_errors"))
        co.mark_simulated(result, session)
        with (directory / "result.json").open("x", encoding="utf-8") as output:
            json.dump(result, output, ensure_ascii=False, indent=2)
    return result
