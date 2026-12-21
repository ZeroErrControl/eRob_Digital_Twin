"""One EtherCAT owner: cyclic PDO exchange for every slave on the chain, loopback command interface."""
from __future__ import annotations

import csv
import ctypes
from functools import lru_cache
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
from pathlib import Path
import queue
import struct
import subprocess
import sys
import threading
import time
import urllib.error
import urllib.request

from zeroerr_ethercat import (
    NO_HALT_NOTE, SIMULATION_NOTE, STOP_SPEED_DEFAULT_HINT, STOP_SPEED_REQUIRED, Connection, as_text, backend,
    check_motion_speed_threshold, check_speed_threshold, decode, dictionary, emit, encode, is_virtual, key,
    mark_simulated, read_identity, resolve, require_init_permission, SERVICE_INIT_SCOPE, stop_attempt_status,
)

RX_PDOS = (0x1605,)
TX_PDOS = (0x1A06, 0x1A1F, 0x1A07)
SIGNED = ("SINT", "INT", "DINT", "LINT")
# Commands that act on one drive; they need an explicit topology number, never a default.
SLAVE_ACTIONS = ("motion", "move-wait", "sequence", "velocity-run", "cyclic-run", "stop", "disable", "fault-reset",
                 "state", "save", "param-roundtrip")
MOTION_ACTIONS = ("motion", "move-wait", "sequence", "velocity-run", "queue", "multi-move", "cyclic-run")
POSITION_JOBS = ("move-wait", "sequence", "queue", "multi-move")
# Still executed when the HTTP side already gave up on the request: they only stop or switch off.
SAFETY_ACTIONS = ("stop", "stop-all", "disable", "disable-all", "close", "job-cancel")
# Read-only requests; harmless either way.
QUERY_ACTIONS = ("ping", "status", "discover", "job-result", "capture-result")
# Bus-level columns shared by every slave in a capture row.
FRAME_FIELDS = ("sample", "host_time_s", "cycle_interval_s", "wkc", "valid", "wall_time_s", "output_sent")
# Per-slave output columns added to every row (what the master sent in that frame).
OUTPUT_FIELDS = ("TargetVelocity", "TargetPosition", "TargetTorque", "Controlword")
# Outputs that carry a motion intent; any change on a non-target slave is reported.
OUTPUT_KEYS = (0x607A, 0x60FF, 0x6071, 0x6040, 0x6060)
NEVER_ROUNDTRIP = (0x1010, 0x1011)  # store / restore parameters
# Tool policy, not drive data: how long a standstill must hold, how long to wait for it.
STOP_SECONDS = 0.2
STOP_TIMEOUT = 3.0
RESET_TIMEOUT = 3.0  # fault-reset: wait for Statusword bit3 to clear (same default as the CANopen side)
SYNC_LIMIT = 10.0  # synchronous waits stay under the 12 s request limit
REQUEST_WAIT_S = 12.0  # the HTTP handler waits this long for the cycle owner, then abandons the request
STATE_WAIT = 2.0  # tool policy: CiA402 / PP set-point handshake waits inside one request
ENABLE_INTERVAL = 0.31  # manual V1.10: servo off/on interval must be > 300 ms
PP_ARM_S = 0.01  # bit4 stays low >= 10 ms with the new target before the rising edge
# SDK resource limits, not device ratings or accuracy claims.
MAX_CYCLIC_SAMPLES = 50000
MAX_CYCLIC_SECONDS = 600.0
CYCLIC_MODES = {"csp": (8, 0x607A, "count"), "csv": (9, 0x60FF, "count/s"),
                "cst": (10, 0x6071, "mA")}
NOT_SYNCHRONIZED = "Each axis plans and confirms arrival independently, with targets issued in the same cycle; this is not synchronized interpolated control"
AFTER_HELP = "--after stop|preserve is required (normal completion action must be specified explicitly)"
# Position jobs: arrived = in the window, then for --stable-seconds both the position spread and every frame's speed
# stay small (2026-10-22 release review: a spread alone also passes an axis that still moves through a wide window).
ARRIVAL_RULE = ("|Pos - target| <= position_window, and for stable_seconds consecutive seconds both position spread "
                "<= stable_window and every frame |SpdActual| <= stop_speed_window (--stop-speed-window); "
                "on --after preserve success, top-level stopped uses this criterion and verifies end-frame speed "
                "(null when stable_seconds is 0)")


def request(port, payload):
    data = json.dumps(payload).encode()
    req = urllib.request.Request(f"http://127.0.0.1:{port}/", data=data,
                                 headers={"Content-Type": "application/json"})
    try:
        with urllib.request.urlopen(req, timeout=15) as response:
            return json.load(response)
    except urllib.error.URLError as exc:
        raise RuntimeError(f"Persistent communication service unavailable (127.0.0.1:{port}); starting a new connect "
                           "initializes the entire EtherCAT chain and is not read-only. Explain the impact and obtain "
                           "operator authorization first, then run --allow-init connect (with the same --interface "
                           "and --port as this command). Note: serve runs in the foreground and blocks the terminal; "
                           "do not invoke it directly") from exc


def service_available(port):
    try:
        return request(port, {"action": "ping"}).get("service") == "zeroerr-ethercat"
    except RuntimeError:
        return False


def connect_service(args):
    if not args.interface:
        raise ValueError("connect requires --interface")
    slave = getattr(args, "slave", None)
    if service_available(args.port):
        payload = {"action": "status", "interface": args.interface}
        if slave is not None:
            payload["slave"] = slave
        return request(args.port, payload)
    require_init_permission(args.interface, getattr(args, "allow_init", False))
    entry = Path(__file__).with_name("zeroerr_ethercat.py")
    command = [sys.executable, "-B", "-u", str(entry), "--port", str(args.port),
               "--interface", args.interface]
    if slave is not None:
        command.extend(["--slave", str(slave)])
    if getattr(args, "allow_init", False):
        command.append("--allow-init")
    command.extend(["serve", "--period-ms", str(args.period_ms), "--sync", args.sync])
    process = subprocess.Popen(command, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE,
                               stderr=subprocess.STDOUT, encoding="utf-8",
                               start_new_session=sys.platform != "win32",
                               creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0))
    line = process.stdout.readline()
    process.stdout.close()
    if not line:
        raise RuntimeError(f"Communication service failed to start, exit code {process.wait()}")
    result = json.loads(line)
    if not result.get("ok"):
        raise RuntimeError(result.get("error", line))
    result["pid"] = process.pid
    # R2-8: the first offline command says so at the top level too (the reuse branch above goes through handle()).
    return mark_simulated(result, is_virtual(args.interface))


def poll_result(port, payload, seconds, label):
    deadline = time.monotonic() + seconds + 15
    while time.monotonic() < deadline:
        result = request(port, payload)
        if not result.get("pending"):
            return result
        time.sleep(0.2)
    raise TimeoutError(f"{label} result did not return")


def wait_capture(port, capture_id, seconds):
    return poll_result(port, {"action": "capture-result", "capture_id": capture_id}, seconds, "Capture")


def wait_job(port, job_id, seconds):
    return poll_result(port, {"action": "job-result", "job_id": job_id}, seconds, "Job")


def position_target(current, target, relative):
    return target + current if relative else target


def point_reference(point):
    reference = point.get("reference") or ("relative" if point.get("relative") else "absolute")
    if reference not in ("absolute", "relative", "q0"):
        raise ValueError(f"Point reference must be absolute, relative, or q0, got {reference!r}")
    return reference


def point_target(point, current, q0):
    """absolute: target as position; relative: segment start + displacement; q0: slave start position at job launch + offset."""
    base = {"absolute": 0, "relative": current, "q0": q0}[point_reference(point)]
    return base + point["target"]


@lru_cache(maxsize=None)
def pdo_layout(indices):
    """(index, subindex, bytes) per entry of the given PDOs in ESI order; every eRob slave shares one ESI."""
    import xml.etree.ElementTree as ET
    from zeroerr_ethercat import ESI, number
    device = ET.parse(ESI).getroot().find("Descriptions/Devices/Device")
    all_pdos = device.findall("RxPdo") + device.findall("TxPdo")
    layout = []
    for index in indices:
        pdo = next(p for p in all_pdos if number(p.findtext("Index")) == index)
        for field in pdo.findall("Entry"):
            idx = number(field.findtext("Index", "0"))
            sub = number(field.findtext("SubIndex", "0"))
            bits = number(field.findtext("BitLen"))
            if bits % 8:
                raise ValueError("PDO entries must be byte-aligned")
            layout.append((idx, sub, bits // 8))
    return tuple(layout)


def pdo_managed():
    """Objects written every cycle through RxPDO 0x1605; SDO writes to them would be overwritten."""
    return {index for index, _, _ in pdo_layout(RX_PDOS) if index}


def finite(value, label, optional=False):
    """Numbers from JSON may be NaN / Infinity; any such value would silently disable a timeout or a window."""
    if value is None and optional:
        return None
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ValueError(f"{label} must be a finite number, got {value!r}")
    return value


def finish_action(payload):
    after = payload.get("after")
    if after not in ("stop", "preserve"):
        raise ValueError(f"{AFTER_HELP}; got {after!r}")
    return after


def cyclic_settings(payload, owner_period=None):
    """Validate the complete finite program before changing any output. No trajectory generation here."""
    if payload.get("after") != "disable":
        raise ValueError("cyclic-run only supports explicit after='disable'")
    mode = payload.get("mode")
    if mode not in CYCLIC_MODES:
        raise ValueError("cyclic-run mode must be csp, csv, or cst")
    trajectory = payload.get("trajectory")
    if not isinstance(trajectory, dict):
        raise ValueError("trajectory must be a JSON object containing period_ms and samples")
    period = finite(trajectory.get("period_ms"), "trajectory.period_ms") / 1000
    if period <= 0 or (owner_period is not None and not math.isclose(period, owner_period, rel_tol=0, abs_tol=1e-12)):
        raise ValueError("trajectory.period_ms must be positive and match the current owner period (abs_tol 1e-12 s)")
    samples = trajectory.get("samples")
    if not isinstance(samples, list) or not 2 <= len(samples) <= MAX_CYCLIC_SAMPLES:
        raise ValueError(f"samples must contain 2..{MAX_CYCLIC_SAMPLES} finite samples")
    if len(samples) * period > MAX_CYCLIC_SECONDS:
        raise ValueError(f"Sample duration must not exceed {MAX_CYCLIC_SECONDS:g} s (software resource limit)")
    if mode == "csp" and trajectory.get("reference", "q0") != "q0":
        raise ValueError("cyclic CSP only accepts reference='q0' (count offset relative to fresh disabled position)")
    if mode != "csp" and "reference" in trajectory:
        raise ValueError("CSV/CST do not use reference; samples are native velocity/current")
    limit = finite(payload.get("limit_count"), "--limit-count")
    step = finite(payload.get("max_step"), "--max-step")
    if limit <= 0 or step <= 0:
        raise ValueError("limit_count and max_step must be positive")
    maximum = finite(payload.get("max_target"), "--max-target") if mode != "csp" else limit
    if maximum <= 0:
        raise ValueError("max_target must be positive (CSV count/s, CST mA)")
    for i, value in enumerate(samples):
        finite(value, f"samples[{i}]")
        if mode != "cst":
            if not isinstance(value, int):
                raise ValueError("CSP/CSV samples must be integer count / count/s")
            encode(value, resolve("TargetPosition" if mode == "csp" else "Speed"))
        if abs(value) > maximum or (i and abs(value - samples[i - 1]) > step):
            raise ValueError(f"samples[{i}] exceeds explicit target/step bounds (unit {CYCLIC_MODES[mode][2]})")
    if samples[0] != 0 or (mode != "csp" and samples[-1] != 0):
        raise ValueError("CSP first offset must be 0; CSV/CST first and last samples must be 0")
    stop = stop_settings(payload)
    if stop["window"] is None or stop["speed_window"] is None or stop["seconds"] <= 0:
        raise ValueError("cyclic-run requires stop_window, stop_speed_window, and positive stop_seconds")
    window = finite(payload.get("position_window"), "--position-window") if mode == "csp" else None
    if window is not None and window < 0:
        raise ValueError("position_window cannot be negative")
    gap_ms = payload.get("max_cycle_ms")
    gap_ms = max(5 * period * 1000, 100.0) if gap_ms is None else finite(gap_ms, "--max-cycle-ms")
    if gap_ms / 1000 < period - 1e-12:
        raise ValueError("max_cycle_ms cannot be smaller than owner period")
    total = payload.get("total_timeout")
    total = MAX_CYCLIC_SECONDS if total is None else finite(total, "--total-timeout")
    if not 0 < total <= MAX_CYCLIC_SECONDS:
        raise ValueError(f"total_timeout must be within (0, {MAX_CYCLIC_SECONDS:g}] s")
    if payload.get("record_interval_ms", 0) not in (None, 0):
        raise ValueError("cyclic-run records every frame; record_interval_ms must be 0")
    return dict(mode=mode, mode_number=CYCLIC_MODES[mode][0], target_index=CYCLIC_MODES[mode][1],
                unit=CYCLIC_MODES[mode][2], samples=list(samples), period=period, limit=limit,
                max_step=step, max_target=maximum, position_window=window, max_gap=gap_ms / 1000,
                stop=stop, total_timeout=total, nominal_duration_s=len(samples) * period)


def wait_settings(payload):
    """Arrival criterion for position jobs: window W, stable spread X (default W), stable time S, timeout T."""
    window, stable_s, timeout = payload.get("position_window"), payload.get("stable_seconds"), payload.get("timeout")
    if window is None or stable_s is None or timeout is None:
        raise ValueError("--position-window, --stable-seconds, and --timeout are required")
    stable_window = payload.get("stable_window")
    if stable_window is None:
        stable_window = window
    finite(window, "position_window")
    finite(stable_window, "stable_window")
    finite(stable_s, "stable_seconds")
    finite(timeout, "timeout")
    if window < 0 or stable_window < 0 or stable_s < 0:
        raise ValueError("position_window, stable_window, and stable_seconds cannot be negative")
    if timeout <= 0:
        raise ValueError("timeout must be greater than 0")
    others = finite(payload.get("others_window"), "others_window", optional=True)
    if others is not None and others < 0:
        raise ValueError("others_window cannot be negative")
    total = finite(payload.get("total_timeout"), "total_timeout", optional=True)
    if total is not None and total <= 0:
        raise ValueError("total_timeout must be greater than 0")
    return {"window": window, "stable_window": stable_window, "stable_s": stable_s, "timeout": timeout,
            "others_window": others, "total_timeout": total}


def stop_settings(payload, default_window=None):
    """Standstill after Halt: position spread <= window and every frame |SpdActual| <= speed_window
    (--stop-speed-window), held together for `seconds`, within `timeout`. R2-1 decision (2026-10-22): a window in
    force (given, or a job's default = the stable window) needs the speed threshold too, which has no safe default;
    the old fallback (only the confirming frame <= window / seconds) never refused an axis that was still braking and
    is gone. Refused here, before any command. No window and no speed -> not checked (stop / stop-all: Halt only)."""
    window = payload.get("stop_window")
    defaulted = window is None and default_window is not None
    if window is None:
        window = default_window
    seconds = payload.get("stop_seconds")
    timeout = payload.get("stop_timeout")
    seconds = STOP_SECONDS if seconds is None else seconds
    timeout = STOP_TIMEOUT if timeout is None else timeout
    speed_window = payload.get("stop_speed_window")
    finite(window, "stop_window", optional=True)
    finite(speed_window, "standstill speed threshold --stop-speed-window", optional=True)
    finite(seconds, "stop_seconds")
    finite(timeout, "stop_timeout")
    if window is not None and window < 0:
        raise ValueError("stop_window cannot be negative")
    if speed_window is not None and speed_window < 0:
        raise ValueError("standstill speed threshold --stop-speed-window cannot be negative")
    if speed_window is not None and window is None:
        raise ValueError("--stop-speed-window must be provided together with --stop-window (standstill confirmation checks both position spread and speed)")
    if window is not None and speed_window is None:
        raise ValueError(f"{STOP_SPEED_REQUIRED}; {STOP_SPEED_DEFAULT_HINT}" if defaulted else STOP_SPEED_REQUIRED)
    if seconds <= 0 or timeout <= 0:
        raise ValueError("stop_seconds and stop_timeout must be greater than 0")
    if timeout < seconds:
        raise ValueError("stop_timeout cannot be smaller than stop_seconds")
    if timeout > SYNC_LIMIT:
        raise ValueError(f"stop_timeout cannot exceed {SYNC_LIMIT:g} s")
    return {"window": window, "seconds": seconds, "timeout": timeout, "speed_window": speed_window}


def stop_rule(check):
    """The standstill criterion a check used, for the result (R2-1). Only the frame-by-frame speed rule exists:
    the window_over_hold fallback was removed by the 2026-10-22 decision (it never refused a braking axis)."""
    window, hold, speed_window = check["window"], check["seconds"], check.get("speed_window")
    if window is None or speed_window is None:
        raise ValueError(STOP_SPEED_REQUIRED)  # stop_settings refuses this before any command; never reached
    return {"speed_rule": "stop_speed_window", "speed_window_count_s": speed_window,
            "speed_limit_count_s": speed_window,
            "criterion": f"position spread <= {window} count and every frame |SpdActual| <= {speed_window:g} count/s "
                         f"(--stop-speed-window), held continuously for {hold:g} s"}


def all_stopped(stops):
    """Logical AND of standstill results: any False -> False; else any unchecked (None, Halt only) -> None; else True."""
    values = [s["stopped"] for s in stops]
    if any(v is False for v in values):
        return False
    return None if any(v is None for v in values) else True


def check_points(points):
    if not points:
        raise ValueError("At least one point is required")
    for point in points:
        target = point.get("target")
        if isinstance(target, bool) or not isinstance(target, int):
            raise ValueError("Point target must be an integer count")
        point_reference(point)
        encode(target, resolve("TargetPosition"))
        finite(point.get("dwell_s", 0), "dwell_s")
        if point.get("dwell_s", 0) < 0:
            raise ValueError("dwell_s cannot be negative")


def record_sources():
    """Per-slave fields a job recording may name: the TxPDO aliases, current in mA and the sent outputs."""
    names = []
    for index, sub, _ in pdo_layout(TX_PDOS):
        if index:
            obj = dictionary()[key(index, sub)]
            names.append(obj.get("aliases", [obj["name"]])[0])
    return names + ["CurrentActual_mA", *OUTPUT_FIELDS]


def prepare_output(path_text, label):
    """Evidence file checks at request time (never inside the cycle): not existing, parent directory usable."""
    if not path_text:
        raise ValueError(f"{label}requires an output path")
    path = Path(path_text)
    if path.exists():
        raise ValueError(f"{label}output file already exists: {path}; choose another filename instead of overwriting existing results")
    try:
        path.parent.mkdir(parents=True, exist_ok=True)
    except OSError as exc:
        raise ValueError(f"{label}output directory is unusable: {path.parent} ({type(exc).__name__}: {exc})") from None
    if not path.parent.is_dir():
        raise ValueError(f"{label}output directory is unusable: {path.parent}")
    return path


def write_csv(path, rows):
    """Exclusive create; header is the union of row keys in first-seen order."""
    fields = list(dict.fromkeys(name for row in rows for name in row))
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("x", newline="", encoding="utf-8-sig") as file:
        writer = csv.DictWriter(file, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)


def rate_summary(rows, interval):
    elapsed = rows[-1]["host_time_s"] - rows[0]["host_time_s"] if rows else 0
    gaps = [b["host_time_s"] - a["host_time_s"] for a, b in zip(rows, rows[1:])]
    return {"samples": len(rows), "valid_samples": sum(1 for r in rows if r.get("valid")), "elapsed_s": elapsed,
            "interval_ms": interval * 1000, "target_rate_hz": 1 / interval if interval > 0 else None,
            "actual_rate_hz": (len(rows) - 1) / elapsed if elapsed > 0 else None,
            "max_gap_ms": 1000 * max(gaps) if gaps else None}


def halt_on_wire(mark):
    """A Halt mark counts only when the frame that filled it carried 0x6040 bit8."""
    return bool(mark and mark.get("host_time_s") is not None and (mark.get("controlword") or 0) & 0x100)


class Interrupted(KeyboardInterrupt):
    """Ctrl+C after the cleanup (restore) already ran; carries the result so callers can still report it."""

    def __init__(self, result):
        super().__init__("Interrupted")
        self.result = result


def check_rounds(rounds):
    if isinstance(rounds, bool) or not isinstance(rounds, int) or rounds < 1:
        raise ValueError("rounds must be an integer >= 1")


def roundtrip(read, write, ref, value):
    """Backup -> write test value -> readback -> restore original -> verify readback; never saves.
    Attempts restore on any failure and records each step."""
    obj = resolve(ref)
    if obj["index"] in pdo_managed():
        raise ValueError("This object is managed by cyclic PDO and cannot use SDO roundtrip; use motion/stop/disable")
    if obj["index"] in NEVER_ROUNDTRIP:
        raise ValueError("Parameter store/restore objects are not allowed for roundtrip")
    wanted = encode(value, obj)  # read-only and range errors before anything is written
    steps = []
    interrupted = []

    def step(name, function, *args):
        try:
            result = function(*args)
        except Exception as exc:
            steps.append({"step": name, "ok": False, "error": f"{type(exc).__name__}: {exc}"})
            return False, None
        except BaseException as exc:  # Ctrl+C: note it, still restore below, re-raise at the end
            steps.append({"step": name, "ok": False, "error": f"{type(exc).__name__}: Interrupted"})
            interrupted.append(exc)
            return False, None
        steps.append({"step": name, "ok": True, "value": result})
        return True, result

    result = {"object": key(obj["index"], obj["subindex"]), "name": obj["name"], "ref": ref,
              "test_value": value, "saved": False, "steps": steps}
    ok, original = step("backup", read, ref)
    result["original"] = original
    if interrupted:
        raise Interrupted({"ok": False, **result, "cancelled": True, "restore_ok": None,
                           "error": "Interrupted (Ctrl+C) during backup read; nothing written"})
    if not ok:
        return {"ok": False, **result, "error": "Backup read failed; nothing written"}
    if encode(original, obj) == wanted:
        return {"ok": False, **result, "error": "Test value equals the original value and cannot verify writes; choose a different test value"}
    written, _ = step("write", write, ref, value)
    readback, matched = None, False
    if written and not interrupted:
        got, readback = step("readback", read, ref)
        matched = got and encode(readback, obj) == wanted
        if got and not matched:
            steps[-1].update(ok=False, error=f"Readback {readback} does not match written value {value}")
    step("restore", write, ref, original)  # always, also after Ctrl+C or a failed write
    got, restored = step("verify", read, ref)
    restore_ok = got and encode(restored, obj) == encode(original, obj)
    if got and not restore_ok:
        steps[-1].update(ok=False, error=f"Post-restore readback {restored}, original {original}")
    result.update(readback=readback, readback_matched=matched, restored=restored, restore_ok=restore_ok)
    ok = written and matched and restore_ok and not interrupted
    if not ok:
        errors = [s["error"] for s in steps if not s["ok"]]
        if not restore_ok:
            errors.append("Original value restoration not confirmed; manual verification required")
        result["error"] = "; ".join(errors)
    if interrupted:
        result.update(cancelled=True, error="Interrupted (Ctrl+C); " + (
            "original value restored and verified" if restore_ok
            else "original value restoration not confirmed; manual verification required") +
                      "; " + result.get("error", ""))
        raise Interrupted({"ok": False, **result})
    return {"ok": ok, **result}


class Axis:
    """One slave's PDO targets and feedback. The Runtime owns bus timing and the shared frame."""

    def __init__(self, number, device, rx, tx):
        self.number = number
        self.device = device
        self.rx = rx
        self.tx = tx
        self.outputs = {0x607A: self.read_value("Pos"), 0x60FF: 0, 0x6071: 0,
                        0x6072: self.read_value("0x6072"), 0x6040: 0, 0x6060: 3}
        self.rated_ma = self.read_value("RatedCurrent")
        self.enabled = False
        # Unknown history at start-up (a crashed service may have left it enabled): count from now.
        self.off_at = time.perf_counter()
        self.motion = None
        self.last_error = None
        self.snapshot = {}
        self.missing_wkc = 0
        self.bus_error = None
        self.stop_check = None
        self.marks = []
        self.identity, self.identity_errors = read_identity(self.read_value)

    def read_value(self, ref):
        obj = resolve(ref)
        return decode(self.device.sdo_read(obj["index"], obj["subindex"]), obj)

    def write_value(self, ref, value):
        obj = resolve(ref)
        self.device.sdo_write(obj["index"], obj["subindex"], encode(value, obj))

    def encode_outputs(self):
        parts = []
        for index, sub, size in self.rx:
            value = self.outputs.get(index, 0)
            obj = dictionary().get(key(index, sub), {})
            parts.append(int(value).to_bytes(size, "little", signed=obj.get("datatype") in SIGNED))
        return b"".join(parts)

    def decode_inputs(self):
        raw = self.device.input
        if len(raw) != sum(size for _, _, size in self.tx):
            raise ValueError("PDO input length does not match configured mapping")
        offset = 0
        result = {}
        for index, sub, size in self.tx:
            data = raw[offset:offset + size]
            offset += size
            if index:
                obj = dictionary()[key(index, sub)]
                alias = obj.get("aliases", [obj["name"]])[0]
                result[alias] = decode(data, obj)
        result["CurrentActual_mA"] = result["CurrentActual"] * self.rated_ma / 1000
        return result

    def clear_targets(self):
        """Withdraw motion outputs of this slave only (fault, PDO loss, failed request, shutdown)."""
        self.outputs.update({0x60FF: 0, 0x6071: 0, 0x6040: 0})
        self.enabled = False
        self.motion = None
        self.off_at = time.perf_counter()  # servo-off moment for the >300 ms re-enable interval

    def has_feedback(self):
        """The last frame carried this slave's inputs (an invalid frame has no Pos / Statusword)."""
        return self.snapshot.get("valid", 1) != 0 and "Pos" in self.snapshot

    def halt(self):
        """Halt bit (0x6040 bit8) for this slave; sent by the next cycle, no pumping here.
        CiA402: the drive decelerates per 0x605D and stays in Operation Enabled."""
        self.outputs[0x60FF] = 0
        self.outputs[0x6071] = 0
        self.outputs[0x6040] |= 0x100
        self.motion = None

    def powered_off(self):
        """Switch on disabled, or Fault (manual: drive function disabled). An invalid frame carries no Statusword."""
        word = self.snapshot.get("Statusword")
        return word is not None and word & 0x4F in (0x40, 0x08)

    def status(self):
        result = {"slave": self.number, "enabled": self.enabled, "motion": self.motion,
                  "last_error": self.last_error, "pdo": self.snapshot, "bus_error": self.bus_error,
                  "identity": getattr(self, "identity", {})}
        if getattr(self, "identity_errors", None):
            result["identity_errors"] = self.identity_errors
        return result


class Runtime:
    def __init__(self, connection, period_ms, sync="free", slave=None):
        self.connection = connection
        self.master = connection.master
        # pysoem, or the offline namespace of virtual_ethercat for a virtual interface (results are then marked).
        self.api = getattr(connection, "api", None) or backend()
        self.simulated = bool(getattr(connection, "simulated", False))
        self.abandoned = []
        if not math.isfinite(period_ms) or period_ms <= 0:
            raise ValueError("Cycle period must be greater than 0")
        count = len(self.master.slaves)
        if slave is not None and not 1 <= slave <= count:
            raise ValueError(f"Only {count} slave(s) found; --slave {slave} is out of range")
        self.period = period_ms / 1000
        self.sync = sync
        self.origin = time.perf_counter()
        self.wall_origin = time.time()
        self.next_tick = self.origin
        self.previous_tick = None
        self.running = True
        self.capture = None
        self.capture_results = {}
        self.jobs = {}
        self.job_counter = 0
        self.sample_count = 0
        self.frame = {}
        self.dc_integral = 0
        self.bus_fault = None
        self.touched = set()
        rx, tx = pdo_layout(RX_PDOS), pdo_layout(TX_PDOS)
        self.axes = [Axis(i + 1, device, rx, tx) for i, device in enumerate(self.master.slaves)]
        for axis in self.axes:
            axis.device.setup_func = self.configure
            axis.device.dc_sync(False, 0)
        if self.sync == "dc":
            self.master.config_dc()
            for axis in self.axes:
                axis.device.dc_sync(True, round(self.period * 1e9))
        self.master.config_map()
        for axis in self.axes:
            axis.device.output = axis.encode_outputs()
        self.master.send_processdata()
        self.master.receive_processdata(2000)
        self.pump_for(0.1)
        self.master.state = self.api.OP_STATE
        self.master.write_state()
        self.pump_until(lambda: self.master.state_check(self.api.OP_STATE, 0) == self.api.OP_STATE,
                        3, "EtherCAT OP")
        self.cycle()

    # ---- slave selection ----
    def axis(self, number):
        """1-based topology number -> Axis; anything else is an error, never a default slave."""
        if isinstance(number, bool) or not isinstance(number, int) or not 1 <= number <= len(self.axes):
            raise ValueError(f"Slave index must be an integer in 1..{len(self.axes)}, got {number!r}")
        return self.axes[number - 1]

    def job_of(self, number):
        """The unfinished motion job that reserves this slave (observe jobs reserve nothing)."""
        return next((j for j in self.jobs.values() if not j["done"] and number in j["slaves"]), None)

    def ensure_idle(self, numbers):
        busy = [n for n in numbers if self.job_of(n)]
        if busy:
            raise RuntimeError(f"Slave {', '.join(map(str, busy))} already has a running job; stop or wait for completion first")

    def axis_status(self, axis):
        job = self.job_of(axis.number)
        return {**axis.status(), "job": job["id"] if job else None}

    def status(self, axis=None, expect_count=None):
        base = {"ok": True, "interface": self.connection.interface, "expected_wkc": self.master.expected_wkc,
                "period_ms": self.period * 1000, "sync": self.sync, "bus_fault": getattr(self, "bus_fault", None)}
        if axis is not None:
            result = {**base, **self.axis_status(axis)}
        else:
            result = {**base, "slave_count": len(self.axes), "slaves": [self.axis_status(a) for a in self.axes],
                      "jobs": [self.job_brief(j) for j in self.jobs.values() if not j["done"]]}
            if len(self.axes) == 1:
                # Single-slave chains keep the flat fields older clients read (slave, enabled, pdo, ...).
                result.update(self.axis_status(self.axes[0]))
        if expect_count is not None and expect_count != len(self.axes):
            result.update(ok=False, error=f"Found {len(self.axes)} slaves, expected {expect_count}")
        if getattr(self, "abandoned", None):
            result["abandoned_requests"] = self.abandoned[-10:]
        return result

    @staticmethod
    def job_brief(job):
        slaves = job["observed"] if job["type"] == "observe" else job["slaves"]
        brief = {"job_id": job["id"], "type": job["type"], "slaves": slaves, "phase": job["phase"]}
        if len(slaves) == 1:
            brief["slave"] = slaves[0]
        return brief

    # ---- bus cycle ----
    def configure(self, device):
        for index, assignments in ((0x1C12, [0x1605]), (0x1C13, [0x1A06, 0x1A1F, 0x1A07])):
            device.sdo_write(index, 0, b"\0")
            for sub, pdo in enumerate(assignments, 1):
                device.sdo_write(index, sub, struct.pack("<H", pdo))
            device.sdo_write(index, 0, bytes([len(assignments)]))
        rx_sync, tx_sync = {"free": (0, 0), "sm": (1, 34), "dc": (2, 2)}[self.sync]
        device.sdo_write(0x1C32, 1, struct.pack("<H", rx_sync))
        device.sdo_write(0x1C33, 1, struct.pack("<H", tx_sync))

    def stamp(self, perf):
        return {"host_time_s": perf - self.origin, "wall_time_s": self.wall_origin + (perf - self.origin)}

    def mark(self, axis, label):
        """Timestamp slot filled with the send time of the next frame that carries this axis's outputs,
        together with the 0x6040 that frame actually carried (a Halt counts only if bit8 went out)."""
        entry = {"label": label, "slave": axis.number, "host_time_s": None, "wall_time_s": None, "controlword": None}
        axis.marks.append(entry)
        return entry

    def cycle(self):
        now = time.perf_counter()
        delay = self.next_tick - now
        if delay > 0:
            time.sleep(delay)
        start = time.perf_counter()
        self.next_tick = max(self.next_tick + self.period, start)
        try:
            self.cyclic_before_send(start)
        except Exception as exc:
            job = self.active_cyclic()
            if job is None:
                raise
            self.cyclic_release(job, start, "error", f"Sample preparation failed: {type(exc).__name__}: {exc}")
        frame_outputs = {}
        for axis in self.axes:
            axis.device.output = axis.encode_outputs()
            frame_outputs[axis.number] = dict(axis.outputs)
        output_sent = False
        try:
            self.master.send_processdata()
            output_sent = True
            # Receive errors can withdraw live targets. Evidence must retain the frame already sent.
            for axis in self.axes:
                sent = {**self.stamp(start), "controlword": frame_outputs[axis.number][0x6040]}
                for entry in axis.marks:
                    entry.update(sent)
                axis.marks.clear()
            self.cyclic_sent(start, frame_outputs)
            wkc = self.master.receive_processdata(2000)
        except Exception as exc:
            job = self.active_cyclic()
            if job is None:
                raise
            self.cyclic_release(job, start, "transport", f"PDO transport failed: {type(exc).__name__}: {exc}")
            wkc = 0
        end = time.perf_counter()
        # Phase-lock host send times to the slave DC clock; one frame per DC period.
        if self.sync == "dc":
            cycle_ns = round(self.period * 1e9)
            delta = (self.master.dc_time - cycle_ns // 2) % cycle_ns
            if delta > cycle_ns // 2:
                delta -= cycle_ns
            self.dc_integral += (delta > 0) - (delta < 0)
            self.next_tick += (-delta / 100 - self.dc_integral / 20) * 1e-9
        self.sample_count += 1
        valid = int(wkc == self.master.expected_wkc)
        self.frame = {"sample": self.sample_count, "host_time_s": end - self.origin,
                      "cycle_interval_s": 0 if self.previous_tick is None else start - self.previous_tick,
                      "wkc": wkc, "valid": valid, "wall_time_s": self.wall_origin + (end - self.origin),
                      "output_sent": output_sent}
        self.previous_tick = start
        lost = False
        for axis in self.axes:
            # pysoem keeps one input buffer per slave, so no global offset is needed.
            row = dict(self.frame)
            if valid:
                try:
                    row.update(axis.decode_inputs())
                    axis.missing_wkc = 0
                except Exception as exc:
                    row.update(valid=0, feedback_error=f"{type(exc).__name__}: {exc}")
                    axis.missing_wkc += 1
            else:
                axis.missing_wkc += 1
            transmitted = frame_outputs[axis.number] if output_sent else {}
            row.update({"TargetVelocity": transmitted.get(0x60FF), "TargetPosition": transmitted.get(0x607A),
                        "TargetTorque": transmitted.get(0x6071), "Controlword": transmitted.get(0x6040)})
            axis.snapshot = row
            if axis.enabled and row.get("Statusword", 0) & 8:
                axis.clear_targets()
                axis.last_error = f"CiA402 fault: 0x{row.get('ErrorCode', 0):04X}"
            if row.get("valid"):
                enabled = row["Statusword"] & 0x6F == 0x27
                if axis.enabled and not enabled:
                    axis.off_at = end  # the drive left Operation Enabled on its own
                axis.enabled = enabled
            if axis.missing_wkc == 3:
                axis.clear_targets()
                axis.last_error = "Consecutive PDO communication failures"
                lost = True
        if lost:
            # WKC is frame-wide; the per-slave EtherCAT state tells which node actually dropped out.
            self.master.read_state()
            suspects = []
            for axis in self.axes:
                if axis.missing_wkc == 3:
                    state, al_status = axis.device.state, axis.device.al_status
                    suspect = state != self.api.OP_STATE or al_status != 0
                    axis.bus_error = {"state": state, "al_status": al_status,
                                      "description": self.api.al_status_code_to_string(al_status),
                                      "suspect": suspect}
                    if suspect:
                        suspects.append(axis.number)
            self.bus_fault = {"host_time_s": end - self.origin, "suspects": suspects}
        for axis in self.axes:
            self.update_stop_check(axis, end)
        self.advance_jobs(end)
        if self.capture:
            try:
                self.step_capture(end)
            except Exception as exc:  # a capture problem ends the capture, never the cycle owner
                cap, self.capture = self.capture, None
                if cap is not None:
                    self.capture_results[cap["id"]] = {"ok": False, "capture_id": cap["id"],
                                                       "error": f"{type(exc).__name__}: {exc}"}

    def pump_until(self, predicate, seconds, label):
        deadline = time.perf_counter() + seconds
        while time.perf_counter() < deadline:
            self.cycle()
            if predicate():
                return
        self.master.read_state()
        states = {a.number: f"state={a.device.state}, AL=0x{a.device.al_status:04X}" for a in self.axes}
        raise TimeoutError(f"{label} did not complete; {states}, PDO={[a.snapshot for a in self.axes]}")

    def pump_for(self, seconds):
        end = time.perf_counter() + seconds
        while time.perf_counter() < end:
            self.cycle()

    def pump_while(self, predicate, seconds):
        """Cycle until predicate() is false or the time is up; never raises."""
        end = time.perf_counter() + seconds
        while predicate() and time.perf_counter() < end:
            self.cycle()

    # ---- standstill confirmation after Halt ----
    def start_stop_check(self, axis, now, criteria):
        axis.stop_check = {"since": now, "window": criteria["window"], "seconds": criteria["seconds"],
                           "timeout": criteria["timeout"], "speed_window": criteria.get("speed_window"),
                           "stable_since": None, "low": None, "high": None, "result": None, "blocked_by": None}
        if criteria["window"] is None:
            # Only a timed motion --after preserve without --stop-window gets here (its failure / cancel Halt):
            # Halt only, nothing to check against; reported as unchecked (stopped None), never as stopped.
            axis.stop_check["result"] = {"stopped": None, "confirm_s": None, "speed_rule": None,
                                         "reason": "Neither --stop-window nor --stop-speed-window was provided: Halt sent only, standstill not confirmed",
                                         "position": axis.snapshot.get("Pos"),
                                         "speed_count_s": axis.snapshot.get("SpdActual")}
            return axis.stop_check
        axis.stop_check["rule"] = stop_rule(axis.stop_check)  # fixed for the check; not rebuilt every cycle
        return axis.stop_check

    def update_stop_check(self, axis, now):
        """Standstill (R2-1 decision): position spread ≤ window and every frame |SpdActual| ≤ --stop-speed-window,
        held together for `seconds`; a faster frame or a larger spread restarts the hold."""
        check = axis.stop_check
        if check is None or check["result"] is not None:
            return
        snap = axis.snapshot
        rule = check["rule"]
        limit = rule["speed_limit_count_s"]
        if snap.get("valid") and "Pos" in snap:
            position, speed = snap["Pos"], snap.get("SpdActual")
            if speed is None or abs(speed) > limit:
                check.update(stable_since=None, low=None, high=None, blocked_by="speed")
            elif check["stable_since"] is None or \
                    max(check["high"], position) - min(check["low"], position) > check["window"]:
                check.update(stable_since=now, low=position, high=position, blocked_by="position")
            else:
                check.update(low=min(check["low"], position), high=max(check["high"], position))
            if check["stable_since"] is not None and now - check["stable_since"] >= check["seconds"]:
                check["result"] = {"stopped": True, "confirm_s": now - check["since"],
                                   "spread_count": check["high"] - check["low"], "position": position,
                                   "speed_count_s": speed, "window_count": check["window"],
                                   "hold_s": check["seconds"], **rule}
                return
        else:
            check["stable_since"] = None
        if now - check["since"] > check["timeout"]:
            timeout, speed = check["timeout"], snap.get("SpdActual")
            if not snap.get("valid"):
                reason = "No valid PDO feedback; cannot confirm standstill"
            elif check["blocked_by"] == "speed":
                reason = f"|SpdActual| did not drop to <= {limit:g} count/s (--stop-speed-window) within {timeout:g} s; current {speed}"
            else:
                reason = f"Position did not stabilize within {timeout:g} s"
            check["result"] = {"stopped": False, "confirm_s": None, "reason": reason,
                               "spread_count": None if check["low"] is None else check["high"] - check["low"],
                               "position": snap.get("Pos"), "speed_count_s": speed,
                               "window_count": check["window"], "hold_s": check["seconds"], **rule}

    # ---- CiA402 per slave ----
    def disable_drives(self, axes):
        was_enabled = any(axis.enabled for axis in axes)
        for axis in axes:
            axis.outputs.update({0x60FF: 0, 0x6071: 0, 0x6040: 0})
            axis.off_at = time.perf_counter()
        self.pump_until(lambda: all(axis.powered_off() for axis in axes), 2, "CiA402 disable")
        for axis in axes:
            axis.enabled = False
            axis.motion = None
        if was_enabled:
            # Public manual requires >300 ms between servo off/on.
            self.pump_for(ENABLE_INTERVAL)

    def disable_drive(self, axis):
        self.disable_drives([axis])

    def wait_feedback(self, axes, label):
        """Never read Pos from a frame without feedback (WKC mismatch): wait for a valid one."""
        if not all(axis.has_feedback() for axis in axes):
            self.pump_until(lambda: all(axis.has_feedback() for axis in axes), STATE_WAIT, label)

    def wait_enable_interval(self, axis):
        """Manual V1.10: servo off -> on > 300 ms, whatever withdrew the enable (abort, fault, PDO loss, 0x80)."""
        off_at = getattr(axis, "off_at", None)
        if off_at is not None:
            remaining = ENABLE_INTERVAL - (time.perf_counter() - off_at)
            if remaining > 0:
                self.pump_for(remaining)

    def enable(self, axis, mode):
        self.touched.add(axis.number)
        if axis.enabled and axis.snapshot.get("ModeDisplay") == mode:
            return
        self.disable_drive(axis)
        self.wait_feedback([axis], f"Slave {axis.number} PDO feedback")
        axis.outputs.update({0x6060: mode, 0x60FF: 0, 0x6071: 0, 0x607A: axis.snapshot["Pos"]})
        self.pump_until(lambda: axis.snapshot.get("ModeDisplay") == mode, STATE_WAIT,
                        f"Slave {axis.number} operation mode confirmation")
        self.pump_for(0.05)
        self.wait_enable_interval(axis)
        for control, state in ((6, 0x21), (7, 0x23), (15, 0x27)):
            axis.outputs[0x6040] = control
            self.pump_until(lambda: axis.snapshot.get("Statusword", 0) & 0x6F == state, STATE_WAIT,
                            f"Slave {axis.number} CiA402 0x{control:04X}")
        axis.enabled = True
        axis.last_error = None
        self.pump_for(0.5)  # Public manual: motion starts >=500 ms after servo on.

    def check_stale_target(self, axis, window):
        """PP under Halt keeps the interrupted set-point; clearing Halt would first resume it (same rule as the
        CANopen side). Refuse when that old target is more than `window` count away from the position."""
        if not axis.outputs.get(0x6040, 0) & 0x100 or not axis.enabled or axis.snapshot.get("ModeDisplay") != 1:
            return
        pending, position = axis.outputs.get(0x607A), axis.snapshot.get("Pos")
        if position is None or abs(pending - position) > window:
            raise RuntimeError(f"Slave {axis.number} is in Halt with stale target {pending} differing from current "
                               f"position {position} by more than {window} count; clearing Halt would resume the "
                               "old target, so the request was refused. Run disable first")

    def write_profile(self, axis, payload):
        for name, alias in (("accel", "Accel"), ("decel", "Decel")):
            if payload.get(name) is not None:
                axis.write_value(alias, payload[name])

    def read_profile(self, axis):
        """SDO read-back of the profile the drive will really use (requested values may be clamped or absent)."""
        profile = {}
        for alias in ("ProfileVelocity", "Accel", "Decel"):
            try:
                profile[alias] = axis.read_value(alias)
            except Exception as exc:
                profile[alias] = None
                profile.setdefault("errors", {})[alias] = f"{type(exc).__name__}: {exc}"
        self.cycle()
        return profile

    def pp_trigger(self, axis, target):
        """Immediate PP set-point (motion position), manual V1.10 §5.6.1: new target with bit4 low, wait for
        Statusword bit12 = 0, raise bit4 (bit5 = change immediately), wait for bit12 = 1, release bit4."""
        axis.outputs.update({0x6040: 15, 0x607A: target})
        self.pump_for(PP_ARM_S)
        self.pump_until(lambda: axis.has_feedback() and not axis.snapshot.get("Statusword", 0) & 0x1000,
                        STATE_WAIT, f"Slave {axis.number} PP setpoint acknowledge bit12 clear")
        axis.outputs[0x6040] = 0x3F
        sent = self.mark(axis, "trigger")
        self.pump_until(lambda: axis.has_feedback() and axis.snapshot.get("Statusword", 0) & 0x1000,
                        STATE_WAIT, f"Slave {axis.number} PP setpoint acknowledge bit12 set")
        acknowledged = self.stamp(time.perf_counter())
        axis.outputs[0x6040] = 0x2F
        return sent, acknowledged

    def abort_motion(self, number):
        """A motion-type request failed inside handle(): withdraw that slave's targets only."""
        if not isinstance(number, bool) and isinstance(number, int) and 1 <= number <= len(self.axes):
            job = self.job_of(number)
            if job and job["type"] == "cyclic-run":
                self.cyclic_release(job, time.perf_counter(), "error", "Request failed; withdrawing cyclic targets")
            self.axes[number - 1].clear_targets()
            self.pump_for(0.05)

    def stop_axes(self, axes, payload, reason):
        """Halt the axes (and every job that uses them); confirm standstill when a window is given."""
        criteria = stop_settings(payload)
        now = time.perf_counter()
        before = {axis.number: axis.stop_check for axis in axes}
        jobs = self.cancel_jobs(axes, reason, now)
        cyclic = {n:j for j in jobs if j["type"] == "cyclic-run" for n in j["slaves"]}
        marks = {}
        for axis in axes:
            if axis.number in cyclic:
                continue
            axis.halt()
            marks[axis.number] = self.mark(axis, "halt")
            if criteria["window"] is not None:
                self.start_stop_check(axis, now, criteria)
        self.pump_for(0.1)
        checks = {axis.number: axis.stop_check for axis in axes
                  if axis.number not in cyclic and axis.stop_check is not None
                  and axis.stop_check is not before[axis.number]}
        limit = max([c["timeout"] for c in checks.values()] +
                    [STATE_WAIT + j["stop"]["timeout"] for j in cyclic.values()] + [0]) + 0.5
        self.pump_while(lambda: any(c["result"] is None for c in checks.values())
                        or any(not j["done"] for j in jobs), limit)
        entries = []
        for axis in axes:
            if axis.number in cyclic:
                entries.append((axis, self.cyclic_stop_entry(cyclic[axis.number])))
                continue
            check = checks.get(axis.number)
            entry = {"halt_sent": halt_on_wire(marks[axis.number]), "halt_time": marks[axis.number],
                     "stopped": None, "stop_check": None}
            if check is not None:
                entry["stop_check"] = check["result"]
                # None = Halt only, nothing checked (a cancelled timed preserve motion without --stop-window)
                entry["stopped"] = False if check["result"] is None else check["result"]["stopped"]
            entries.append((axis, entry))
        return entries, [j["id"] for j in jobs]

    def flush_halts(self, jobs):
        """Cancelled jobs set bit8; put that frame on the wire before a disable / fault reset overwrites 0x6040,
        so the job's halt_sent describes a Halt that really went out."""
        if any(job["state"] == "halting" for job in jobs):
            self.cycle()

    # ---- finite cyclic samples; no pump/SDO call from any per-frame step below ----
    def active_cyclic(self):
        return next((j for j in self.jobs.values() if j["type"] == "cyclic-run" and not j["done"]), None)

    def cyclic_stop_entry(self, job):
        result = job["result"] or {}
        axis = self.axes[job["slaves"][0] - 1]
        confirmed, stopped = job["disable_confirmed"], result.get("stopped")
        if not axis.has_feedback():
            confirmed = None
            stopped = None if stopped is True else stopped
        elif not axis.powered_off():
            confirmed, stopped = False, False
        elif stopped is True:
            position = (result.get("post_disable_stop") or {}).get("position")
            speed = axis.snapshot.get("SpdActual")
            stopped = (position is not None and speed is not None and
                       abs(axis.snapshot["Pos"] - position) <= job["stop"]["window"] and
                       abs(speed) <= job["stop"]["speed_window"])
        return {"halt_sent": None, "disable_sent": job["disable_command"] is not None,
                "disable_confirmed": confirmed, "stopped": stopped,
                "stop_check": result.get("post_disable_stop"), "stop_method": "controlword-zero"}

    def disabled_result(self, axes, jobs, marks, error=None):
        """Public cleanup success is based on the final feedback, not an earlier successful wait."""
        cyclic = {n:j for j in jobs if j["type"] == "cyclic-run" for n in j["slaves"]}
        rows, confirmed = [], True
        for axis in axes:
            if axis.number in cyclic:
                entry = self.cyclic_stop_entry(cyclic[axis.number])
                complete = entry["stopped"] is True
            else:
                command = marks[axis.number]
                entry = {"disable_sent": command["host_time_s"] is not None and command["controlword"] == 0,
                         "disable_confirmed": bool(axis.powered_off()) if axis.has_feedback() else None,
                         "stopped": None, "disable_command": command}
                complete = True  # legacy disable promises servo-off, not a new standstill window
            complete = complete and entry["disable_sent"] is True and entry["disable_confirmed"] is True
            confirmed = confirmed and complete
            rows.append({**self.axis_status(axis), **entry, "control_cleanup_confirmed": complete})
        result = {"ok": confirmed and error is None, "control_cleanup_confirmed": confirmed,
                  "slaves": rows, "cancelled_jobs": [j["id"] for j in jobs]}
        if error or not confirmed:
            result["error"] = error or "Control cleanup not fully confirmed: final disable feedback or cyclic job standstill result missing/failed"
        return result

    def start_cyclic(self, axis, payload):
        settings = cyclic_settings(payload, self.period)
        if self.capture or any(not j["done"] and j["type"] != "observe" for j in self.jobs.values()) or \
                any(a.enabled for a in self.axes if a is not axis):
            raise ValueError("Finish active capture/other motion jobs and disable other axes before starting cyclic-run; precheck SDOs are not interleaved into an active cycle")
        supported = axis.read_value("0x6502")
        if not isinstance(supported, int) or not supported & (1 << (settings["mode_number"] - 1)):
            raise ValueError(f"0x6502 does not report support for {settings['mode']} (mode {settings['mode_number']})")
        offsets = (0x60B1, 0x60B2) if settings["mode"] in ("csp", "csv") else (0x60B2,)
        for index in offsets:
            if axis.read_value(f"0x{index:04X}") != 0:
                raise ValueError(f"Feedforward offset 0x{index:04X} is non-zero; cyclic-run refuses implicit superposition")
        encoded = list(settings["samples"])
        if settings["mode"] == "cst":
            rated = finite(axis.read_value("RatedCurrent"), "RatedCurrent")
            if rated <= 0:
                raise ValueError("RatedCurrent must be positive; cannot guess current scaling")
            encoded = [round(value * 1000 / rated) for value in settings["samples"]]
            for value in encoded:
                encode(value, resolve("TargetTorque"))
                if abs(value * rated / 1000) > settings["max_target"] + 1e-12:
                    raise ValueError("Quantized CST mA exceeds max_target; provide a valid explicit bound")
            axis.rated_ma = rated  # feedback CurrentActual_mA uses this same read-back
        record_payload = dict(payload)
        if record_payload.get("record_sources"):
            record_payload["record_sources"] = list(dict.fromkeys(record_payload["record_sources"] + record_sources()))
        record = self.recording(record_payload, [axis.number])
        job = self.make_job("cyclic-run", [axis.number], [], 1, settings["stop"], settings,
                            after="disable", record=record, encoded_samples=encoded, supported_modes=supported,
                            samples_sent=0, samples_valid=0, frames_valid=0, last_valid=None,
                            phase="precheck", phase_since=time.perf_counter(), seed=None, seed_command=None,
                            disable_command=None, disable_confirmed=None, pre_stop=None, post_stop=None,
                            max_excursion_count=0, max_follow_error_count=0, max_cycle_interval_s=0,
                            last_frame_sample=None, sent_index=None, pending_index=None,
                            sample_min=min(encoded), sample_max=max(encoded),
                            rated_ma=axis.rated_ma, max_encoded_step=max(abs(b-a) for a,b in zip(encoded, encoded[1:])))
        job["start"] = time.perf_counter()
        job["phase_since"] = job["start"]
        job["deadline"] = job["start"] + job["max_duration_s"]
        job["watch"] = {a.number: {"slave": a.number, "start_position": a.snapshot.get("Pos"),
                       "max_abs_change_count": 0, "outputs": {k: a.outputs.get(k) for k in OUTPUT_KEYS},
                       "outputs_changed": False} for a in self.axes if a is not axis}
        if record:
            record["next"] = job["start"]
        self.touched.add(axis.number)
        axis.clear_targets()
        self.start_stop_check(axis, job["start"], job["stop"])
        self.jobs[job["id"]] = job
        return {"ok": True, "job_id": job["id"], "type": "cyclic-run", "slave": axis.number,
                "slaves": job["slaves"], "mode": job["mode"], "mode_number": job["mode_number"],
                "max_duration_s": job["max_duration_s"], "nominal_duration_s": job["nominal_duration_s"],
                "completion_action": "disable", "software_limits": self.cyclic_limits()}

    @staticmethod
    def cyclic_limits():
        return {"max_samples": MAX_CYCLIC_SAMPLES, "max_seconds": MAX_CYCLIC_SECONDS,
                "note": "SDK software resource limits, not device ratings"}

    def cyclic_seed(self, job, axis):
        pos = axis.snapshot["Pos"]
        if job["mode"] == "csp":
            for offset in (job["sample_min"], job["sample_max"]):
                encode(pos + offset, resolve("TargetPosition"))
        job["q0"] = {axis.number: pos}
        job["seed"] = {"position": pos, "feedback_sample": axis.snapshot["sample"],
                       "host_time_s": axis.snapshot["host_time_s"]}
        axis.outputs.update({0x607A: pos, 0x60FF: 0, 0x6071: 0})

    def cyclic_release(self, job, now, tag=None, error=None):
        """Freeze the trajectory first. Idempotent: failures never reset a cleanup deadline."""
        axis = self.axes[job["slaves"][0] - 1]
        if tag and job["ok"] is not False:
            job.update(ok=False, fail_tag=tag, error=error, failed_slaves=list(job["slaves"]))
        if job["phase"] not in ("disabling", "postcheck"):
            job.update(phase="disabling", state="disabling", phase_since=now, disable_command=None,
                       release_deadline=min(now + STATE_WAIT + job["stop"]["timeout"], job["deadline"]),
                       pending_index=None)
            axis.stop_check = None
        axis.clear_targets()

    def cyclic_before_send(self, now):
        job = self.active_cyclic()
        if job is None:
            return
        axis = self.axes[job["slaves"][0] - 1]
        job.update(pending_index=None, sent_index=None, send_time=None, frame_phase=job["phase"])
        gap = 0.0 if self.previous_tick is None else now - self.previous_tick
        job["max_cycle_interval_s"] = max(job["max_cycle_interval_s"], gap)
        if job["phase"] != "samples":
            return
        if now >= job["deadline"] - STATE_WAIT - job["stop"]["timeout"]:
            self.cyclic_release(job, now, "timeout", "cyclic-run total time budget reached; reserving bounded disable confirmation window")
        elif self.previous_tick is not None and gap > job["max_gap"] + 1e-12:
            self.cyclic_release(job, now, "cycle-timeout", f"Send interval {gap:g} s exceeded explicit limit {job['max_gap']:g} s")
        elif not axis.has_feedback() or axis.snapshot.get("ModeDisplay") != job["mode_number"] or \
                axis.snapshot.get("Statusword", 0) & 0x6F != 0x27:
            self.cyclic_release(job, now, "feedback", "Valid feedback, mode, or enable requirement not met before sending next sample")
        else:
            i = job["samples_sent"]
            if i < len(job["samples"]):
                target = job["encoded_samples"][i]
                if job["mode"] == "csp":
                    target += job["q0"][axis.number]
                if i == 0:
                    job["first_sample_delta"] = target - axis.outputs[job["target_index"]]
                axis.outputs.update({job["target_index"]: target, 0x6040: 15})
                job["pending_index"] = i

    def cyclic_sent(self, now, frame_outputs):
        """Called only after send_processdata returned: sent != received valid != physically executed."""
        job = self.active_cyclic()
        if job is None:
            return
        axis = self.axes[job["slaves"][0] - 1]
        sent_controlword = frame_outputs[axis.number][0x6040]
        job["send_time"] = {**self.stamp(now), "sample": self.sample_count + 1,
                            "controlword": sent_controlword}
        if job["pending_index"] is not None:
            job["sent_index"] = job["pending_index"]
            job["samples_sent"] += 1
            job["pending_index"] = None
        if job["phase"] == "enable15" and job["seed_command"] is None:
            job["seed_command"] = dict(job["send_time"])
        if job["phase"] == "disabling" and job["disable_command"] is None and sent_controlword == 0:
            job["disable_command"] = dict(job["send_time"])

    def step_cyclic(self, job, now):
        axis = self.axes[job["slaves"][0] - 1]
        snap, phase = axis.snapshot, job["phase"]
        fresh = (snap.get("valid") and snap.get("sample") != job["last_frame_sample"] and
                 all(k in snap for k in ("Pos", "SpdActual", "Statusword", "ModeDisplay")))
        job["last_frame_sample"] = snap.get("sample")
        self.watch_others(job)
        self.record_frame(job, now)
        if fresh:
            job["frames_valid"] += 1
            job["samples_valid"] += int(job["sent_index"] is not None)
            job["last_valid"] = dict(snap)
            if job["seed"]:
                excursion = abs(snap["Pos"] - job["seed"]["position"])
                job["max_excursion_count"] = max(job["max_excursion_count"], excursion)
                if excursion > job["limit"]:
                    self.cyclic_release(job, now, "limit", "Actual position exceeded limit_count native excursion bound")
                if job["mode"] == "csp":
                    job["max_follow_error_count"] = max(job["max_follow_error_count"],
                                                        abs(snap["Pos"] - snap["TargetPosition"]))
        if not fresh:
            self.cyclic_release(job, now, "feedback", "First invalid/incomplete PDO feedback: halted sample advancement; stale position cannot be used for confirmation")
        elif snap["Statusword"] & 8:
            self.cyclic_release(job, now, "fault", f"Drive fault 0x{snap.get('ErrorCode', 0):04X}")
        elif phase not in ("precheck", "mode") and snap["ModeDisplay"] != job["mode_number"]:
            self.cyclic_release(job, now, "mode", "ModeDisplay feedback does not match requested mode")
        elif phase in ("ready", "samples", "settling") and snap["Statusword"] & 0x6F != 0x27:
            self.cyclic_release(job, now, "state", "Cyclic job unexpectedly exited Operation Enabled")
        if job["phase"] in ("disabling", "postcheck"):
            command = job["disable_command"]
            if job["phase"] == "disabling" and fresh and command and snap["sample"] > command["sample"] \
                    and axis.powered_off():
                job.update(disable_confirmed=True, disable_confirmation=dict(snap), phase="postcheck", phase_since=now)
                self.start_stop_check(axis, now, job["stop"])
            if job["phase"] == "postcheck":
                if fresh and not axis.powered_off():
                    job["disable_confirmed"] = False
                    self.cyclic_release(job, now, "state", "Drive state changed again after disable confirmation")
                check = axis.stop_check
                if check and check["result"] is not None:
                    job["post_stop"] = dict(check["result"])
                    self.finish_cyclic(job, now)
                    return
            if now >= job["release_deadline"]:
                if job["disable_confirmed"] is None and fresh:
                    job["disable_confirmed"] = False
                job["post_stop"] = {"stopped": False if fresh else None,
                                    "reason": "Bounded cleanup ended; standstill or disable was not confirmed with complete fresh feedback"}
                self.finish_cyclic(job, now)
            return
        if now >= job["deadline"] - STATE_WAIT - job["stop"]["timeout"]:
            self.cyclic_release(job, now, "timeout", "Job total time budget reached")
            return
        if phase == "precheck":
            check = axis.stop_check
            if fresh and axis.powered_off() and check and check["result"] and check["result"]["stopped"]:
                self.cyclic_seed(job, axis)
                axis.outputs.update({0x6060: job["mode_number"], 0x6040: 0})
                job.update(phase="mode", phase_since=now)
            elif now - job["phase_since"] > job["stop"]["timeout"]:
                self.cyclic_release(job, now, "precheck", "Disabled and standstill state not confirmed before startup")
        elif phase == "mode":
            if fresh and snap["ModeDisplay"] == job["mode_number"] and now - axis.off_at >= ENABLE_INTERVAL:
                axis.outputs[0x6040] = 6
                job.update(phase="enable6", phase_since=now)
            elif now - job["phase_since"] > STATE_WAIT:
                self.cyclic_release(job, now, "mode", "Startup mode feedback timed out")
        elif phase in ("enable6", "enable7", "enable15"):
            expected = {"enable6": 0x21, "enable7": 0x23, "enable15": 0x27}[phase]
            if fresh and snap["Statusword"] & 0x6F == expected:
                if phase == "enable6":
                    axis.outputs[0x6040] = 7
                    job.update(phase="enable7", phase_since=now)
                elif phase == "enable7":
                    self.cyclic_seed(job, axis)  # final seed and q0 come from the same fresh disabled frame
                    axis.outputs[0x6040] = 15
                    job.update(phase="enable15", phase_since=now)
                else:
                    job.update(phase="ready", phase_since=now)
                    axis.motion = job["mode"]
            elif now - job["phase_since"] > STATE_WAIT:
                self.cyclic_release(job, now, "state", f"Startup {phase} state feedback timed out")
        elif phase == "ready" and now - job["phase_since"] >= 0.5:
            if abs(snap["Pos"] - job["seed"]["position"]) > job["stop"]["window"] or \
                    abs(snap["SpdActual"]) > job["stop"]["speed_window"]:
                self.cyclic_release(job, now, "seed", "Position/speed before first sample was outside explicit standstill window")
            else:
                job.update(phase="samples", phase_since=now)
        elif phase == "samples" and job["samples_sent"] == len(job["samples"]):
            job.update(phase="settling", phase_since=now)
            self.start_stop_check(axis, now, job["stop"])
        elif phase == "settling":
            endpoint = job["mode"] != "csp" or abs(snap["Pos"] - axis.outputs[0x607A]) <= job["position_window"]
            check = axis.stop_check
            if not endpoint:
                check.update(stable_since=None, low=None, high=None, result=None)
            if endpoint and check["result"] and check["result"]["stopped"]:
                job["pre_stop"] = dict(check["result"])
                self.cyclic_release(job, now)
            elif now - job["phase_since"] >= job["stop"]["timeout"]:
                self.cyclic_release(job, now, "stop-timeout", "Endpoint/standstill not confirmed after final target hold; CST zero current does not guarantee braking")

    def finish_cyclic(self, job, now):
        axis = self.axes[job["slaves"][0] - 1]
        axis.clear_targets()
        stopped = (job["post_stop"] or {}).get("stopped")
        sent = job["disable_command"] is not None
        if not axis.has_feedback():
            job["disable_confirmed"] = None
        ok = (job["ok"] is not False and job["samples_sent"] == len(job["samples"]) and
              bool(job["pre_stop"]) and stopped is True and sent and job["disable_confirmed"] is True)
        result = {"ok": ok, "job_id": job["id"], "type": "cyclic-run", "slave": axis.number,
                  "slaves": job["slaves"], "mode": job["mode"], "requested_mode": job["mode_number"],
                  "final_mode": (job["last_valid"] or {}).get("ModeDisplay"), "final_feedback": dict(axis.snapshot),
                  "last_valid_feedback": job["last_valid"], "q0": job["q0"], "seed": job["seed"],
                  "seed_command": job["seed_command"], "first_sample_delta": job.get("first_sample_delta"),
                  "samples_sent": job["samples_sent"], "samples_valid": job["samples_valid"],
                  "frames_valid": job["frames_valid"], "sample_count": len(job["samples"]),
                  "unit": job["unit"], "max_step": job["max_step"], "max_encoded_step": job["max_encoded_step"],
                  "rated_current_ma": job["rated_ma"] if job["mode"] == "cst" else None,
                  "supported_modes": job["supported_modes"], "period_ms": self.period * 1000,
                  "max_cycle_ms": job["max_gap"] * 1000, "max_cycle_interval_s": job["max_cycle_interval_s"],
                  "max_excursion_count": job["max_excursion_count"], "max_follow_error_count": job["max_follow_error_count"],
                  "completion_action": "disable", "stop_method": "controlword-zero", "halt_sent": None,
                  "disable_sent": sent, "disable_command": job["disable_command"],
                  "disable_confirmed": job["disable_confirmed"], "stopped": stopped,
                  "disable_confirmation": job.get("disable_confirmation"),
                  "pre_disable_stop": job["pre_stop"], "post_disable_stop": job["post_stop"],
                  "cancelled": job.get("fail_tag") == "cancelled", "fail_tag": job.get("fail_tag"),
                  "cancel_reason": job.get("cancel_reason"), "elapsed_s": now - job["start"],
                  "software_limits": self.cyclic_limits(),
                  "non_target": [{k:v for k,v in w.items() if k != "outputs"} for w in job["watch"].values()]}
        if not ok:
            result["error"] = job.get("error") or "Cyclic job did not satisfy full standstill and disable confirmation"
        job.update(done=True, ok=ok, state="done", phase="done", result=mark_simulated(result, self.simulated))
        if job["record"]:
            self.save_recording(job)

    # ---- asynchronous jobs ----
    def make_job(self, kind, slaves, lanes, rounds, stop, settings=None, **extra):
        self.job_counter += 1
        job = {"id": f"{time.time_ns()}-{self.job_counter}", "type": kind, "slaves": list(slaves), "lanes": lanes,
               "rounds": rounds, "stop": stop, "start": None, "done": False, "ok": None, "error": None,
               "result": None, "state": "running", "phase": "start", "round": 1, "index": 0, "target": None,
               "segments": [],
               "halt_sent": False, "halts": [], "stops": [], "failed_slaves": [], "q0": {}, "watch": {},
               "total_segments": sum(len(lane["items"]) for lane in lanes), "record": None, "saving": False}
        job.update(settings or {})
        job.update(extra)
        job["max_duration_s"] = self.job_budget(job)
        return job

    @staticmethod
    def new_lane(kind, items):
        return {"kind": kind, "items": items, "cursor": -1, "phase": None, "segment": None, "armed_at": None,
                "triggered_at": None, "arrived_at": None, "history": [], "window_since": None, "target": None,
                "done": False, "finished_s": None, "rest_since": None, "acc": None}

    def recording(self, payload, slaves):
        """--record-output: frame-by-frame rows inside the service (M04), validated before anything moves."""
        output = payload.get("record_output")
        if not output:
            return None
        allowed = record_sources()
        sources = payload.get("record_sources") or allowed
        unknown = [name for name in sources if name not in allowed]
        if unknown:
            raise ValueError(f"Unknown --record-sources: {', '.join(map(str, unknown))}; available: {', '.join(allowed)}")
        interval = finite(payload.get("record_interval_ms") or 0, "--record-interval-ms")
        if interval < 0:
            raise ValueError("--record-interval-ms cannot be negative")
        path = prepare_output(output, "--record-output ")
        return {"path": path, "sources": list(dict.fromkeys(sources)), "slaves": list(slaves),
                "interval": interval / 1000, "next": None, "rows": []}

    def position_job(self, kind, lanes_spec, payload, rounds, serial):
        """lanes_spec: [(slave, points)]. serial -> one lane that walks every slave in turn (queue)."""
        after = finish_action(payload)
        settings = wait_settings(payload)
        stop = stop_settings(payload, settings["stable_window"])
        check_rounds(rounds)
        slaves = [self.axis(number).number for number, _ in lanes_spec]
        if len(set(slaves)) != len(slaves):
            raise ValueError("Duplicate slaves are not allowed in the same job")
        for _, points in lanes_spec:
            check_points(points)
        if payload.get("speed") is None:
            raise ValueError("--speed (0x6081 ProfileVelocity) is required")
        encode(payload["speed"], resolve("ProfileVelocity"))
        check_speed_threshold(stop["speed_window"], payload["speed"])  # arrival and standstill share it
        self.ensure_idle(slaves)
        if serial:
            items = [{"slave": n, "round": r, "index": i, "point": p}
                     for r in range(1, rounds + 1) for n, points in lanes_spec for i, p in enumerate(points, 1)]
            lanes = [self.new_lane("position", items)]
        else:
            lanes = [self.new_lane("position", [{"slave": n, "round": r, "index": i, "point": p}
                                                for r in range(1, rounds + 1) for i, p in enumerate(points, 1)])
                     for n, points in lanes_spec]
        for number in slaves:  # before any write: a halted PP drive must not resume an old target
            self.check_stale_target(self.axes[number - 1], settings["window"])
        record = self.recording(payload, slaves)
        return self.make_job(kind, slaves, lanes, rounds, stop, settings, order=slaves, after=after, record=record,
                             points=len(lanes_spec[0][1]) if len(lanes_spec) == 1 else None,
                             requested_profile={"speed": payload["speed"], "accel": payload.get("accel"),
                                                "decel": payload.get("decel")})

    def velocity_job(self, axis, payload):
        after = finish_action(payload)
        speed, duration = payload.get("speed"), payload.get("duration")
        limit, rest = payload.get("limit"), payload.get("rest") or 0
        rounds = payload.get("rounds", 1)
        if isinstance(speed, bool) or not isinstance(speed, int) or speed == 0:
            raise ValueError("velocity-run requires a non-zero integer --speed (count/s)")
        encode(speed, resolve("Speed"))
        encode(-speed, resolve("Speed"))
        finite(duration, "duration", optional=True)
        finite(limit, "--limit", optional=True)
        finite(rest, "rest")
        if duration is None or duration <= 0:
            raise ValueError("duration must be greater than 0")
        if limit is None or limit <= 0:
            raise ValueError("velocity-run requires a positive --limit (position limit relative to start, count)")
        if rest < 0:
            raise ValueError("rest duration cannot be negative")
        check_rounds(rounds)
        measure_start = finite(payload.get("measure_start"), "measure_start", optional=True)
        measure_end = finite(payload.get("measure_end"), "measure_end", optional=True)
        measure_start = duration * 0.75 if measure_start is None else measure_start
        measure_end = duration if measure_end is None else measure_end
        if not 0 <= measure_start < measure_end <= duration:
            raise ValueError("Mean-speed measurement window must satisfy 0 <= start < end <= duration")
        stop = stop_settings(payload)
        if stop["window"] is None:
            raise ValueError("velocity-run requires --stop-window and --stop-speed-window "
                             "(position window in count and speed threshold in count/s for standstill check after Halt)")
        check_speed_threshold(stop["speed_window"], speed)
        self.ensure_idle([axis.number])
        record = self.recording(payload, [axis.number])
        directions = (1, -1) if payload.get("reverse") else (1,)
        items = [{"slave": axis.number, "round": r, "index": i, "speed": speed * d}
                 for r in range(1, rounds + 1) for i, d in enumerate(directions, 1)]
        return self.make_job("velocity-run", [axis.number], [self.new_lane("velocity", items)], rounds, stop,
                             speed=speed, duration=duration, rest=rest, limit=limit, after=after, record=record,
                             measure=(measure_start, measure_end), max_excursion_count=0, limit_exceeded=None,
                             requested_profile={"speed": speed, "accel": payload.get("accel"),
                                                "decel": payload.get("decel")})

    @staticmethod
    def timed_settings(payload):
        """motion --after is required (R2S3). preserve: --seconds optional (none = start and return, motion kept);
        stop: --seconds, --stop-window and --stop-speed-window required (a --stop-window given with preserve needs
        the speed threshold too). Returns None for an untimed preserve (no job)."""
        seconds = payload.get("seconds")
        try:
            after = finish_action(payload)
        except ValueError as exc:
            raise ValueError(f"motion: {exc}; preserve=keep moving after issuing (--seconds optional), "
                             "stop=run for --seconds then Halt and confirm standstill "
                             "(requires --stop-window and --stop-speed-window)") from None
        if seconds is not None:
            finite(seconds, "--seconds")
            if seconds <= 0:
                raise ValueError("--seconds must be greater than 0")
        if after == "stop" and seconds is None:
            raise ValueError("motion --after stop requires --seconds (run duration before Halt and standstill check)")
        stop = stop_settings(payload)
        if after == "stop":
            if stop["window"] is None:
                raise ValueError("motion --after stop requires --stop-window and --stop-speed-window "
                                 "(position window in count and speed threshold in count/s for standstill check after Halt)")
        if payload.get("mode") in ("velocity", "position"):
            check_speed_threshold(stop["speed_window"], payload.get("speed"))
        if seconds is None:
            return None
        return {"seconds": seconds, "after": after, "stop": stop}

    def job_budget(self, job):
        """Upper bound of the job's run time; clients poll at least this long."""
        stop = job["stop"]["timeout"]
        if job["type"] == "cyclic-run":
            return job["total_timeout"]
        if job["type"] == "velocity-run":
            return len(job["lanes"][0]["items"]) * (job["duration"] + stop + job["rest"]) + stop + 2
        if job["type"] == "motion":
            return job["seconds"] + stop + 2
        # per segment: bit12 handshake (two waits, each <= STATE_WAIT) + travel (T from the trigger frame) + dwell
        spans = [sum(job["timeout"] + 2 * STATE_WAIT + PP_ARM_S + item["point"].get("dwell_s", 0)
                     for item in lane["items"]) for lane in job["lanes"]]
        span = max(spans)
        if job.get("total_timeout"):
            span = min(span, job["total_timeout"])
        return span + 2 * stop + 2

    def begin_job(self, job, now):
        job["start"] = now
        for number in job["slaves"]:
            job["q0"][number] = self.axes[number - 1].snapshot["Pos"]
        for axis in self.axes:
            if axis.number not in job["slaves"]:
                job["watch"][axis.number] = {
                    "slave": axis.number, "start_position": axis.snapshot.get("Pos"), "max_abs_change_count": 0,
                    "outputs": {k: axis.outputs.get(k) for k in OUTPUT_KEYS}, "outputs_changed": False}
        if job["record"]:
            job["record"]["next"] = now
        for lane in job["lanes"]:
            self.advance_lane(job, lane, now)
        self.sync_view(job)

    def advance_lane(self, job, lane, now):
        lane["cursor"] += 1
        if lane["cursor"] >= len(lane["items"]):
            lane.update(done=True, phase="done", finished_s=now - self.origin)
            return
        if lane["kind"] == "velocity":
            self.start_run(job, lane, now)
        elif lane["kind"] == "timed":
            self.start_timed(job, lane, now)
        else:
            # The next segment starts from a frame that carries feedback; a frame lost to a WKC mismatch
            # leaves the lane pending for the next valid one instead of reading a missing Pos.
            lane["phase"] = "pending"
            if self.axes[lane["items"][lane["cursor"]]["slave"] - 1].has_feedback():
                self.start_segment(job, lane, now)

    def start_segment(self, job, lane, now):
        item = lane["items"][lane["cursor"]]
        axis = self.axes[item["slave"] - 1]
        point = item["point"]
        current = axis.snapshot["Pos"]
        reference = point_reference(point)
        segment = {"lane": job["lanes"].index(lane), "slave": item["slave"], "round": item["round"],
                   "index": item["index"], "requested": point["target"], "reference": reference,
                   "relative": reference == "relative", "target": None, "start_position": current,
                   "start_s": now - self.origin, "command": None, "setpoint_acknowledged": None,
                   "arrival_s": None, "arrived_host_s": None,
                   "position": None, "error_count": None, "dwell_s": point.get("dwell_s", 0),
                   "dwell_actual_s": None, "result": "running"}
        job["segments"].append(segment)
        lane["segment"] = segment
        target = point_target(point, current, job["q0"][item["slave"]])
        encode(target, resolve("TargetPosition"))  # range check before touching the PDO outputs
        segment["target"] = target
        lane.update(target=target, phase="arm", armed_at=now, triggered_at=None, arrived_at=None, history=[],
                    window_since=None)
        # PP handshake (manual V1.10 §5.6.1): new target with bit4 low; the rising edge follows once
        # Statusword bit12 = 0 and >= 10 ms have passed (step_segment), bit4 is released after bit12 = 1.
        axis.outputs.update({0x6040: 15, 0x607A: target})
        axis.motion = "position"

    def start_timed(self, job, lane, now):
        """motion --seconds: the command already went out in handle(); t0 is the frame that carried it."""
        item = lane["items"][lane["cursor"]]
        axis = self.axes[item["slave"] - 1]
        run = {"lane": 0, "slave": item["slave"], "round": 1, "index": 1, "mode": job["mode"],
               "start_position": axis.snapshot.get("Pos"), "command": job["command"], "halt": None, "run_s": None,
               "stop": None, "end_position": None, "left_running": False, "result": "running"}
        job["segments"].append(run)
        lane.update(segment=run, phase="run")

    def start_run(self, job, lane, now):
        item = lane["items"][lane["cursor"]]
        axis = self.axes[item["slave"] - 1]
        run = {"lane": 0, "slave": item["slave"], "round": item["round"], "index": item["index"],
               "speed": item["speed"], "start_position": axis.snapshot.get("Pos"),
               "command": self.mark(axis, "velocity"), "halt": None, "run_s": None,
               "measure_window_s": list(job["measure"]), "samples_in_window": 0, "mean_speed_count_s": None,
               "mean_speed_from_position_count_s": None, "speed_error_count_s": None, "speed_error_ratio": None,
               "stop": None, "end_position": None, "rest_s": job["rest"], "rest_actual_s": None,
               "result": "running"}
        job["segments"].append(run)
        lane.update(segment=run, phase="run", acc={"sum": 0, "count": 0, "first": None, "last": None})
        axis.outputs.update({0x60FF: item["speed"], 0x6040: 15})  # clears a previous Halt
        axis.motion = "velocity"

    def advance_jobs(self, now):
        for job in list(self.jobs.values()):
            if job["done"]:
                continue
            try:
                if job["type"] == "observe":
                    self.step_observe(job, now)
                elif job["type"] == "cyclic-run":
                    self.step_cyclic(job, now)
                else:
                    self.step_job(job, now)
            except Exception as exc:
                # A bug or an unexpected frame must fail this job (Halt + standstill check on its slaves),
                # never escape cycle() and end the service with every drive switched off.
                self.job_crashed(job, now, exc)

    def job_crashed(self, job, now, exc):
        error = f"Job progression exception {type(exc).__name__}: {exc}"
        if job["type"] == "cyclic-run":
            self.cyclic_release(job, now, "error", error)
            if now >= job["release_deadline"]:
                self.finish_cyclic(job, now)
            return
        if job["type"] == "observe":
            job.update(done=True, ok=False, phase="done",
                       result={"ok": False, "job_id": job["id"], "type": "observe", "read_only": True, "error": error})
            return
        if job["state"] == "running":
            self.fail_job(job, now, "error", error, list(job["slaves"]))
            return
        try:  # already halting: finish with what is known
            job.update(ok=False, error=job.get("error") or error)
            self.finish_job(job, now)
        except Exception:
            job.update(done=True, ok=False, state="done", phase="done",
                       result={"ok": False, "job_id": job["id"], "type": job["type"], "slaves": job["slaves"],
                               "halt_sent": job["halt_sent"], "error": error})

    def sync_view(self, job):
        """Single-lane jobs expose the lane's phase / round / index on the job (older clients read these).
        Display only: control flow uses job["state"]."""
        if job["state"] != "running":
            return
        if len(job["lanes"]) != 1:
            job["phase"] = "running"
            return
        lane = job["lanes"][0]
        job["phase"] = lane["phase"]
        if not lane["done"]:
            item = lane["items"][lane["cursor"]]
            job["round"], job["index"], job["target"] = item["round"], item["index"] - 1, lane["target"]

    def watch_others(self, job):
        for watch in job["watch"].values():
            axis = self.axes[watch["slave"] - 1]
            if axis.snapshot.get("valid") and "Pos" in axis.snapshot:
                if watch["start_position"] is None:
                    watch["start_position"] = axis.snapshot["Pos"]
                watch["max_abs_change_count"] = max(watch["max_abs_change_count"],
                                                    abs(axis.snapshot["Pos"] - watch["start_position"]))
            if not watch["outputs_changed"] and any(axis.outputs.get(k) != v for k, v in watch["outputs"].items()):
                watch["outputs_changed"] = True

    def track_excursion(self, job, now):
        """velocity-run: position supervision relative to the start; returns the failure on the first crossing."""
        number = job["slaves"][0]
        snap = self.axes[number - 1].snapshot
        if not snap.get("valid") or "Pos" not in snap:
            return None
        excursion = snap["Pos"] - job["q0"][number]
        job["max_excursion_count"] = max(job["max_excursion_count"], abs(excursion))
        if abs(excursion) > job["limit"] and job["limit_exceeded"] is None:
            job["limit_exceeded"] = {"slave": number, "position": snap["Pos"], "excursion_count": excursion,
                                     **self.stamp(now)}
            return ("limit", f"Slave {number} position limit exceeded: excursion {excursion} count from start, limit +/-{job['limit']}", [number])
        return None

    def axis_failure(self, axis):
        if axis.bus_error and axis.missing_wkc >= 3:
            suspects = (self.bus_fault or {}).get("suspects") or []
            message = axis.last_error
            if suspects:
                message += f"; suspected faulty slave(s): {', '.join(map(str, suspects))}"
            return ("bus", message, suspects or [axis.number])
        return ("fault", axis.last_error or "Drive exited Operation Enabled", [axis.number])

    def check_health(self, job):
        """Every slave of the job, every cycle: finished lanes and slaves still queued included (S2)."""
        for number in job["slaves"]:
            axis = self.axes[number - 1]
            if not axis.enabled:
                return self.axis_failure(axis)
        return None

    def check_others(self, job):
        """--others-window exceeded on a slave outside the job: the job fails and its own slaves are halted;
        nothing is commanded to the non-target slave."""
        limit = job.get("others_window")
        if limit is None:
            return None
        for watch in job["watch"].values():
            if watch["max_abs_change_count"] > limit:
                return ("others", f"Non-target slave {watch['slave']} position changed by {watch['max_abs_change_count']} count, "
                                  f"exceeding --others-window {limit}", [watch["slave"]])
        return None

    def record_frame(self, job, now):
        record = job["record"]
        if not record or record["next"] is None or now < record["next"]:
            return
        row = dict(self.frame)
        if job["type"] == "cyclic-run":
            axis = self.axes[job["slaves"][0] - 1]
            i = job["sent_index"]
            row.update(cyclic_phase=job.get("frame_phase"), cyclic_sample_index=None if i is None else i + 1,
                       target_input=None if i is None else job["samples"][i],
                       target_unit=job["unit"], target_encoded=axis.snapshot.get(
                           {0x607A:"TargetPosition", 0x60FF:"TargetVelocity", 0x6071:"TargetTorque"}[job["target_index"]]),
                       feedback_valid=axis.snapshot.get("valid", 0),
                       feedback_error=axis.snapshot.get("feedback_error"),
                       send_host_time_s=(job.get("send_time") or {}).get("host_time_s"))
            row["target_effective"] = (row["target_encoded"] * job["rated_ma"] / 1000
                                       if job["mode"] == "cst" and row["target_encoded"] is not None
                                       else row["target_encoded"])
        for number in record["slaves"]:
            snap = self.axes[number - 1].snapshot
            row.update((f"s{number}_{name}", snap.get(name)) for name in record["sources"])
        record["rows"].append(row)
        if record["interval"] <= 0:
            record["next"] = now
            return
        while record["next"] <= now:  # fixed beat: the mean rate stays at the requested interval
            record["next"] += record["interval"]

    def step_job(self, job, now):
        self.watch_others(job)
        self.record_frame(job, now)
        # Excursion is tracked while halting too (overshoot during deceleration is reported).
        failure = self.track_excursion(job, now) if job["type"] == "velocity-run" else None
        if job["state"] == "halting":
            checks = [self.axes[n - 1].stop_check for n in job["slaves"]]
            if all(check is not None and check["result"] is not None for check in checks):
                job["stops"] = [{"slave": n, **check["result"]} for n, check in zip(job["slaves"], checks)]
                if job.get("ending") == "stop" and job["ok"] is not False \
                        and not all(stop["stopped"] for stop in job["stops"]):
                    unconfirmed = [s["slave"] for s in job["stops"] if not s["stopped"]]
                    job.update(ok=False, fail_tag="stop-timeout", failed_slaves=unconfirmed,
                               error=f"Job completed, but slave(s) {', '.join(map(str, unconfirmed))} did not confirm standstill after Halt")
                self.finish_job(job, now)
            return
        if failure is None:
            failure = self.check_health(job)
        if failure is None:
            failure = self.check_others(job)
        if failure is None and job.get("total_timeout") and now - job["start"] > job["total_timeout"]:
            failure = ("timeout", f"Job total duration exceeded {job['total_timeout']:g} s", list(job["slaves"]))
        steppers = {"velocity": self.step_run, "timed": self.step_timed, "position": self.step_segment}
        for lane in job["lanes"]:
            if failure is not None:
                break
            if not lane["done"]:
                failure = steppers[lane["kind"]](job, lane, now)
        if failure is not None:
            self.fail_job(job, now, *failure)
            return
        self.sync_view(job)
        if all(lane["done"] for lane in job["lanes"]):
            if job["type"] in POSITION_JOBS and job.get("after") == "stop":
                self.end_with_halt(job, now)
            else:
                self.finish_job(job, now)

    def end_with_halt(self, job, now):
        """--after stop on success: Halt every slave of the job and confirm standstill before reporting."""
        job.update(state="halting", phase="halting", ending="stop")
        for number in job["slaves"]:
            axis = self.axes[number - 1]
            axis.halt()
            job["halts"].append({"slave": number, "time": self.mark(axis, "halt")})
            self.start_stop_check(axis, now, job["stop"])

    def step_segment(self, job, lane, now):
        if lane["phase"] == "pending":
            item = lane["items"][lane["cursor"]]
            axis = self.axes[item["slave"] - 1]
            if not axis.enabled:
                return self.axis_failure(axis)
            if axis.has_feedback():
                try:
                    self.start_segment(job, lane, now)
                except (OverflowError, ValueError) as exc:
                    return ("error", f"{type(exc).__name__}: {exc}", [item["slave"]])
            return None
        segment = lane["segment"]
        axis = self.axes[segment["slave"] - 1]
        if not axis.enabled:
            return self.axis_failure(axis)
        word = axis.snapshot.get("Statusword") if axis.has_feedback() else None
        where = f"Slave {segment['slave']} round {segment['round']} segment {segment['index']}"
        if lane["phase"] == "arm":
            # Rising edge of bit4 only when the drive can take a new set-point (bit12 = 0).
            if now - lane["armed_at"] >= PP_ARM_S and word is not None and not word & 0x1000:
                axis.outputs[0x6040] = 0x3F
                segment["command"] = self.mark(axis, "trigger")
                lane.update(phase="ack", triggered_at=now)
            elif now - lane["armed_at"] > STATE_WAIT:
                return ("setpoint", f"{where}: setpoint acknowledge bit12 did not clear within {STATE_WAIT:g} s; cannot issue new target",
                        [segment["slave"]])
            return None
        if lane["phase"] == "ack":
            if word is not None and word & 0x1000 and segment["command"]["host_time_s"] is not None:
                segment["setpoint_acknowledged"] = self.stamp(now)
                axis.outputs[0x6040] = 0x2F  # release bit4 (bit5 kept): the running set-point is not interrupted
                lane["phase"] = "moving"
            elif now - lane["triggered_at"] > STATE_WAIT:
                return ("setpoint", f"{where}: setpoint not acknowledged (bit12 did not set to 1 within {STATE_WAIT:g} s), target {lane['target']}",
                        [segment["slave"]])
            if lane["phase"] == "ack":
                return None
        if lane["phase"] == "moving":
            # Arrival time and segment timeout count from the frame that carried the trigger (bit4 rising edge).
            elapsed = now - (self.origin + segment["command"]["host_time_s"])
            if word is not None:
                position = axis.snapshot["Pos"]
                speed = axis.snapshot.get("SpdActual")
                segment["position"] = position
                history = lane["history"]
                history.append((now, position, speed))
                while history and history[0][0] < now - job["stable_s"]:
                    history.pop(0)
                if abs(position - lane["target"]) <= job["window"]:
                    if lane["window_since"] is None:
                        lane["window_since"] = now
                else:
                    lane["window_since"] = None
                spread = max(h[1] for h in history) - min(h[1] for h in history)
                # Stable = settled (2026-10-22 release review): over the same S seconds every frame's |SpdActual|
                # must also be <= the job's --stop-speed-window, or an axis still passing through a wide window
                # would count as arrived and a preserve job would report stopped while it moves.
                speeds = [h[2] for h in history]
                fastest = None if any(s is None for s in speeds) else max(abs(s) for s in speeds)
                if (lane["window_since"] is not None and now - lane["window_since"] >= job["stable_s"]
                        and spread <= job["stable_window"]
                        and fastest is not None and fastest <= job["stop"]["speed_window"]):
                    segment.update(arrival_s=elapsed, arrived_host_s=now - self.origin,
                                   error_count=position - lane["target"], max_abs_speed_in_hold=fastest)
                    lane["arrived_at"] = now
                    lane["phase"] = "dwell"
            if lane["phase"] == "moving" and elapsed > job["timeout"]:
                return ("timeout", f"{where} did not arrive within {job['timeout']} s: position {segment['position']}, "
                                   f"target {lane['target']}", [segment["slave"]])
            return None
        if lane["phase"] == "dwell" and now - lane["arrived_at"] >= segment["dwell_s"]:
            segment["dwell_actual_s"] = now - lane["arrived_at"]
            segment["result"] = "ok"
            try:
                self.advance_lane(job, lane, now)
            except (OverflowError, ValueError) as exc:
                return ("error", f"{type(exc).__name__}: {exc}", [lane["segment"]["slave"]])
        return None

    def step_run(self, job, lane, now):
        run = lane["segment"]
        axis = self.axes[run["slave"] - 1]
        snap = axis.snapshot
        if not axis.enabled:
            return self.axis_failure(axis)
        if lane["phase"] == "run":
            if run["command"]["host_time_s"] is None:
                return None  # speed command not on the wire yet; t0 is its send time
            t = now - (self.origin + run["command"]["host_time_s"])
            start, end = job["measure"]
            if snap.get("valid") and start <= t <= end:
                acc = lane["acc"]
                acc["sum"] += snap["SpdActual"]
                acc["count"] += 1
                acc["first"] = acc["first"] or (now, snap["Pos"])
                acc["last"] = (now, snap["Pos"])
            if t >= job["duration"]:
                self.finish_run_stats(run, lane["acc"])
                run["run_s"] = t
                if lane["cursor"] + 1 >= len(lane["items"]) and job.get("after") == "preserve":
                    run.update(result="ok", left_running=True, end_position=snap.get("Pos"),
                               note="--after preserve: last segment keeps speed without Halt; position limit supervision ends with the job")
                    self.advance_lane(job, lane, now)
                    return None
                axis.halt()
                run["halt"] = self.mark(axis, "halt")
                job["halt_sent"] = True
                self.start_stop_check(axis, now, job["stop"])
                lane["phase"] = "stopping"  # planned Halt of the profile, not the job's failure "halting"
            return None
        if lane["phase"] == "stopping":
            result = axis.stop_check["result"]
            if result is None:
                return None
            run.update(stop=result, end_position=snap.get("Pos"))
            if not result["stopped"]:
                return ("stop-timeout", f"Slave {run['slave']} did not confirm standstill within {job['stop']['timeout']:g} s after Halt",
                        [run["slave"]])
            run["result"] = "ok"
            if lane["cursor"] + 1 >= len(lane["items"]):
                self.advance_lane(job, lane, now)  # last run: no rest afterwards
            else:
                lane.update(phase="rest", rest_since=now)
            return None
        if lane["phase"] == "rest" and now - lane["rest_since"] >= job["rest"]:
            run["rest_actual_s"] = now - lane["rest_since"]
            self.advance_lane(job, lane, now)
        return None

    def step_timed(self, job, lane, now):
        """motion --seconds S --after stop|preserve: t0 is the command frame; stop = Halt + standstill check."""
        run = lane["segment"]
        axis = self.axes[run["slave"] - 1]
        if not axis.enabled:
            return self.axis_failure(axis)
        if lane["phase"] == "run":
            if run["command"]["host_time_s"] is None:
                return None
            t = now - (self.origin + run["command"]["host_time_s"])
            if t < job["seconds"]:
                return None
            run["run_s"] = t
            if job["after"] == "preserve":
                run.update(result="ok", left_running=True, end_position=axis.snapshot.get("Pos"),
                           note="--after preserve: no stop command sent at timeout; motion preserved")
                self.advance_lane(job, lane, now)
                return None
            axis.halt()
            run["halt"] = self.mark(axis, "halt")
            self.start_stop_check(axis, now, job["stop"])
            lane["phase"] = "stopping"
            return None
        if lane["phase"] == "stopping":
            result = axis.stop_check["result"]
            if result is None:
                return None
            run.update(stop=result, end_position=axis.snapshot.get("Pos"))
            if not result["stopped"]:
                return ("stop-timeout", f"Slave {run['slave']} did not confirm standstill within {job['stop']['timeout']:g} s after Halt",
                        [run["slave"]])
            run["result"] = "ok"
            self.advance_lane(job, lane, now)
        return None

    @staticmethod
    def finish_run_stats(run, acc):
        run["samples_in_window"] = acc["count"]
        if acc["count"]:
            mean = acc["sum"] / acc["count"]
            run.update(mean_speed_count_s=mean, speed_error_count_s=mean - run["speed"],
                       speed_error_ratio=(mean - run["speed"]) / run["speed"])
        if acc["first"] and acc["last"] and acc["last"][0] > acc["first"][0]:
            (t1, p1), (t2, p2) = acc["first"], acc["last"]
            run["mean_speed_from_position_count_s"] = (p2 - p1) / (t2 - t1)

    def fail_job(self, job, now, tag, error, failed):
        """Any failed segment / limit / timeout / cancel: Halt every slave of the job, then confirm standstill."""
        if job["type"] == "cyclic-run":
            self.cyclic_release(job, now, tag, error)
            return
        for lane in job["lanes"]:
            segment = lane["segment"]
            if segment and segment["result"] == "running":
                segment["result"] = tag if segment["slave"] in failed else "aborted"
                segment["position"] = self.axes[segment["slave"] - 1].snapshot.get("Pos")
                if lane["kind"] == "velocity" and lane["phase"] == "run" and lane["acc"]:
                    self.finish_run_stats(segment, lane["acc"])
        job.update(ok=False, error=error, failed_slaves=list(failed), fail_tag=tag, state="halting",
                   phase="halting", halt_sent=True)
        for number in job["slaves"]:
            axis = self.axes[number - 1]
            axis.halt()
            job["halts"].append({"slave": number, "time": self.mark(axis, "halt")})
            self.start_stop_check(axis, now, job["stop"])

    def cancel_jobs(self, axes, reason, now=None):
        """Jobs using any of these axes are cancelled (Halt on all their slaves); returns them for settling."""
        now = time.perf_counter() if now is None else now
        numbers = {axis.number for axis in axes}
        affected = []
        for job in self.jobs.values():
            if job["done"] or job["type"] == "observe" or not numbers & set(job["slaves"]):
                continue
            if job["state"] == "running" or job["type"] == "cyclic-run":
                self.fail_job(job, now, "cancelled", f"Job interrupted by {reason}", list(job["slaves"]))
                job["cancel_reason"] = reason
            affected.append(job)
        return affected

    def cancel_job(self, job, reason):
        """job-cancel (Ctrl+C / client timeout / abandoned request): Halt every slave of the job, then wait
        for the standstill check within the request limit."""
        now = time.perf_counter()
        if job["done"]:
            return {**(job["result"] or {}), "already_done": True}
        if job["type"] == "cyclic-run":
            self.cyclic_release(job, now, "cancelled", f"Job cancelled by {reason}")
            job["cancel_reason"] = reason
            self.settle([job], min(STATE_WAIT + job["stop"]["timeout"] + 0.1, SYNC_LIMIT))
            if job["done"] and not job.get("saving"):
                return job["result"]
            return {"ok": False, "pending": True, "job_id": job["id"], "type": "cyclic-run",
                    "cancelled": True, "cancel_reason": reason, "halt_sent": None,
                    "disable_sent": job["disable_command"] is not None,
                    "disable_confirmed": job["disable_confirmed"], "stopped": None,
                    "error": "Cyclic samples withdrawn; disable/standstill confirmation or recording save still in progress"}
        if job["type"] == "observe":
            self.finish_observe(job, now)
            job["result"].update(cancelled=True, cancel_reason=reason)
            return job["result"]
        if job["state"] == "running":
            self.fail_job(job, now, "cancelled", f"Job cancelled by {reason}", list(job["slaves"]))
            job["cancel_reason"] = reason
        self.settle([job], min(job["stop"]["timeout"] + 0.5, SYNC_LIMIT))
        if job["done"] and not job.get("saving"):
            return job["result"]
        return {"ok": False, "pending": True, "job_id": job["id"], "cancelled": True, "cancel_reason": reason,
                "halt_sent": any(halt_on_wire(h["time"]) for h in job["halts"]),
                "error": "Halt sent; standstill confirmation still in progress; query with job-result"}

    def settle(self, jobs, limit):
        self.pump_while(lambda: any(not job["done"] for job in jobs), limit)

    def completed_rounds(self, job):
        counts = []
        for index, lane in enumerate(job["lanes"]):
            per_round = len(lane["items"]) // job["rounds"]
            done = [s["round"] for s in job["segments"] if s["lane"] == index and s["result"] == "ok"]
            counts.append(sum(done.count(r) == per_round for r in range(1, job["rounds"] + 1)))
        return min(counts)

    def finish_job(self, job, now):
        ok = job["ok"] is not False
        job.update(done=True, ok=ok, state="done", phase="done")
        segments = job["segments"]
        # R2-7: one list of every Halt / standstill check, in time order: the planned Halt inside a segment
        # (motion / velocity-run, stage "segment") and the job's own Halt (failure, cancel, --after stop: "job").
        place = lambda s: {"round": s.get("round"), "index": s.get("index")}
        segment_halts = [{"slave": s["slave"], "time": s["halt"], "stage": "segment", **place(s)}
                         for s in segments if s.get("halt")]
        segment_stops = [{"slave": s["slave"], "stage": "segment", **place(s), **s["stop"]}
                         for s in segments if s.get("stop")]
        halts = segment_halts + [{**h, "stage": "job"} for h in job["halts"]]
        stops = segment_stops + [{**s, "stage": "job"} for s in job["stops"]]
        # halt_sent only for a Halt whose frame really carried bit8 (a disable right after would not count).
        job["halt_sent"] = any(halt_on_wire(h["time"]) for h in halts)
        result = {"ok": ok, "job_id": job["id"], "type": job["type"], "slaves": job["slaves"],
                  "elapsed_s": now - job["start"], "rounds": job["rounds"],
                  "completed_segments": sum(s["result"] == "ok" for s in segments),
                  "total_segments": job["total_segments"], "completed_rounds": self.completed_rounds(job),
                  "segments": segments, "q0": job["q0"], "halt_sent": job["halt_sent"], "halts": halts,
                  "stops": stops, "last_errors": {n: self.axes[n - 1].last_error for n in job["slaves"]},
                  "non_target": [{k: v for k, v in w.items() if k != "outputs"} for w in job["watch"].values()],
                  "completion_action": job.get("after"), "cancelled": job.get("fail_tag") == "cancelled"}
        if job.get("cancel_reason"):
            result["cancel_reason"] = job["cancel_reason"]
        left_running = bool(segments) and bool(segments[-1].get("left_running")) and ok
        if left_running:
            result["stopped"] = None  # --after preserve: the drive keeps moving by request
        elif stops:
            # A failed check is never overwritten by a later one (R2-1): the job's re-check after a failed
            # segment check is reported separately (stopped_segment / stopped_job), not instead of it.
            result["stopped"] = all_stopped(stops)
        elif job["type"] in ("velocity-run", "motion"):
            result["stopped"] = all(s["stop"] and s["stop"]["stopped"] for s in segments) if segments else None
        else:
            # Success (--after preserve): the last arrival of every lane needed, for S s, the spread ≤ the stable
            # threshold and every frame |SpdActual| ≤ --stop-speed-window; the end frame is checked as well.
            # S = 0 proves no standstill.
            limit = job["stop"]["speed_window"]
            speeds = [self.axes[n - 1].snapshot.get("SpdActual") for n in job["slaves"]]
            if job["stable_s"] <= 0:
                result["stopped"] = None
            else:
                result["stopped"] = all(s is not None and abs(s) <= limit for s in speeds)
        if segment_stops:
            result["stopped_segment"] = all_stopped(segment_stops)
        if job["stops"]:
            result["stopped_job"] = all_stopped(job["stops"])
        if result.get("stopped_segment") is False and result.get("stopped_job"):
            result["stop_note"] = "Initial standstill confirmation after segment Halt failed; job-level Halt recheck passed, so top-level stopped remains false per initial result"
        if left_running:
            result["left_running"] = True
        if not ok:
            result.update(error=job["error"], failed_slaves=job["failed_slaves"])
        if job["type"] in POSITION_JOBS:
            result["criteria"] = {"position_window": job["window"], "stable_window": job["stable_window"],
                                  "stable_seconds": job["stable_s"], "timeout_s": job["timeout"],
                                  "total_timeout_s": job.get("total_timeout"), "others_window": job.get("others_window"),
                                  "stop": dict(job["stop"]), "arrival_rule": ARRIVAL_RULE}
        elif job["type"] == "velocity-run":
            result["criteria"] = {"duration_s": job["duration"], "rest_s": job["rest"], "limit_count": job["limit"],
                                  "measure_window_s": list(job["measure"]), "stop": dict(job["stop"])}
        elif job["type"] == "motion":
            result["criteria"] = {"seconds": job["seconds"], "stop": dict(job["stop"])}
        if job.get("requested_profile") is not None:
            result["requested_profile"] = job["requested_profile"]
        if job.get("profile") is not None:
            result["profile"] = job["profile"]
        if job.get("others_window") is not None:
            result["non_target_within_window"] = all(w["max_abs_change_count"] <= job["others_window"]
                                                     for w in job["watch"].values())
        arrivals = [abs(s["error_count"]) for s in segments if s.get("error_count") is not None and s["result"] == "ok"]
        if job["type"] in POSITION_JOBS:
            result["max_position_error_count"] = max(arrivals) if arrivals else None
        if len(job["slaves"]) == 1:
            axis = self.axes[job["slaves"][0] - 1]
            result.update(slave=axis.number, position=axis.snapshot.get("Pos"), last_error=axis.last_error,
                          points=job.get("points"))
        if job["type"] == "move-wait":
            segment = segments[0]
            position = result["position"]
            final_error = None if position is None or segment["target"] is None else position - segment["target"]
            # final_error_count = position − target at the end (not the distance travelled); `distance` is the
            # same value under its old name, kept for existing callers.
            result.update(target=segment["target"], arrival_s=segment["arrival_s"], final_error_count=final_error,
                          distance=final_error)
        elif job["type"] == "queue":
            result["order"] = job["order"]
            result["note"] = "Sequential per-axis order: next slave target is issued only after previous slave arrives, stabilizes, and completes dwell"
        elif job["type"] == "multi-move":
            result.update(self.lane_timing(job), synchronized=False, note=NOT_SYNCHRONIZED)
        elif job["type"] == "velocity-run":
            result.update(speed=job["speed"], duration_s=job["duration"], limit_count=job["limit"],
                          max_excursion_count=job["max_excursion_count"], limit_exceeded=job["limit_exceeded"],
                          runs=segments)
            del result["segments"]
        elif job["type"] == "motion":
            result.update(mode=job["mode"], seconds=job["seconds"], command_time=job["command"])
        job["result"] = result
        if job["record"]:
            self.save_recording(job)

    def save_recording(self, job):
        """Rows are immutable once the job is done; the CSV is written outside the cycle owner.
        job-result stays pending until the file is written."""
        record = job["record"]
        job["saving"] = True

        def save():
            try:
                write_csv(record["path"], record["rows"])
                summary = {"ok": True, "output": str(record["path"]), "sources": record["sources"],
                           "slaves": record["slaves"], **rate_summary(record["rows"], record["interval"]),
                           "time_basis": "One EtherCAT frame per row: host_time_s/wall_time_s is when the host received that frame"}
            except Exception as exc:
                summary = {"ok": False, "output": str(record["path"]), "error": f"{type(exc).__name__}: {exc}"}
                if job["type"] == "cyclic-run":
                    job["ok"] = job["result"]["ok"] = False
                    job["result"]["error"] = (job["result"].get("error", "") + "; recording save failed: " + summary["error"]).strip("; ")
            job["result"]["recording"] = summary
            job["saving"] = False

        threading.Thread(target=save, daemon=False).start()

    def lane_timing(self, job):
        lanes, groups = [], {}
        for index, lane in enumerate(job["lanes"]):
            segments = [s for s in job["segments"] if s["lane"] == index]
            commands = [s["command"]["host_time_s"] for s in segments
                        if s["command"] and s["command"]["host_time_s"] is not None]
            lanes.append({"slave": lane["items"][0]["slave"], "completed_segments": sum(s["result"] == "ok" for s in segments),
                          "first_command_s": min(commands) if commands else None, "finished_s": lane["finished_s"]})
            for segment in segments:
                groups.setdefault((segment["round"], segment["index"]), []).append(segment)

        def spread(values):
            values = [v for v in values if v is not None]
            return max(values) - min(values) if len(values) > 1 else None

        skews = []
        for (round_number, index), segments in sorted(groups.items()):
            skews.append({"round": round_number, "index": index, "slaves": [s["slave"] for s in segments],
                          "command_skew_s": spread([s["command"]["host_time_s"] if s["command"] else None
                                                    for s in segments]),
                          "arrival_skew_s": spread([s["arrived_host_s"] for s in segments])})
        values = lambda name: [s[name] for s in skews if s[name] is not None]
        return {"lanes": lanes, "timing": {
            "first_command_skew_s": spread([lane["first_command_s"] for lane in lanes]),
            "finish_skew_s": spread([lane["finished_s"] for lane in lanes]),
            "max_command_skew_s": max(values("command_skew_s"), default=None),
            "max_arrival_skew_s": max(values("arrival_skew_s"), default=None),
            "segments": skews}}

    def job_result(self, job_id):
        job = self.jobs.get(job_id)
        if job is None:
            raise ValueError(f"Unknown job: {job_id}")
        if job["done"] and not job.get("saving"):
            return job["result"]
        now = time.perf_counter()
        if job["done"]:
            return {"ok": True, "pending": True, "job_id": job_id, "type": job["type"], "phase": "saving",
                    "slaves": job["slaves"], "remaining_s": 1}
        if job["type"] == "observe":
            return {"ok": True, "pending": True, "job_id": job_id, "type": "observe", "slaves": job["observed"],
                    "elapsed_s": now - job["start"], "remaining_s": max(0.0, job["end"] - now)}
        result = {"ok": True, "pending": True, "job_id": job_id, "type": job["type"], "slaves": job["slaves"],
                  "phase": job["phase"], "elapsed_s": now - job["start"],
                  "completed_segments": sum(s["result"] == "ok" for s in job["segments"]),
                  "total_segments": job["total_segments"]}
        if len(job["lanes"]) == 1 and len(job["slaves"]) == 1:
            axis = self.axes[job["slaves"][0] - 1]
            result.update(slave=axis.number, round=job["round"], index=job["index"] + 1, target=job["target"],
                          position=axis.snapshot.get("Pos"))
        else:
            result["lanes"] = [{"slave": lane["segment"]["slave"] if lane["segment"] else None,
                                "phase": lane["phase"], "target": lane["target"],
                                "round": lane["segment"]["round"] if lane["segment"] else None,
                                "index": lane["segment"]["index"] if lane["segment"] else None,
                                "position": self.axes[lane["segment"]["slave"] - 1].snapshot.get("Pos")
                                if lane["segment"] else None} for lane in job["lanes"]]
        return result

    # ---- read-only observation ----
    def observe_snapshot(self, axis):
        return {**self.stamp(time.perf_counter()), "enabled": axis.enabled, "last_error": axis.last_error,
                "identity": axis.identity, "pdo": dict(axis.snapshot),
                "outputs": {f"0x{k:04X}": axis.outputs.get(k) for k in OUTPUT_KEYS}}

    def start_observe(self, payload):
        seconds = finite(payload.get("seconds"), "observe duration", optional=True)
        if seconds is None or seconds <= 0:
            raise ValueError("Observe duration must be greater than 0")
        observed = payload.get("slaves") or [axis.number for axis in self.axes]
        observed = [self.axis(number).number for number in observed]
        if len(set(observed)) != len(observed):
            raise ValueError("--slaves cannot contain duplicates")
        now = time.perf_counter()
        self.job_counter += 1
        stats = {}
        for number in observed:
            axis = self.axes[number - 1]
            stats[number] = {"samples": 0, "valid_samples": 0, "enabled_samples": 0, "fault_samples": 0,
                             "start_position": axis.snapshot.get("Pos"), "position_min": None, "position_max": None,
                             "max_abs_change_count": 0, "error_codes": set(), "statuswords": set(),
                             "controlwords_sent": set(), "became_enabled": False, "previous_enabled": axis.enabled,
                             "outputs": {k: axis.outputs.get(k) for k in OUTPUT_KEYS}, "outputs_changed": False}
        job = {"id": f"{time.time_ns()}-{self.job_counter}", "type": "observe", "slaves": [], "observed": observed,
               "phase": "observing", "done": False, "ok": None, "result": None, "start": now, "end": now + seconds,
               "seconds": seconds, "stats": stats, "max_duration_s": seconds + 2,
               "start_snapshots": {n: self.observe_snapshot(self.axes[n - 1]) for n in observed}}
        self.jobs[job["id"]] = job
        return job

    def step_observe(self, job, now):
        for number, stats in job["stats"].items():
            axis = self.axes[number - 1]
            snap = axis.snapshot
            stats["samples"] += 1
            stats["controlwords_sent"].add(axis.outputs.get(0x6040))
            if not stats["outputs_changed"] and any(axis.outputs.get(k) != v for k, v in stats["outputs"].items()):
                stats["outputs_changed"] = True
            if not snap.get("valid") or "Statusword" not in snap:
                continue
            stats["valid_samples"] += 1
            word, position = snap["Statusword"], snap["Pos"]
            enabled = word & 0x6F == 0x27
            stats["enabled_samples"] += enabled
            if enabled and not stats["previous_enabled"]:
                stats["became_enabled"] = True
            stats["previous_enabled"] = enabled
            stats["fault_samples"] += bool(word & 8)
            if snap.get("ErrorCode"):
                stats["error_codes"].add(snap["ErrorCode"])
            if len(stats["statuswords"]) < 32:
                stats["statuswords"].add(word)
            if stats["start_position"] is None:
                stats["start_position"] = position
            stats["position_min"] = position if stats["position_min"] is None else min(stats["position_min"], position)
            stats["position_max"] = position if stats["position_max"] is None else max(stats["position_max"], position)
            stats["max_abs_change_count"] = max(stats["max_abs_change_count"], abs(position - stats["start_position"]))
        if now >= job["end"]:
            self.finish_observe(job, now)

    def finish_observe(self, job, now):
        slaves = []
        for number, stats in job["stats"].items():
            axis = self.axes[number - 1]
            entry = {k: v for k, v in stats.items() if k not in ("outputs", "previous_enabled")}
            entry.update(slave=number, start=job["start_snapshots"][number], end=self.observe_snapshot(axis),
                         error_codes=[f"0x{c:04X}" for c in sorted(stats["error_codes"])],
                         statuswords=[f"0x{w:04X}" for w in sorted(stats["statuswords"])],
                         controlwords_sent=[f"0x{w:04X}" for w in sorted(stats["controlwords_sent"])])
            slaves.append(entry)
        job.update(done=True, ok=True, phase="done")
        job["result"] = {
            "ok": True, "job_id": job["id"], "type": "observe", "read_only": True, "seconds": job["seconds"],
            "elapsed_s": now - job["start"], "slaves": slaves,
            "any_enabled": any(s["enabled_samples"] for s in slaves),
            "any_became_enabled": any(s["became_enabled"] for s in slaves),
            "any_outputs_changed": any(s["outputs_changed"] for s in slaves),
            "any_fault": any(s["fault_samples"] for s in slaves),
        }

    # ---- capture ----
    def capture_row(self, slaves):
        row = dict(self.frame)
        for number in slaves:
            prefix = f"s{number}_"
            row.update((prefix + name, value) for name, value in self.axes[number - 1].snapshot.items()
                       if name not in FRAME_FIELDS)
        return row

    def step_capture(self, now):
        cap = self.capture
        if cap["state"] == "recording":
            if now >= cap["next_sample"]:
                cap["rows"].append(self.capture_row(cap["slaves"]))
                cap["next_sample"] = now + cap["interval"]
            if now >= cap["end"]:
                if cap["stop"]:
                    self.begin_capture_stop(cap, now)
                else:
                    self.finish_capture()
        else:
            for number in cap["checks"]:
                # a later stop on the same slave replaces its check; follow the newest one
                cap["checks"][number] = self.axes[number - 1].stop_check or cap["checks"][number]
            if all(check["result"] is not None for check in cap["checks"].values()):
                self.finish_capture()

    def begin_capture_stop(self, cap, now):
        """--after stop: cancel jobs on the captured slaves, Halt them and confirm standstill (asynchronously)."""
        axes = [self.axes[number - 1] for number in cap["slaves"]]
        self.cancel_jobs(axes, "capture --after stop", now)
        for axis in axes:
            axis.halt()
            cap["halts"].append({"slave": axis.number, "time": self.mark(axis, "halt")})
            cap["checks"][axis.number] = self.start_stop_check(axis, now, cap["stop_criteria"])
        cap["state"] = "stopping"

    def finish_capture(self):
        cap = self.capture
        self.capture = None
        axes = [self.axes[number - 1] for number in cap["slaves"]]
        halts = cap["halts"]
        stops = {number: check["result"] for number, check in cap["checks"].items()}
        rows = cap["rows"]
        errors = {axis.number: axis.last_error for axis in axes}
        path = Path(cap["path"])
        # Keep file I/O outside the cycle owner. Rows are immutable after detachment.
        def save():
            try:
                write_csv(path, rows)
                valid = [r for r in rows if r["valid"]]
                summaries = []
                for number in cap["slaves"]:
                    p = f"s{number}_"
                    speeds = [r[p + "SpdActual"] for r in valid]
                    summaries.append({
                        "slave": number, "samples": len(rows), "valid_samples": len(valid),
                        "mean_speed_count_s": sum(speeds) / len(speeds) if speeds else None,
                        "mean_current_mA": sum(r[p + "CurrentActual_mA"] for r in valid) / len(valid) if valid else None,
                        "enabled_samples": sum((r[p + "Statusword"] & 0x6F) == 0x27 for r in valid),
                        "position_delta_count": valid[-1][p + "Pos"] - valid[0][p + "Pos"] if valid else None,
                        "last_error": errors[number],
                    })
                    if cap["stop"]:
                        stop = stops.get(number)
                        summaries[-1].update(stopped=bool(stop and stop["stopped"]), stop_check=stop)
                result = {
                    "ok": True, "capture_id": cap["id"], "output": str(path), **rate_summary(rows, cap["interval"]),
                    "max_cycle_interval_ms": 1000 * max(r["cycle_interval_s"] for r in rows),
                    "completion_action": "stop" if cap["stop"] else "preserve_motion",
                    "halt_sent": any(halt_on_wire(h["time"]) for h in halts), "halts": halts,
                    "time_basis": "One EtherCAT frame per row: host_time_s/wall_time_s is when the host received that frame; "
                                  "all slaves in the same row come from the same frame (internal slave sampling is unsynchronized in free-run)",
                    "slaves": summaries,
                }
                if cap["stop"]:
                    unconfirmed = [s["slave"] for s in summaries if not s["stopped"]]
                    result.update(stopped=not unconfirmed, stop_criteria=cap["stop_criteria"])
                    if unconfirmed or not result["halt_sent"]:
                        result.update(ok=False, error=f"Capture completed; slave(s) {', '.join(map(str, unconfirmed))} "
                                                      "did not confirm standstill after Halt" if unconfirmed
                                                      else "Capture completed; Halt transmission was not confirmed")
                if len(summaries) == 1:
                    # One captured slave keeps the flat summary fields older clients read.
                    result.update({k: v for k, v in summaries[0].items()
                                   if k not in ("slave", "samples", "valid_samples", "stopped", "stop_check")})
                if getattr(self, "simulated", False):
                    mark_simulated(result, True)
                self.capture_results[cap["id"]] = result
            except Exception as exc:
                self.capture_results[cap["id"]] = {"ok": False, "capture_id": cap["id"],
                                                   "output": str(path), "error": f"{type(exc).__name__}: {exc}"}
        threading.Thread(target=save, daemon=False).start()

    # ---- command interface ----
    def param_roundtrip(self, axis, payload):
        if axis.enabled:
            raise ValueError(f"Slave {axis.number} is enabled; disable it before running param-roundtrip")
        self.ensure_idle([axis.number])

        def read(ref):
            value = axis.read_value(ref)
            self.cycle()
            return value

        def write(ref, value):
            axis.write_value(ref, value)
            self.cycle()

        try:
            return {"slave": axis.number, **roundtrip(read, write, payload["object"], payload["value"])}
        except Interrupted as exc:
            exc.result = {"slave": axis.number, **exc.result}
            raise

    def handle(self, payload):
        """One request; every result of the offline backend carries simulated=true and the note."""
        try:
            result = self.dispatch(payload)
        except Interrupted as exc:
            mark_simulated(exc.result, getattr(self, "simulated", False))
            raise
        return mark_simulated(result, getattr(self, "simulated", False))

    def dispatch(self, payload):
        action = payload["action"]
        self.touched = set()
        if payload.get("interface"):
            from zeroerr_ethercat import normalize_interface
            if normalize_interface(payload["interface"]) != self.connection.interface:
                raise ValueError("Requested interface differs from the service interface")
        axis = self.axis(payload["slave"]) if payload.get("slave") is not None else None
        if action == "ping":
            return {"ok": True, "service": "zeroerr-ethercat"}
        if action in ("status", "discover"):
            return self.status(axis, payload.get("expect_count"))
        if action == "capture-result":
            return self.capture_results.get(payload["capture_id"], {"ok": True, "pending": True})
        if action == "job-result":
            return self.job_result(payload["job_id"])
        if action == "job-cancel":
            job = self.jobs.get(payload.get("job_id"))
            if job is None:
                raise ValueError(f"Unknown job: {payload.get('job_id')}")
            return self.cancel_job(job, payload.get("reason") or "job-cancel")
        if action in SLAVE_ACTIONS and axis is None:
            raise ValueError(f"{action} requires --slave (1..{len(self.axes)})")
        active = self.active_cyclic()
        if active and action not in QUERY_ACTIONS + SAFETY_ACTIONS:
            raise ValueError("Cyclic sample job is running; only snapshot queries and stop/disable/cancel are accepted (no SDO or new motion)")
        if action == "cyclic-run":
            return self.start_cyclic(axis, payload)
        if action == "state":
            if payload["state_action"] == "read":
                rows = []
                for ref in payload["refs"]:
                    try:
                        rows.extend(self.connection.read(axis.number, [ref]))
                    except Exception as exc:
                        raise RuntimeError(f"Failed to read {ref} on slave {axis.number}: {type(exc).__name__}: {exc}") from exc
                    self.cycle()
                return {"ok": True, "slave": axis.number, "rows": rows}
            rows = []
            for item in payload["items"]:
                ref, sep, value = item.partition("=")
                if not sep:
                    raise ValueError("Write format: object=value")
                obj = resolve(ref)
                if obj["index"] in axis.outputs:
                    raise ValueError("This object is managed by cyclic PDO; use motion/stop/disable")
                before = axis.read_value(ref)
                axis.write_value(ref, value)
                after = axis.read_value(ref)
                if encode(after, obj) != encode(value, obj):
                    raise RuntimeError(f"Readback mismatch: {ref}={after}")
                rows.append({"ref": ref, "before": before, "after": after})
                self.cycle()
            return {"ok": True, "slave": axis.number, "rows": rows}
        if action == "param-roundtrip":
            return self.param_roundtrip(axis, payload)
        if action == "motion":
            self.ensure_idle([axis.number])
            mode = payload["mode"]
            if mode not in ("velocity", "position", "current"):
                raise ValueError(f"Unknown mode: {mode}")
            timed = self.timed_settings(payload)  # validated before the drive is touched
            if payload.get("record_output"):
                raise ValueError("motion does not support --record-output; use capture or a job command to record")
            acknowledged = None
            if mode == "position":
                self.check_stale_target(axis, 0)  # no arrival window here: any old target under Halt is refused
            self.write_profile(axis, payload)
            if mode == "velocity":
                encode(payload["speed"], resolve("Speed"))
                self.enable(axis, 3)
                axis.outputs.update({0x60FF: payload["speed"], 0x6040: 15})
                sent = self.mark(axis, "velocity")
            elif mode == "position":
                axis.write_value("ProfileVelocity", payload["speed"])
                self.enable(axis, 1)
                self.wait_feedback([axis], f"Slave {axis.number} PDO feedback")
                # This drive implements absolute PP; relative requests become absolute targets.
                target = position_target(axis.snapshot["Pos"], payload["target"], payload.get("relative"))
                encode(target, resolve("TargetPosition"))
                sent, acknowledged = self.pp_trigger(axis, target)
            else:
                if axis.rated_ma <= 0 or not math.isfinite(payload["ma"]):
                    raise ValueError("RatedCurrent must be positive and target current must be finite")
                target = round(payload["ma"] * 1000 / axis.rated_ma)
                encode(target, resolve("TargetTorque"))
                self.enable(axis, 4)
                axis.outputs.update({0x6071: target, 0x6040: 15})
                sent = self.mark(axis, "current")
            axis.motion = mode
            if timed:
                job = self.make_job("motion", [axis.number], [self.new_lane("timed", [
                    {"slave": axis.number, "round": 1, "index": 1}])], 1, timed["stop"],
                    seconds=timed["seconds"], after=timed["after"], mode=mode, command=sent)
                self.wait_feedback([axis], f"Slave {axis.number} PDO feedback")
                self.begin_job(job, time.perf_counter())
                self.jobs[job["id"]] = job
            self.pump_for(0.02)
            result = {"ok": True, "slave": axis.number, "mode": mode, "command_time": sent, "pdo": axis.snapshot}
            if acknowledged:
                result["setpoint_acknowledged"] = acknowledged
            if timed:
                result.update(job_id=job["id"], type="motion", max_duration_s=job["max_duration_s"],
                              completion_action=timed["after"])
            else:
                result.update(completion_action="preserve", left_running=True,
                              note="--after preserve without --seconds: returned immediately after issuing with motion kept; "
                                   "run stop / stop-all separately to stop")
            return result
        if action in POSITION_JOBS:
            if action == "move-wait":
                lanes_spec = [(axis.number, [{"target": payload["target"], "relative": bool(payload.get("relative")),
                                              "dwell_s": 0}])]
                rounds = 1
            elif action == "sequence":
                lanes_spec, rounds = [(axis.number, payload["points"])], payload.get("rounds", 1)
            else:
                lanes = payload.get("lanes") or []
                if not lanes:
                    raise ValueError(f"{action} requires --lane, or --slaves with --point")
                lanes_spec, rounds = [(lane["slave"], lane["points"]) for lane in lanes], payload.get("rounds", 1)
                if action == "multi-move" and not payload.get("total_timeout"):
                    raise ValueError("multi-move requires --total-timeout (overall maximum duration)")
            job = self.position_job(action, lanes_spec, payload, rounds, serial=action != "multi-move")
            axes = [self.axes[n - 1] for n in job["slaves"]]  # validated before any drive is touched
            for each in axes:
                self.write_profile(each, payload)
                each.write_value("ProfileVelocity", payload["speed"])
            job["profile"] = {each.number: self.read_profile(each) for each in axes}  # what the drives will use
            for each in axes:
                self.enable(each, 1)
            self.wait_feedback(axes, "Job slave PDO feedback")
            self.begin_job(job, time.perf_counter())
            self.jobs[job["id"]] = job
            self.pump_for(0.02)
            started = {"ok": True, "job_id": job["id"], "type": action, "slaves": job["slaves"],
                       "total_segments": job["total_segments"], "max_duration_s": job["max_duration_s"],
                       "completion_action": job["after"]}
            if len(axes) == 1:
                started.update(slave=axes[0].number, target=job["target"], pdo=axes[0].snapshot)
            return started
        if action == "velocity-run":
            job = self.velocity_job(axis, payload)
            self.write_profile(axis, payload)
            job["profile"] = {axis.number: self.read_profile(axis)}
            self.enable(axis, 3)
            self.wait_feedback([axis], f"Slave {axis.number} PDO feedback")
            self.begin_job(job, time.perf_counter())
            self.jobs[job["id"]] = job
            self.pump_for(0.02)
            return {"ok": True, "job_id": job["id"], "type": action, "slave": axis.number, "slaves": job["slaves"],
                    "total_segments": job["total_segments"], "max_duration_s": job["max_duration_s"],
                    "q0": job["q0"][axis.number], "pdo": axis.snapshot, "completion_action": job["after"]}
        if action == "observe":
            if not payload.get("slaves") and axis is not None:
                payload = {**payload, "slaves": [axis.number]}
            job = self.start_observe(payload)
            return {"ok": True, "job_id": job["id"], "type": "observe", "slaves": job["observed"],
                    "max_duration_s": job["max_duration_s"], "read_only": True}
        if action == "save":
            axis.device.sdo_write(0x1010, 1, b"save")
            deadline = time.perf_counter() + 8
            while time.perf_counter() < deadline:
                self.pump_for(0.1)
                value = axis.read_value("StoreParameters")
                if value == 2:
                    return {"ok": True, "slave": axis.number, "command": "save", "value": value, "saved": True}
            raise TimeoutError(f"StoreParameters status did not reach 2; current {value}")
        if action in ("stop", "stop-all"):
            try:
                stop_settings(payload)  # refused before any Halt: say so, the axes keep doing what they did
            except ValueError as exc:
                raise ValueError(f"{exc}; {NO_HALT_NOTE}") from exc
        if action == "stop":
            entries, cancelled = self.stop_axes([axis], payload, action)
            entry = entries[0][1]
            confirmed = entry["stopped"] is True
            sent = entry.get("disable_sent") if "disable_sent" in entry else entry["halt_sent"]
            result = {"ok": confirmed and bool(sent) and entry.get("disable_confirmed", True) is True,
                      **self.axis_status(axis), **entry,
                      "confirmed": confirmed, "cancelled_jobs": cancelled}
            if "disable_sent" in entry:
                if not result["ok"]:
                    result["error"] = "Cyclic targets withdrawn; disable or standstill confirmation incomplete"
            elif entry["stopped"] is False:
                result["error"] = f"Halt sent, but slave {axis.number} did not confirm standstill"
            elif entry["stopped"] is None:
                result["error"] = "Halt sent; --stop-window and --stop-speed-window were not provided, so standstill was not confirmed"
            elif not entry["halt_sent"]:
                result["error"] = "Halt transmission was not confirmed"
            return result
        if action == "stop-all":
            entries, cancelled = self.stop_axes(self.axes, payload, action)
            slaves = [{**self.axis_status(each), **entry} for each, entry in entries]
            unconfirmed = [s["slave"] for s in slaves if s["stopped"] is False]
            unchecked = [s["slave"] for s in slaves if s["stopped"] is None]
            result = {"ok": not unconfirmed and not unchecked and all(
                          (s.get("disable_sent") and s.get("disable_confirmed")) if "disable_sent" in s
                          else s["halt_sent"] for s in slaves),
                      "confirmed": not unconfirmed and not unchecked, "stopped": all_stopped(slaves),
                      "slaves": slaves, "cancelled_jobs": cancelled}
            if not result["ok"] and any("disable_sent" in s for s in slaves):
                result["error"] = "Stop cleanup not fully confirmed; check per-slave disable and standstill fields"
            elif unconfirmed:
                result["error"] = f"Halt sent, but slave(s) {', '.join(map(str, unconfirmed))} did not confirm standstill"
            elif unchecked:
                result["error"] = "Halt sent; --stop-window and --stop-speed-window were not provided, so standstill was not confirmed"
            return result
        if action in ("disable", "disable-all"):
            targets = [axis] if action == "disable" else self.axes
            jobs = self.cancel_jobs(targets, action)
            self.flush_halts(jobs)
            marks = {a.number: self.mark(a, "disable") for a in targets}
            error = None
            try:
                self.disable_drives(targets)
            except TimeoutError as exc:
                error = f"Disable not confirmed: {exc}"
            self.settle(jobs, 8)
            result = self.disabled_result(targets, jobs, marks, error)
            if action == "disable":
                result.update(result.pop("slaves")[0])
            return result
        if action == "fault-reset":
            reset_timeout = payload.get("reset_timeout")
            reset_timeout = RESET_TIMEOUT if reset_timeout is None else finite(reset_timeout, "--reset-timeout")
            if not 0 < reset_timeout <= SYNC_LIMIT:
                raise ValueError(f"--reset-timeout must be within (0, {SYNC_LIMIT:g}] s")
            jobs = self.cancel_jobs([axis], action)
            self.flush_halts(jobs)
            word, code = axis.snapshot.get("Statusword"), axis.snapshot.get("ErrorCode")
            axis.outputs.update({0x60FF: 0, 0x6071: 0, 0x6040: 0x80})
            axis.enabled = False
            axis.off_at = time.perf_counter()
            reset_command = self.mark(axis, "fault-reset")
            deadline = time.perf_counter() + reset_timeout
            self.pump_for(0.05)
            axis.outputs[0x6040] = 0
            self.pump_for(0.05)
            self.pump_while(lambda: not axis.has_feedback() or axis.snapshot.get("Statusword", 0) & 8,
                            max(deadline - time.perf_counter(), 0))
            self.settle(jobs, 8)
            after, code_after = axis.snapshot.get("Statusword"), axis.snapshot.get("ErrorCode")
            if not axis.has_feedback():
                after = code_after = None
            hexed = lambda value: None if value is None else f"0x{value:04X}"
            cleared = None if after is None else not after & 8
            result = {"ok": cleared is True, **self.axis_status(axis), "cancelled_jobs": [j["id"] for j in jobs],
                      "reset_command": reset_command, "reset_timeout_s": reset_timeout, "auto_enable": False,
                      "fault_before": None if word is None else bool(word & 8), "error_code_before": hexed(code),
                      "fault_after": None if after is None else bool(after & 8), "error_code_after": hexed(code_after),
                      "fault_cleared": cleared}
            if cleared is False:
                result["error"] = "Fault still present: inspect 0x603F in error_code_after against the official manual"
            elif cleared is None:
                result["error"] = "No valid PDO feedback; cannot confirm whether fault cleared"
            return result
        if action == "close":
            jobs = self.cancel_jobs(self.axes, action)
            self.flush_halts(jobs)
            marks = {a.number: self.mark(a, "disable") for a in self.axes}
            error = None
            try:
                self.disable_drives(self.axes)
            except TimeoutError as exc:
                error = f"Disable not confirmed for all slaves; service still closing and withdrawing all targets: {exc}"
            self.settle([j for j in jobs if j["type"] == "cyclic-run"], SYNC_LIMIT)
            self.running = False
            result = self.disabled_result(self.axes, jobs, marks, error)
            result.update(service_close_requested=True,
                          cyclic_results=[j["result"] for j in jobs if j["type"] == "cyclic-run"])
            return result
        if action == "capture":
            if self.capture:
                raise RuntimeError("A capture is already running")
            seconds = finite(payload.get("seconds"), "capture duration", optional=True)
            interval_ms = finite(payload.get("interval_ms") or 0, "capture interval")
            if seconds is None or seconds <= 0:
                raise ValueError("Capture duration must be greater than 0")
            if interval_ms < 0:
                raise ValueError("Capture interval cannot be negative")
            after = finish_action(payload)
            criteria = stop_settings(payload)
            if after == "stop" and criteria["window"] is None:
                raise ValueError("capture --after stop requires --stop-window and --stop-speed-window "
                                 "(position window in count and speed threshold in count/s for per-slave standstill confirmation after Halt)")
            slaves = payload.get("slaves") or ([axis.number] if axis else [a.number for a in self.axes])
            slaves = [self.axis(number).number for number in slaves]
            if len(set(slaves)) != len(slaves):
                raise ValueError("--slaves cannot contain duplicates")
            path = prepare_output(payload.get("output"), "capture ")  # checked here, never inside the cycle
            now = time.perf_counter()
            capture_id = str(time.time_ns())
            self.capture = {"id": capture_id, "path": str(path), "rows": [], "slaves": slaves,
                            "end": now + seconds, "next_sample": now, "interval": interval_ms / 1000,
                            "stop": after == "stop", "stop_criteria": criteria, "state": "recording",
                            "halts": [], "checks": {}}
            return {"ok": True, "capture_id": capture_id, "slaves": slaves, "completion_action": after}
        raise ValueError(f"Unknown command: {action}")

    def shutdown(self):
        """Service exit: Halt whatever still moves (best effort), withdraw every target, flush a capture, leave OP."""
        cyclic = self.active_cyclic()
        if cyclic:
            try:
                self.cyclic_release(cyclic, time.perf_counter(), "cancelled", "Owner exiting; withdrawing cyclic targets")
                self.settle([cyclic], STATE_WAIT + cyclic["stop"]["timeout"] + 0.1)
            except BaseException:
                pass
            if not cyclic["done"]:
                self.finish_cyclic(cyclic, time.perf_counter())
        moving = [axis for axis in self.axes if axis.enabled and axis.outputs.get(0x6060) not in (8, 9, 10)]
        if moving:
            try:
                for axis in moving:
                    axis.halt()
                # Tool policy: wait up to STOP_TIMEOUT for the reported speed to reach 0 before switching off.
                self.pump_while(lambda: any(a.enabled and a.has_feedback() and a.snapshot.get("SpdActual")
                                            for a in moving), STOP_TIMEOUT)
            except BaseException:
                pass  # the bus itself may be what failed; switching off below must still happen
        for axis in self.axes:
            axis.clear_targets()
        try:
            self.pump_for(0.05)
        finally:
            if self.capture:
                self.finish_capture()
            self.master.state = self.api.INIT_STATE
            self.master.write_state()
        for axis in self.axes:
            axis.device.dc_sync(False, 0)


class Client:
    """Python entry for customer programs: talks to a running service on 127.0.0.1 and keeps a call log."""

    def __init__(self, port=8792, interface=None):
        self.port = port
        self.interface = interface
        self.log = []

    def call(self, action, **fields):
        payload = {"action": action, **{k: v for k, v in fields.items() if v is not None}}
        if self.interface:
            payload.setdefault("interface", self.interface)
        sent = time.time()
        try:
            json.dumps(payload).encode()
        except Exception as exc:
            # This is a definite local rejection: no start request was sent.
            result = {"ok": False, "invalid_request": True, "error": f"{type(exc).__name__}: {exc}"}
        else:
            try:
                result = request(self.port, payload)
            except Exception as exc:
                result = {"ok": False, "transport_error": True, "error": f"{type(exc).__name__}: {exc}"}
        self.log.append({"wall_time_s": sent, "request": payload, "response": result})
        return result

    def cancel(self, job_id, reason, cause=None):
        """job-cancel: the service halts every slave of the job and confirms standstill. The result says only
        what is known (R2S2): halt_sent / stopped stay None when delivery is not confirmed; a pending
        reply is polled to the job's final result; `cause` (why the client cancels) is kept in the error."""
        try:
            reply = self.call("job-cancel", job_id=job_id, reason=reason)
        except KeyboardInterrupt as exc:
            reply = {"ok": False, "transport_error": True, "interrupted": True,
                     "error": f"{type(exc).__name__}: {exc}"}
        if reply.get("pending") and "halt_sent" in reply:
            reply = self.settle_cancel(job_id, reply)
        def report(result):
            if reply.get("interrupted"):
                result["interrupted"] = True
                raise Interrupted(result)
            return result
        cause = cause or f"Job interrupted ({reason})"
        if "halt_sent" not in reply and not reply.get("read_only"):
            return report(self.mark({
                "ok": False, "job_id": job_id, "cancelled": None, "cancel_reason": reason,
                "cancel_delivered": None if reply.get("transport_error") else True,
                "halt_sent": None, "stopped": None, "cancel_reply": reply,
                "error": f"{cause}; cancel request did not receive valid confirmation ({reply.get('error') or 'no reply from service'}): "
                         "unknown whether Halt was sent; run stop/stop-all immediately and check with status"}))
        result = dict(reply)
        result.update(ok=False, cancelled=reply.get("cancelled"), cancel_reason=reason, cancel_delivered=True)
        halt, stopped = reply.get("halt_sent"), reply.get("stopped")
        cancel_note = "job cancelled, " if reply.get("cancelled") is True else ""
        if reply.get("read_only"):
            status = "read-only job finished"
        elif "disable_sent" in reply:
            status = (f"cyclic targets withdrawn; disable_sent={reply.get('disable_sent')}, "
                      f"disable_confirmed={reply.get('disable_confirmed')}, stopped={stopped}")
        elif halt is not True:
            status = "cancel request delivered, but Halt transmission was not confirmed: run stop/stop-all immediately and check with status"
        elif reply.get("pending"):
            status = "Halt sent; standstill confirmation did not finish within the wait time: check with job-result / status"
        elif stopped is True:
            status = f"{cancel_note}Halt sent and standstill confirmed"
        elif stopped is False:
            status = f"{cancel_note}Halt sent, but standstill was not confirmed: check with status"
        else:
            status = f"{cancel_note}Halt sent, standstill not checked: check with status"
        if reply.get("error"):
            result["job_error"] = reply["error"]  # the service's own words stay in the result
        result["error"] = f"{cause}; {status}"
        return report(result)

    def settle_cancel(self, job_id, reply):
        """job-cancel answered pending (Halt sent, standstill check still running): poll job-result up to the
        longest standstill timeout plus margin. A failed poll keeps the pending reply (what is known)."""
        payload = {"action": "job-result", "job_id": job_id}
        deadline = time.monotonic() + SYNC_LIMIT + 5
        try:
            while time.monotonic() < deadline:
                result = request(self.port, payload)
                if not result.get("pending"):
                    self.log.append({"wall_time_s": time.time(), "request": payload, "response": result})
                    return result
                time.sleep(0.2)
        except KeyboardInterrupt:
            return {**reply, "interrupted": True}
        except Exception:
            return reply
        return reply

    def halt_slaves(self, fields, reason, action=None):
        """Interrupted while the start request was in flight: no job id yet, so Halt the slaves it names."""
        slaves = [lane["slave"] for lane in fields.get("lanes") or []] or \
                 ([fields["slave"]] if fields.get("slave") is not None else [])
        window = next((fields[k] for k in ("stop_window", "stable_window", "position_window")
                       if fields.get(k) is not None), None)
        speed = fields.get("stop_speed_window")
        if window is None or speed is None:
            window = speed = None  # never block the Halt itself: a window goes out only with its speed threshold
        stops = []
        for number in slaves:
            try:
                stops.append(self.call("disable" if action == "cyclic-run" else "stop", slave=number,
                                       stop_window=window, stop_speed_window=speed))
            except KeyboardInterrupt as exc:
                # Preserve the original interruption after every named axis has
                # had a stop attempt; a second Ctrl+C must not skip later axes.
                stops.append({"ok": False, "slave": number, "halt_sent": None, "stopped": None,
                              "interrupted": True, "error": f"{type(exc).__name__}: {exc}"})
        return stops

    def abort_start(self, fields, reason, cause, action=None):
        """An unacknowledged motion request may already be running on the service."""
        stops = self.halt_slaves(fields, reason, action)
        result = self.mark({
            "ok": False, "cancelled": None, "cancel_reason": reason, "stops": stops,
            **stop_attempt_status(stops),
            "error": f"{cause}; start request may have been accepted; attempted to send stop requests to the involved "
                     "slaves; see stops for send/standstill status and verify with status"})
        if any(stop.get("interrupted") for stop in stops):
            result["interrupted"] = True
            raise Interrupted(result)
        return result

    @staticmethod
    def check_stop_speed(action, fields):
        """R2-1 decision: a standstill window in force (stop_window, or a position job's default stable window)
        needs stop_speed_window (count/s) too, and that threshold must be below |speed|; refused here, before any
        request reaches the service."""
        if fields.get("stop_speed_window") is None:
            if fields.get("stop_window") is not None:
                raise ValueError(f"{STOP_SPEED_REQUIRED}; {NO_HALT_NOTE}" if action in ("stop", "stop-all")
                                 else STOP_SPEED_REQUIRED)
            if action in POSITION_JOBS:
                raise ValueError(f"{STOP_SPEED_REQUIRED}; {STOP_SPEED_DEFAULT_HINT}")
        check_motion_speed_threshold(action, fields)

    def mark(self, result):
        """Results the client builds itself (interrupted start, undelivered cancel) carry the offline marks too."""
        if isinstance(result, dict):
            nested = [s for s in result.get("stops") or [] if isinstance(s, dict)]
            mark_simulated(result, is_virtual(self.interface) or any(s.get("simulated") for s in nested)
                           or bool((result.get("cancel_reply") or {}).get("simulated")))
        return result

    def run_job(self, action, *, after, **fields):
        """Start a job and poll it. `after` is keyword-only without a default: 'stop' or 'preserve' for motion
        jobs, None for the read-only observe. Position jobs and any stop_window need stop_speed_window (count/s).
        Timeout, polling failure or Ctrl+C cancel the job (Halt) first."""
        if action == "cyclic-run":
            fields["after"] = after
            cyclic_settings(fields)
        elif action == "observe":
            if after is not None:
                raise ValueError("observe is a read-only job; after must be None")
        elif after not in ("stop", "preserve"):
            raise ValueError(f"after must be explicitly 'stop' or 'preserve', got {after!r}")
        else:
            fields["after"] = after
            self.check_stop_speed(action, fields)
        job_id = None
        try:
            started = self.call(action, **fields)
            if started.get("transport_error") and action in MOTION_ACTIONS:
                return self.abort_start(fields, "start request failed", started["error"], action)
            if not started.get("ok") or "job_id" not in started:
                return started
            job_id = started["job_id"]
            deadline = time.monotonic() + started.get("max_duration_s", 60) + 15
            payload = {"action": "job-result", "job_id": job_id}
            while time.monotonic() < deadline:
                try:
                    result = request(self.port, payload)
                except Exception as exc:
                    return self.cancel(job_id, "poll failed", f"Job result polling failed ({type(exc).__name__}: {exc})")
                if not result.get("pending"):
                    self.log.append({"wall_time_s": time.time(), "request": payload, "response": result})
                    return result
                time.sleep(0.2)
            return self.cancel(job_id, "client wait timeout", "Job result did not return within the time limit")
        except Interrupted:
            raise  # cancellation already attempted; preserve its evidence without sending twice
        except BaseException as exc:
            reason = "Ctrl+C" if isinstance(exc, KeyboardInterrupt) else f"client exception {type(exc).__name__}"
            if job_id is not None:
                result = self.cancel(job_id, reason, f"Job interrupted ({reason})")
            elif action in MOTION_ACTIONS:
                result = self.abort_start(fields, reason, f"Job interrupted ({reason})", action)
            else:
                result = None
            if isinstance(exc, KeyboardInterrupt) and result is not None:
                raise Interrupted(result) from exc  # still a KeyboardInterrupt; .result tells what was done
            raise

    def status(self, slave=None, expect_count=None):
        return self.call("status", slave=slave, expect_count=expect_count)

    def move_wait(self, slave, target, *, speed, position_window, stable_seconds, timeout, after,
                  stop_speed_window=None, relative=False, **extra):
        """Position job; its standstill window defaults to the stable window, so stop_speed_window (count/s) has
        to be given (no default): without it ValueError before any request."""
        return self.run_job("move-wait", after=after, slave=slave, target=target, relative=relative, speed=speed,
                            position_window=position_window, stable_seconds=stable_seconds, timeout=timeout,
                            stop_speed_window=stop_speed_window, **extra)

    def motion(self, slave, mode, *, after, seconds=None, stop_window=None, stop_speed_window=None, **extra):
        """motion with an explicit end action (R2S3): after='preserve' without seconds starts and returns (the drive
        keeps moving; stop it yourself); with seconds, or after='stop' (needs seconds, stop_window and
        stop_speed_window), the timed job is polled to its end like run_job (Ctrl+C / timeout cancel it with Halt)."""
        return self.run_job("motion", after=after, slave=slave, mode=mode, seconds=seconds, stop_window=stop_window,
                            stop_speed_window=stop_speed_window, **extra)

    def stop(self, slave, stop_window=None, stop_speed_window=None, **extra):
        """Halt. With stop_window the standstill is confirmed and stop_speed_window (count/s) is then required
        (ValueError before any request); without both only the Halt goes out and the result is ok=false."""
        self.check_stop_speed("stop", {"stop_window": stop_window, "stop_speed_window": stop_speed_window})
        return self.call("stop", slave=slave, stop_window=stop_window, stop_speed_window=stop_speed_window, **extra)

    def save_log(self, path, overwrite=False):
        """The call log is evidence: an existing file is refused unless overwrite=True is passed explicitly."""
        path = Path(path)
        path.parent.mkdir(parents=True, exist_ok=True)
        with path.open("w" if overwrite else "x", encoding="utf-8") as file:
            file.write(json.dumps(self.log, ensure_ascii=False, indent=2) + "\n")
        return str(path.resolve())


def make_server(port, requests):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *unused):
            pass

        def do_POST(self):
            try:
                payload = json.loads(self.rfile.read(int(self.headers["Content-Length"])))
                done = threading.Event()
                entry = {"lock": threading.Lock(), "abandoned": False}
                requests.put((payload, done, entry))
                done.wait(REQUEST_WAIT_S)
                with entry["lock"]:
                    if not done.is_set():
                        # Tell the cycle owner nobody waits any more: a motion request that has not run is
                        # dropped, one that is already running is cancelled with Halt (run_loop).
                        entry["abandoned"] = True
                if entry["abandoned"]:
                    response = {"ok": False, "abandoned": True,
                                "error": f"Communication thread did not finish handling this request within {REQUEST_WAIT_S:g} s; "
                                         "request abandoned: motion requests will not execute, started jobs will be cancelled with Halt, "
                                         "while stop/disable requests still run. Check with status"}
                else:
                    response = entry["response"]
                data = json.dumps(response, ensure_ascii=False).encode()
                self.send_response(200)
                self.send_header("Content-Type", "application/json; charset=utf-8")
                self.send_header("Content-Length", str(len(data)))
                self.end_headers()
                self.wfile.write(data)
            except (BrokenPipeError, ConnectionResetError):
                pass

    server = ThreadingHTTPServer(("127.0.0.1", port), Handler)
    server.daemon_threads = True
    return server


def is_abandoned(entry):
    lock = entry.get("lock")
    if lock is None:
        return bool(entry.get("abandoned"))
    with lock:
        return bool(entry.get("abandoned"))


def withdraw_abandoned(runtime, payload, response):
    """The HTTP side gave up while this request ran: cancel what it started (Halt), never leave it moving."""
    action = payload.get("action")
    record = {"action": action, **runtime.stamp(time.perf_counter()), "handled": True, "cancelled_job": None,
              "halted": []}
    job = runtime.jobs.get(response.get("job_id")) if isinstance(response, dict) else None
    if job is not None and not job["done"] and job["type"] != "observe":
        runtime.cancel_jobs([runtime.axes[n - 1] for n in job["slaves"]], "request timed out and abandoned (client stopped waiting)")
        job["error"] = ("Request timed out and abandoned (client stopped waiting); cyclic targets withdrawn" if job["type"] == "cyclic-run"
                        else "Request timed out and abandoned (client stopped waiting); job cancelled and Halted")
        record["cancelled_job"] = job["id"]
    elif action == "motion" and isinstance(response, dict) and response.get("ok"):
        axis = runtime.axes[response["slave"] - 1]
        runtime.cancel_jobs([axis], "request timed out and abandoned (client stopped waiting)")
        axis.halt()
        record["halted"].append(axis.number)
    runtime.abandoned.append(record)


def run_loop(runtime, requests):
    """The cycle owner: one request at a time between cycles; a failed motion request withdraws only what it touched.
    A request the HTTP side already abandoned is dropped unless it only stops / switches off / reads."""
    try:
        while runtime.running:
            runtime.cycle()
            try:
                payload, done, entry = requests.get_nowait()
            except queue.Empty:
                continue
            action = payload.get("action")
            if is_abandoned(entry) and action not in SAFETY_ACTIONS + QUERY_ACTIONS:
                runtime.abandoned.append({"action": action, **runtime.stamp(time.perf_counter()), "handled": False})
                entry["response"] = {"ok": False, "abandoned": True, "error": "Request abandoned (client stopped waiting); not executed"}
                done.set()
                continue
            interrupt = None
            try:
                response = runtime.handle(payload)
            except BaseException as exc:
                for number in sorted(runtime.touched):
                    runtime.abort_motion(number)
                response = getattr(exc, "result", None) or {"ok": False, "error": f"{type(exc).__name__}: {exc}"}
                mark_simulated(response, getattr(runtime, "simulated", False))
                if not isinstance(exc, Exception):
                    interrupt = exc  # Ctrl+C on a foreground serve: answer, then stop the service
            lock = entry.get("lock")
            if lock is not None:
                with lock:
                    if entry.get("abandoned") and action not in SAFETY_ACTIONS + QUERY_ACTIONS:
                        withdraw_abandoned(runtime, payload, response)
                    entry["response"] = response
                    done.set()
            else:
                entry["response"] = response
                done.set()
            if interrupt is not None:
                raise interrupt
    finally:
        runtime.shutdown()


def serve(args):
    require_init_permission(args.interface, getattr(args, "allow_init", False))
    requests = queue.Queue()
    server = make_server(args.port, requests)
    timer = ctypes.windll.winmm if hasattr(ctypes, "windll") else None
    if timer:
        timer.timeBeginPeriod(1)
        ctypes.windll.kernel32.SetPriorityClass(ctypes.windll.kernel32.GetCurrentProcess(), 0x80)
    listening = False
    try:
        with Connection(args.interface, allow_init=getattr(args, "allow_init", False)) as connection:
            runtime = Runtime(connection, args.period_ms, args.sync, getattr(args, "slave", None))
            threading.Thread(target=server.serve_forever, daemon=True).start()
            listening = True
            emit(mark_simulated({"ok": True, "service": "zeroerr-ethercat", "port": args.port,
                                 "initialization_performed": True, "initialization_scope": SERVICE_INIT_SCOPE,
                                 "status": runtime.handle({"action": "status"})},
                                getattr(runtime, "simulated", False)))  # R2S4: top level, not only status
            run_loop(runtime, requests)
    finally:
        if listening:
            # Stop the serve_forever loop first; closing its socket under it printed a half thread traceback.
            # Only when the loop was started: shutdown() waits for a loop that never ran forever.
            server.shutdown()
        server.server_close()
        if timer:
            timer.timeEndPeriod(1)
