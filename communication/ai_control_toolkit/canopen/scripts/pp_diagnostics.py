"""Opt-in, bounded PP/SDO evidence capture. No motion policy or transport retries.

TX is the exact payload passed to Network.send_message, not proof of receipt on
the wire. RX is the exact payload delivered to Network.notify. Phase/transaction
labels describe host context only: a late reply can belong to an earlier request.
"""
from collections import deque
from contextlib import contextmanager
from functools import wraps
import json
from pathlib import Path
import threading
import time

import canopen


def timestamp():
    return {"monotonic_s": time.perf_counter(), "wall_time_s": time.time()}


class Recorder:
    def __init__(self, output, capacity=100000):
        if capacity < 1:
            raise ValueError("diagnostic capacity must be positive")
        self.output, self.capacity = str(output), capacity
        self.events = deque(maxlen=capacity)
        self.lock = threading.RLock()
        self.sequence = 0
        self.phase = "outside_pp"
        self.pp_id = 0
        self.snapshot_id = 0
        self.io_error = None

    def event(self, kind, **data):
        with self.lock:
            self.sequence += 1
            event = dict(sequence=self.sequence, kind=kind, pp_id=self.pp_id,
                         phase=self.phase, at=timestamp(), **data)
            self.events.append(event)
            return self.sequence

    def mark(self, phase, **data):
        with self.lock:
            self.phase = phase
            return self.event("phase", **data)

    def report(self):
        with self.lock:
            return {"version": "V2.1.0-rc1-pp-discrete", "purpose": "evidence_only",
                    "capacity": self.capacity, "total_events": self.sequence,
                    "dropped_oldest_events": max(0, self.sequence - self.capacity),
                    "complete_history": self.sequence <= self.capacity,
                    "io_error": self.io_error,
                    "limits": ["TX API acceptance is not wire acknowledgement",
                               "RX host context is not proof of transaction ownership",
                               "same-object delayed replies have no sequence number",
                               "SDO snapshots are sequential, not simultaneous",
                               "capture covers default SDO COB-IDs 0x580..0x67F"],
                    "events": list(self.events)}

    def save(self, path=None):
        target = Path(path or self.output)
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_text(json.dumps(self.report(), ensure_ascii=False, indent=2) + "\n",
                          encoding="utf-8")
        return str(target)


class DiagnosticNetwork(canopen.Network):
    def __init__(self, recorder, *args, **kwargs):
        self.recorder = recorder
        super().__init__(*args, **kwargs)

    def send_message(self, can_id, data, remote=False):
        capture = 0x580 <= can_id <= 0x67F
        sequence = None
        if capture:
            sequence = self.recorder.event("tx_attempt", can_id=can_id,
                                           hex=bytes(data).hex(), length=len(data), remote=remote)
        try:
            result = super().send_message(can_id, data, remote)
        except BaseException as exc:
            if capture:
                self.recorder.event("tx_failed_or_unknown", request_sequence=sequence,
                                    error=f"{type(exc).__name__}: {exc}")
            raise
        if capture:
            self.recorder.event("tx_api_returned", request_sequence=sequence)
        return result

    def notify(self, can_id, data, timestamp):
        if 0x580 <= can_id <= 0x67F:
            self.recorder.event("rx", can_id=can_id, hex=bytes(data).hex(), length=len(data),
                                transport_timestamp=timestamp)
        return super().notify(can_id, data, timestamp)


def mark(session, phase, **data):
    recorder = getattr(session, "pp_diagnostics", None)
    if recorder is not None:
        recorder.mark(phase, **data)


def trace_pp(method):
    @wraps(method)
    def wrapped(session, target, *args, **kwargs):
        recorder = getattr(session, "pp_diagnostics", None)
        if recorder is None:
            return method(session, target, *args, **kwargs)
        previous = recorder.phase
        recorder.pp_id += 1
        recorder.mark("pp_start", can_id=session.node.id, target=target)
        try:
            result = method(session, target, *args, **kwargs)
        except BaseException as exc:
            recorder.event("pp_failed", error=f"{type(exc).__name__}: {exc}")
            raise
        else:
            recorder.event("pp_ack_pending" if result.get("ack_pending") else
                           "pp_handshake_complete", arrival_confirmed=False,
                           handshake_complete=result["handshake_complete"])
            return result
        finally:
            recorder.phase = previous
    return wrapped


SNAPSHOT_REFS = ("Controlword", "Statusword", "TargetPosition", "Pos", "0x6062:0",
                 "0x606B:0", "SpdActual", "0x60F4:0", "CurrentActual",
                 "ErrorCode", "ErrorRegister", "ModeDisplay")


def snapshot(session, label):
    """Explicit opt-in reads only. Never called automatically by pp_setpoint.

    Not supported during a handshake, and never reads the absent 0x60FC object.
    Stop on the first read failure; don't delay a caller's safety closeout by
    attempting more diagnostic reads after a transport failure.
    """
    recorder = getattr(session, "pp_diagnostics", None)
    if recorder is None:
        raise ValueError("enable --pp-diagnostics-output before taking a diagnostic snapshot")
    if recorder.phase.startswith("pp_"):
        raise ValueError("do not insert diagnostic reads inside the PP handshake")
    previous = recorder.phase
    recorder.snapshot_id += 1
    result = {"snapshot_id": recorder.snapshot_id, "label": label,
              "can_id": session.node.id, "started": timestamp(), "samples": [],
              "unsupported": [{"object": "0x60FC:0", "reason": "absent_from_bundled_EDS",
                               "read_attempted": False}], "simultaneous": False}
    recorder.mark("snapshot", snapshot_id=recorder.snapshot_id, label=label)
    result["first_event_sequence"] = recorder.sequence
    try:
        for ref in SNAPSHOT_REFS:
            row = {"ref": ref, "started": timestamp(), "first_event_sequence": recorder.sequence + 1}
            result["samples"].append(row)
            try:
                row["value"] = session.read(ref)
            except (Exception, KeyboardInterrupt) as exc:
                row.update(error=f"{type(exc).__name__}: {exc}", finished=timestamp(),
                           last_event_sequence=recorder.sequence)
                result["complete"] = False
                recorder.event("snapshot_failed", snapshot_id=recorder.snapshot_id, row=row)
                if isinstance(exc, KeyboardInterrupt):
                    raise
                break
            row.update(finished=timestamp(), last_event_sequence=recorder.sequence)
        else:
            result["complete"] = True
        return result
    finally:
        result.update(finished=timestamp(), last_event_sequence=recorder.sequence)
        recorder.event("snapshot_result", snapshot=result)
        recorder.phase = previous
