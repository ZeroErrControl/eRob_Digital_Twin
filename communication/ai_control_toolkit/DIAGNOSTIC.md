# Discrete PP Handoff Compatibility Candidate & Diagnostics

> **V2.1.0-rc4 (2026-11-04) Update:** Multi-segment jobs no longer use the non-immediate update mode described under "Historical Segment-by-Segment PP Behavior" below (all three 2026-10-29 hardware trials stalled after arrival with `bit12` failing to release). Instead, jobs now use immediate-update handshaking plus per-segment trajectory start confirmation and bounded retriggering — see [CHANGELOG](CHANGELOG.md) and the final section of [canopen/references/communication.md](canopen/references/communication.md). The diagnostic entry points below (`--pp-diagnostics-output`, snapshots) remain fully active; the behavioral section below is preserved as a 2026-10-29 historical record.

Version: `V2.1.0-rc1-pp-discrete`. Fixes reproduced SDO response-handling bugs and adds low-level wire diagnostics; the hardware root cause of the Node 11 return-stroke stall remains under investigation. This package never initiates motion automatically or silently retries failed moves.

## Usage Entry Point

Keep the original command and prepend `--pp-diagnostics-output <unique_absolute_json_path>` before the action subcommand. Disabled by default. Enabling diagnostic capture itself issues zero bus requests and inserts no sleeps. The handoff strategy below is candidate motion-software behavior and is not controlled by the diagnostic toggle. Capturing introduces local execution overhead, so completely zero timing perturbation cannot be claimed.

Diagnostics save automatically when the session closes, or explicitly via `session.save_pp_diagnostics(path)`. Save failures print to `stderr` and store the exception in `session.pp_diagnostics.io_error`; callers must verify the evidence file exists and is readable rather than treating motion completion as proof that diagnostics were saved.

The recorder captures actual `Network.send_message` arguments and `Network.notify` callback bytes directly rather than reconstructing CAN frames from high-level values. TX submission/return does not guarantee drive receipt. Host timestamps, callback timestamps, PP phase labels, consumed SDO frames, and decoded values are all preserved. The host phase at receive time does not guarantee transaction attribution.

## Internal Demands & Read-Only Snapshot

`session.pp_diagnostic_snapshot(label)` explicitly reads the current node's `Controlword`, `Statusword`, `TargetPosition`, `Pos`, `0x6062`, `0x606B`, `SpdActual`, `0x60F4`, `CurrentActual`, `ErrorCode`, `ErrorRegister`, and `ModeDisplay`. Read order and individual timestamps are preserved (not simultaneous sampling). `0x60FC` is absent from the distributed EDS and is explicitly not read. On error, all values already read are saved and subsequent diagnostic reads stop immediately; fault Halt must never be delayed for evidence collection.

Snapshots are never auto-inserted during PP handshakes, and invoking a snapshot inside a handshake is rejected. For continuous process data, explicitly add the needed objects to `--record-sources`; additional reads lower the achieved sampling rate, so rely on actual recorded timestamps rather than nominal frequency.

Standalone API snippet to save a snapshot together with its raw frames (invoke only after authorization and node selection):

```python
import json
from pathlib import Path

snapshot = session.pp_diagnostic_snapshot("after_handshake")
events = session.pp_diagnostics.report()["events"]
first, last = snapshot["first_event_sequence"], snapshot["last_event_sequence"]
evidence = {"snapshot": snapshot,
            "events": [row for row in events if first <= row["sequence"] <= last]}
Path(snapshot_output).write_text(json.dumps(evidence, ensure_ascii=False, indent=2), encoding="utf-8")
```

## Diagnostic Boundaries

- Consumed frames are tracked separately from last-received frames: SDO download-initiate responses require command specifier `0x60` and matching index/subindex; segmented aborts require matching the original transaction object. Errors return immediately without quietly scanning for a convenient reply.
- After a segmented-transfer failure, no trailing segments are sent implicitly; subsequent explicit Stop/Halt commands are exempt from global send blocking.
- Stale frames for the same object carry no request sequence number and cannot be identified with absolute certainty. Completion of the `bit12` handshake does not imply motion occurred or arrival was achieved.
- Only demand position/velocity captured at fault time helps distinguish trajectory generation from execution; post-disable zero demands cannot diagnose the original fault.
- Raw frame capture covers default SDO COB-IDs `0x580..0x67F` and does not prove whole-bus exclusivity. Buffer capacity is `100000` events; on overflow, `complete_history=false` and the dropped-event count are reported.
- Re-running previously failed cases preserves original targets, speeds, arrival/standstill criteria, non-target axis guards, and failure cleanup — never silently adding delays, blind retries, or relaxed tolerances.

## Historical Segment-by-Segment PP Behavior (2026-10-29 Candidate)

Following vendor CANopen/EtherCAT Manual V1.10 §5.6.2, multi-segment motion explicitly used non-immediate update: `0x0F → write & readback new target → 0x1F → ACK high → clear bit4 to 0x0F`. Because ACK low may not occur until positioning completes for the active segment, the software waited within the regular motion poll loop instead of blocking on a fixed 3 s synchronous ACK-release wait.

Original arrival criteria (actual position, velocity, and stability duration) continued evaluating on every poll cycle; advancement to the next segment required both ACK low and actual arrival. The original segment deadline started at `0x1F` submission without resetting, extending startup budgets, resending targets, inserting fixed sleeps, or disable/re-enable cycling. Low-level `pp_setpoint` defaults and on-the-fly target updates retained immediate-update semantics.

Per-axis ACK transactions were independent. Halt, disable, close, a new command on the same axis, timeout, or polling error invalidated the active transaction; group stops invalidated all target axes first. Before clearing `bit4`, actual `Controlword` and `Statusword` were verified, refusing bit clearing on Halt, disable, or cancellation. Subsequent ACK polling was strictly read-only without rewriting the controlword.

An earlier trial path that waited for `0x6062` to advance before clearing `bit4` was removed from this candidate because new M04 evidence showed zero demand progression even while holding `bit4` continuously high. Although non-immediate update had a protocol basis in the manual, its real-joint compatibility remained unverified pending controlled live testing and could not be claimed as a fix.

Inherits the diagnostic package's boundaries for late same-object SDO replies, output overwrite protection, and external cancellation of segmented transfers. Operators do not need to supply low-level flags or repeat troubleshooting steps manually.
