# CANopen Communication Reference

## Fault & Alarm Checks During Motion

Motion preparation, pre-dispatch checks before every segment target, and runtime polling all read `Statusword`, `ErrorCode`, and `ErrorRegister`. If the statusword fault bit is set, `ErrorCode` is non-zero, `ErrorRegister` is non-zero, or any read fails, no further motion targets are issued; failures during active motion enter the existing Halt and standstill confirmation path. `0x1001=0x11` contains both generic error and communication error bits — even if `0x603F=0`, it must not be treated as error-free. The toolkit never automatically clears error codes, resets faults, or clears error history.

Halt, standstill confirmation, and disable may still be attempted while an alarm is present. SDO polling is not hard real-time safety protection: detection incurs polling and timeout latency, and stop commands cannot be guaranteed delivered if communication is lost. Results report Halt sent and standstill confirmed separately; if unknown, they remain unknown. Alarms occurring during stationary rest periods are intercepted before the next segment target, with no claim of instantaneous detection during rest.

## Common Public Objects

| Object | Alias | Units / Purpose |
|---|---|---|
| `0x1018:1` / `:2` / `:3` | `VendorId` / `ProductCode` / `RevisionNumber` | Device identity |
| `0x6040` / `0x6041` | `Controlword` / `Statusword` | CiA402 controlword and statusword |
| `0x603F` | `ErrorCode` | Drive fault code |
| `0x6060` / `0x6061` | `OperationMode` / `ModeDisplay` | PP=1, PV=3, PT=4 |
| `0x6064` / `0x606C` | `Pos` / `SpdActual` | Output-side position (`count`), velocity (`count/s`) |
| `0x607A` / `0x60FF` | `TargetPosition` / `Speed` | Target position, target velocity |
| `0x6081` / `0x6083` / `0x6084` | `ProfileVelocity` / `Accel` / `Decel` | `count/s`, `count/s²`, `count/s²` |
| `0x6071` / `0x6077` / `0x6078` | `TargetTorque` / `TorqueActual` / `CurrentActual` | Thousandths of rated current (0.1%) |
| `0x6075` | `RatedCurrent` | Rated current (`mA`) |
| `0x6079` | `VBus` | DC bus voltage (`mV`) |
| `0x2240` / `0x2241` | `MotorEncPos` / `DualEncoderDifference` | Motor encoder position / dual-encoder difference |
| `0x1010:1` | `StoreParameters` | Write ASCII `save`; manual defines status 1=in progress, 2=completed |

The public EDS does not list `0x1008`/`0x1009`/`0x100A`, but 70F hardware units actually return these strings. `identity`/`identity-state` attempt bounded standard SDO uploads (maximum 128 bytes, 19 segments) with segmented transfer support; unsupported, timeout, and format anomalies are recorded separately. Timeouts never trigger resends, error clearing, or firmware upgrades. `0x1018:4` is not yet included in this release's public identity interface. Object types, access permissions, bit lengths, and PDO attributes originate from the official EDS; query them with `dictionary` or `objects.json`. See [Units Reference](../../references/units.md) for units and counts per revolution.

## Messaging & Motion

- Standard 11-bit CAN frames; SDO request `0x600+Node ID`, response `0x580+Node ID`. Device discovery reads `0x1018:1` and never sends NMT Reset. Each transaction addresses only the specified Node ID.
- CiA402 enable sequence: after disabling, set operation mode and zero targets, then enable via `0x0006`, `0x0007`, `0x000F`; keep > 300 ms between enable/disable transitions, and wait at least 500 ms after a fresh enable before sending motion targets (communication manual pp. 41–42).
- PP follows manual V1.10 §5.6.1 handshake: wait for `0x6041` bit12=0 before raising bit4, wait for bit12=1, then release bit4. Relative motion computes an absolute target on the host by adding the displacement to the current position (the manual states bit6 relative motion is unsupported). PV/PT use the drive's built-in profiles.
- Halt (`0x6040` bit8) decelerates according to `0x605D` halt option code; the manual default 1 stops along the deceleration ramp while remaining enabled. Clearing Halt resumes the previous target, so when an axis is in Halt and the old target lies outside the position window from the current position, jobs reject motion (`stale_target`) — run `disable` first.
- Standstill confirmation: after Halt, continuously read `SpdActual` and `Pos`; `stopped: true` is reported only when `|SpdActual| <= --stop-speed-tolerance` and position span `<= --stop-position-tolerance` continuously for `--stop-stable-seconds` within `--stop-timeout`. Every sample during the hold interval must satisfy both thresholds; any single exceedance of velocity or position span restarts the hold timer. Defaults (`5 s`, `0.2 s`, `10 count/s`, `2 count`) are toolkit policy rather than device parameters; pass test-plan values explicitly. For a plan specifying "observe up to 5 s; continuous 1 s with velocity ≤ 0.2°/s and position change ≤ 0.2°", converting at 524288 counts/rev (`units --counts-per-rev 524288 --deg-per-s 0.2 --window-deg 0.2`) yields `--stop-timeout 5 --stop-stable-seconds 1 --stop-speed-tolerance 291 --stop-position-tolerance 291`.
- Each CLI command opens an independent connection and disconnects upon exit (without disabling or sending NMT); reconnecting neither enables drives nor replays previous commands.
- GCAN-212 is read-only by default — see [GCAN-212 Setup Guide](../../references/gcan212.md); pass `--gcan-allow-control` per command to permit control operations.

## Commands & Examples

Prefix: `python scripts/zeroerr.py canopen --interface ecan --channel 0` (replace with full prefix when running). Root arguments such as `--can-id`, `--can-ids`, `--gcan-allow-control`, and `--timeout` (SDO timeout, default `0.5 s`) go before the subcommand. Example counts assume S/M models with 524288 counts/rev (3° = 4369, 2°/s = 2913, 0.5° = 728, 0.2° = 291).

| Command | Purpose |
|---|---|
| `dictionary`, `adapters` | Query public object dictionary; list adapter candidates (no hardware connection) |
| `gateway-probe`, `identity-state` | GCAN-212 specific: listen only for gateway status notifications; read identity and state item by item |
| `discover` | Scan Node IDs (reads `0x1018:1`) |
| `state read/write` | Read/write public objects; writes return pre-write value and readback value |
| `monitor` | Read-only periodic polling for single or multiple nodes |
| `identity` | Multi-node identification and mapping table (M01) |
| `motion position/velocity/current` | Timed motion for `--seconds`, then finalize via `--after`; supports simultaneous capture |
| `move-wait`, `sequence` | PP arrival wait; multi-point sequence (J03/J09/J10) |
| `velocity-run` | Segmented velocity execution (J04) |
| `axis-move`, `queue`, `multi-move` | Move one axis while monitoring others (M02), sequential per-axis moves (M03), multi-axis moves in one job (M05) |
| `stop`, `stop-all`, `disable`, `disable-all` | Issue Halt and confirm standstill; disable drives |
| `fault-reset` | Bit7 fault reset with optional read-only observation |
| `param-roundtrip` | Disabled-state parameter write/readback/restore roundtrip (J07) without saving |
| `pdo-config`, `capture`, `save` | Configure TxPDO; capture data; explicitly save parameters |

Complete runnable examples:

```text
python scripts/zeroerr.py canopen dictionary Pos
python scripts/zeroerr.py canopen adapters
python scripts/zeroerr.py canopen --interface gcan212 --channel 169.254.212.10:4001 gateway-probe
python scripts/zeroerr.py canopen --interface gcan212 --channel 169.254.212.10:4001 --can-id 1 identity-state
python scripts/zeroerr.py canopen --interface ecan --channel 0 discover
python scripts/zeroerr.py canopen --interface ecan --channel 0 --can-id 1 state read ProductCode Statusword ErrorCode Pos SpdActual
python scripts/zeroerr.py canopen --interface ecan --channel 0 --can-id 1 state write Accel=2913 Decel=2913
python scripts/zeroerr.py canopen --interface ecan --channel 0 --can-ids 1,2 monitor --seconds 10 --interval-ms 100 --sources Statusword,ErrorCode,Pos,SpdActual --output out/monitor.csv
python scripts/zeroerr.py canopen --interface ecan --channel 0 --can-ids 1,2,3 identity --expect-count 3 --labels 1=J1,2=J2,3=J3 --observe-seconds 10
python scripts/zeroerr.py canopen --interface ecan --channel 0 --can-id 1 motion position --target 4369 --relative --speed 2913 --accel 2913 --decel 2913 --seconds 1 --after stop
python scripts/zeroerr.py canopen --interface ecan --channel 0 --can-id 1 motion velocity --speed 2913 --accel 2913 --decel 2913 --seconds 2 --position-guard 8738 --mean-window-start 1.5 --mean-window-end 2 --after stop
python scripts/zeroerr.py canopen --interface ecan --channel 0 --can-id 1 motion current --ma 100 --seconds 1 --after stop
python scripts/zeroerr.py canopen --interface ecan --channel 0 --can-id 1 move-wait --target 4369 --relative --speed 2913 --accel 2913 --decel 2913 --position-window 728 --stable-seconds 1 --stable-tolerance 291 --wait-timeout 10 --after stop --output out/move.json
python scripts/zeroerr.py canopen --interface ecan --channel 0 --can-id 1 sequence --point q0+4369::1 --point q0-4369::1 --point q0::1 --rounds 3 --speed 2913 --accel 2913 --decel 2913 --position-window 728 --stable-seconds 1 --stable-tolerance 291 --wait-timeout 10 --after stop --output out/seq.json
python scripts/zeroerr.py canopen --interface ecan --channel 0 --can-id 1 velocity-run --speed 2913 --accel 2913 --decel 2913 --run-seconds 2 --rest-seconds 1 --reverse --rounds 2 --position-guard 8738 --mean-window-start 1.5 --mean-window-end 2 --after stop --output out/vel.json
python scripts/zeroerr.py canopen --interface ecan --channel 0 --can-ids 1,2,3 axis-move --axis 2 --point q0+4369 --point q0 --rounds 2 --other-tolerance 291 --speed 2913 --accel 2913 --decel 2913 --position-window 728 --stable-seconds 1 --wait-timeout 10 --after stop
python scripts/zeroerr.py canopen --interface ecan --channel 0 --can-ids 1,2,3 queue --point q0+4369 --point q0 --rounds 3 --speed 2913 --accel 2913 --decel 2913 --position-window 728 --stable-seconds 1 --wait-timeout 10 --after stop --record-sources Pos,SpdActual,CurrentActual,Statusword --record-interval-ms 100 --record-output out/queue.csv
python scripts/zeroerr.py canopen --interface ecan --channel 0 --can-ids 1,2 multi-move --plan 1=q0+4369,q0 --plan 2=q0-4369,q0 --rounds 2 --total-timeout 45 --speed 2913 --accel 2913 --decel 2913 --position-window 728 --stable-seconds 1 --wait-timeout 10 --after stop
python scripts/zeroerr.py canopen --interface ecan --channel 0 --can-id 1 stop --stop-timeout 5 --stop-speed-tolerance 291 --stop-position-tolerance 291 --stop-stable-seconds 1
python scripts/zeroerr.py canopen --interface ecan --channel 0 --can-ids 1,2,3 stop-all
python scripts/zeroerr.py canopen --interface ecan --channel 0 --can-id 1 disable
python scripts/zeroerr.py canopen --interface ecan --channel 0 --can-ids 1,2,3 disable-all
python scripts/zeroerr.py canopen --interface ecan --channel 0 --can-id 1 fault-reset --reset-timeout 3 --observe-seconds 5
python scripts/zeroerr.py canopen --interface ecan --channel 0 --can-id 1 param-roundtrip --object ProfileVelocity --value 2913
python scripts/zeroerr.py canopen --interface ecan --channel 0 --can-id 1 pdo-config --sources Pos,SpdActual,CurrentActual,Statusword --interval-ms 10
python scripts/zeroerr.py canopen --interface ecan --channel 0 --can-id 1 capture --seconds 10 --method sdo --interval-ms 100 --sources Pos,SpdActual,CurrentActual,Statusword --after stop --output out/capture.csv
python scripts/zeroerr.py canopen --interface ecan --channel 0 --can-id 1 save
```

Key notes:
- Point syntax `target[:abs|rel|q0][:dwell_s]`: `q0`, `q0+N`, and `N:q0` are absolute targets relative to the job start position; `N:rel` is relative to the current segment start; prefix negative values with `=`, e.g., `--point=-4369:rel`. `queue`/`multi-move` accept `--point` (identical across axes) or `--plan node=pt,pt` (per axis).
- Arrival criteria: `|Pos − target| <= --position-window`, followed by continuous `--stable-seconds` with position span `<= --stable-tolerance` (defaults to the position window) AND every sample during that hold having `|SpdActual| <= --stop-speed-tolerance` (the same velocity threshold used for standstill confirmation; default `10 count/s` is toolkit policy, adding one `SpdActual` read per polling cycle during motion segments). `criteria.speed_tolerance_count_s` and `segments[].max_abs_speed_in_hold` report the threshold used and the measured maximum. Per-segment timeout is `--wait-timeout`; an optional job-wide cap is `--total-timeout`.
- Velocity threshold must be significantly smaller than motion speed: in position jobs (including `axis-move`), `velocity-run`, and `motion velocity/position --after stop`, if `--stop-speed-tolerance` (including the default `10 count/s`) `>= |motion_speed|`, the command is rejected before opening the adapter (the public `move_to` API likewise raises `ValueError`), reporting that a speed threshold not smaller than the motion speed invalidates standstill determination (skipped if speed is 0). The tool strictly blocks `>=`, but thresholds close to motion speed are also ineffective; follow test plans (e.g., motion speed 2913 count/s, threshold 291 count/s).
- `--after` is mandatory. On any segment timeout, fault, loss of enable, communication exception, or Ctrl+C during a job: Halt is issued to all axes in the job (failed axis last) and standstill is confirmed per axis; pressing Ctrl+C on the CLI outputs the result JSON and exits with code 1; every polling cycle checks all axes in the job (including completed and queued axes). In `axis-move`, if a non-target axis exceeds `--other-tolerance`, only the moving axis is Halted — zero commands are sent to non-target axes.
- `velocity-run`: `t0` is the timestamp when the velocity command is actually issued; Halt is sent when `--run-seconds` elapses; stationary rest `--rest-seconds` starts after standstill confirmation completes (no rest after the final segment); with `--after preserve`, Halt is skipped at the end of the final segment and the position guard ceases when the job ends.
- `param-roundtrip`: requires the drive to be disabled; rejects control/motion target objects and communication parameter regions; on any failure or Ctrl+C, makes best-effort restoration of the original value (`cancelled`, `restored`, `restored_readback`) and never writes `0x1010`.
- `fault-reset`: resets only; `ok` is true iff the fault bit clears within `--reset-timeout`; if the drive becomes enabled during `--observe-seconds`, `ok: false`.
- `--record-*`: recording spans the entire job — the motion phase plus the Halt and standstill-confirmation phases after normal completion or failure, until the job returns (documented in `recording.coverage`). Read failures during the stop phase only append the node to `recording.lost_nodes` (tagged with `recording_phase`), and bus errors are recorded in `recording.stop_phase_error`; neither interrupts Halt or standstill confirmation.
- Whenever `stopped` is not true, the result includes an explicit `error` message using consistent phrasing across `motion`/`capture --after stop`, `stop`, `stop-all`, and jobs (indicating either that Halt was sent to node N but standstill was not confirmed within X s, or that Halt was not delivered to node N along with the cause); if the job already had an error, this message is appended. If Halt delivery fails during `stop`, it outputs `halt_sent: false`, `stopped: false`, and `halt_error` rather than solely raising a raw exception.
- `--output` and `--record-output` reject existing file paths (no silent overwrite).

Main JSON fields (`halt_sent` / `stopped` live under `stop`, not at the top level — whereas EtherCAT places them at the top level; when `--after preserve` succeeds there is no `stop` block, inspect `final_state`): position jobs return `criteria`, `profile` (readback of `ProfileVelocity`/`Accel`/`Decel`), `q0`, `segments[]` (`target`, `setpoint_sent`/`setpoint_acknowledged`, `arrival_s`, `error_at_arrival`, `result`), `completed_rounds`, `max_abs_position_error`, `total_elapsed_s`, `stop.halt_sent`/`stop.stopped`/`stop.axes[]`, `failure{kind, can_id}`, `cancelled`, `commands_by_node`, `recording.channels[]` (actual rate, max gap), `recording.coverage`, and `error` (when standstill is unconfirmed or Halt undelivered); `axis-move` adds `other_axes[]`; `multi-move` adds `timing[]` and `sync_note` (not synchronized interpolation); `velocity-run` includes per-segment `halt_to_standstill_s` and `standstill_rest_s`; `monitor` includes `start_snapshot`/`end_snapshot`, `summary[]`, `node_errors`, and `commands_sent` (expected 0); `identity` includes `identified_count`, `unresponsive_ids`, and `mapping`. Offline simulation adds top-level `simulated` and `simulation_note`.

## Python Public API (J12)

`canopen/scripts/motion_jobs.py`:
- `connect(interface, channel, can_id, **root_kwargs)`: establishes communication only.
- `read_state(s, can_id)`: read-only snapshot.
- `move_to(s, can_id, target, *, speed, position_window, stable_seconds, wait_timeout, after, relative=False, ...)`: `after` has no default value.
- `stop_axes(s, [ids])`: issues Halt and confirms standstill.
- `save_log(s, path, overwrite=False)`: saves all call records; rejects existing paths by default.
- `s.close()`: disconnects.

Full example: `examples/j12_canopen_client.py`.

Ctrl+C handling: the public API always issues Halt and confirms standstill before propagating the interrupt to the caller, preventing user loops from dispatching a subsequent segment.
- `move_to`: Halts the node, runs standstill confirmation, writes the complete result (`cancelled`, `stop.halt_sent`, `stop.stopped`) into the call log, then raises `motion_jobs.Interrupted` (a subclass of `KeyboardInterrupt` whose `.result` holds the full result dict).
- `stop_axes`: Ctrl+C never skips Halt for any node (an interrupted node receives a follow-up Halt); incomplete standstill confirmations are marked `confirm_interrupted` and `stopped: false` (never reported as stopped), and `Interrupted` is raised once cleanup finishes.
- `read_state`: read-only; Ctrl+C propagates directly to the caller.
- CLI behavior is unchanged: prints result JSON and exits with code 1.

## Data Capture

Four TxPDOs are configured via `0x1800–0x1803` and `0x1A00–0x1A03`, 64 bits per frame. `pdo-config` maps fields while disabled and in NMT Pre-operational, sets the asynchronous event period, and transitions to Operational; it modifies RAM only and never auto-saves.

Transmission type 255 can be triggered by data changes, so Event Timer alone does not cap the maximum transmit rate. For period `P` ms, the toolkit writes both `Event Timer = P` and `Inhibit Time = 10P` (in 100 μs units); default `P = 10`. Motion capture reads the mapping and subscribes while in Pre-operational before entering Operational and starting motion. PDO mapping entries are written by explicit slots: disable PDO, set mapping count to 0, write entries, write back count, enable PDO.

`capture --method pdo` reads existing mappings and subscribes without reconfiguring a running node; `--method sdo` polls via SDO, recording per-channel timestamps and read durations without claiming simultaneity. `monitor` and job `--record-*` perform per-node SDO polling paced by `time.perf_counter` (job recording continues through Halt and standstill confirmation); `capture` and `motion` sampling likewise use fixed `time.perf_counter` cadence, skipping overdue ticks rather than issuing catch-up bursts. Actual rates over GCAN-212 TCP have not been hardware-benchmarked; rely on the actual frequency and max gap reported in the result.

## Capture Outputs & Error Context

Per-field CSVs preserve raw object values, timestamps, and read durations; `.frames.csv` rows align with received PDO frames or SDO poll groups, leaving cross-PDO fields blank. Current equivalents for `0x6077`/`0x6078` are computed as `raw × RatedCurrent / 1000` in `mA` (not load-side `Nm`). `.meta.json` contains rated current, requested scenario, initial and final states, actual duration, per-channel coverage, frequency, and gaps. Interrupted or incomplete captures keep a `.partial` filename suffix; data completeness and physical stop status are reported separately.

Errors include `stage`, `can_id`, `object`, `operation`, and `current_state` (with `age_s`). Discovery reports the scanned range, unresponsive nodes, and anomalous nodes.

## Offline Simulation

`--interface virtual --channel <spec>`: supports `empty`, `1,2,3`, followed after a semicolon by options such as `lost=2[@sec]`, `lost=2@1-6` (recoverable), `fault=1:0x2310[:persist]`, `trip=1:0x2310@sec` (elapsed time in Operation Enabled), `pos=1:1000`, `vendor=2:0x12345678`, `stall=2@3` (acknowledges the 3rd accepted setpoint without starting trajectory, to test start confirmation and retrigger), and `share=<name>` (within the same process only). Full syntax is documented in the `canopen/scripts/virtual_drive.py` docstring. Results include `simulated: true`, `ProductCode=0x56495254` (`"VIRT"`), and simulated measurements; EDS default acceleration/deceleration is `200 count/s²`, so pass `--accel`/`--decel` during rehearsals. Each CLI invocation is a fresh process starting from power-on without shared state across commands: inspect each command's own JSON output rather than issuing a follow-up `state read` (noted in `simulation_note`).

## Troubleshooting & Scenario Extensions

For unresponsive nodes, first check adapter drivers, bus bitrate, termination resistors, Node IDs, and module power. SDO abort codes represent protocol object-access errors, whereas `0x603F` represents drive faults — interpret them separately. `0x730F` (decimal 29455) corresponds to load-encoder multi-turn battery low voltage; handle the battery and encoder alarm according to the manual.

`0x7314` (decimal 29460) records detection of a reconnected multi-turn counter battery. Possible causes listed in the CANopen/EtherCAT User Manual v1.10 §7.2.16 include replacing the battery without resetting the load-side encoder or a loose connector; this code alone does not prove the battery is currently disconnected, depleted, or that firmware is damaged. Per User Manual V3.44 §9.4 and Chapter 10, resolution involves resetting the load-side encoder and re-verifying device zero. Read-only tasks must report this alarm without automatic reset; subsequent handling requires confirming site conditions and reset authorization. This toolkit refuses motion preparation whenever `ErrorCode` is non-zero; this software safeguard does not imply verified proof that hardware rejects enabling under all conditions.

Official manual titles and download links are listed in [SOURCES.md](../../SOURCES.md). When designing new scenarios, first define operation mode, target units, and capture channels; consult the official EDS and manuals whenever introducing additional objects.

## V2.0.1 Job Finalization

Under normal `--after preserve`, targets and enable state are preserved. If any node fails during the final state read, or if the final recording callback or file close raises an exception / Ctrl+C, the job sets `ok=false`, retains the original error, and attempts Halt across all involved nodes. `final_state` may contain partial pre-failure readings and must not be treated as post-Halt state; inspect `stop` for standstill evidence. `halt_sent` and `stopped` separately indicate command delivery vs. feedback confirmation; stopping cannot be guaranteed when communication fails. If finalization triggers an additional stop, previous stop records are preserved in `earlier_stop_attempts` and never flip the job to success.

## Optional Identity Information

Each `nodes` entry adds `device_name`, `hardware_version`, `firmware_version`, `optional_identity_reads`, `optional_identity_complete`, and `firmware_details`. Values appear only when successfully read; existing `ok`/`identified` flags still denote standard node identity/state read success and do not imply full model decoding or completeness of all optional fields. Full model strings are never synthesized from `ProductCode`, EDS defaults, or historical labels. Firmware date decoding follows eRob User Manual V3.44 Fig. 19-1; the support threshold for the vendor `0x0232` model field is documented in eRunner Ver1.7 p. 50 (`X5061715X`). Standard `identity` without `--full-identity` transmits no vendor frames; `inspect --single-joint` uses the verified legacy `0x0201` path when a single joint is confirmed (see [legacy_identity.md](legacy_identity.md)). Do not apply the newer `0x0232` firmware threshold to the legacy path.

## V2.1.0-rc1 Full Identity, PP, and Temporary PDO

`identity` adds `--full-identity`, `--isolated-low-id-bus`, and `--output`, preserving backward compatibility for standard identity reads. `capture-many` and single-axis `--temporary-pdo` perform actual backup, apply, stop/disable, and restore-with-readback; see [Full Identity & Temporary PDO](full_identity_and_pdo.md) for detailed status keys and restoration contracts.

PP asserts bit5 prior to raising bit4, issuing `0x002F → 0x003F → 0x002F` and waiting for `Statusword` bit12 low → high → low. Before each write, `Controlword`, `Statusword`, `TargetPosition`, and `Pos` are read; clearing Halt is blocked only when in Halt with an old target outside the caller's position window. `bit10 == 0` alone does not prohibit normal active target updates; handshake completion does not guarantee motion or arrival. Multi-axis Halt commands and exceptions are attributed per node.

Starting in V2.1.0-rc4 (2026-11-04), multi-segment position jobs (`move-wait`, `sequence`, `axis-move`, `queue`, `multi-move`, Python `move_to`) exclusively use the immediate-update handshake above and verify trajectory start on every segment: after setpoint acknowledgement, a segment is considered started once internal demand position `0x6062` moves from its pre-send value toward the target OR actual `Pos` advances toward the target by more than `max(stable_tolerance, 20 count)`. If not started within 1 s, the same absolute target is retriggered up to 2 times, only when at least 1 s remains before the original segment deadline and the axis is still outside the arrival window. Before retriggering, `Controlword` is read; if the axis is in Halt or no longer commanded to run, no retrigger or write occurs (classified as `halted`/`control_changed`). `pp_setpoint(..., deadline=)` ensures a retrigger's bit4 rising edge never occurs past the original segment deadline. Retriggers never extend the failure deadline: segments still fail on the original timeout, recording `pp_not_started` if never started; if the retrigger handshake itself fails, the segment immediately fails as `pp_not_started` (with `resend_error`); on failure, all axes are Halted without disabling or re-running completed segments. Start confirmation is skipped when segment displacement does not exceed the arrival window; if the device rejects reading `0x6062`, only actual position is used (healthy joints at very low acceleration may see one extra retrigger). Each segment result includes `start_check` and `pp_retriggers`, job results include `pp_retriggers_total`, and multi-axis timing tables annotate rows with retriggers. This host-side compatibility measure addresses the 2026-10-29 hardware observation (setpoint acknowledged while `0x6062` stayed at the previous target and the joint did not move; under non-immediate update, bit12 failed to release after arrival); the return-stroke root cause remains under investigation, and hardware verification is tracked separately. Low-level `pp_setpoint(immediate=False)` and `poll_pp_handoff` remain for diagnostic comparison only and are no longer used by jobs.
