# ZeroErr EtherCAT Communication Reference

For the `cyclic-run` finite-sample entry (CSP8 / CSV9 / CST10, `after=disable`, independent stop reporting) added on 2026-10-30, see [Cyclic Sample Entry](cyclic.md). Existing PP / PV / PT commands below remain unchanged.

## Initialization & Read Boundaries (V2.0.1)

Creating a new `Connection` on a real NIC calls `config_init`, enumerating the entire daisy chain, configuring station addresses, and changing AL communication state. Standalone `discover`, `state read/write`, and `param-roundtrip` (when no service is running) all take this path and require prior operator authorization to initialize the entire chain on that NIC, passed via `--allow-init` before the subcommand. `--slave` does not restrict the initialization scope.

`connect`/`serve` additionally write PDO/Sync configuration, request OP, and cyclically transmit Controlword `0`, Mode `3`, zero velocity, and zero torque; they neither enable drives nor restore prior targets, but they are not pure read operations. Queries against an already running service do not re-initialize, and the service's existing cyclic output continues uninterrupted. Low-level Python `Connection(interface, allow_init=True)` likewise requires explicit authorization; `Client` never instantiates a master. Offline `virtual:...` interfaces have zero physical side effects.

## Optional CAN Identity Read

Generic names returned by standard CoE are not full joint model strings. This entry is intended for scenarios with a confirmed single unique joint whose EtherCAT and CAN cables are both connected to that same joint. By default it uses the Windows ECanVCI adapter (device index 0, selected channel, 1 Mbps); GCAN-212 is also supported. Stop any existing EtherCAT master and other CAN masters first, verify the joint is disabled, and run under existing authorization:

```text
python ethercat/scripts/identity_debug_can.py --interface <confirmed_nic> --allow-init --unique-same-joint-confirmed --service-port <old_owner_port> --output <new_result.json>
```

GCAN-212 uses the same command structure on Windows and macOS (on macOS, invoke the local `.venv` Python interpreter):

```text
python ethercat/scripts/identity_debug_can.py --can-interface gcan212 --gateway <ipv4:tcp_port> --gateway-channel <1_or_2> --local-address auto --interface <ethercat_nic> --allow-init --unique-same-joint-confirmed --output <new_result.json>
```

`--interface` is the EtherCAT NIC directly wired to the joint; the GCAN TCP connection selects the unique matching wired adapter via `--local-address auto`, or binds explicitly via `--local-address <local_ipv4> --interface-index <if_index>`. Do not mix the two cables — the gateway is not an EtherCAT adapter. Pre-configure the gateway for TCP Server mode, the target port/channel, and the CAN bitrate matching the joint; enabling channel status notifications is recommended for link verification (see [GCAN-212 Setup Guide](../../references/gcan212.md)). This entry never modifies gateway configuration; `CanSource.bitrate` and `gateway.can_bitrate` are reported as `null` and must not be cited as hardware-read bitrates.

`--toolkit` defaults to the toolkit root directory and `--service-port` defaults to `8792`; legacy ECan `--channel` is `0` or `1` and `--device-type` defaults to `4`. `--can-interface` defaults to `ecan`. `--allow-init` is mandatory to authorize full-chain EtherCAT `config_init` enumeration and ECan USB-CAN initialization; GCAN only opens a TCP connection without configuring the gateway. Neither path configures PDOs, requests OP, or sends enable, disable, motion, or parameter writes. If the joint is found in Operation Enabled, reading is refused without auto-disabling. The script checks the specified service port at startup and again after CAN readiness, which does not substitute for physical verification that no other software/port holds the bus.

Reads run immediately by default. To bring CAN ready before powering on the joint, supply a new pair of `--ready <file>` and `--continue-file <file>`: the script writes the ready file, waits in receive-only mode up to 300 s for the operator to power on the joint and create the continue file, and re-checks owner status afterward. Both flags must be paired; output and trigger paths must be distinct and non-existent (existing outputs are never overwritten).

Reading anchors on live CoE Vendor/HW/FW values, uses `0x100B` as the candidate CAN Node ID, verifies CAN HW/FW, and sends exactly six fixed read-only vendor queries. The current command table targets `HW 1005`; no blind scans, retries, or model/scale guesses are performed. Output contains `CanSource`, `coe_anchor`, raw `frames`, per-field `rows`, `parameter_sources`, and decoded results; failures preserve all collected evidence. Because vendor replies do not echo indices, inter-frame checks cannot rule out arbitrary late replies, and this attribution caveat is preserved in the output. If auxiliary CAN is absent or fails, report the unknown fields — native count-based control remains usable under its own conditions. This entry does not emit the CANopen `--identity-record` format and provides no automatic cross-connection cache.

GCAN remains strictly read-only, opening the six-query window only after the CoE anchor passes; it neither requires nor accepts `--gcan-allow-control`. Results additionally include 13-byte TCP traces in `gateway.trace` and error context; the window and connection close on completion or failure without reconnecting or retrying. Both the GCAN branch and macOS import/binding branch have been verified offline only; live macOS wiring and hardware responses still require on-hardware testing.

## Common Objects

| Object | Alias | Meaning / Units |
|---|---|---|
| `0x1008` | `DeviceName` | Device name |
| `0x1009` / `0x100A` | `HardwareVersion` / `SoftwareVersion` | Hardware / software version strings |
| `0x1018:1–4` | `VendorId`, `ProductCode`, `SerialNumber`, etc. | Identity record |
| `0x2422` | `FirmwareVersion` | Numeric firmware version |
| `0x6040` / `0x6041` | `Controlword` / `Statusword` | CiA402 controlword / statusword |
| `0x603F` | `ErrorCode` | Fault code (interpret in hexadecimal) |
| `0x6060` / `0x6061` | `OperationMode` / `ModeDisplay` | Requested / active mode: 1 PP, 3 PV, 4 PT, 8 CSP, 9 CSV, 10 CST |
| `0x6064` / `0x606C` | `Pos` / `SpdActual` | Output-side position (`count`), velocity (`count/s`) |
| `0x607A` / `0x60FF` | `TargetPosition` / `Speed` | Target position (`count`), target velocity (`count/s`) |
| `0x6081` / `0x6083` / `0x6084` | `ProfileVelocity` / `Accel` / `Decel` | Profile velocity, acceleration, deceleration |
| `0x6071` | `TargetTorque` | Target current, in thousandths of rated current (0.1%) |
| `0x6077` / `0x6078` | `TorqueActual` / `CurrentActual` | Actual current, in thousandths of rated current (0.1%) |
| `0x6075` | `RatedCurrent` | Rated current (`mA`) |
| `0x6079` | `VBus` | DC bus voltage (`mV`) |
| `0x20A0` | `AuxiliaryPosition` | Auxiliary position (`count`) |
| `0x2240` / `0x2241` | `MotorEncPos` / `DualEncoderDifference` | Motor encoder position / dual-encoder difference |
| `0x1010:1` | `StoreParameters` | Write `0x65766173` to save; status 1 in progress, 2 completed |

Raw dictionary data types come from the ESI; strings decode according to the returned payload length. See [Units Reference](../../references/units.md) for units and counts per revolution.

## Communication Experience

- One persistent service owns PDO and CoE traffic for the entire chain on a given NIC; during motion, parameter queries go through that service so cyclic frames stay uninterrupted. The service binds only to `127.0.0.1` (default port `8792`).
- Windows defaults to Free-run (`0x1C32:1` and `0x1C33:1` set to `0`). After PDO configuration, cyclic exchange runs continuously while requesting OP; DC mode demands tight host timing, and Windows scheduling jitter can trigger `0x001A` sync errors.
- Mode switching sequence: zero target, disable, select mode, verify mode display, CiA402 enable; only then issue non-zero targets.
- Wait > 300 ms between enable/disable transitions (enforced after any drop of enable; toolkit uses `0.31 s`), and wait at least 500 ms after every fresh enable before sending motion targets (communication manual pp. 41–42). `0x60FE` bit0 is digital output control and must not be used to infer brake engagement.
- PP follows manual V1.10 §5.6.1 handshake: wait for `Statusword` bit12=0 before raising bit4, wait for bit12=1, then send `0x2F` to release bit4; each step waits at most 2 s (toolkit policy), failing with setpoint-not-acknowledged and issuing Halt on timeout. `--relative` adds displacement to current position on the host and sends an absolute position (the manual states bit6 relative motion is unsupported).
- Halt (`0x6040` bit8) decelerates per `0x605D` halt option code; manual default 1 stops along the deceleration ramp while staying Operation Enabled (use `disable` to drop enable). ESI V3.2.0 omits `0x605D`, so the toolkit cannot read it. Clearing Halt resumes the old target: if a slave is in Halt and its previous target exceeds the arrival window from current position, motion is rejected — run `disable` first.
- `fault-reset` uses `0x6040` bit7. `0x730F` (decimal 29455) denotes load-encoder multi-turn battery low voltage; if it recurs after reset, resolve the battery and encoder alarm.
- Host CSVs record actual receive timestamps; fields on the same row come from the same PDO frame, though internal sampling across slaves is unsynchronized in Free-run mode.

## Commands & Examples

Motion, stop, disable, fault-reset, and parameter read/write commands require `--slave` (1-based topology index) — no command is sent without an explicit target; `serve` and `connect` require only `--interface`. Prefix: `python scripts/zeroerr.py ethercat --interface en5` (on Windows, replace `en5` with the NPF device name). Example counts assume S/M models with 524288 counts/rev (3° = 4369, 2°/s = 2913, 0.5° = 728, 0.2° = 291, 6° = 8738).

```text
python scripts/zeroerr.py ethercat adapters
python scripts/zeroerr.py ethercat dictionary Pos
python scripts/zeroerr.py ethercat --interface en5 --allow-init discover --expect-count 3
python scripts/zeroerr.py ethercat --interface en5 --allow-init connect
python scripts/zeroerr.py ethercat --interface en5 status --expect-count 3
python scripts/zeroerr.py ethercat --interface en5 --slave 1 state read DeviceName SoftwareVersion Statusword ErrorCode Pos
python scripts/zeroerr.py ethercat --interface en5 --slave 1 state write Accel=2913 Decel=2913
python scripts/zeroerr.py ethercat --interface en5 observe --seconds 10 --slaves 1,3 --output out/observe.json
python scripts/zeroerr.py ethercat --interface en5 --slave 1 monitor --seconds 5 --interval-ms 500
python scripts/zeroerr.py ethercat --interface en5 --slave 1 motion position --target 4369 --relative --speed 2913 --accel 2913 --decel 2913 --seconds 1 --after stop --stop-window 291 --stop-speed-window 291
python scripts/zeroerr.py ethercat --interface en5 --slave 1 motion velocity --speed 2913 --accel 2913 --decel 2913 --seconds 2 --after stop --stop-window 291 --stop-speed-window 291
python scripts/zeroerr.py ethercat --interface en5 --slave 1 motion velocity --speed 2913 --accel 2913 --decel 2913 --after preserve
python scripts/zeroerr.py ethercat --interface en5 --slave 1 motion current --ma 100 --seconds 1 --after stop --stop-window 291 --stop-speed-window 291
python scripts/zeroerr.py ethercat --interface en5 --slave 1 move-wait --target 4369 --relative --speed 2913 --accel 2913 --decel 2913 --position-window 728 --stable-seconds 1 --stable-window 291 --timeout 10 --after stop --stop-speed-window 291 --output out/move.json
python scripts/zeroerr.py ethercat --interface en5 --slave 1 sequence --point q0+4369::1 --point q0-4369::1 --point q0::1 --rounds 3 --speed 2913 --accel 2913 --decel 2913 --position-window 728 --stable-seconds 1 --timeout 10 --after stop --stop-speed-window 291 --output out/seq.json
python scripts/zeroerr.py ethercat --interface en5 --slave 1 velocity-run --speed 2913 --accel 2913 --decel 2913 --duration 2 --rest 1 --reverse --rounds 2 --limit 8738 --measure-start 1.5 --measure-end 2 --after stop --stop-window 291 --stop-speed-window 291 --output out/vel.json
python scripts/zeroerr.py ethercat --interface en5 queue --slaves 1,2,3 --point q0+4369 --point q0 --rounds 3 --speed 2913 --position-window 728 --stable-seconds 1 --timeout 10 --after stop --stop-speed-window 291 --record-output out/queue.csv --record-sources Pos,SpdActual,CurrentActual_mA,Statusword --record-interval-ms 100
python scripts/zeroerr.py ethercat --interface en5 multi-move --lane 1=q0+4369,q0 --lane 2=q0-4369,q0 --rounds 2 --total-timeout 45 --speed 2913 --position-window 728 --stable-seconds 1 --timeout 10 --after stop --stop-speed-window 291
python scripts/zeroerr.py ethercat --interface en5 job-result <job_id>
python scripts/zeroerr.py ethercat --interface en5 job-cancel <job_id> --reason operator_cancel
python scripts/zeroerr.py ethercat --interface en5 --slave 1 stop --stop-window 291 --stop-speed-window 291 --stop-seconds 1 --stop-timeout 5
python scripts/zeroerr.py ethercat --interface en5 stop-all --stop-window 291 --stop-speed-window 291
python scripts/zeroerr.py ethercat --interface en5 --slave 1 disable
python scripts/zeroerr.py ethercat --interface en5 disable-all
python scripts/zeroerr.py ethercat --interface en5 --slave 1 fault-reset --reset-timeout 3 --observe-seconds 5
python scripts/zeroerr.py ethercat --interface en5 --slave 1 param-roundtrip --object ProfileVelocity --value 2913 --output out/param.json
python scripts/zeroerr.py ethercat --interface en5 capture --slaves 1,2 --seconds 10 --interval-ms 100 --after stop --stop-window 291 --stop-speed-window 291 --output out/capture.csv
python scripts/zeroerr.py ethercat --interface en5 --slave 1 save
python scripts/zeroerr.py ethercat --interface en5 close
```

Key notes:
- **Jobs**: `move-wait`, `sequence`, `velocity-run`, `queue`, `multi-move`, `observe`, and timed `motion` (with `--seconds`) run asynchronously inside the service (`motion --after preserve` without `--seconds` does not create a job), while the CLI polls automatically until completion. Query via `job-result <job_id>` and cancel via `job-cancel <job_id>` (`job_id` comes from job output or `status`'s `jobs[].job_id`, e.g., `1792668127714882400-3`). Only one active job is permitted per slave; concurrent `motion` calls on that slave are rejected.
- **Completion action**: all five motion jobs, `motion`, and `capture` require explicit `--after stop|preserve`. `motion --after stop` additionally requires `--seconds`, `--stop-window`, and `--stop-speed-window`, issuing Halt and confirming standstill when time elapses. `motion --after preserve` may omit `--seconds`, returning immediately while motion continues (`completion_action: "preserve"`, `left_running: true`, with a note stating that a separate `stop`/`stop-all` is required). Both CLI and server enforce the same checks before actuating the drive; `motion` does not accept `--record-output`. For position jobs, `stop` Halts and confirms standstill across all job slaves on success (if unconfirmed, `ok: false`), whereas `preserve` retains target and enable. For `velocity-run`, `preserve` omits Halt at the end of the final segment and the position limit expires when the job ends.
- **Velocity threshold must be well below motion speed**: in position jobs (`move-wait`, `sequence`, `queue`, `multi-move`, compared against profile speed `--speed`, which must be positive), `velocity-run`, and `motion velocity/position` (when `--stop-speed-window` is supplied), if `--stop-speed-window >= |motion_speed|`, the request is rejected before any command is sent (enforced at CLI, server, and `Client`), reporting that a speed threshold not smaller than the motion speed invalidates standstill detection (not compared when speed is 0). Only `>=` is rejected mechanically, but values close to motion speed are likewise ineffective; follow test plans (e.g., speed 2913 count/s, threshold 291 count/s).
- **Cancellation & timeouts**: if any segment times out, faults, drops enable, loses PDO, exceeds limits, causes a non-target slave to exceed `--others-window`, or is cancelled by `stop`/`disable`/`fault-reset`/`capture --after stop`/`job-cancel`, Halt is sent to every slave in the job and standstill is confirmed individually. CLI Ctrl+C or polling timeout issues `job-cancel`; if Ctrl+C occurs mid-startup (before a `job_id` exists), the CLI sends `stop` to each named slave individually. Every cycle monitors all slaves in the job (including finished and queued ones).
- **Standstill criteria**: after Halt, every frame during the hold window must satisfy position span `<= --stop-window` AND `|SpdActual| <= --stop-speed-window` (`count/s`) continuously for `--stop-seconds` (default `0.2 s`); any out-of-bounds frame resets the hold timer. Failure to satisfy within `--stop-timeout` (default `3 s`, max `10 s`) yields `stopped: false`, reporting actual speed vs. limit when velocity has not decayed.
  - **Standstill confirmation always checks both position and velocity**: `--stop-speed-window` has no default; whenever a stop position window applies, `--stop-speed-window` is mandatory and omitted calls are rejected prior to sending any bus command. Checking position span alone or only a single final velocity frame cannot distinguish a still-decelerating axis and is not accepted as standstill proof. For a plan specifying "1 s continuous velocity ≤ 0.2°/s and position change ≤ 0.2°", pass `--stop-window 291 --stop-speed-window 291 --stop-seconds 1 --stop-timeout 5` (0.2°/s converts via `units --counts-per-rev 524288 --deg-per-s 0.2` to ~291 count/s; counts/rev must be verified by the operator per model).
  - **Window & speed-threshold rules**: position jobs (`move-wait`, `sequence`, `queue`, `multi-move`) default the stop window to the stability threshold and require `--stop-speed-window` under both `--after stop` and `preserve` (needed for fault/cancellation standstill checks); `velocity-run`, `capture --after stop`, and `motion --after stop` require both `--stop-window` and `--stop-speed-window`; `motion --after preserve` requires `--stop-speed-window` whenever `--stop-window` is provided. For `stop`/`stop-all`, omitting both sends Halt only (`ok: false`, `confirmed: false`, top-level `stopped: null`, plus per-slave entries in `slaves[]` for `stop-all`); providing only one of the two is rejected with a notice that no Halt was sent and axes remain unchanged (to stop immediately, run bare `stop`/`stop-all` first, then confirm standstill with both thresholds). `--stop-speed-window` cannot be negative or NaN, and supplying speed threshold without position window is rejected — all checked before issuing commands. Cancelling a timed `motion --after preserve` without a stop window issues Halt only (`stopped: null`).
  - **Output fields**: every standstill result (`stops[]`, `segments[].stop`, and `stop`'s `stop_check`) carries `speed_rule: "stop_speed_window"`, `speed_window_count_s`, `speed_limit_count_s`, `speed_count_s`, and a descriptive `criterion` string.
  - Top-level `stopped` on a job is the logical AND of all standstill confirmations: if an initial segment-level confirmation fails, a subsequent passing job-level recheck will not flip it to `true`. `stopped_segment` and `stopped_job` are reported separately, with `stop_note` attached whenever they disagree.
- **Arrival & timestamps**: `|Pos − target| <= --position-window`, continuous `--stable-seconds` with position span `<= --stable-window`, and every frame during the hold having `|SpdActual| <= --stop-speed-window` (consistent with standstill criteria so an axis coasting through a wide window is not falsely marked arrived). `criteria.arrival_rule` states this rule and `segments[].max_abs_speed_in_hold` reports peak `|speed|` during the hold. When `--after preserve` succeeds, top-level `stopped` reflects this criterion plus the final frame's speed (`null` when `--stable-seconds 0`). `arrival_s` and per-segment `--timeout` are measured from the trigger frame, alongside `setpoint_acknowledged`. In `velocity-run`, `t0` is the frame where the velocity target is dispatched; rest begins after standstill confirmation (omitted after the final segment).
- **Points**: `target[:abs|rel|q0][:dwell_s]`; `q0+4369` is equivalent to `4369:q0`; `queue`/`multi-move` take `--slaves` + `--point` (shared across axes) or one `--lane slave=pt,pt` per axis. Prefix negative offsets with `=` (`--point=-4369:rel`). `queue` waits for the previous axis to arrive, stabilize, and finish dwelling before dispatching the next axis; `multi-move` plans each axis independently and dispatches in the same cycle (not synchronized interpolation; `timing` reports inter-axis deltas).
- **Recording**: adding `--record-output`, `--record-sources`, and `--record-interval-ms` (`0` = every frame) records per-frame data inside the service with column prefixes `s{n}_`, continuing until job completion including Halt and standstill confirmation.
- **`fault-reset`**: resets only — never enables or resumes motion; `ok` is true iff the fault bit clears within `--reset-timeout`; any enable observed during `--observe-seconds` sets `ok: false`.
- **Parameter roundtrip**: requires disabled state; backup → write test value → readback → restore → verify readback without saving; best-effort restore on any failure or Ctrl+C.
- **Inputs & files**: rejects `NaN`/`inf`; rejects existing paths for `--output`, `--record-output`, and `capture` outputs prior to starting the job.
- **HTTP timeout**: requests unanswered within 12 s are abandoned — unexecuted motion, parameter, capture, or reset requests will not run, and in-progress jobs whose request was abandoned are cancelled and Halted. Abandoned entries appear under `status`'s `abandoned_requests`. `queue`/`multi-move` enable axes sequentially within a single request (~0.6–1 s per axis).
- **Disconnection**: WKC applies to the entire frame; consecutive PDO loss revokes targets on all slaves, while `bus_fault.suspects` and per-slave `bus_error.suspect` flag suspect nodes based on EtherCAT AL state/codes. Re-running `connect` requires full-chain initialization authorization and alters communication/control state (Controlword 0, target set to current position, disabled, no old target restored). The service performs no automatic recovery for disconnected slaves (recovered slaves stay in `SAFE-OP+ERROR`); live recovery requires verifying site safety and full-chain init authorization, then running `close` followed by `--allow-init connect`.

Main JSON fields: `move-wait` returns `target`, `position`, `final_error_count` (residual `position − target` at end, not travel distance; legacy alias `distance` retained for compatibility); `discover` returns `slaves[].state` (numeric AL state) and `state_name` (`INIT` / `PRE-OP` / `BOOT` / `SAFE-OP` / `OP`, suffixed `+ERROR` when error bit is set). Jobs return `completion_action`, `criteria`, `requested_profile`, `profile` (SDO readback at job start), `q0`, `segments[]` (`reference`, `command`, `setpoint_acknowledged`, `arrival_s`, `error_count`, `result`: `ok`, `timeout`, `fault`, `bus`, `limit`, `setpoint`, `others`, `cancelled`, `aborted`), `completed_rounds`, `max_position_error_count`, `elapsed_s`, `halt_sent`, `halts[]` (`time` with actual controlword), `stopped`, `stopped_segment`, `stopped_job`, `stop_note`, `stops[]`, `failed_slaves`, `non_target[]`, `cancelled`, `cancel_reason`, `left_running`, `recording`. `halts[]` and `stops[]` aggregate every Halt and standstill check in the job (including inside `motion` and `velocity-run` segments), tagged with `stage` (`segment` / `job`), `round`, and `index`, while per-segment details also remain in `segments[].halt` / `segments[].stop`. `velocity-run` adds `runs[]` (command/halt timestamps, `mean_speed_count_s`, `speed_error_ratio`, `stop`, `rest_actual_s`), `max_excursion_count`, and `limit_exceeded`; `multi-move` adds `timing` and `synchronized: false`; `observe` adds `any_became_enabled`, `any_fault`, `any_outputs_changed`; `stop` adds `confirmed` and `stop_check`; untimed `motion --after preserve` adds `completion_action`, `left_running`, and `note`; `capture` adds `target_rate_hz`, `actual_rate_hz`, `max_gap_ms`, and `stopped`; `fault-reset` adds `fault_cleared`, `auto_enable`, and `observation`.

## Python Public API (J12)

From `ethercat/scripts`, import `from ethercat_runtime import Client`: `Client(port=8792, interface=...)` provides `status(slave)`, `move_wait(slave, target, *, speed, position_window, stable_seconds, timeout, after, stop_speed_window=..., relative=False, ...)`, `motion(slave, mode, *, after, seconds=None, stop_window=None, stop_speed_window=None, ...)`, `run_job(action, *, after, ...)`, `stop(slave, stop_window=..., stop_speed_window=...)`, `call(action, **fields)`, and `save_log(path, overwrite=False)`. `after` is keyword-only with no default; `motion(..., after='stop')` requires `seconds`, `stop_window`, and `stop_speed_window`, while `after='preserve'` without `seconds` returns immediately after dispatch. Standstill checks strictly enforce both position and velocity: supplying `stop_window` or calling position jobs (`move-wait`, `sequence`, `queue`, `multi-move`, whose stop window defaults to stability threshold) without `stop_speed_window` (`count/s`, no default) raises `ValueError` prior to sending any request; `stop(slave)` with neither window issues Halt only (`ok: false`).

On timeout, polling failure, or Ctrl+C, `run_job` first sends `job-cancel` and reports only verified facts:
- If the cancel request fails to receive confirmation due to a communication error: `cancel_delivered`, `cancelled`, `halt_sent`, and `stopped` are all set to `null` (never assuming the request was undelivered); explicit service replies preserve their confirmations. The original error is kept along with a warning to issue `stop`/`stop-all` immediately and verify via `status`.
- Halt is reported as sent only when the service returns `halt_sent: true`; `false` reports Halt delivery unconfirmed. If the service returns `pending`, the client keeps polling `job-result` (up to ~15 s). The service's own error string is stored in `job_error`.
- After handling Ctrl+C, `Client` raises `Interrupted` (a subclass of `KeyboardInterrupt` whose `.result` holds the result dict above).

When the service is unreachable, `Client` returns `ok: false` rather than raising a connection exception. `save_log` rejects existing files by default. See `examples/j12_ethercat_client.py` for a complete example.

## Offline Simulation

`--interface "virtual:N[;options]"` uses `virtual_ethercat.py` without requiring PySOEM or a NIC (`virtual:empty` creates an empty chain). Options: `lost=K@t1[-t2]` (measured from service open, `t1>0`; recovers at `t2` if given), `fault=K:code[:persist]`, `trip=K:code@sec` (elapsed time from open, triggers once), `pos=K:init`, and `ackdelay=K:sec`. Results carry top-level `simulated: true` and `simulation_note` (including `connect` and `serve` outputs); simulated slaves report `DeviceName` `"VIRTUAL eRob (simulated)"` and `ProductCode` `0x56495254`.

Simulation trade-offs: each `connect` starts freshly powered-on slaves with no cross-process state; `lost=K@...` disconnects only node `K` (simulate downstream loss explicitly, e.g., `lost=2@8,3@8`); clearing Halt resumes the prior command; `bit5=0` is not modeled; CSP/CSV/CST only decelerate to a stop; `0x6083`/`0x6084`/`0x6085` use simulated defaults of `524288 count/s²` (manual default `0`), and `0x6075`/`0x6079`/`0x6502` are simulated; WKC behavior under `SAFE-OP` is inferred and unverified on hardware.

## Troubleshooting by Return Message

| Message or Symptom | Action |
|---|---|
| Missing Npcap or `wpcap.dll` on Windows | Install Npcap with **WinPcap API-compatible Mode** enabled; use 64-bit Python from the project `.venv`. Verify with `selfcheck --ethercat`. |
| Insufficient BPF permissions on macOS | Start the service once with `sudo` per [macOS Guide](../../references/macos.md); run subsequent commands as a normal user. |
| NIC link up, but `discover` finds no slaves | Ethernet link does not imply EtherCAT response; verify the wired NIC, module power, `IN` port, and active firmware protocol. EtherCAT does not use CAN IDs or module IP addresses. |
| Persistent service unavailable | Run `connect` first (matching `--interface` and `--port`) to start the background service; `serve` runs in the foreground and blocks the terminal — avoid invoking it directly. |
| Service already running or NIC occupied | Run `status` with the same `--interface`/`--port`; explicitly `close` the old service before switching NICs. Disconnect any other EtherCAT master software first. |
| Requested NIC differs from service NIC | Command `--interface` mismatches the NIC passed to `connect`; use the identical interface name. |
| Failed to enter OP | Preserve the actual AL status code; verify slave ESI, fixed PDO mapping, and sync mode (`--sync free` by default — do not switch to DC blindly just to suppress errors). |
| Cyclic interruption / insufficient WKC | Check actual cycle period, valid row count, cable/power/NIC health, and master exclusivity; once resolved, run `close` then `connect`. |
| SDO abort | Diagnose using ESI index, subindex, data type, access permissions, and device state; distinct from CiA402 fault codes. |
| Unable to enable or runtime fault | Read `ErrorCode`, `Statusword`, and `ModeDisplay`, and interpret per the public manual; if faults recur after `fault-reset`, fix the physical or configuration root cause. |
| Setpoint not acknowledged | `bit12` handshake timed out; verify mode is PP, slave is Operation Enabled, and no fault is active. |

Install missing dependencies first; dictionary queries, example `--help`, offline simulation, and offline unit tests run without hardware.

## Official Documentation

- CANopen / EtherCAT Communication Manual v1.10 (`eRob_CANopen_EtherCAT_v1.10.pdf`, see [SOURCES.md](../../SOURCES.md)): [Official Download](https://www.zeroerr.cn/d/file/download/eRob%20CANopen%20and%20EtherCAT%E7%94%A8%E6%88%B7%E6%89%8B%E5%86%8Cv1.10.pdf).
- eRob Robotic Joint Module User Manual v3.44 (`eRob_User_Manual_v3.44.pdf`, see [SOURCES.md](../../SOURCES.md)): [Official Download](https://download.zeroerr.cn/static/download/eRob%E6%9C%BA%E5%99%A8%E4%BA%BA%E5%85%B3%E8%8A%82%E6%A8%A1%E7%BB%84%E7%94%A8%E6%88%B7%E6%89%8B%E5%86%8C_V3.44.pdf?=20260823).
- EtherCAT Slave Information (`EtherCAT_ESI.zip`, see [SOURCES.md](../../SOURCES.md)): [Official Download](https://www.zeroerr.cn/d/file/download/EtherCAT%E8%AE%BE%E5%A4%87%E6%8F%8F%E8%BF%B0%E6%96%87%E4%BB%B6.zip). The XML actively used by this toolkit is located at [../../../reference/ZeroErr Driver_V3.2.0.xml](<../../../reference/ZeroErr Driver_V3.2.0.xml>).
- [ZeroErr Official Download Page](https://www.zeroerr.cn/download/eRob.html): check for the latest official manuals and device description files.
- [PySOEM Documentation](https://pysoem.readthedocs.io/en/stable/).
- [Npcap Download & Licensing](https://npcap.com/).

## On-Demand Reference Lookup for Agents

Invoke existing commands directly. When encountering communication errors not covered here, or when designing new scenarios or capture channels, consult the official communication manual and ESI first; consult the joint module user manual for wiring, LED indicators, and power supply questions. If newer editions are needed, obtain operator confirmation before downloading the **eRob CANopen and EtherCAT User Manual** and **EtherCAT Device Description File (ESI)** from the ZeroErr download page into `references/downloads/` and reusing them.

| Need | Lookup & Diagnostic Path |
|---|---|
| Communication failure, cannot enter OP, PDO loss | Diagnose from the returned slave state, AL status code, WKC, and exception text; look up EtherCAT state machine, sync, PDO, SDO, and matching error codes in the communication manual. |
| Drive fault or unable to enable | Look up `0x603F` error codes in the communication manual for cause and remedy alongside `0x6041` Statusword and `0x6040` Controlword. Interpret drive error codes and EtherCAT AL status codes separately. |
| Designing custom motion or capture | Check the target quantity, units, and controlword timing for the chosen mode; verify index, subindex, data type, bit length, PDO-mappability, and cycle constraints for target channels. |

Compose scenarios from the supported motion and capture commands. To expand fixed PDO channels, update mappings, encode/decode logic, and CSV fields inside the existing persistent service per the manual and ESI while keeping the same master; report a new channel as available only after completing real capture verification.
