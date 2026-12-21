# EtherCAT Finite Cyclic Samples: `cyclic-run`

Applies to: 2026-10-30 cyclic engineering candidate. This entry updates a single slave frame-by-frame inside an existing EtherCAT owner service using `CSP=8`, `CSV=9`, or `CST=10`. It does not generate motion trajectories; the calling agent generates finite sample arrays from the user's request, known device units, and scenario parameters. The SDK embeds no hardcoded joint parameters, test amplitudes, repeat counts, or motion presets.

Existing `motion position/velocity/current` commands remain PP1 / PV3 / PT4, and existing CANopen scripts are untouched. This entry never treats PP as CSP, nor treats a settable mode as proof of hardware support or accuracy acceptance.

## Inputs

```text
python ethercat/scripts/zeroerr_ethercat.py --port <existing_service_port> --slave <slave_index>
  cyclic-run --mode <csp|csv|cst> --trajectory <samples.json> --after disable
  --limit-count <travel_limit_from_start_count> --max-step <max_adjacent_sample_delta>
  --stop-window <standstill_position_span_count> --stop-speed-window <standstill_speed_count_s>
  [--position-window <csp_endpoint_error_count>] [--max-target <csv_or_cst_magnitude_cap>]
  [--stop-seconds <continuous_standstill_s>] [--stop-timeout <standstill_timeout_s>]
  [--max-cycle-ms <max_send_interval_ms>] [--total-timeout <max_total_job_s>]
  [--record-output <per_frame.csv>] [--output <result.json>]
```

Line breaks above are for readability only; execute as a single command. The agent populates parameters from the user prompt and verified conditions without asking the user to fill flags manually. When a verifiable angular scale is missing, never substitute a default counts-per-rev value; report the scale as unknown and do not pass off raw-count runs as completed angular tasks.

The JSON trajectory object has the schema `{"period_ms": <period_in_ms>, "samples": [<finite_numbers>]}`. CSP may additionally include `"reference": "q0"` (defaulting to `q0` if omitted); absolute CSP samples are not accepted in this version.

| Mode | Sample Units & Endpoint Requirements | Required Limits |
|---|---|---|
| `CSP8` | Signed integer `count` offset, first sample `0`; referenced to actual feedback position at startup | `limit_count`, `max_step`, `position_window` |
| `CSV9` | Signed integer `count/s`, first and last samples `0` | `limit_count`, `max_step`, `max_target` |
| `CST10` | Finite `mA` (decimals allowed), first and last samples `0` | `limit_count`, `max_step`, `max_target` |

`max_step` and `max_target` use the external units in the table above; `limit_count` is always the actual position excursion relative to the starting position. Before starting CST, the service reads a live positive `RatedCurrent` and converts each sample to an `int16` `0x6071` target via `round(mA * 1000 / RatedCurrent)`; both the JSON result and CSV retain the requested, encoded, and quantized effective values. Missing/invalid rated current, encoding overflow, or quantized values exceeding the explicit magnitude cap are rejected. CSP and CSV check `int32` bounds, including `q0 + sample` overflow checks.

Resource bounds: maximum 50,000 samples; `len(samples) × period` ≤ 600 s; `total_timeout` defaults to 600 s and cannot exceed 600 s (covering startup and shutdown, reserving disable-confirmation margin near the deadline — long trajectories must budget for startup and standstill); CLI trajectory files ≤ 8 MiB. These are SDK resource bounds, not motor ratings.

Sample period must match the current owner's cycle period (comparing seconds within absolute tolerance `1e-12`) without reconfiguring cycle period, sync mode, or `0x60C2`. `max_cycle_ms` defaults to `max(5 * period_ms, 100 ms)`, and explicit overrides cannot be smaller than the owner period. Each actual transmit frame consumes at most one sample; normal Windows timing jitter is logged, failing only when an interval exceeds the explicit cap without issuing catch-up bursts. There is no default or mandatory runtime following-error trip; maximum following error is logged as diagnostic data only.

## Startup & Shutdown

Pre-start validation checks the corresponding support bit in `0x6502`, verifies applicable feedforward offsets are zero, and validates all samples and output paths. Both CSP and CSV require velocity offset `0x60B1 == 0` and torque offset `0x60B2 == 0`; CST requires `0x60B2 == 0` to prevent implicit offset superposition. Because these checks issue SDO reads, `cyclic-run` rejects concurrent motion jobs, active captures, or other still-enabled axes without altering other slaves' outputs. While running, only snapshot/result queries and stop, disable, cancel, or close requests are accepted so blocking SDOs cannot disrupt the cycle.

The target axis is first disabled and confirmed stationary via fresh PDO feedback, then pre-seeded with its actual `Pos`. `q0` and the pre-enable safety seed come from the same valid feedback frame (preserving the frame counter) — legacy `TargetPosition` is never reused. Startup follows `6 → 7 → 15` with existing wait timings; before consuming sample 0, current `Pos` and actual velocity are re-verified inside the explicit standstill window. None of these steps are skipped even if the slave is already in the target mode.

Normal termination: CSP holds the final position and checks endpoint error; CSV holds zero velocity; CST holds zero current. All three confirm standstill using continuous position span and per-frame actual velocity, then send Controlword `0`, confirm fresh disabled status, and observe the standstill window again. Note that zero current in CST does not guarantee mechanical braking; continued coasting fails the run — unloading, disabling, and holding are never conflated.

The first invalid or truncated PDO, mode mismatch, fault, timeout, travel-limit exceedance, or cancellation stops sample consumption, clears velocity/torque targets, sends Controlword `0`, and performs bounded confirmation of disable and standstill without relying on PP handshakes or Halt. `job-cancel`, `stop`, `disable`, `close`, request abandonment, and owner exit all seal off subsequent samples. Even if stop confirmation fails, output remains revoked and the drive is never auto-re-enabled. On communication loss, only send attempts and unconfirmed status are reported.

## Python API & Recording

```python
from ethercat_runtime import Client

# Prepare trajectory and limits from verified task requirements and units; same validation as CLI.
result = Client(port=existing_port).run_job(
    "cyclic-run", slave=slave, mode=mode, after="disable",
    trajectory=trajectory, record_output=csv_path, **limits)
```

Uses the existing `job-result`, `job-cancel`, and `Client.run_job` polling/interrupt mechanisms. The launch reply includes `max_duration_s`; if the launch reply is lost before `job_id` is known, the client sends `disable` to the specified slave instead of relying on Halt for cyclic modes.

In results, `samples_sent` counts only samples for which `send_processdata` actually returned; `samples_valid` counts how many of those transmit frames received complete, valid feedback (which does not prove the drive executed the target). `frames_valid` additionally includes preparation and shutdown frames. Recording is strictly per-frame, retaining all raw PDO fields and outputs plus `cyclic_sample_index`, `target_input`, `target_encoded`, `target_effective`, `feedback_valid`, and transmit timestamps so sample rows reconcile directly against the summary.

Each frame freezes a copy of its output before transmission. `output_sent=true` indicates the local transmit call returned successfully; subsequent receive failures or zeroing for the next frame never alter that frame's recorded target or controlword. If the transmit call itself fails, `output_sent=false` and that frame's transmitted target fields are blank — indicating transmit success was unconfirmed, not guaranteeing zero output appeared on the wire.

`disable_sent` indicates the host actually transmitted Controlword `0`; `disable_confirmed` indicates fresh device-status confirmation; `stopped` reports post-disable continuous position/velocity confirmation. Missing fresh feedback yields `null` or unconfirmed status; prior confirmation snapshots are stored separately under `disable_confirmation` so they never masquerade as live feedback. `halt_sent` is fixed to `null` for `cyclic-run`. An original failure is never overwritten to `ok=true` by a subsequent successful disable, and CSV save failure also marks the job failed.

For `disable`, `disable-all`, and `close`, `ok` reflects both final disable confirmation and standstill results of any involved cyclic jobs (`false` if any required confirmation is missing). `control_cleanup_confirmed` separately reports whether control cleanup completed; on `close`, `service_close_requested=true` indicates only that service shutdown was requested (shutdown proceeds even when control cleanup is unconfirmed) and does not imply the joint has come to a stop.

## Verification Boundaries

Offline tests validate real PDO byte layout for all three modes, capability-bit and mode feedback checks, non-zero position seeding, invalid feedback / long-cycle handling, cancellation and shared exit paths, client startup and polling faults, per-frame recording, and legacy PP/PV/PT regressions. Virtual CSP consumes positions directly; virtual CSV consumes velocities directly without applying a PV profile; virtual CST performs undamped inertial integration, deliberately preserving coasting under zero current. Virtual disable remains idealized; passing offline tests does not prove hardware support, physical braking, hard real-time behavior, synchronization accuracy, or mechanical safety.
