# CANopen Communication Reference

**English** | **[简体中文](communication_zh.md)**

## Common Public Objects

| Object | Alias | Unit / Purpose |
|---|---|---|
| `0x1018:1` / `:2` / `:3` | `VendorId` / `ProductCode` / `RevisionNumber` | Device identity |
| `0x6040` / `0x6041` | `Controlword` / `Statusword` | CiA402 Controlword and Statusword |
| `0x603F` | `ErrorCode` | Drive fault code |
| `0x6060` / `0x6061` | `OperationMode` / `ModeDisplay` | PP=1, PV=3, PT=4 |
| `0x6064` / `0x606C` | `Pos` / `SpdActual` | User position (count), velocity (count/s) |
| `0x607A` / `0x60FF` | `TargetPosition` / `Speed` | Target position, target velocity |
| `0x6081` / `0x6083` / `0x6084` | `ProfileVelocity` / `Accel` / `Decel` | count/s, count/s², count/s² |
| `0x6071` / `0x6077` / `0x6078` | `TargetTorque` / `TorqueActual` / `CurrentActual` | Per-mille (‰) of rated current |
| `0x6075` | `RatedCurrent` | Rated current (mA) |
| `0x6079` | `VBus` | DC bus voltage (mV) |
| `0x2240` / `0x2241` | `MotorEncPos` / `DualEncoderDifference` | Motor encoder position / dual-encoder difference |
| `0x1010:1` | `StoreParameters` | Write ASCII `save`; manual defines status 1=in progress, 2=done |

The EDS does not define `0x1008`/`0x1009`/`0x100A` or `0x1018:4`—do not apply EtherCAT string identity objects directly to CANopen. The object dictionary shares the official production firmware `X5072917X` table [canopen.json](../../../reference/canopen.json) with `communication/device.py` (250 entries total: 222 from official EDS V1.5 + 28 added in production firmware covering `0x2F00`–`0x2F02` CAN offline diagnostics/recovery configuration and `0x6007` communication-interrupt reaction), accessible via the `dictionary` command or directly in that file.

## Messaging & Motion

- Standard 11-bit CAN frames; SDO request `0x600 + Node ID`, response `0x580 + Node ID`; index, subindex, and payload follow CANopen encoding.
- Device discovery reads `0x1018:1` and never sends NMT Reset. Each transaction addresses only the specified Node ID.
- In CiA402, set the operation mode and zero target while disabled, then enable sequentially via `0x0006`, `0x0007`, `0x000F`, waiting for Statusword confirmation at each step. Keep an interval > 300 ms between enable/disable transitions and wait at least 500 ms after a fresh enable before issuing motion targets, per pages 41–42 of the communication manual.
- PP uses a rising edge on bit 4 and checks bit 12 for acknowledgment; relative motion constructs an absolute target by adding the displacement to the current user position. PV/PT use the drive's internal profile generator without requiring Python to stream millisecond position trajectories.
- `stop` sets Controlword bit 8 (Halt) to decelerate along the drive profile, then reads `SpdActual` and `Pos` to confirm standstill. Returns `halt_sent`, `stopped`, confirmation duration, and final state; Halt write success and standstill confirmation are reported separately. Default confirmation window: 5 s, `|velocity| <= 10 count/s`, and position span `<= 2 count` over 0.2 continuous seconds. `disable` withdraws enable; `fault-reset` toggles bit 7—if an error persists, read `0x603F` and consult the official manual.

## Capture

Four TxPDOs are configured via `0x1800`–`0x1803` and `0x1A00`–`0x1A03`, 64 bits per frame. `pdo-config` maps requested fields while disabled in NMT Pre-operational, configures the asynchronous event period, and then switches to Operational; changes apply to RAM only and are not saved automatically.

Transmission type `255` can also trigger on data change, so setting Event Timer alone does not cap the maximum transmit rate. For period `P` ms, write both subindex 5 (Event Timer) = `P` and subindex 3 (Inhibit Time) = `10 * P` (in units of 100 μs); default `P = 10`. Motion capture stays in Pre-operational while reading mappings, reading metadata, and subscribing, then transitions to Operational and starts motion.

PDO mapping entries must be written by explicit slot: disable PDO, set mapped count to `0`, write each entry, write back the count, and re-enable PDO. The public EDS defines mapping objects as `ARRAY`; when count is `0`, do not rely on dynamic array length to enumerate slots to write.

`capture --method pdo` reads existing mappings and subscribes to incoming frames without reconfiguring a running node. Each PDO is timestamped at host reception; arriving in the same host frame does not imply identical internal sampling delay across physical quantities. GCAN timestamps use host reception time; SDO records per-object read latency and cannot guarantee high-rate multi-channel synchronization.

## Capture Output & Error Context

Per-field CSV preserves raw object values, timestamps, and read durations; `.frames.csv` aligns samples by received PDO frame or SDO polling group, leaving fields from other PDOs blank. The current equivalent of `0x6077`/`0x6078` is `raw_value × RatedCurrent / 1000` in mA, not load-side N·m.

`.meta.json` records rated current, requested operating condition, initial drive settings, final state, actual capture duration, and per-channel coverage, frequency, boundary gaps, and maximum internal gap. Reference criteria are boundary gaps within 2× period and internal gaps within 3× period; frequency deviating more than ±20% from the configured period is flagged separately. Quality evaluation runs after capture completes. Interrupted or incomplete files keep the `.partial` suffix; capture completeness and physical standstill are reported independently.

Errors include `stage`, `can_id`, `object`, `operation`, and `current_state`, with the latest cached state tagged by `age_s`. Discovery reports the scanned range, non-responding nodes, and anomalous nodes; abnormal-length SDO replies are logged before continuing to remaining nodes, while an adapter failure marks that endpoint's scan incomplete.

## Troubleshooting & Extending Workloads

If there is no response, check adapter drivers, bus bitrate, termination resistors, Node ID, and module power first. SDO abort codes report protocol object-access errors, whereas `0x603F` reports drive faults—interpret them separately. `0x730F` (decimal `29455`) indicates low load-encoder multi-turn backup battery voltage; follow the manual to service the battery and encoder alarm.

The official EDS resides at `communication/reference/ZeroErr Driver_V1.5.eds`; download the full official communication manual and module user manual from the [ZeroErr Official Download Page](https://www.zeroerr.cn/download/eRob.html), and see [SOURCES.md](../../SOURCES.md) for the complete reference inventory. When designing new workloads, define mode, target units, and capture channels first and reuse the same Session; rely on the official EDS and manual when adding new objects.
