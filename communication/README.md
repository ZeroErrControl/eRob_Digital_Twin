# Module Communication & AI Hardware Control (CANopen / EtherCAT)

**English** | **[简体中文](README_zh.md)**

This public release provides two industrial standard protocol interfaces—**CANopen** and **EtherCAT**—targeting baseline production firmware `X5072917X`. Choose the interface that matches your module's firmware and bus wiring. Proprietary Custom-CAN protocol documentation, on-board Recorder tooling, and dedicated runtime libraries are not distributed in this public repository and may be requested separately from ZeroErr.

## AI Standard-Protocol Hardware Control Toolkit (V2.1.0)

This directory bundles the CLI and AI-agent hardware control toolkit [ai_control_toolkit/](ai_control_toolkit/README.md) (**V2.1.0, 2026-11-09 official release**), sharing the same production firmware `X5072917X` standard-protocol dictionaries and device description files under `reference/` with the Python API ([device.py](device.py) and [fault_lookup.py](fault_lookup.py)) (`CANopen` 250 objects + EDS V1.5, `EtherCAT` 236 objects + ESI V3.2.0). It provides environment self-check (`selfcheck`), unit conversion (`units`), GCAN-212 Ethernet-CAN gateway checks (`gateway-check`), read-only discovery and full identity reads, multi-segment / multi-axis PP/PV/PT jobs (with immediate-update PP handshake `0x2F→0x3F→0x2F`, complete `bit12` verification, and CANopen `0x6062`/`Pos` trajectory start-check with bounded retrigger to eliminate consecutive-PP `bit12` stalls), finite EtherCAT cyclic runs (`cyclic-run` CSP/CSV/CST), temporary PDO capture with explicit restoration contracts, and offline `virtual` simulation:

- **AI Agent Skill entry**: [ai_control_toolkit/SKILL.md](ai_control_toolkit/SKILL.md)
- **Unified CLI entry**: `python communication/ai_control_toolkit/scripts/zeroerr.py detect` (routes to `canopen` / `ethercat` / `selfcheck` / `units` / `gateway-check`)

## Included Reference Files

| Interface | Bundled Files | Coverage |
|---|---|---|
| CANopen | [Object Dictionary](reference/canopen.json) · [Official EDS V1.5](<reference/ZeroErr Driver_V1.5.eds>) | 250 index/subindex entries (222 from official EDS V1.5 + 28 production firmware CAN offline diagnostics/recovery & communication-interrupt reaction entries), including data types, access rights, bit widths, and PDO mapping attributes. |
| EtherCAT | [CoE Object Dictionary](reference/ethercat.json) · [Official ESI V3.2.0](<reference/ZeroErr Driver_V3.2.0.xml>) | 236 index/subindex entries, including CoE data types, bit widths, access rights, and PDO mapping attributes. |
| Fault Diagnostics | [Error Codes & Diagnostics](reference/faults.json) | 396 source-scoped codes across 6 categories (drive, controller, warning, and bus communication), including normal state. 34 drive fault codes include manual troubleshooting guidance and original PDF page numbers. |
| Official Manuals | [ZeroErr Official Download Page](https://www.zeroerr.cn/download/eRob.html) | Large official PDF manuals (`eRob Robotic Joint Module User Manual`, `eRob CANopen and EtherCAT User Manual v1.10`) are not duplicated in the Git repository; download the latest editions from the official website or corresponding Release. |

## Reading Live Status from a Module

Read live module status using the Python API (`read_status(protocol, node, ...)` in [device.py](device.py)) or the unified CLI (`python communication/ai_control_toolkit/scripts/zeroerr.py`), specifying the protocol (`canopen` / `ethercat`) and node address:

- **CANopen**: When using a GCAN USB-CAN adapter on Windows, first install the GCAN device driver and download the ECanVCI DLL matching your Python architecture from GCAN's website into `communication/vendor/windows/{x64,x86}/` (or set the `ZEROERR_ECAN_DLL` environment variable); see the [GCAN Runtime Setup Guide](vendor/README.md). Default parameters: device type 4, adapter index 0, channel 0, bitrate 1 Mbit/s. On macOS or with other adapters, use `slcan`, `gs_usb`, or other `python-can` backends through the CLI toolkit.
- **EtherCAT**: Use a dedicated wired Ethernet NIC with Npcap (on Windows, enable **WinPcap API-compatible Mode**; on macOS, use native system BPF) and select slaves by 1-based physical topology order. Probing initializes the master and puts the bus into configuration state; if a master is already running, read through that master.
- Both EtherCAT and offline digital-twin simulation skip GCAN installation completely.

`device.py` (`read_status()`) reads objects sequentially and records the host UTC completion timestamp (`timestamp_utc`, with `sampled_together=False`). Both CANopen and EtherCAT return CiA402 `Statusword` (`0x6041`), `ModeDisplay` (`0x6061`), `Pos` (`0x6064`), `SpdActual` (`0x606C`), `CurrentActual` (`0x6078`), and `ErrorCode` (`0x603F`), along with the decoded drive fault text from [fault_lookup.py](fault_lookup.py). Sequential SDO polling is intended for status inspection; use periodic synchronized PDO capture for high-rate or synchronized multi-axis waveform analysis.

## Multi-Axis CSP on Production Modules

The Mecha and Great Wave examples demonstrate offline trajectory planning, optimization, and closed-loop replay. The simulation assumes all six axes apply the next set of position targets simultaneously every 1.25 ms. For hardware deployment, implement cyclic synchronized master communication for your chosen industrial bus:

| Bus | How All Axes Adopt the Same Target Set in Each Cycle |
|---|---|
| CANopen | Map Target Position `0x607A` to each axis's synchronous RxPDO. The master sends all axis targets for the current cycle and then broadcasts `SYNC`, so all axes update their targets on the same `SYNC`. Cycle period depends on bus bitrate, axis count, and frames per cycle. |
| EtherCAT | Map `0x607A` to each axis's RxPDO, enable Distributed Clocks (DC), and configure slave `SYNC0` period and phase. The master delivers each cycle's target set to all axes prior to the corresponding `SYNC0`. |

`sequence_relative` and `apply_tick` in the example files specify the offline target order and intended application timestamps. Implement these timings at a cycle period supported by your hardware; if your cycle period differs from 1.25 ms, regenerate and replay the trajectory at the actual period first. On hardware, verify when the drive actually latches the target—host transmit timestamps only indicate when frames leave the PC.

For detailed configuration, see `eRob CANopen and EtherCAT User Manual v1.10` from the [ZeroErr Download Page](https://www.zeroerr.cn/download/eRob.html): Section 3.7.1 (PDO Transmission Type), Section 4.5 (DC & SYNC0), and Section 5.5 (CSP).

## Time Alignment of Multi-Axis Feedback

Have your master archive per-axis feedback by synchronous cycle number, then read back by cycle index and node (for example, one column per axis for a given cycle row before computing end-effector pose).

- **CANopen**: The master broadcasts `SYNC` periodically, and each node sets its TxPDO transmission type to `1` (transmit on every `SYNC`). The master collects every node's PDO within that sync window and groups them into the same cycle. CAN frames traverse the bus sequentially; actual internal sampling instants of position, current, and other signals inside the drive are determined by firmware.
- **EtherCAT**: The master enables Distributed Clocks (DC) and configures all slaves with a unified `SYNC0` cycle and sampling phase, saving each cycle's TxPDO inputs per axis. Sensor sampling phase is also affected by slave input delay.

Sequential reads via [device.py](device.py) (`read_status()`) or CLI SDO commands query the selected node's objects one by one and record the host completion time, which is suitable for status observation; for periodic logging, use the CLI `capture` command (PDO/SDO). For synchronized bus configuration, refer to "Transmission Type" (CANopen) and "DC Mode" (EtherCAT) in the official communication manual.

## Sending Commands & Interpreting Feedback (CiA402)

| Motion Quantity | CANopen / EtherCAT (CiA402) |
|---|---|
| Position | PP mode `1`: `0x607A` is the absolute target; `0x6081`/`0x6083`/`0x6084` set profile velocity, acceleration, and deceleration. Triggered by a rising edge on Controlword bit 4 and acknowledged by Statusword bit 12. CSP mode `8` writes `0x607A` cyclically over PDO. |
| Velocity | PV mode `3` or CSV mode `9`; velocity target is `0x60FF`. |
| Current / Torque | PT mode `4` or CST mode `10`; the torque command in `0x6071` is converted by the drive to a current command, as production modules close the current loop. Raw actual current `0x6078` must be multiplied by `0x6075` rated current (mA) and divided by `1000` to obtain mA. |

In CiA402, `0x6060`/`0x6061` are requested/actual operation modes, and `0x6040`/`0x6041` are Controlword/Statusword. While disabled, configure the operation mode and initial target, then step through `0x0006 → 0x0007 → 0x000F`, confirming each transition via Statusword. Read faults from `0x603F`. Monitor communication timeouts, drive faults, Controlword state transitions, and brake status independently. Refer to the official manual for PDO mapping/startup, mode-switching constraints, and brake timing. CANopen SDO request/response COB-IDs are `0x600 + node` and `0x580 + node` with little-endian scalar encoding. EtherCAT uses CoE SDO for acyclic object access and continuous cyclic RxPDO/TxPDO frames for process data.

## Fault Lookup & Reference Scope

Select the reporting source first, then look up the numeric code—drive `ErrorCode` and bus protocol status registers use independent code spaces. For example, reading `0x8500` from drive `0x603F` indicates that position following error exceeded the configured threshold. Use [fault_lookup.py](fault_lookup.py) (`explain()` / `explain_drive()`) to look up codes by source, or read the decoded drive fault string returned directly by [device.py](device.py) (`read_status()`).

| Reporting Register / Source | Lookup Group | Code Count |
|---|---|---:|
| `ErrorCode` / `0x603F` | Drive errors | 213 |
| `ConFlt` | Controller faults | 78 |
| `WarnCode` | Drive warnings | 9 |
| `CANopen EMCY` | CANopen emergency messages | 9 |
| `EtherCAT AL Status Code` | Slave application-layer status | 53 |
| `SDO Abort Code` | CANopen / EtherCAT CoE object access result | 34 |

**Shared-code example:** Load encoder fault `0x730F` means low multi-turn backup battery voltage when accompanied by `ConFlt=3110`, or wrong data length returned by the Tamagawa encoder when accompanied by `ConFlt=3116`. [fault_lookup.py](fault_lookup.py) returns both discrimination criteria together when looking up `0x730F`.

**OEM-defined scope:** Seventeen dedicated codes (`0x5114–0x5119`, `0x5441–0x5445`, and `0x5454–0x5459`) are defined only to the power-rail, contact, or fuse category. The exact fault location of `0x7304` and `0x7308` depends on the installed encoder model. `0xFF03–0xFF07` have documented meanings, while their warning-reporting channel in the current firmware remains to be confirmed.

See [requirements.txt](../requirements.txt) for Python runtime dependencies. ZeroErr and GCAN retain all rights to their respective files and software. [ZeroErr Official Downloads](https://www.zeroerr.cn/download/eRob.html)
