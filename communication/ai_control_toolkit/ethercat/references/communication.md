# ZeroErr EtherCAT Communication Reference

**English** | **[简体中文](communication_zh.md)**

## Common Objects

| Object | Alias | Meaning & Unit |
|---|---|---|
| `0x1008` | `DeviceName` | Device name |
| `0x1009` / `0x100A` | `HardwareVersion` / `SoftwareVersion` | Hardware / software version strings |
| `0x1018:1–4` | `VendorId`, `ProductCode`, `SerialNumber`, etc. | Identity record |
| `0x2422` | `FirmwareVersion` | Numeric firmware version |
| `0x6040` / `0x6041` | `Controlword` / `Statusword` | CiA402 Controlword / Statusword |
| `0x603F` | `ErrorCode` | Drive fault code (interpreted in hex) |
| `0x6060` / `0x6061` | `OperationMode` / `ModeDisplay` | Requested / actual mode: 1 PP, 3 PV, 4 PT, 8 CSP, 9 CSV, 10 CST |
| `0x6064` / `0x606C` | `Pos` / `SpdActual` | User position (count), velocity (count/s) |
| `0x607A` / `0x60FF` | `TargetPosition` / `Speed` | Target position (count), velocity (count/s) |
| `0x6081` / `0x6083` / `0x6084` | `ProfileVelocity` / `Accel` / `Decel` | Profile velocity, acceleration, deceleration |
| `0x6071` | `TargetTorque` | Target current, per-mille (‰) of rated current |
| `0x6077` / `0x6078` | `TorqueActual` / `CurrentActual` | Actual current, per-mille (‰) of rated current |
| `0x6075` | `RatedCurrent` | Rated current (mA) |
| `0x6079` | `VBus` | DC bus voltage (mV) |
| `0x20A0` | `AuxiliaryPosition` | Auxiliary position (count) |
| `0x2240` / `0x2241` | `MotorEncPos` / `DualEncoderDifference` | Motor encoder position / dual-encoder difference |
| `0x1010:1` | `StoreParameters` | Write `0x65766173` to save; status 1=in progress, 2=done |

Read data types in the raw dictionary are provided by the ESI; strings are decoded using the actual returned length. Non-CoE CAN register IDs cannot be used directly as EtherCAT CoE indices.

## Communication Guidelines

- One continuous service owns PDO and CoE traffic on a given network interface; query parameters through that service during motion so cyclic frames continue uninterrupted.
- Windows defaults to Free-run mode by configuring `0x1C32:1` and `0x1C33:1` to `0`. After PDO configuration, exchange cyclic frames continuously and request `OP`; send the `OP` state request once and wait for transition completion. DC mode requires tight host cycle determinism; Windows scheduler jitter can trigger `0x001A` synchronization errors.
- Mode-switching sequence: zero target → disable → select mode → confirm mode → CiA402 enable; send nonzero targets only after mode switching completes.
- When disabling this drive, `0x6041` updates first, followed by internal brake engagement and power-stage shutoff. During mode transitions, monitor `0x60FE` bit 0 for actual brake output state and wait for the drive's required 300 ms shutoff interval before re-enabling; `0x4602` is the brake-release command, not actual brake status.
- PP mode uses absolute position commands triggered by a rising edge on bit 4. `--relative` adds the displacement to the current measured position on the host before sending the absolute target.
- `fault-reset` uses `0x6040` bit 7. `0x730F` (decimal `29455`) indicates low load-encoder multi-turn backup battery voltage; if it reappears after reset, resolve the battery and encoder alarm rather than treating it as a stale shutdown code.
- Capture and live monitor keep motion running after finishing. If an actual drive fault or consecutive PDO communication failures occur, the service revokes motion output and reports the fault.
- Host CSV logs actual reception timestamps; before running high-frequency harmonic analysis, verify that sampling rate, timing jitter, and observed channels meet measurement requirements.

## Official References

- **CANopen / EtherCAT Communication Manual v1.10**: Download the PDF from the [ZeroErr Official Download Page](https://www.zeroerr.cn/download/eRob.html) or the [direct website link](https://www.zeroerr.cn/d/file/download/eRob%20CANopen%20and%20EtherCAT%E7%94%A8%E6%88%B7%E6%89%8B%E5%86%8Cv1.10.pdf).
- **Robotic Joint Module User Manual**: Page-by-page searchable text is in [manual_pages.json](../../../../knowledge/manual_pages.json); download the latest complete PDF from the [ZeroErr Official Download Page](https://www.zeroerr.cn/download/eRob.html).
- **EtherCAT Slave Information (ESI)**: The sole shared XML in this repository is [ZeroErr Driver_V3.2.0.xml](<../../../reference/ZeroErr Driver_V3.2.0.xml>), and the normalized CoE dictionary is [ethercat.json](../../../reference/ethercat.json); the original archive can be downloaded from the [ZeroErr Website](https://www.zeroerr.cn/download/eRob.html).
- [ZeroErr Official Download Page](https://www.zeroerr.cn/download/eRob.html): Check for the latest official manuals and device description files.
- [PySOEM Documentation](https://pysoem.readthedocs.io/en/stable/).
- [Npcap Download & License](https://npcap.com/).

## On-Demand Detailed References for Agents

Call existing commands directly. When encountering communication errors not covered by this toolkit, or when a task requires new workloads or capture channels, consult the bundled [Fault Dictionary](../../../reference/faults.json), [Official ESI](<../../../reference/ZeroErr Driver_V3.2.0.xml>), and [Page-by-Page User Manual Text](../../../../knowledge/manual_pages.json) first. If the full PDF manual or newer official files are needed, open the ZeroErr Download Page and download **eRob CANopen and EtherCAT User Manual** and the **EtherCAT ESI** under the Communication Manuals section.

| Current Need | Where to Look & Action Path |
|---|---|
| Communication failure, unable to enter `OP`, PDO drop | Diagnose using the returned slave state, AL Status Code, WKC, and exception message; search the communication manual for EtherCAT state machine, synchronization, PDO, SDO, and the corresponding error code. Check PySOEM documentation for API and exception semantics. |
| Drive fault or unable to enable | Look up the `0x603F` error code in the communication manual for causes and remedies, alongside `0x6041` Statusword and `0x6040` Controlword. Interpret drive error codes separately from EtherCAT AL Status Codes. |
| Designing custom motion & capture | Check target quantities, units, and Controlword sequences for PP/PV/PT or synchronous modes; verify index, subindex, type, bit length, PDO-mappable attribute, and cycle requirements for desired channels. Search keywords: `SDO`, `PDO`, `0x1C12`, `0x1C13`, `RxPDO`, `TxPDO`, object dictionary. |

Compose workloads from the supported motion and capture commands. When extending fixed PDO channels, update mapping, encoding/decoding, and CSV columns within the existing continuous communication service according to the manual and ESI while reusing the same master; report the new channel as ready only after verifying a real capture. If direct download URLs change, locate the documents by title on the official download page.
