# ZeroErr Module Standard-Protocol Communication Toolkit (Agent Edition)

**English** | **[简体中文](README_zh.md)**

Integrates standard **CANopen** and **EtherCAT** industrial protocols on Windows and macOS: automatic connection and protocol discovery, parameter read/write, motion control, and data capture. Shares the same production firmware `X5072917X` standard-protocol dictionaries and device description files (`../reference/canopen.json` 250 entries, `../reference/ZeroErr Driver_V1.5.eds`, `../reference/ethercat.json` 236 entries, `../reference/ZeroErr Driver_V3.2.0.xml`) with the repository's Python communication modules (`../device.py`, `../fault_lookup.py`). On macOS, EtherCAT connects over a wired Ethernet interface and CANopen uses SLCAN / `gs_usb`-compatible adapters.

> Proprietary Custom-CAN protocol and on-board Recorder tooling are not included in this public toolkit; please request them separately from ZeroErr if needed.

## When the User Says "Wiring Is Connected"

The agent runs a single command directly:

```powershell
python -B scripts/zeroerr.py detect
```

The command inspects wired Ethernet interfaces and CAN adapters. CANopen scans Node IDs `1–64` by default, reading the CANopen Identity object (`0x1018:1`) to confirm a module; EtherCAT probes slaves on wired Ethernet interfaces. On Windows, GCAN USB-CAN is used by default (place official DLLs per the [GCAN Setup Guide](../vendor/README.md)); on macOS, `gs_usb` is enumerated automatically while SLCAN requires an explicitly specified serial port. Protocol probing runs serially with only one receiver at a time. Discovery is strictly read-only and never sends motion, enable, save, or reset commands.

When multiple links or multiple node addresses respond, ask the user which target to control; never assume two different links belong to the same module.

- `ready`: A unique device was found. Continue the user's task using `selected.command_prefix` and `next_command` with the returned address; do not scan again.
- `ethercat_setup_required`: A wired Ethernet link is up; install PySOEM or resolve permissions per `requirements`. If Npcap is missing on Windows, install it from the [Npcap website](https://npcap.com/#download) with **WinPcap API-compatible Mode** checked. macOS uses BPF and does not install Npcap.
- `can_setup_required`: Specify the SLCAN serial port, or install `gs_usb` / GCAN runtime dependencies; listed serial ports are candidates only—never send CAN commands automatically to arbitrary serial devices.
- `select_device`: Multiple devices responded; ask the user which device to control.
- `no_device`: Inspect the returned interface errors, module power supply, and cabling.

Ordinary network link-up status and EtherCAT slave responses are reported separately; EtherCAT is confirmed only when a slave responds. If this toolkit's EtherCAT service is already running, reuse it to query status while keeping motion uninterrupted.

## Runtime Environment

- Common: 64-bit Python 3.11+ (Windows x64 or native macOS Intel / Apple Silicon Python).
- Windows CANopen (GCAN): Install the GCAN USB-CAN system driver and download official ECanVCI DLLs matching your Python bitness (`ECanVci64.dll` + `CHUSBDLL64.dll` or 32-bit equivalents) from the [GCAN website](https://www.gcan.com.cn/3d05/222b/fb1d/f582/3816) following the [GCAN Runtime Setup Guide](../vendor/README.md). Defaults: type 4, index 0, channel 0, 1 Mbps.
- macOS CANopen: SLCAN (e.g., Lawicel protocol firmware) or `gs_usb`/candleLight-compatible adapters; `gs_usb` also requires `libusb` and `canopen/requirements-gs-usb.txt`. Windows GCAN DLLs do not run on macOS.
- EtherCAT: `pysoem>=1.1.12`; Windows additionally requires Npcap, and macOS requires a wired Ethernet port with BPF access permission.

```powershell
python -m pip install -r requirements.txt
```

Npcap is installed separately by the user; deployment count and redistribution follow the [Npcap official license](https://npcap.com/oem/).

### macOS Setup & Wiring

#### Connection Method & Official Documentation

The [ZeroErr Official Download Page](https://www.zeroerr.cn/download/eRob.html) provides CANopen / EtherCAT communication manuals, EDS/ESI files, and wiring instructions; the downloadable eTuner utility is labeled for Windows. The current public download page does not provide a dedicated macOS GUI, USB-CAN driver, or Mac-specific adapter recommendation.

This toolkit implements the macOS entrypoint based on the public EtherCAT object definitions and wiring specifications using macOS-compatible [PySOEM](https://pypi.org/project/pysoem/). Connection topology: **Mac wired Ethernet port → EtherCAT IN → EtherCAT module**. If your Mac lacks a built-in Ethernet port, use a macOS-supported USB-C/Thunderbolt wired Ethernet adapter; power the module separately per spec. Connect directly to the module—do not go through Wi-Fi, a router, or a standard switch, and do not assign an IP address to the module. CAN-variant modules still require a CAN adapter and cannot use EtherCAT simply by swapping cables.

SLCAN / `gs_usb` are optional compatible backends and are not adapters officially recommended by ZeroErr.

#### EtherCAT Quick Start

Run from this toolkit directory once macOS recognizes the wired NIC as `enX`:

```bash
python3 -m venv .venv
.venv/bin/python -m pip install -r requirements.txt
.venv/bin/python scripts/zeroerr.py detect
```

If EtherCAT reports insufficient BPF permissions, run `sudo "$(pwd)/.venv/bin/python" scripts/zeroerr.py detect`. Use the same `sudo` Python invocation for `connect` when starting the communication service; once running, a regular user can invoke local `state`, motion, capture, and `close` commands.

```bash
# en5 is an example; use the actual interface returned by detect
sudo "$(pwd)/.venv/bin/python" scripts/zeroerr.py ethercat --interface en5 --slave 1 connect
.venv/bin/python scripts/zeroerr.py ethercat --slave 1 state read Pos ErrorCode
.venv/bin/python scripts/zeroerr.py ethercat --slave 1 close
```

#### Optional macOS CANopen Connection

Verify that your adapter supports SLCAN or `gs_usb`, then install optional dependencies (not needed when using EtherCAT only):

```bash
brew install libusb  # needed for gs_usb only
.venv/bin/python -m pip install -r canopen/requirements-gs-usb.txt

# SLCAN: specify the adapter's serial port explicitly, then discover CANopen nodes
.venv/bin/python scripts/zeroerr.py detect --can-interface slcan --can-channel /dev/cu.usbmodemXXXX
# gs_usb: use the device index returned by canopen adapters
.venv/bin/python scripts/zeroerr.py canopen adapters
.venv/bin/python scripts/zeroerr.py canopen --interface gs_usb --channel 0 --can-id 3 state read ProductCode Statusword
```

CANopen interface settings can be reused via the `ZEROERR_CAN_INTERFACE` and `ZEROERR_CAN_CHANNEL` environment variables. SLCAN serial baud rate is configured via `--serial-baud`, separate from the 1 Mbps CAN bus bitrate.

macOS EtherCAT communication has been hardware-verified; macOS CANopen has not yet been tested on hardware due to lack of a macOS-compatible USB-CAN adapter. Both operating systems record actual capture timestamps; standard desktop OSes do not guarantee hard real-time cycle determinism.

## Using the Discovered Connection

The unified entrypoint forwards subsequent commands directly to the corresponding protocol CLI, preserving each protocol's units and arguments.

```powershell
# CANopen: use the discovered adapter and CAN ID
python scripts/zeroerr.py canopen --interface ecan --channel 0 --can-id 3 state read ProductCode Statusword SpdActual

# EtherCAT: use the discovered NIC GUID and slave index
python scripts/zeroerr.py ethercat --interface '{NIC_GUID}' --slave 1 connect
python scripts/zeroerr.py ethercat --slave 1 state read Pos SpdActual RatedCurrent ErrorCode
python scripts/zeroerr.py ethercat --slave 1 motion velocity --speed 10000
python scripts/zeroerr.py ethercat --slave 1 capture --seconds 5 --output results/run.csv
python scripts/zeroerr.py ethercat --slave 1 stop
python scripts/zeroerr.py ethercat --slave 1 close
```

After discovery, reuse the returned command prefix for the user's task. EtherCAT capture keeps the current motion running by default; pass `--stop-after-capture` or run `stop` to halt. CANopen capture and timed motion require an explicit `--after stop` or `--after preserve`. Parameter saving and fault reset use each protocol's dedicated subcommands without issuing a firmware Reset.

## CANopen

Object names, indices, and units come from the shared official EDS and production firmware dictionary (`../reference/ZeroErr Driver_V1.5.eds` + `../reference/canopen.json`).

```powershell
python scripts/zeroerr.py canopen dictionary SpdActual
python scripts/zeroerr.py canopen --interface ecan --channel 0 --can-id 3 state read VendorId ProductCode Statusword Pos
# Run velocity mode for 5 s and stop; pass --after preserve if the user wants to keep running
python scripts/zeroerr.py canopen --interface ecan --channel 0 --can-id 3 motion velocity --speed 10000 --seconds 5 --after stop --output results/canopen.csv
# Capture ongoing motion while preserving current state
python scripts/zeroerr.py canopen --interface ecan --channel 0 --can-id 3 capture --seconds 5 --after preserve --output results/read.csv
python scripts/zeroerr.py canopen --interface ecan --channel 0 --can-id 3 stop
```

Position mode uses `motion position --target 10000 --relative --speed 10000 --seconds 5 --after stop`; current mode uses `motion current --ma 100 --seconds 1 --after stop`. Fault reset is `fault-reset`, persistent storage is `save`, and regular parameter writes use `state write NAME=VALUE` (writes to RAM and reads back).

`capture --method sdo` polls objects; `--method pdo` captures the existing PDO mapping. To change mapping during a user-authorized disabled configuration phase, run `pdo-config`—see [CANopen Communication Reference](canopen/references/communication.md). Different SDO/PDO frames retain their own timestamps.

`0x6071`/`0x6077`/`0x6078` are in per-mille (‰) of rated current and do not directly represent load-side N·m. Position and velocity are in drive user units. Read-only Python example: [basic_canopen.py](examples/basic_canopen.py).

## Verification Status

| OS | CANopen | EtherCAT |
|---|---|---|
| Windows | Verified | Verified |
| macOS | Not yet tested (no compatible adapter available) | Verified |

Hardware verification above does not exhaustively cover every adapter model and operating condition; the unified standard-protocol entrypoint also provides full offline unit tests.

## Capabilities & References

| | CANopen | EtherCAT |
|---|---|---|
| Parameter read/write & velocity/position/current control | Shared production CANopen dictionary (250 items, EDS + X5072917X) | Official ESI / CoE dictionary (236 items) |
| Continuous reading & capture | SDO / PDO, CSV | Continuous PDO, CSV |
| Motion target | Explicit Node ID | Single slave |

- [CANopen Communication Reference](canopen/references/communication.md), [Shared Production CANopen Dictionary](../reference/canopen.json), [Official EDS V1.5](<../reference/ZeroErr Driver_V1.5.eds>), [Read-Only Example](examples/basic_canopen.py).
- [EtherCAT Guide](ethercat/README.md), [CoE Communication Reference](ethercat/references/communication.md), [Shared EtherCAT Dictionary](../reference/ethercat.json), [Official ESI V3.2.0](<../reference/ZeroErr Driver_V3.2.0.xml>), [Basic Control Example](ethercat/examples/basic_communication.py).
- [Agent Skill Entry](SKILL.md), [Documentation & Software Sources](SOURCES.md), [Third-Party Dependencies](THIRD_PARTY.md), [GCAN Official Runtime Setup Guide](../vendor/README.md).
- Discovery outputs JSON to the terminal; captured data is written to the specified CSV path.

## Self-Troubleshooting & Official Manuals

Call existing subcommands directly. When encountering uncovered communication errors or needing detailed parameter definitions, consult the bundled [Fault Dictionary](../reference/faults.json), EDS/ESI files, and [Page-by-Page User Manual Text Index](../../knowledge/manual_pages.json) first; download full official PDF manuals (`eRob CANopen and EtherCAT User Manual v1.10`, `eRob Robotic Joint Module User Manual`) from the [ZeroErr Official Download Page](https://www.zeroerr.cn/download/eRob.html).

## Offline Tests

```powershell
python -B -m unittest discover -s tests -v
python -B -m unittest discover -s canopen/tests -v
python -B -m unittest discover -s ethercat/tests -v
```
