# ZeroErr EtherCAT Module Communication Toolkit (Agent Edition)

**English** | **[简体中文](README_zh.md)**

Connects to ZeroErr EtherCAT modules through a wired Ethernet interface on Windows or macOS, providing slave discovery, CoE parameter read/write, velocity/position/current control, live monitoring, and PDO data capture. The motion service runs continuously and keeps the current motion running after capture finishes; use `stop` to halt motion, `disable` to disable the drive, and `close` to stop and shut down the service.

## Installation

1. Install 64-bit Python.
2. On Windows, install Npcap from the [Npcap Website](https://npcap.com/) with **WinPcap API-compatible Mode** checked; macOS uses native system BPF and does not install Npcap.
3. From this toolkit directory, run:

```powershell
python -m pip install -r requirements.txt
```

Npcap is installed separately by the user under its own license; this package provides the download link only. The free edition typically allows up to 5 systems per organization; for bulk deployment or product redistribution, refer to the [Npcap OEM License](https://npcap.com/oem/).

Connect an Ethernet cable from your PC's wired NIC directly to the module's **EtherCAT IN** port. Motion control and PDO capture in this entrypoint target a single slave; `discover` and offline CoE dictionary queries can list multiple entries.

The [ZeroErr Official Website](https://www.zeroerr.cn/download/eRob.html) publicly provides the EtherCAT communication manual and ESI files, while eTuner is labeled for Windows. This toolkit's macOS implementation is built on those public protocol specifications and PySOEM, with no dependency on eTuner or USB-CAN. If your Mac lacks a built-in Ethernet port, use a macOS-supported USB-C/Thunderbolt wired Ethernet adapter connected directly to `EtherCAT IN`; power the module separately and do not configure an IP address on the module.

On macOS (Intel / Apple Silicon), use native Python 3.10+ and the `enX` interface name. First run `python scripts/zeroerr_ethercat.py adapters` and choose the wired NIC by description. When BPF permissions are insufficient, run `discover`, `connect`, or `serve` with `sudo` and the absolute path to your virtual environment's Python; once the service is running, all remaining commands can be invoked as a regular user:

```bash
sudo /abs/path/.venv/bin/python scripts/zeroerr_ethercat.py --interface en5 discover
sudo /abs/path/.venv/bin/python scripts/zeroerr_ethercat.py --interface en5 --slave 1 connect
python scripts/zeroerr_ethercat.py --slave 1 state read Pos ErrorCode
python scripts/zeroerr_ethercat.py --slave 1 close
```

Replace `en5` with the actual discovered interface name. EtherCAT communication has been user-verified on both Windows and macOS (specific NIC models, control modes, and capture scenarios were not individually cataloged). Free-run mode is the default; both requested and actual cycle intervals are logged, and desktop OSes do not guarantee hard real-time determinism.

## Shortest Workflow

```powershell
# List network adapters and pick the wired NIC name or GUID connected to the module
python scripts/zeroerr_ethercat.py adapters

# Discover slaves; EtherCAT uses topology index rather than CAN ID
python scripts/zeroerr_ethercat.py --interface '{NIC_GUID}' discover

# Start the continuous background service (default: Free-run, requested cycle 2 ms)
python scripts/zeroerr_ethercat.py --interface '{NIC_GUID}' --slave 1 connect

# Read parameters
python scripts/zeroerr_ethercat.py --slave 1 state read FirmwareVersion Pos SpdActual RatedCurrent ErrorCode

# Velocity mode; speed is 0x60FF in count/s
python scripts/zeroerr_ethercat.py --slave 1 motion velocity --speed 10000 --accel 100000 --decel 100000

# Capture for 5 s; motion continues after capture completes
python scripts/zeroerr_ethercat.py --slave 1 capture --seconds 5 --output results/pv.csv

# Explicitly stop motion
python scripts/zeroerr_ethercat.py --slave 1 stop

# Stop, disable, and close the communication service
python scripts/zeroerr_ethercat.py --slave 1 close
```

Omitting `--accel` or `--decel` preserves the module's existing values. `--port` defaults to `8792`, and the service listens on localhost only. `serve` can be used in place of `connect` to keep the service running in the foreground terminal. All online commands execute serially through the single service. Windows defaults to drive-supported Free-run mode where internal motion control still runs on the drive and the host exchanges targets and feedback cyclically. `--sync dc` is provided for environments with matching cycle-timing precision.

## Additional Commands

```powershell
# Read and write ordinary parameters; writes include live readback and modify RAM only by default
python scripts/zeroerr_ethercat.py --slave 1 state read Accel Decel
python scripts/zeroerr_ethercat.py --slave 1 state write Accel=100000 Decel=100000
python scripts/zeroerr_ethercat.py --slave 1 state read 0x1018:1 0x1018:4

# Search the dictionary by alias, name, or index
python scripts/zeroerr_ethercat.py dictionary position

# Absolute position, or relative displacement (+10000 count from current measured position)
python scripts/zeroerr_ethercat.py --slave 1 motion position --target 100000 --speed 10000
python scripts/zeroerr_ethercat.py --slave 1 motion position --target 10000 --relative --speed 10000

# Profile Torque mode; input is target current in mA
python scripts/zeroerr_ethercat.py --slave 1 motion current --ma 500

# Monitor live values for 5 s without altering motion
python scripts/zeroerr_ethercat.py --slave 1 monitor --seconds 5 --interval-ms 100

# Stop motion automatically when capture finishes
python scripts/zeroerr_ethercat.py --slave 1 capture --seconds 5 --output results/run.csv --stop-after-capture

# Query status, disable drive, or execute standard CiA402 fault reset
python scripts/zeroerr_ethercat.py --slave 1 status
python scripts/zeroerr_ethercat.py --slave 1 disable
python scripts/zeroerr_ethercat.py --slave 1 fault-reset

# Invoke only when the user explicitly requests saving; completes when save status returns 2
python scripts/zeroerr_ethercat.py --slave 1 save
```

## Output

- Command results: Terminal JSON containing `ok`, live readings, or detailed error context.
- `capture`: CSV written to the specified path recording position, velocity, actual current, `0x6077`, auxiliary position, mode, Statusword, error code, target command, host timestamp, and WKC.
- `valid=1` indicates the frame's WKC matched the expected value; `valid=0` rows keep timestamps and commanded values without fabricating measured data.
- `host_time_s` is when the host received the PDO; `cycle_interval_s` is the host communication interval. Requesting 2 ms does not mean every sample is spaced by strictly 2 ms; the CSV preserves actual timestamps.
- `Pos`, `SpdActual`, and `Speed` are in CoE user coordinates (`count`, `count/s`); `MotorEncPos` is the independent motor encoder count readable via `state read`. Auxiliary position and motor encoder position are distinct objects.
- Per the official manual, both `CurrentActual` (`0x6078`) and `TorqueActual` (`0x6077`) are in per-mille (‰) of rated current and must not be treated directly as N·m: `CurrentActual_mA = CurrentActual × RatedCurrent / 1000`.
- CSV capture comes from continuous PDO exchange; FoE firmware upgrade and multi-slave motion are not yet provided.

## Troubleshooting & Custom Workloads

Use the existing CLI commands directly for supported capabilities. When encountering uncovered communication errors or extending motion/capture capabilities, agents should follow the [Detailed Reference Guide](references/communication.md#on-demand-detailed-references-for-agents) to check the bundled official ESI, fault code dictionary, and page-by-page manual text index first, and download the full official PDF manuals from ZeroErr's website when needed.

## Files

- `scripts/zeroerr_ethercat.py`: CLI entrypoint.
- `examples/basic_communication.py`: Example covering connect, read, motion, capture, and stop.
- `../../reference/ZeroErr Driver_V3.2.0.xml`: Shared original official ESI.
- `../../reference/ethercat.json`: Shared normalized CoE indices, subindices, data types, access attributes, and aliases.
- [references/communication.md](references/communication.md): Common objects, communication guidelines, and official reference links.
- `tests/test_toolkit.py`: Offline unit tests requiring no hardware.

```powershell
python -B -m unittest discover -s tests -v
```
