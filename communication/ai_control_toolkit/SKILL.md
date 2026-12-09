---
name: zeroerr-module-communication
description: Discover and control ZeroErr joint modules through CANopen or EtherCAT on Windows and macOS. Use for connected-module identification, parameter access, motion, and data capture with this standard-protocol toolkit.
---

# ZeroErr Module Standard-Protocol Communication (CANopen / EtherCAT)

**English** | **[简体中文](SKILL_zh.md)**

When the user indicates that wiring is connected, run `python -B scripts/zeroerr.py detect`. The entrypoint performs read-only probing across connected wired Ethernet interfaces and CAN adapters (CANopen scans Node IDs `1–64` by default). Follow `selected.command_prefix` and `next_command` for subsequent tasks and reuse the discovered address.

## Connection Selection

- `ready`: A unique connection address has been identified; reuse the returned address for the task without scanning again.
- `select_device`: Multiple addresses or multiple links responded; ask the user which device to control. Never assume a CANopen node and an EtherCAT slave are the same physical device based on model name.
- `ethercat_setup_required`: Configure the environment per the returned `requirements`. If Npcap is missing on Windows, provide https://npcap.com/#download and instruct enabling **WinPcap API-compatible Mode**; wait for user confirmation before installation. macOS uses BPF permissions and does not install Npcap.
- `can_setup_required`: Resolve adapter drivers/dependencies (Windows GCAN adapters require downloading bitness-matched DLLs from GCAN per the [GCAN Setup Guide](../vendor/README.md)); SLCAN serial port candidates must be confirmed by the user—never treat an arbitrary USB serial port as a CAN adapter.
- `no_device`: Troubleshoot based on the returned interface errors, power supply, wiring, and bitrate. An `Up` Ethernet link only indicates physical link status; EtherCAT is confirmed only when a slave responds.

## Command Entrypoints

| Route | Capabilities & References |
|---|---|
| `scripts/zeroerr.py canopen` | Shared production CANopen dictionary (250 items), official EDS V1.5, CiA402, SDO/PDO capture; see [README](README.md#canopen) and [Communication Reference](canopen/references/communication.md) |
| `scripts/zeroerr.py ethercat` | Official ESI V3.2.0, CoE, continuous PDO, motion & capture; see [EtherCAT Guide](ethercat/README.md) |

Each adapter or network interface must be owned by a single receiver. Probing runs protocols serially during discovery; during operation, use the selected route and never switch protocols automatically mid-control. Reuse an existing EtherCAT service if one is already running instead of reconnecting.

The two protocols maintain independent object dictionaries, control entrypoints, and capture parameters. Consult the respective dictionary and official manual when translating tasks. Handle post-capture motion explicitly according to user intent and each route's flags; `--after stop|preserve` is required for CANopen.

See [README.md](README.md) for runtime environment, wiring, and examples, and [SOURCES.md](SOURCES.md) for code and reference scope. Parameter saves must be invoked explicitly; fault resets use CiA402 bit 7 and never invoke a firmware Reset.
