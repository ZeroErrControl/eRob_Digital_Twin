# macOS Wiring, Installation & Permissions

Engineering candidate `V2.1.0-rc3-gcan212-identity` adds GCAN-212 dual-interface assisted identity reading — see [Optional CAN Identity Entry](../ethercat/references/communication.md#optional-can-identity-read). That entry issues six fixed read-only queries and never unlocks control permissions. **Always run `selfcheck` first on a new Mac** (see Installation below). macOS + CAN uses **GCAN-212 over Ethernet** (see [GCAN-212 Setup Guide](gcan212.md)), while existing CANopen control commands retain the per-command `--gcan-allow-control` rule. The macOS branch, NIC binding, and new assisted entry have been verified offline only and have not yet been tested on live macOS hardware. Legacy SLCAN / `gs_usb` paths remain available; never probe a GCAN-212 Ethernet link as an EtherCAT interface.

## Choosing a Connection Method

| Interface | Physical Connection | Software Requirements |
|---|---|---|
| EtherCAT | Mac wired Ethernet port or macOS-supported USB-C / Thunderbolt Ethernet adapter → module `EtherCAT IN` | 64-bit native Python, PySOEM, BPF permissions |
| CANopen / GCAN-212 | Mac wired Ethernet → GCAN-212 → module CAN | `canopen/requirements.txt`; recommended gateway IP `169.254.212.10/16` allows direct connection with the wired NIC left on automatic IP (DHCP) |
| CANopen / SLCAN | Mac USB → SLCAN-capable USB-CAN adapter → module CAN | `python-can`, `pyserial`, plus adapter serial driver as required |
| CANopen / `gs_usb` | Mac USB → `gs_usb`-compatible USB-CAN adapter → module CAN | `python-can`, `gs_usb`, `libusb` |

EtherCAT and CANopen are separate entry points. Supply module power independently; EtherCAT uses raw wired Ethernet frames without assigning a module IP and never runs over Wi-Fi. Always use the actually discovered `enX` interface name — never assume `en0` is wired Ethernet. Bundled Windows DLLs cannot be used on macOS.

## Installation

Run from the toolkit root directory (the directory containing `requirements.txt`). Use native-architecture Python 3.10+: `arm64` on Apple Silicon or `x86_64` on Intel, ensuring Python and all installed packages share the same architecture (Python running under Rosetta translation fails `selfcheck`).

```bash
python3 -m venv .venv
.venv/bin/python -m pip install -r requirements.txt
.venv/bin/python scripts/zeroerr.py selfcheck
.venv/bin/python scripts/zeroerr.py selfcheck --ethercat
.venv/bin/python scripts/zeroerr.py selfcheck --gateway 169.254.212.10
```

For EtherCAT-only setups, install `-r ethercat/requirements.txt` instead. If `pip` reports missing build tools, install Xcode Command Line Tools (`xcode-select --install`) after user confirmation. `selfcheck` is strictly read-only and never installs packages or changes settings: it reports Python version/architecture, dependencies, wired NICs, and BPF access; `--ethercat` makes `pysoem`, BPF, and a wired NIC mandatory, and `--gateway` adds a GCAN-212 direct-link check. On first access to GCAN-212, macOS may prompt to allow finding and connecting to devices on the local network — click **Allow** (if previously denied, enable the terminal app under **System Settings → Privacy & Security → Local Network**).

## EtherCAT: Start the Service Once, Operate as a Normal User

```bash
.venv/bin/python scripts/zeroerr.py ethercat adapters
.venv/bin/python scripts/zeroerr.py detect
```

`adapters` lists NICs, and `detect` inspects existing EtherCAT services read-only without initializing a new bus. Identify the wired NIC first; `discover` below initializes station addresses and AL state across the entire chain, and `connect` additionally writes PDO/Sync settings and continuously sends control outputs — neither is a pure read. Only after obtaining operator authorization to initialize that chain, run in the user's terminal (substituting the actual wired interface for `en5`). `sudo` grants BPF access only and does not substitute for initialization authorization; the user enters the password directly in the terminal.

```bash
sudo "$(pwd)/.venv/bin/python" scripts/zeroerr.py ethercat --interface en5 --allow-init discover
sudo "$(pwd)/.venv/bin/python" scripts/zeroerr.py ethercat --interface en5 --allow-init connect
```

`connect` starts the background persistent PDO service for the entire chain and continues running after returning. Subsequent commands run as a normal user against that service (default localhost port `8792`):

```bash
.venv/bin/python scripts/zeroerr.py ethercat --interface en5 status
.venv/bin/python examples/basic_ethercat.py --interface en5 --slave 1
.venv/bin/python scripts/zeroerr.py ethercat --interface en5 --slave 1 state read Pos SpdActual ErrorCode
```

Execute scenarios using operator-specified speed, acceleration/deceleration, standstill windows, and completion action. The example below runs velocity motion for 2 s, stops and confirms standstill (`--stop-window 291` ≈ 0.2°, `--stop-speed-window 291` ≈ 0.2°/s at 524288 counts/rev, supplied by the operator), captures 5 s, and closes the service:

```bash
.venv/bin/python scripts/zeroerr.py ethercat --interface en5 --slave 1 motion velocity --speed 2913 --accel 2913 --decel 2913 --seconds 2 --after stop --stop-window 291 --stop-speed-window 291
.venv/bin/python scripts/zeroerr.py ethercat --interface en5 --slave 1 capture --seconds 5 --output output/run.csv --after preserve
.venv/bin/python scripts/zeroerr.py ethercat --interface en5 close
```

`--after` must always be specified explicitly (including for `motion`); `motion --after stop` additionally requires `--seconds`, `--stop-window`, and `--stop-speed-window`, and `capture --after stop` requires `--stop-window` and `--stop-speed-window`. Standstill confirmation always checks both position and velocity: whenever `--stop-window` is supplied, or for position jobs (`move-wait`, `sequence`, `queue`, `multi-move`, whose stop window defaults to the stability threshold), `--stop-speed-window` (`count/s`, no default; 0.2°/s ≈ 291 at 524288 counts/rev, confirmed per model by the operator) is mandatory and omitted calls are rejected before any bus command is sent. `close` disables drives and shuts down the service; reconnecting requires BPF privilege again. Use `--port` to select another localhost port and pass the same port to follow-up commands. See [EtherCAT Communication Reference](../ethercat/references/communication.md) for the complete command set.

The service listens solely on `127.0.0.1` for local clients; it is not an authenticated multi-user or remote-control server — never forward this port over the network, and avoid launching a second EtherCAT master concurrently. CSV files are written by the service process, so a `sudo`-started service may create root-owned files; read them and write analysis outputs into a user-writable directory.

## CANopen: GCAN-212 or USB-CAN

GCAN-212 (leave wired NIC on automatic IP when gateway is pre-configured to `169.254.212.10`; for factory `192.168.1.10`, apply the temporary static IP shown in `gateway-check`'s `setup_guide` manually):

```bash
.venv/bin/python scripts/zeroerr.py gateway-check --gateway 169.254.212.10
.venv/bin/python scripts/zeroerr.py canopen --interface gcan212 --channel 169.254.212.10:4001 gateway-probe
.venv/bin/python scripts/zeroerr.py canopen --interface gcan212 --channel 169.254.212.10:4001 --can-ids 1,2 identity --expect-count 2
```

SLCAN (`--serial-baud` is the host-to-adapter serial baud rate, distinct from the CAN bus `--bitrate`; adjust for your hardware):

```bash
.venv/bin/python scripts/zeroerr.py canopen adapters
.venv/bin/python scripts/zeroerr.py canopen --interface slcan --channel /dev/cu.usbmodemXXXX --serial-baud 115200 --bitrate 1000000 discover
.venv/bin/python scripts/zeroerr.py canopen --interface slcan --channel /dev/cu.usbmodemXXXX --serial-baud 115200 --bitrate 1000000 --can-id 3 state read ProductCode Statusword Pos
```

`gs_usb` (install `libusb` via Homebrew after user confirmation):

```bash
brew install libusb
.venv/bin/python -m pip install -r canopen/requirements-gs-usb.txt
.venv/bin/python scripts/zeroerr.py detect --can-interface gs_usb --can-channel 0
.venv/bin/python scripts/zeroerr.py canopen --interface gs_usb --channel 0 --can-id 3 state read ProductCode Statusword Pos
```

Use actual discovered Node IDs (default scan range `1–64`). If connected hardware does not respond, verify bus bitrate, `CAN_H`/`CAN_L` wiring, termination resistors, power supply, and exclusive adapter access. Serial device candidates may belong to unrelated sensors — confirm a port is the SLCAN adapter before opening it.

## Rehearsing Without Hardware

```bash
.venv/bin/python scripts/zeroerr.py detect --can-interface virtual --can-channel 1
.venv/bin/python scripts/zeroerr.py ethercat --interface virtual:2 discover --expect-count 2
```

Offline simulation requires neither `pysoem`, BPF permissions, nor a physical NIC; outputs include `simulated: true` and must not be treated as hardware test records.

## Distinguishing Permission Sources

| Symptom / Prompt | Resolution |
|---|---|
| BPF / raw socket `permission denied` | Run the initial `discover` / `connect` with `sudo` using the exact `.venv` Python path; reuse the service afterward. Do not install Npcap on macOS. |
| `pysoem` not found under `sudo` | Pass the absolute path `"$(pwd)/.venv/bin/python"` so `sudo` does not fall back to system Python. |
| Local network access denied (GCAN-212 unreachable / TCP timeout) | **System Settings → Privacy & Security → Local Network** — enable the terminal application in use. |
| Desktop / Downloads / Documents access prompt | **System Settings → Privacy & Security → Files & Folders** — grant access to the terminal or host app running commands. See [Apple Support](https://support.apple.com/guide/mac-help/control-access-to-files-and-folders-on-mac-mchld5a35146/mac). |
| Agent host prompts for approval on every command | Managed by the host application's execution-approval settings, independent of macOS BPF permissions. This toolkit adds no per-command approval UI. |

This toolkit never installs privileged launch daemons and never modifies `sudoers`, OS permissions, or network settings. For NIC, OP/PDO, sync, and drive-fault troubleshooting, see [EtherCAT Communication Reference](../ethercat/references/communication.md); for documentation sources, see [SOURCES.md](../SOURCES.md).
