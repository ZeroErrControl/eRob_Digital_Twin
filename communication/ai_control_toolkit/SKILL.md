---
name: zeroerr-public-protocol-control
description: Control ZeroErr eRob joint modules through public CANopen or EtherCAT interfaces (toolkit V2.1.0, released 2026-11-09; same code as V2.1.0-rc4-can-pp-start-check). Use for environment self-check, discovery, per-node full model/serial/LoadEncRes reads, temporary PDO capture with explicit restoration contracts, GCAN-212 gateway checks, position/velocity jobs with PP bit12 handshake & start-check, finite EtherCAT CSP/CSV/CST samples, multi-joint queues, parameter round trips, fault reset, unit conversion, and offline simulation on Windows or macOS.
---

# ZeroErr Public-Protocol Module Control (Toolkit V2.1.0)

**English** | **[简体中文](SKILL_zh.md)**

Version: **V2.1.0 (2026-11-09 official release)** — code-identical to `V2.1.0-rc4-can-pp-start-check` (2026-11-04). Entrypoint: `scripts/zeroerr.py`.

## Command Entrypoints

| Command | Purpose & Reference |
|---|---|
| `scripts/zeroerr.py selfcheck [--ethercat] [--gateway IP]` | Read-only host environment check (Python, `.venv`, dependencies, wired NICs, Npcap / macOS BPF, Windows GCAN DLL / VC++ 2013 runtime) |
| `scripts/zeroerr.py detect` | Read-only CANopen discovery & existing EtherCAT service check; probing a new EtherCAT bus requires explicit `--ethercat-interface <NIC> --allow-ethercat-init` |
| `scripts/zeroerr.py gateway-check --gateway IP` | Direct-link check for GCAN-212 Ethernet-CAN gateway (never modifies host network settings) |
| `scripts/zeroerr.py units ...` | Convert physical angles/speeds ↔ drive counts using live per-axis `LoadEncRes` ([references/units.md](references/units.md)) |
| `scripts/zeroerr.py canopen ...` | Public CANopen CLI (`ecan` / `gcan212` / `slcan` / `gs_usb` / `virtual` offline simulator), shared 250-object `X5072917X` dictionary + EDS V1.5 ([canopen/references/communication.md](canopen/references/communication.md), [full_identity_and_pdo.md](canopen/references/full_identity_and_pdo.md)) |
| `scripts/zeroerr.py ethercat ...` | Public EtherCAT CLI (single service for entire chain, multi-slave jobs, finite `cyclic-run` CSP/CSV/CST, `virtual:` offline simulator), ESI V3.2.0 ([ethercat/references/communication.md](ethercat/references/communication.md), [cyclic.md](ethercat/references/cyclic.md)) |

## Consecutive PP Positioning & `bit12` Handshake Rules (V2.1.0)

- **CANopen**: `motion position` and all multi-segment jobs (`move-wait`, `sequence`, `axis-move`, `queue`, `multi-move`, Python `move_to`) use immediate-update handshake (`0x002F → 0x003F → 0x002F`, waiting for `Statusword bit12` low → high → low per manual V1.10 §5.6.1). Multi-segment jobs also verify trajectory start (`0x6062` demand or `Pos` advancing > `max(stable_tol, 20 count)`); if unstarted after `1.0 s`, resend the same absolute target up to 2 times only while `>= 1.0 s` remains before the original deadline and the drive is not in Halt. Failures report `pp_not_started` and Halt all axes. Always report `pp_retriggers` honestly.
- **EtherCAT**: `pp_trigger` and multi-segment `start_segment` / `step_segment` wait for `bit12 == 0` before raising `0x3F`, wait for `bit12 == 1`, and release bit 4 (`0x2F`) so back-to-back PP moves never jam on `bit12`.

## Execution & Safety Rules

1. Run inside `.venv` (`pip install -r requirements.txt`). Terminal JSON output is pure ASCII (`\uXXXX` escapes); parse with PowerShell `ConvertFrom-Json` or Python `json.loads` (`--output` files are UTF-8). Follow `next_command` (Windows cmd: `next_command_text_cmd`). When EtherCAT service is absent, explain chain-initialization impact and obtain explicit user authorization before `--allow-init connect`.
2. **Windows GCAN DLLs**: Not bundled in this public repository; place official bitness-matched DLLs under `communication/vendor/windows/{x64,x86}/` or set `ZEROERR_ECAN_DLL` per [../vendor/README.md](../vendor/README.md).
3. **GCAN-212**: Strictly read-only by default; pass `--gcan-allow-control` explicitly on every write/motion/stop/disable/reset/save/PDO/capture command only after identity & wiring verification and operator approval.
4. **Explicit Completion & Standstill Criteria**: Always pass `--after stop|preserve` (`cyclic-run` enforces `after=disable`). Arrival and standstill check both position window and velocity threshold (EtherCAT requires `--stop-speed-window`, strictly smaller than motion speed). Check `halt_sent` / `stopped` (`stop.halt_sent` / `stop.stopped` in CANopen; top-level + `final_error_count` in EtherCAT).
5. **Offline Simulation**: CANopen `--interface virtual` spawns a freshly powered simulated drive per command (no state shared across commands); EtherCAT `virtual:...` keeps state inside one `connect` service. Never report `simulated: true` outputs as hardware verification.
6. See [README.md](README.md), [CHANGELOG.md](CHANGELOG.md), [CHANGELOG_zh.md](CHANGELOG_zh.md), [DIAGNOSTIC_zh.md](DIAGNOSTIC_zh.md), and [SOURCES.md](SOURCES.md) for complete documentation.
