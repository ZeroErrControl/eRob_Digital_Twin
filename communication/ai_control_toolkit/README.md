# ZeroErr Module Standard-Protocol Communication Toolkit (Agent Edition · V2.1.0)

**English** | **[简体中文](README_zh.md)**

**Version: V2.1.0 (2026-11-09 official release)** — synced from `zeroerr-canopen-ethercat-toolkit-V2.1.0` (code-identical to engineering candidate `V2.1.0-rc4-can-pp-start-check` (2026-11-04)), sharing the repository's production firmware `X5072917X` standard-protocol dictionaries and device description files (`../reference/canopen.json` 250 entries, `../reference/ZeroErr Driver_V1.5.eds`, `../reference/ethercat.json` 236 entries, `../reference/ZeroErr Driver_V3.2.0.xml`).

> Proprietary Custom-CAN protocol, on-board Recorder tooling, and closed-source third-party vendor DLLs / large PDF manuals are not distributed in this public repository; see [THIRD_PARTY.md](THIRD_PARTY.md) and [../vendor/README.md](../vendor/README.md).

## Key Upgrades in V2.1.0

| Area | Highlights |
|---|---|
| **Consecutive PP & `bit12` Handshake Fix** | **CANopen**: Single `motion position` and multi-segment jobs (`move-wait`, `sequence`, `axis-move`, `queue`, `multi-move`, Python `move_to`) uniformly use immediate-update handshake (`0x002F → 0x003F → 0x002F` per manual V1.10 §5.6.1, verifying `Statusword bit12` low → high → low) plus per-segment trajectory start confirmation (`0x6062` demand position or actual `Pos` advancing > `max(stable_tol, 20 count)`), with bounded retrigger (up to 2 resends of the same absolute target, never clearing Halt or exceeding segment deadline; unstarted segments fail as `pp_not_started` and Halt all axes).<br>**EtherCAT**: `pp_trigger` (`motion position`) and multi-segment `start_segment` / `step_segment` wait for `bit12 == 0` before raising `0x3F`, wait for `bit12 == 1`, and release bit 4 to `0x2F`, eliminating consecutive-PP `bit12` hangs. |
| **CANopen Multi-Axis Jobs & Diagnostics** | Adds `monitor`, `identity` (including `--full-identity` per-axis model/SN/`LoadEncRes`), `inspect`, `move-wait`, `sequence`, `velocity-run`, `param-roundtrip`, `axis-move`, `queue`, `multi-move`, `capture-many` / `--temporary-pdo` (with explicit restoration contracts), `stop-all`, `disable-all`, `--pp-diagnostics-output`, and Python API `canopen/scripts/motion_jobs.py`. |
| **EtherCAT Multi-Slave & Cyclic Modes** | Single service manages the entire chain; adds `observe`, `move-wait`, `sequence`, `velocity-run`, `queue`, `multi-move`, `param-roundtrip`, `job-result`, `job-cancel`, `stop-all`, `disable-all`, finite cyclic sample execution `cyclic-run --mode csp\|csv\|cst` ([cyclic.md](ethercat/references/cyclic.md)), and optional CAN-assisted identity reader `ethercat/scripts/identity_debug_can.py`. |
| **Environment Self-Check, Gateway & Units** | Adds `selfcheck` (Python/venv/dependencies, Windows ECAN DLL & VC++ 2013 runtime check, Npcap / macOS BPF), `gateway-check` for GCAN-212 Ethernet-CAN gateway (strictly read-only by default; control requires explicit `--gcan-allow-control` per command), and `units` (angle/velocity ↔ drive counts). |
| **Offline Simulators** | CANopen `--interface virtual` (with `stall=node@seq` fault injection) and EtherCAT `--interface "virtual:..."` (with `ackdelay=` injection); results include top-level `simulated: true`. |
| **Explicit Safety Semantics** | Motion and capture commands require explicit `--after stop\|preserve` (`cyclic-run` enforces `after=disable`); arrival and standstill check both position window and velocity threshold (`--stop-speed-window` mandatory for EtherCAT); faults/timeouts/Ctrl+C Halt all job axes and report `halt_sent` and `stopped` separately. |

## Quick Start

Run from this toolkit directory inside a dedicated virtual environment (`.venv\Scripts\python.exe` on Windows; `.venv/bin/python` on macOS, created via `python3 -m venv .venv` + `pip install -r requirements.txt`):

```powershell
# 1. Read-only environment self-check (add --ethercat or --gateway <IP> as needed)
python scripts/zeroerr.py selfcheck
# 2. Discover CANopen nodes or an existing EtherCAT service (new EtherCAT buses require explicit NIC + --allow-ethercat-init)
python scripts/zeroerr.py detect
# 3. Direct-link check for GCAN-212 Ethernet-CAN gateway (read-only)
python scripts/zeroerr.py gateway-check --gateway 169.254.212.10
# 4. Offline simulation check (no hardware required)
python scripts/zeroerr.py detect --can-interface virtual --can-channel 1
# 5. Query shared production CANopen / EtherCAT object dictionaries
python scripts/zeroerr.py canopen dictionary Statusword
python scripts/zeroerr.py ethercat dictionary Pos
```

Windows GCAN USB-CAN users should download official bitness-matched ECanVCI DLLs into `communication/vendor/windows/{x64,x86}/` (or set `ZEROERR_ECAN_DLL`) per [../vendor/README.md](../vendor/README.md). Terminal JSON output is pure ASCII (`\uXXXX` escapes) so both PowerShell 5.1 (`ConvertFrom-Json`) and Python (`json.loads`) parse identically regardless of console code page; `--output` files are UTF-8.

## References & Examples

- **AI Agent Skill**: [SKILL.md](SKILL.md) · [SKILL_zh.md](SKILL_zh.md)
- **Changelog & Diagnostics**: [CHANGELOG.md](CHANGELOG.md) · [CHANGELOG_zh.md](CHANGELOG_zh.md) · [DIAGNOSTIC_zh.md](DIAGNOSTIC_zh.md)
- **CANopen**: [Communication Reference](canopen/references/communication.md) · [Full Identity & Temporary PDO](canopen/references/full_identity_and_pdo.md) · [Legacy Identity Decoder](canopen/references/legacy_identity.md) · [Shared Dictionary](../reference/canopen.json) · [EDS V1.5](<../reference/ZeroErr Driver_V1.5.eds>)
- **EtherCAT**: [CoE Communication Reference](ethercat/references/communication.md) · [Cyclic Sample Mode](ethercat/references/cyclic.md) · [Shared Dictionary](../reference/ethercat.json) · [ESI V3.2.0](<../reference/ZeroErr Driver_V3.2.0.xml>)
- **Guides & Examples**: [Units](references/units.md) · [GCAN-212](references/gcan212.md) · [macOS Guide](references/macos.md) · [Examples](examples/) · [Sources](SOURCES.md) · [Third-Party Notices](THIRD_PARTY.md)

## Offline Unit Tests

```powershell
python -B -m unittest discover -s tests -p "test_*.py"
python -B -m unittest discover -s canopen/tests -p "test_*.py"
python -B -m unittest discover -s ethercat/tests -p "test_*.py"
```

Note: Full three-suite execution takes ~3 minutes; `Transfer aborted` messages printed during `test_canopen.py` are expected error-path test output. See [CHANGELOG.md](CHANGELOG.md) and [CHANGELOG_zh.md](CHANGELOG_zh.md) for detailed test scope and known limitations.
