# Changelog

**English** | **[简体中文](CHANGELOG_zh.md)**

## V2.1.0 (2026-11-09) — Official Release

- Code-identical to engineering candidate `V2.1.0-rc4-can-pp-start-check` (2026-11-04); hardware-verified on macOS + CANopen (GCAN-212), macOS + EtherCAT, Windows + CANopen dual-joint, and Windows + EtherCAT.
- **CANopen consecutive PP & `bit12` fix**: All multi-segment position jobs (`move-wait`, `sequence`, `axis-move`, `queue`, `multi-move`, Python `move_to`) use immediate-update handshake (`0x002F → 0x003F → 0x002F` per manual V1.10 §5.6.1, verifying `Statusword bit12` 0 → 1 → 0) with per-segment trajectory start confirmation (`0x6062` demand position or `Pos` advancing > `max(stable_tol, 20 count)`), bounded retrigger (up to 2 resends of the same absolute target, never clearing Halt or crossing deadline), and `pp_not_started` failure reporting with all-axis Halt. Low-level `pp_setpoint(immediate=False)` and `poll_pp_handoff` remain for diagnosis only.
- **EtherCAT consecutive PP & `bit12` fix**: `pp_trigger` (`motion position`) and multi-segment `start_segment` / `step_segment` wait for `Statusword bit12 == 0` before raising `0x3F`, wait for `bit12 == 1`, and release bit 4 to `0x2F`.
- **Full V2.0 → V2.1.0 feature set**: Multi-axis jobs, finite EtherCAT `cyclic-run` (CSP8/CSV9/CST10, `after=disable`), `identity --full-identity`, temporary PDO capture with explicit restoration contracts, GCAN-212 read-only-by-default gateway support, `selfcheck`, `units`, `gateway-check`, and offline `virtual` simulators for both CANopen and EtherCAT.

For the full chronological Chinese changelog (V2.0 through V2.1.0) and known limitations, see [CHANGELOG_zh.md](CHANGELOG_zh.md) and [DIAGNOSTIC_zh.md](DIAGNOSTIC_zh.md).
