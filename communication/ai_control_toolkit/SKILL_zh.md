---
name: zeroerr-public-protocol-control
description: Control ZeroErr eRob joint modules through public CANopen or EtherCAT interfaces (toolkit V2.1.0, released 2026-11-09; same code as engineering candidate V2.1.0-rc4-can-pp-start-check). Use for environment self-check, discovery, per-node full model/serial/LoadEncRes reads, temporary PDO capture with explicit restoration contracts, GCAN-212 gateway checks, position/velocity jobs, finite CSP/CSV/CST samples, multi-joint queues, parameter round trips, fault reset, unit conversion and offline simulation on Windows or macOS.
---

# ZeroErr 公开协议通讯（工具包 V2.1.0）

**[English](SKILL.md)** | **简体中文**

版本：V2.1.0（2026-11-09），正式版；代码与工程候选 `V2.1.0-rc4-can-pp-start-check`（2026-11-04）逐文件相同。本公开仓库与 `communication/device.py` 共用 `../reference/` 下的量产固件 `X5072917X` 字典与 EDS/ESI，且不随仓库分发闭源 GCAN Windows DLL（需按 [../vendor/README_zh.md](../vendor/README_zh.md) 下载至 `communication/vendor/windows/{x64,x86}/`）。

- **CANopen 多段位置与 `bit12`**：单次 `motion position` 与多段作业（`move-wait`、`sequence`、`axis-move`、`queue`、`multi-move`、Python `move_to`）一律走立即更新握手（`0x002F → 0x003F → 0x002F`，完整确认 `bit12` 清零/置位/释放），并逐段确认轨迹已启动（`0x6062` 或实际位置前进）；1 秒未启动按同一绝对目标补发（最多 2 次，处于 Halt 时绝不补发），失败记 `pp_not_started` 并全部轴 Halt。报告时如实写出 `pp_retriggers`。
- **EtherCAT 多段位置与 `bit12`**：`pp_trigger` 与多段位置作业均等待 `bit12 == 0` 后拉高 `0x3F`，确认 `bit12 == 1` 后释放 `0x2F`，消除连发两段 PP 卡 `bit12`。另保留有限周期样本 `cyclic-run --mode csp|csv|cst`（专用 `after=disable`，详见 [ethercat/references/cyclic.md](ethercat/references/cyclic.md)）。
- **环境与输出**：使用 `.venv` 并执行 `python -m pip install -r requirements.txt`；先跑 `selfcheck`，再 `detect`（GCAN-212 用 `gateway-check`）。终端 JSON 为纯 ASCII，PowerShell 用 `ConvertFrom-Json` 解析；优先按 `next_command`（Windows cmd 用 `next_command_text_cmd`）执行。EtherCAT 缺持续服务时先说明整链初始化影响并取得授权后再 `--allow-init connect`。
- **安全与离线口径**：GCAN-212 默认只读，控制逐条加 `--gcan-allow-control`；运动/采集必填 `--after stop|preserve`；到位与停稳同时看位置与速度（EtherCAT 必填 `--stop-speed-window`，且明显小于运动速度）；CANopen 结果看 `stop.halt_sent` / `stop.stopped`，EtherCAT 看顶层 `halt_sent` / `stopped` / `final_error_count`。CANopen `--interface virtual` 每条命令为新上电模拟驱动，不跨命令共享状态。

完整变更与历史案例见 [README_zh.md](README_zh.md)、[CHANGELOG_zh.md](CHANGELOG_zh.md)、[DIAGNOSTIC_zh.md](DIAGNOSTIC_zh.md)（原 `DIAGNOSTIC.md`）。
