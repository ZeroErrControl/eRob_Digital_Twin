# ZeroErr 模组标准协议通讯工具包（Agent 版 · V2.1.0）

**[English](README.md)** | **简体中文**

**版本：V2.1.0（2026-11-09 正式版）**，基于 `zeroerr-canopen-ethercat-toolkit-V2.1.0`（代码与工程候选 `V2.1.0-rc4-can-pp-start-check`（2026-11-04）逐文件一致），与本仓库 `communication/device.py` 共用 `../reference/` 下的量产固件 `X5072917X` 标准协议字典与描述文件（`../reference/canopen.json` 250 项、`../reference/ZeroErr Driver_V1.5.eds`、`../reference/ethercat.json` 236 项、`../reference/ZeroErr Driver_V3.2.0.xml`）。

> 本公开仓库不包含专有 Custom-CAN 协议、板内 Recorder、闭源第三方厂商 DLL 与大体积原厂 PDF 手册；Windows GCAN 运行库下载与放置方式见 [../vendor/README_zh.md](../vendor/README_zh.md) 与 [THIRD_PARTY_zh.md](THIRD_PARTY_zh.md)。

## V2.1.0 主要更新

| 模块 | 更新内容 |
|---|---|
| **PP 连续位置与 `bit12` 修复** | **CANopen**：单次 `motion position` 与多段作业（`move-wait`、`sequence`、`axis-move`、`queue`、`multi-move`、Python `move_to`）一律走立即更新握手（`0x002F → 0x003F → 0x002F`，按手册 V1.10 §5.6.1 完整确认 `Statusword bit12` 清零/置位/释放），并逐段核对轨迹已启动（`0x6062` 需求位置或实际位置朝目标前进超过 `max(稳定阈值, 20 count)`）；1 秒未启动按同一绝对目标补发（最多 2 次，不清除 Halt、不超原段期限），从未启动记 `pp_not_started` 并全部轴 Halt（详见 [CHANGELOG_zh.md](CHANGELOG_zh.md) 与 [DIAGNOSTIC_zh.md](DIAGNOSTIC_zh.md)）。回程根因尚未确定，本版为主机侧兼容处理，已在 Mac/Windows CANopen 与 EtherCAT 实机通过测试。<br>**EtherCAT**：`pp_trigger` 与多段 `start_segment` / `step_segment` 等待 `bit12 == 0` 后拉高 `0x3F`，等待 `bit12 == 1` 后释放 `0x2F`，消除连发两段 PP 卡 `bit12` 问题。 |
| **CANopen 多轴作业与临时 PDO** | 新增 `monitor`、`identity --full-identity`（逐轴完整型号/SN/`LoadEncRes`）、`inspect`、`move-wait`、`sequence`、`velocity-run`、`param-roundtrip`、`axis-move`、`queue`、`multi-move`、`capture-many` / `--temporary-pdo`（显式恢复合同）、`stop-all`、`disable-all`、`--pp-diagnostics-output`；Python 接口 `canopen/scripts/motion_jobs.py`。 |
| **EtherCAT 多从站与周期样本** | 单服务管理整条链；新增 `observe`、`move-wait`、`sequence`、`velocity-run`、`queue`、`multi-move`、`param-roundtrip`、`job-result`、`job-cancel`、`stop-all`、`disable-all`、有限周期样本入口 `cyclic-run --mode csp\|csv\|cst`（详见 [ethercat/references/cyclic.md](ethercat/references/cyclic.md)）及可选 CAN 辅助身份脚本 `ethercat/scripts/identity_debug_can.py`。 |
| **环境自检、网关与单位** | 新增 `selfcheck`、`gateway-check`（GCAN-212 网关，默认严格只读，控制逐条加 `--gcan-allow-control`）、`units`（角度/速度 ↔ count 换算，详见 [references/units.md](references/units.md)）。 |
| **离线模拟与安全口径** | CANopen `--interface virtual`、EtherCAT `--interface "virtual:..."`（带 `simulated: true` 标记）；所有运动/采集必填 `--after stop\|preserve`（`cyclic-run` 专用 `after=disable`）；到位与停稳同时判位置窗口和速度阈值。 |

## 快速开始

在工具包目录内使用虚拟环境运行（首次通过 `python -m venv .venv` / macOS `python3 -m venv .venv` 创建并 `pip install -r requirements.txt`）：

```powershell
python scripts/zeroerr.py selfcheck
python scripts/zeroerr.py detect
python scripts/zeroerr.py gateway-check --gateway 169.254.212.10
python scripts/zeroerr.py detect --can-interface virtual --can-channel 1
```

终端输出为单行 ASCII JSON（中文为 `\uXXXX` 转义），PowerShell 用 `ConvertFrom-Json`、Python 用 `json.loads` 解析；`--output` 文件为 UTF-8。

## 离线测试

三组完整离线单元测试运行约 3 分钟（`test_canopen.py` 过程中的 `Transfer aborted` 属预期错误路径验证）：

```powershell
python -B -m unittest discover -s tests -p "test_*.py"
python -B -m unittest discover -s canopen/tests -p "test_*.py"
python -B -m unittest discover -s ethercat/tests -p "test_*.py"
```

更多细节与已知限制见 [SKILL_zh.md](SKILL_zh.md)、[CHANGELOG_zh.md](CHANGELOG_zh.md)、[DIAGNOSTIC_zh.md](DIAGNOSTIC_zh.md) 与 [SOURCES_zh.md](SOURCES_zh.md)。
