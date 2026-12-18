# eRob 关节模组数字孪生（eRob Digital Twin）

**[English](README.md)** | **简体中文**

面向 ZeroErr（零差云控）eRob 系列机器人关节模组的纯物理机理数字孪生仿真、参数体系与标准协议（CANopen / EtherCAT）通信工程包。

所有型号与六轴整臂共用同一套闭环仿真架构：**20 kHz 伺服电流环 + 40 kHz 耦合机械 / 34-DOF 柔性 Newton 动力学**，包含波发生器 O2/O4 连续齿廓运动学、单边齿隙接触、多支路 HMS 预滑移滞回、广义 Maxwell 黏弹性松弛、内部动态柔度、高速输入端/低速输出端双端润滑脂剪切稀化流变以及四象限载荷相关啮合摩擦。支持量产模组的**位置（1）、速度（2）、电流（3）**三种闭环控制模式，并在仿真结果中自动计算区间能量积分**机电效率（电压电流输入 → 对外有用机械功输出）**。

**适用范围与型号覆盖**：对参数完整并完成实机标定的模组，可预测其在不同位置、速度或电流指令与负载下的位置、速度、电流和输出扭矩响应。当前参数库共收录 44 份型号，其中 **9 款已具备完整参数并可直接运行完整动态仿真**（`eRob70-100 V4`、新增 **`eRob70-100 V5`**（带载标定 `v13`）、新增 **`eRob80-100 V5`**（3 台装机参考标定 `v13`）、`eRob80-100 V6`（升级带载标定 `v17`）、`eRob90-100 V6`（带载标定 `v15`）、`eRob110-120 V4`、`eRob110-120 V6`（带载标定 `v16`）、`eRob142-120`（带载标定 `v13`）、`eRob170-120`（带载标定 `v13`））；其余 35 份待补齐基础物理参数（详见 [knowledge/MODEL_PARAMETER_GAPS_zh.md](knowledge/MODEL_PARAMETER_GAPS_zh.md) 与 [CAPABILITIES_zh.md](CAPABILITIES_zh.md)）。

> 想在 **NVIDIA Isaac Sim** 中装配或做高保真带载仿真 **eRob110I V6**？请参阅完整直通指南：[在 Isaac Sim 中使用 eRob110I V6](Isaac-Sim-110_zh.md)（含 **路径 A**：[Hugging Face SimReady 1.0.2 3D 试装](https://huggingface.co/datasets/zeroerr/simready-erob) + **路径 B**：[开源 Isaac Sim 20 kHz 闭环插件](isaac_sim_extension/README_zh.md)，已通过 `100 N·m` 实机 `R² = 0.9963` 验证）

---

## 实机落纸验证（位置 / 速度 / 电流三通道高保真对齐）

直接运行本仓库 `examples/` 中的两幅六轴绘画原版指令（[pattern_1/command.npz](examples/pattern_1/command.npz)、[pattern_2/command.npz](examples/pattern_2/command.npz)）在实机上完成全段落纸绘画，对照传统**理想刚体动力学**（忽略转子惯量、谐波柔顺/滞回、非线性润滑脂摩擦与伺服动态延迟）：

| 实机 6 轴精确同拍指标（落笔段） | 图案一 · 机甲（29.985 s） | 图案二 · 神奈川冲浪里（28.000 s） |
|---|---:|---:|
| **位置对齐 RMS**（vs 理想刚体零跟踪误差） | **7.60 cnt**（`0.0052°`） vs `38.39 cnt`（**5.0×**） | **9.66 cnt**（`0.0066°`） vs `44.94 cnt`（**4.7×**） |
| **速度对齐 RMS**（vs 理想指令微分速度） | **0.191 °/s** vs `1.858 °/s`（**9.7×**，J1～J4 `R² ≥ 0.9995`） | **0.204 °/s** vs `2.610 °/s`（**12.8×**，J1～J4 `R² ≥ 0.9994`） |
| **电流对齐 RMS**（vs 理想刚体动力学电流） | **0.532 A** vs `3.159 A`（**5.9×**，J1～J4 `R² = 0.967～0.979`） | **0.619 A** vs `3.872 A`（**6.3×**，J1～J4 `R² = 0.968～0.982`） |
| **末端 TCP（20 Hz 同步）** 孪生 vs 实机（平面 / 法向） | **0.0879 / 0.1224 mm**（实机 vs 目标 `0.1209 / 0.1275 mm`） | **0.0995 / 0.1471 mm**（实机 vs 目标 `0.1323 / 0.1799 mm`） |

- **图案一实机落纸画图 720p 视频（MP4，9.2 MB）**：[examples/pattern_1/real_demo_720p.mp4](examples/pattern_1/real_demo_720p.mp4)
- **双图案三通道对照图与随包轻量实测数据（纯实测，不含仿真数组）**：[图案一对齐图](examples/pattern_1/real_alignment_zh.png) · [图案一实测数据](examples/pattern_1/real_measurement.npz) · [图案二对齐图](examples/pattern_2/real_alignment_zh.png) · [图案二实测数据](examples/pattern_2/real_measurement.npz) · [详细说明](examples/README_zh.md#实机落纸验证位置--速度--电流三通道高保真对齐)

---

## 快速开始

### 1. 环境准备

- 推荐环境：64 位 Windows，Python 3.11+（已在 Windows x64 / Python 3.14 实测通过，需包含 Tkinter）。
- 在仓库根目录安装运行依赖：

```bash
python -m pip install -r requirements.txt
```

### 2. 启动单关节仿真工程台

```bash
python joint_workbench.pyw
```

支持预设型号（`eRob70`～`eRob170`）与六轴示例标定轴（J1～J6）切换、6 种标准激励波形、伺服三环 PID 与滤波器调整、分级机理参数编辑、基线 A/B 波形叠绘、8 项工程 KPI（含 `机电效率 η`）、参数 JSON 导入/导出，以及顶部 **`Language`** 按钮一键实时切换**中文 / English / 日本語**（默认中文）。首次运行会在本目录 `.cache/` 下自动编译缓存 Numba 内核。

> 提示：界面默认加载六轴示例标定轴 `J1 (erob110_120)`（V4）；如需演示或测试 `eRob110-120 V6`、`eRob142-120` 或 `eRob170-120`，请在预设下拉框中选择对应型号。

### 3. 本地 Python 脚本直接调用（纯离线，无需网络/Web API）

数字孪生仿真完全在本机离线运行，无需联网或外部 API。除图形界面外，也可在本地 Python 脚本中直接导入 `engine.joint.simulate` 进行批量仿真：

```python
import numpy as np
from engine.joint import OperatingCondition, simulate

t = np.arange(20001) / 20000.0                 # 1.0 s @ 20 kHz
ref = np.where(t >= 0.05, 1.0, 0.0)            # 1.0 rad/s 速度阶跃

result = simulate(
    ref,
    t,
    model_id="erob110_120_v6",
    control_mode=2,                            # 1=位置(rad), 2=速度(rad/s), 3=电流(A)
    condition=OperatingCondition(
        additional_load_inertia_kg_m2=0.0,
        gravity_torque_amplitude_nm=0.0,
    ),
    external_load_torque_nm=60.0,              # 恒定外载阻力矩 (N·m)
    capture_fields=("omega_l", "iq", "tau_tr_l"),
)

eff = result.efficiency
print(f"机电总效率: {eff.overall_efficiency * 100:.1f}%")
print(f"电输入能: {eff.electrical_input_energy_j:.2f} J, "
      f"对外机械功: {eff.mechanical_output_energy_j:.2f} J, "
      f"绕组铜损: {eff.copper_loss_energy_j:.2f} J")
```

### 4. 运行六轴 Newton 轨迹示例

在仓库根目录运行默认回放脚本，可复现「机甲」与「神奈川冲浪里」两幅六轴轨迹（J1～J3 为 eRob110T V4，J4～J6 为 eRob70T V4；按 800 Hz 组点评分，两例落笔平面 / 法向 RMS 分别为 **0.0400 / 0.0534 mm** 与 **0.0556 / 0.1047 mm**，六轴启停扭矩需求校核全部通过，详见 [examples/README_zh.md](examples/README_zh.md)）：

```bash
python examples/run_examples.py
```

### 5. AI 实机标准协议控制工具包

面向 AI Agent 与命令行的实体模组发现、参数读写、运动控制与采集工具包（**V2.1.0**）位于 [communication/ai_control_toolkit/README_zh.md](communication/ai_control_toolkit/README_zh.md)，共用 `communication/reference/` 下的同一套量产固件 `X5072917X` 标准协议字典（CANopen 250 项 + EDS V1.5、EtherCAT 236 项 + ESI V3.2.0）：

- **AI 技能入口规范**：[communication/ai_control_toolkit/SKILL_zh.md](communication/ai_control_toolkit/SKILL_zh.md)（英文主版：[SKILL.md](communication/ai_control_toolkit/SKILL.md)）
- **统一标准协议命令行入口**（CANopen / EtherCAT）：
  ```bash
  python communication/ai_control_toolkit/scripts/zeroerr.py detect
  ```

> 注：本公开版保留 CANopen / EtherCAT 标准协议、EDS/ESI 与驱动故障码字典；Windows 下使用 GCAN USB-CAN 适配器进行 CANopen 通信时，请按 [communication/vendor/README_zh.md](communication/vendor/README_zh.md) 从 GCAN 官网下载对应位数的运行库。Custom-CAN 专有协议资料与运行库不随公开仓库分发，可按客户申请另行提供。

### 6. 参数标定标准流程与可复现台架示例

仓库 [calibration/](calibration/README_zh.md) 提供独立完整的参数标定标准流程（[calibration/CALIBRATION_WORKFLOW_zh.md](calibration/CALIBRATION_WORKFLOW_zh.md)）及 **`eRob142-120 V4` 全 39 组实机台架可复现标定示例**（含 39 组归一化 CSV 数据、20 kHz 闭环拟合脚本、15 组冻结盲测验证结果与 8 张对比图）：

```bash
# 复验全部 39 组工况（24 组拟合，15 组盲测，约 1–2 分钟）
python calibration/erob142_120_v4/calibrate_noload.py --verify-only
python calibration/erob142_120_v4/calibrate_unified.py --verify-only
```

| `eRob142-120 V4` 冻结盲测（15 组未参与拟合工况） | 标定前先验 `v11` | 统一正式版 `v13` | 改善倍数 |
|---|---:|---:|---:|
| 空载未见稳态速度对 `I_odd` RMSE（`±5k / ±30k / ±80k`） | `2.060 A` | **`0.0458 A`** | **45.0×** |
| 空载动态四换向+滑行 `ω_m` RMSE（`dyn_rev_h1`） | `8.46 rad/s` | **`1.11 rad/s`** | **7.6×** |
| 带载 `133 N·m` 四象限满圈 `Iq` RMSE（1–3 阶包络） | `2.793 (2.763) A` | **`0.460 (0.150) A`** | **6.1× (18.4×)** |
| 带载 `-133 N·m` 反向悬臂急停 `Iq` / `δ` / `θ_l` | `3.017 A` / `118.8 μrad` / `0.198 mrad` | **`0.563 A` / `76.8 μrad` / `0.109 mrad`** | **5.4× / 1.55× / 1.82×** |

---

## 在 NVIDIA SimReady 与 Isaac Sim 中使用 eRob110I V6

从 **NVIDIA SimReady Central** 出发，可按实际需求沿以下两条无缝衔接的路径在 **NVIDIA Isaac Sim** 中使用 `eRob110I V6`：

1. **路径 A — 免费公开 OpenUSD SimReady 资产（3D 试装与干涉检查，CC BY 4.0）**：
   - 在 [NVIDIA SimReady Central](https://huggingface.co/spaces/nvidia/simready-central) 搜索 `robot joint actuator` 找到 **ZeroErr**（或直接前往 [零差 Hugging Face 公开仓库 1.0.2](https://huggingface.co/datasets/zeroerr/simready-erob/tree/1e4a71dfe69e616565cc35d309d5a5657013d998) 下载刚体版与可动版）。
   - 公开可动版采用标准 OpenUSD 通用位置驱动，提供对照实物修订的外壳材质、顶盖刻字与固定壳体试转示例（`examples/flange_check.usda`），已通过 Isaac Sim 6.1 PhysX 与 Newton 基准测试。完整装配步骤见 [Isaac-Sim-110_zh.md](Isaac-Sim-110_zh.md) 与 [1.0.2 测试结果](https://huggingface.co/datasets/zeroerr/simready-erob/blob/1e4a71dfe69e616565cc35d309d5a5657013d998/TEST_RESULTS.md)。
2. **路径 B — 开源 Isaac Sim 20 kHz 闭环数字孪生插件（[`isaac_sim_extension/`](isaac_sim_extension/README_zh.md)，Apache-2.0）**：
   - 将本仓库的 20 kHz `eRob110-120 V6` 闭环求解器（位置 / 速度 / 电流三模式、随载谐波摩擦、3D 重力矩、外接惯量及实时 `Iq` / 力矩 / `Avg Eff` 遥测）无损耦合到未改动的 Hugging Face `1.0.2_00` USD 模型。
   - **3 条命令快速跑通**（支持免登录自动拉取 HF 模型，或用 `--model-dir` 直接接上从 SimReady Central 已下载的模型目录）：
     ```bash
     python -m venv .venv && pip install numpy scipy numba
     cd isaac_sim_extension && python setup_runtime.py --fetch-hf-model
     python open_in_isaac.py --payload   # 使用 Isaac Sim 自带 Python 启动
     ```
   - **实机 `100 N·m` 重载台架验证（零调参、500 Hz EtherCAT、5×4 kg 工装 CAD `J = 4.4923 kg·m²`）**：在 `10°/s` 全 `180°` 四象限、`20°/s ±60°` 与 `30°/s · 60°/s² ±45°` 三组实测中，**位置 RMS 误差 `0.0075°～0.0191°`**、**运动段 `Iq` `R² = 0.9943～0.9981`（MAE `0.21～0.25 A`）**、**峰值电流误差 `0.9%～2.9%`**。详见 [isaac_sim_extension/README_zh.md](isaac_sim_extension/README_zh.md) 与 [Isaac-Sim-110_zh.md](Isaac-Sim-110_zh.md#4-路径-b在-isaac-sim-中运行-20-khz-高保真带载闭环仿真开源插件)。[如需特定工况评估或样机咨询](https://zeroerr.cn/inquiry/)

---

## 目录结构

所有索引路径见 [product_index.json](product_index.json)（全部相对本目录）：

| 目录 / 文件 | 说明 |
|---|---|
| [README.md](README.md) · [README_zh.md](README_zh.md) | 英文与简体中文仓库主说明 |
| [CAPABILITIES.md](CAPABILITIES.md) · [CAPABILITIES_zh.md](CAPABILITIES_zh.md) | 当前覆盖型号、功能边界与待补项说明 |
| [Isaac-Sim-110.md](Isaac-Sim-110.md) · [Isaac-Sim-110_zh.md](Isaac-Sim-110_zh.md) | 从 NVIDIA SimReady Central 一路到 Isaac Sim 装配（路径 A）与闭环仿真（路径 B）的中英文完整指南 |
| [isaac_sim_extension/](isaac_sim_extension/README_zh.md) | 开源 NVIDIA Isaac Sim 插件（`zeroerr.erob.twin`）：直连 HF `1.0.2` 模型与 20 kHz 求解器，附 `100 N·m` 实机对照图 |
| [joint_workbench.pyw](joint_workbench.pyw) | 单关节闭环仿真与参数调优工程台 GUI（支持中 / 英 / 日三语 `Language` 按钮切换） |
| [engine/](engine/MODEL_ARCHITECTURE_zh.md) | 20 kHz / 40 kHz 单关节闭环内核（`joint.py`）、机电效率汇总（`runtime/efficiency.py`）与 34-DOF 柔性 Newton 六轴求解器（`arm.py`） |
| [parameters/](parameters/models) | 44 份型号参数库（9 款完整就绪，35 份待补）与装机参数映射层 |
| [assembly/](assembly/robot.json) | 六轴示例机械臂装配定义（`robot.json`）、示例标定轴参数（`installed_axes.json`）与编码器坐标映射 |
| [knowledge/](knowledge/PARAMETER_CALIBRATION_TIERS_zh.md) | 型号索引（`models.json`）、参数通用性与标定分级说明、使用诊断指南与待补参数清单 |
| [mechanics/](mechanics/README_zh.md) | 18 个结构型号 36 组质量/重心/法兰惯量数据、原厂安装与总装图纸及[三维模型官网下载页](mechanics/cad_downloads.html) |
| [communication/](communication/README_zh.md) | CANopen / EtherCAT 标准协议字典、官方 EDS/ESI、报错码字典、GCAN 官网安装指引，以及 [AI 标准协议实机控制工具包](communication/ai_control_toolkit/SKILL_zh.md) |
| [examples/](examples/README_zh.md) | Newton 六轴整臂轨迹规划、闭环优化、离线回放与实机三通道验证（机甲含 720p 实机视频 / 海浪） |
| [calibration/](calibration/README_zh.md) | 独立参数标定标准流程（`CALIBRATION_WORKFLOW_zh.md`）与 `eRob142-120 V4` 全 39 组实机数据、闭环拟合脚本与盲测结果 |
| [LICENSE](LICENSE) · [NOTICE](NOTICE) | Apache-2.0 开源许可证与零差云控（ZeroErr）来源署名声明 |

---

## 说明与边界

- **效率口径**：`SimulationResult.efficiency` 按三相 dq 互易折算电功率输入 $P_{\text{in,elec}} = c_{3\text{ph}} v_{q,\text{delay}} i_q$ 与扣除模组自身输出端内摩擦后的对外有用机械功率 $P_{\text{out,mech}}$ 做区间能量积分计算；含绕组铜损与全部机械传动阻尼损耗，不含电机铁损与驱动器开关损耗。
- **参数标定与更多型号**：仓库已随包开放完整参数标定标准流程与 `eRob142-120 V4` 全 39 组实机可复现标定示例（含归一化数据与 20 kHz 闭环拟合脚本），详见 [calibration/](calibration/README_zh.md)；参数通用性与标定分级见 [knowledge/PARAMETER_CALIBRATION_TIERS_zh.md](knowledge/PARAMETER_CALIBRATION_TIERS_zh.md)，后续将持续标定并增量更新更多型号参数集。
- **量产多轴通信**：示例中提供的双图案用于离线轨迹规划与闭环仿真演示；量产模组实机多轴 CSP 请基于 CANopen 或 EtherCAT 同步周期构建主站通信，详见 [communication/README_zh.md](communication/README_zh.md)。

---

## 开源许可与来源说明

- 本仓库代码、文档、参数集与示例采用 **[Apache License 2.0](LICENSE)** 开源发布。任何二次分发、修改、公开展示或项目集成，请遵守许可证条款并保留根目录 [NOTICE](NOTICE) 中的 **ZeroErr Control（零差云控）** 来源署名声明。
- 托管于 Hugging Face 的公开 OpenUSD 模型（`zeroerr/simready-erob`）单独适用其自身的 CC BY 4.0 许可；第三方 Python 依赖及外部驱动（如 GCAN、Npcap）保留原权利方许可条款，详见 [communication/ai_control_toolkit/THIRD_PARTY_zh.md](communication/ai_control_toolkit/THIRD_PARTY_zh.md)。
