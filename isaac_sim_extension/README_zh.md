# ZeroErr eRob 数字孪生 — NVIDIA Isaac Sim 插件（`zeroerr.erob.twin`）

[English Documentation](README.md)

本插件将本仓库开源的 **20 kHz 闭环 `eRob110-120 V6` 数字孪生求解器**（`engine/` + `parameters/`）直接耦合到 Hugging Face 公开的 **SimReady OpenUSD `1.0.2_00` 3D 资产**（[`zeroerr/simready-erob`](https://huggingface.co/datasets/zeroerr/simready-erob)），在 **NVIDIA Isaac Sim**（已通过 Isaac Sim 5.1 与 6.1 实测）中实时驱动关节输出法兰并同步输出力矩、电流与效率遥测。

> **从 NVIDIA SimReady Central 一路进来的用户：**
> - 如果你已经从 [NVIDIA SimReady Central](https://huggingface.co/spaces/nvidia/simready-central) / Hugging Face 下载了 `erob110i_v6_brake_joint` 目录，第 2 步直接加 `--model-dir <已下载目录>` 即可复用；
> - 如果你是直接从本 GitHub 仓库开始，第 2 步运行 `python setup_runtime.py --fetch-hf-model` 即可免登录自动拉取并校验同一份 `1.0.2_00` 公开模型。如需先看 3D 装配与干涉试转（路径 A），见 [../Isaac-Sim-110_zh.md](../Isaac-Sim-110_zh.md)。

## 核心特性

- **无损直连 Hugging Face `1.0.2_00` 公开模型**：通过纯文本 `model/eRob110I_V6.usda` 引用未改动的 `erob110i_v6_brake_joint.usdc`，Git 仓库不重复存放二进制 `.usdc` 与贴图。
- **完整三模式 20 kHz 闭环仿真**：
  - **位置模式（Mode 1，`deg`）**（支持可选帧内线性插值 `target_start`，外部 60 Hz/500 Hz 轨迹输入无阶梯毛刺）
  - **速度模式（Mode 2，`deg/s`）**
  - **电流模式（Mode 3，`A`）**
- **真实重力矩 + 刚性外接惯量**：根据场景 `PhysicsScene` 重力矢量、关节安装姿态、负载质量与质心（`payloadComM`）实时计算正弦重力矩，并支持独立设置绕输出轴外接惯量（`addedInertiaKgM2`）。
- **实时遥测面板与 USD 属性写回**：同步显示输出轴转角、19-bit 编码器角、转速、重力矩、谐波传递力矩、q 轴电流（`Iq`）与累计平均效率（`Avg Eff`）。
- **独立子进程求解**：20 kHz Numba 求解器运行在独立 Python 子进程中，不阻塞 Isaac Sim 视口渲染。

---

## 实机 `100 N·m` 重载台架验证（零调参、零滤波）

使用未改参的开源 `erob110_120_v6`（`v16` 参数集），直接输入现场 **5 × 4 kg 配重工装**的 SolidWorks CAD 参数（`J_add = 4.4923 kg·m²`、水平重力矩 `99.90 N·m`），与实机 `eRob110H120I-BHM-18ET`（`eRob110-120 V6`，`48.3 V`，热态 `40–48 °C`）的 **500 Hz EtherCAT** 实测波形逐帧对照：

![eRob110-120 V6 实机 100 N·m 重载 vs Isaac Sim 插件六联对照图](assets/loaded_100nm_vs_r26.png)

| 500 Hz 实测工况 | 位置 RMS 误差（实机 vs 插件） | 速度 RMS 误差 | 全程 `Iq` `R²` (`r`) | 运动段 `Iq` `R²` / MAE | 峰值 `Iq`（实机 vs 插件） |
|---|---:|---:|---:|---:|---:|
| **Run 1**：`10°/s · 10°/s²` 全 `180°` 四象限（`±100 N·m`） | `0.0075°` | `0.21°/s` | **`0.9963`** (`0.9982`) | **`0.9981`** / `0.21 A` | `11.53 A` vs `11.35 A` (`1.5%`) |
| **Run 2**：`20°/s · 30°/s²` `±60°` 连续穿越零点往复 | `0.0121°` | `0.36°/s` | **`0.9963`** (`0.9982`) | **`0.9962`** / `0.25 A` | `9.72 A` vs `10.00 A` (`2.9%`) |
| **Run 3**：`30°/s · 60°/s²` `±45°` 大惯量加减速往复 | `0.0191°` | `0.35°/s` | **`0.9916`** (`0.9962`) | **`0.9943`** / `0.25 A` | `8.18 A` vs `8.25 A` (`0.9%`) |

**一键本地复现（随包公开 500 Hz 纯实测数据，`558 KB`，不含仿真数组）**：
- 纯实测数据：[`validation/real_100nm_bench_500hz.npz`](validation/real_100nm_bench_500hz.npz)
- 复现与出图脚本：[`validation/replay_100nm_validation.py`](validation/replay_100nm_validation.py)
  ```bash
  cd isaac_sim_extension
  python validation/replay_100nm_validation.py --plot repro_100nm.png
  ```

---

## 快速上手（3 步跑通）

### 1. 准备 20 kHz 求解器 Python 环境

在仓库根目录（`eRob_Digital_Twin`）下创建虚拟环境并安装依赖：

```bash
python -m venv .venv
# Windows PowerShell:
.\.venv\Scripts\Activate.ps1
# Linux / macOS:
# source .venv/bin/activate

pip install numpy scipy numba
```

### 2. 自动下载 Hugging Face `1.0.2_00` USD 模型并跑通 19 项一致性自检

```bash
cd isaac_sim_extension
python setup_runtime.py --fetch-hf-model
```

- **无需登录 Hugging Face**：自动匿名拉取 [`zeroerr/simready-erob`](https://huggingface.co/datasets/zeroerr/simready-erob)（`1e4a71df...`）下的 `erob110i_v6_brake_joint.usdc` 及 6 张 PBR 贴图（共 `12.7 MB`），并逐文件校验 SHA-256。
- **国内镜像加速**：可附加 `--hf-endpoint https://hf-mirror.com`（或设置环境变量 `HF_ENDPOINT`）。
- **离线/已有本地模型**：将 `--fetch-hf-model` 替换为 `--model-dir <本地模型目录>` 即可直接复制校验。
- 自动生成 `runtime_config.json` 并执行 `runtime/worker.py --self-test`，对位置/速度/电流三模式及 `100 N·m` 大惯量平滑斜坡共 **19 项工况** 做零误差一致性自检（返回 `"ok": true`）。

### 3. 在 NVIDIA Isaac Sim 中打开

使用 **Isaac Sim 自带的 Python**（独立安装版的 `python.bat` / `python.sh`，或 pip 版 Isaac Sim 5.1 / 6.1 虚拟环境里的 `python`）运行：

```bash
# 水平悬臂带载重力演示场景（推荐）
python open_in_isaac.py --payload

# 壳体/接口展示视角（默认）
python open_in_isaac.py

# 输出法兰视角
python open_in_isaac.py --flange
```

> **pip 版 Isaac Sim（5.1 / 6.1）提示**：首次非交互启动前，建议设置环境变量 `OMNI_KIT_ACCEPT_EULA=YES`（PowerShell：`$env:OMNI_KIT_ACCEPT_EULA = "YES"`），避免终端等待手动确认 EULA。

进入界面后：
1. 等待右侧 **ZeroErr eRob Digital Twin** 面板状态变为 `Ready. Press Play to run ZeroErr eRob Digital Twin.`（首次运行会自动编译并缓存 Numba 内核至 `.cache/numba`）。
2. 在**停止（Stop）状态**下选择控制模式（Position / Velocity / Current）和外接惯量（`kg·m²`）。
3. 点击 **Play**，即可实时调整目标指令、外部阻力矩或负载质量/质心，观察 3D 关节运动与实时力矩/电流/效率遥测。

---

## 目录结构

```text
isaac_sim_extension/
├── setup_runtime.py                  # 下载并校验 HF 1.0.2 USD、生成 runtime_config.json、跑 19 项自检
├── open_in_isaac.py                  # 通过 --ext-folder 快速启动 Isaac Sim 并加载演示场景
├── runtime/
│   └── worker.py                     # 20 kHz 独立子进程闭环求解器与 19 项一致性自检
├── exts/zeroerr.erob.twin/
│   ├── config/extension.toml         # Kit 插件清单（zeroerr.erob.twin）
│   └── zeroerr_erob_twin/
│       ├── extension.py              # Isaac Sim UI 面板与时间线/求解器桥接
│       ├── model_scene.py            # USD 属性绑定与 3D 重力矩精确投影
│       ├── model_clock.py            # 渲染帧到 20 kHz 确定性步进调度器
│       └── worker_client.py          # 非阻塞 JSON-stdio 子进程客户端
├── model/
│   ├── eRob110I_V6.usda              # 引用 HF 1.0.2 erob110i_v6_brake_joint.usdc 的无损包装层
│   └── studio.usda                   # 场景灯光
├── examples/
│   ├── horizontal_payload.usda       # 水平轴重力配重演示场景
│   └── connector_view.usda           # 产品展示视角
├── assets/
│   └── loaded_100nm_vs_r26.png       # 100 N·m 实机 vs 插件六联验证对照图
└── validation/
    ├── real_100nm_bench_500hz.npz    # 500 Hz EtherCAT 100 N·m 纯实测数据（49,190 帧，不含仿真数组）
    └── replay_100nm_validation.py    # 一键本地复现指标与六联图脚本
```

## 开源许可

- 插件代码与 USD 包装层：**Apache-2.0**（与 `ZeroErrControl/eRob_Digital_Twin` 保持一致）。
- 从 [`zeroerr/simready-erob`](https://huggingface.co/datasets/zeroerr/simready-erob) 下载的公开 3D USD 资产（`erob110i_v6_brake_joint.usdc` 及贴图）：**CC-BY-4.0**。
