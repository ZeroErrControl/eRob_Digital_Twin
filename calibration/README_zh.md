# 数字孪生参数标定流程与可复现示例

**[English](README.md)** | **简体中文**

本目录提供零差云控 `eRob` 旋转关节模组的**纯机理参数辨识标准流程**，以及一套基于本仓库 20 kHz / 40 kHz 全闭环仿真核心（`engine/` + `parameters/`）可直接运行的 **39 组实机完整标定示例（`eRob142-120 V4`）**。

---

## 目录导航

| 路径 | 内容说明 |
|---|---|
| [CALIBRATION_WORKFLOW.md](CALIBRATION_WORKFLOW.md) · [CALIBRATION_WORKFLOW_zh.md](CALIBRATION_WORKFLOW_zh.md) | 独立通用参数标定标准流程：四级参数可观测性分级、阶段 0 板端快照、空载 27 组 + 单摆重力带载 12 组工况设计、20 kHz 全闭环 Stage 0–4 与 Stage L1–L5 分阶段拟合链、冻结盲测验收标准及多轴装机快扫衔接 |
| [erob142_120_v4/README.md](erob142_120_v4/README.md) · [erob142_120_v4/README_zh.md](erob142_120_v4/README_zh.md) | `eRob142-120 V4`（`Nkin = 121`、`FILT 5`、`133.023 N·m` 重力带载）完整标定实例报告：39 组工况明细、真实 CSV 样本、`v11 → v12 → v13` 参数演化全表、15 组冻结盲测成绩与 8 张实测对比图 |
| [erob142_120_v4/calibrate_noload.py](erob142_120_v4/calibrate_noload.py) | 阶段 A 空载 27 组 20 kHz 全闭环拟合与验证脚本 |
| [erob142_120_v4/calibrate_unified.py](erob142_120_v4/calibrate_unified.py) | 阶段 B 带载 12 组 + 空载 27 组联合拟合与全 39 组回归脚本 |
| [erob142_120_v4/data/](erob142_120_v4/data/) | 实机台架采集数据：板端只读快照、标定前先验 `v11` 及全部 39 组归一化 CSV（共约 `6.2 MB`） |
| [erob142_120_v4/results/](erob142_120_v4/results/) | 拟合产出参数集 `v12` / `v13`、逐工况数值验证 JSON 及 8 张英文诊断对比图 |

---

## 快速复现（`eRob142-120 V4` 全 39 组实机工况）

在安装 `pip install -r requirements.txt` 后，从**仓库根目录**执行：

### 1. 快速复验 39 组工况（24 组拟合，15 组盲测，约 1–2 分钟）

加载标定前先验 `v11`、仅空载 `v12` 与统一正式版 `v13`，在全部 39 组实测数据上跑 20 kHz 闭环回归，刷新数值报告并重绘全部 8 张对比图：

```bash
python calibration/erob142_120_v4/calibrate_noload.py --verify-only
python calibration/erob142_120_v4/calibrate_unified.py --verify-only
```

### 2. 从零端到端完整重新拟合（自未标定先验 `v11` 出发）

仅用 24 组训练集执行完整 Stage 0–4 与 Stage L1–L5 闭环参数优化，再对 15 组从未参与拟合的冻结留出集进行盲测验收：

```bash
python calibration/erob142_120_v4/calibrate_noload.py
python calibration/erob142_120_v4/calibrate_unified.py
```

---

## 核心冻结盲测成绩（`eRob142-120 V4`，15 组未参与标定工况）

| 盲测场景 | 核心指标 | 标定前先验 `v11` | 仅空载 `v12` | 统一正式版 `v13` | 改善倍数 (`v11 → v13`) |
|---|---|---:|---:|---:|---:|
| **空载 ±10 A 电流阶跃** (`js_v10000`) | 边沿电流 `Iq` RMSE | `2.212 A` | `0.318 A` | **`0.316 A`** | **7.0×** |
| | 电机角加速度增益误差 | `16.98%` | `2.62%` | **`2.63%`** | **6.5×** |
| **空载动态四换向+滑行** (`dyn_rev_h1`, `±4.5 A`) | 电机角速度 `ω_m` RMSE（起动后） | `8.46 (8.39) rad/s` | `1.11 (0.74) rad/s` | **`1.11 (0.73) rad/s`** | **7.6× (11.4×)** |
| | 输出角位移 `θ_l` RMSE | `14.96 mrad` | `2.44 mrad` | **`2.46 mrad`** | **6.1×** |
| **空载未见稳态速度对** (`±5k / ±30k / ±80k`) | 奇部阻力电流 `I_odd` RMSE | `2.060 A` | `0.0460 A` | **`0.0458 A`** | **45.0×** |
| **带载 133 N·m 满圈四象限** (`±25k / ±60k`) | 全波形 `Iq` RMSE（1–3 阶包络） | `2.793 (2.763) A` | `1.377 (1.275) A` | **`0.460 (0.150) A`** | **6.1× (18.4×)** |
| | 双编扭角 `δ` RMSE | `121.3 μrad` | `143.3 μrad` | **`98.0 μrad`** | **1.24×** |
| **带载 `-133 N·m` 反向高重力急停** (`dyn_stopgo_neg_ho`) | 相电流 `Iq` RMSE | `3.017 A` | `2.144 A` | **`0.563 A`** | **5.4×** |
| | 双编扭角 `δ` RMSE | `118.8 μrad` | `167.0 μrad` | **`76.8 μrad`** | **1.55×** |
| | 输出位置跟踪 `θ_l` RMSE | `0.198 mrad` | `0.165 mrad` | **`0.109 mrad`** | **1.82×** |

> **单档负载可观测性说明**：仅含空载与单一重力负载档位（`0` 与 `133 N·m`）时，`mesh_quadrant_loss` 中的 `mu_sym` 与 `preload_Nm` 强共线（`r ≈ +0.975`）。因此 `calibrate_unified.py` 默认锁定 `preload_Nm = 40.0 N·m`（额定 25% 先验）以保证跨环境稳定复现；若扩展至多档位负载数据，可加 `--free-preload` 联合优化。

通用标定流程详见 **[CALIBRATION_WORKFLOW_zh.md](CALIBRATION_WORKFLOW_zh.md)**；`eRob142-120 V4` 完整分阶段示例与 8 张图表详见 **[erob142_120_v4/README_zh.md](erob142_120_v4/README_zh.md)**。
