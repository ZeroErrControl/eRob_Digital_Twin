# 零差云控 eRob 数字孪生参数标定标准流程

**[English](CALIBRATION_WORKFLOW.md)** | **简体中文**

> **适用范围**：零差云控 `eRob` 全系列单模组台架标准标定（`eRob70`–`eRob170`，全减速比）及多轴机械臂装机个体快速精修。  
> **统一仿真运行核**：`engine/runtime/two_inertia.py`、`fast_core.py`、`harmonic_mechanics.py`（20 kHz 三环伺服闭环 + 40 kHz 耦合机械动力学求解）。  
> **关联文档**：[knowledge/PARAMETER_CALIBRATION_TIERS_zh.md](../knowledge/PARAMETER_CALIBRATION_TIERS_zh.md) · [engine/MODEL_ARCHITECTURE_zh.md](../engine/MODEL_ARCHITECTURE_zh.md) · [完整标定示例：eRob142-120 V4](erob142_120_v4/README_zh.md)

---

## 一、端到端标定总流程

纯机理数字孪生参数标定采用**“先直读锚定 → 再空载解耦 → 再重力带载定标 → 全 39 工况 20 kHz 闭环冻结盲测 → 装机按需快扫”**的递进架构，确保每类参数都在其**信噪比最高、共线性最低**的工况下逐级解耦；所有训练集与留出盲测集在拟合开始前严格冻结。

```mermaid
flowchart TD
    S0["阶段 0：只读硬件快照（< 2 s，不动电机）<br/>直读身份、固件、减速比、FILT 5/6、伺服增益、Q16 滤波器、板端 TP 刚度表"]
    S1["阶段 A 采集：空载标准 27 工况（约 6 min）<br/>4 组电流阶跃 + 1 组动态四换向盲测 + 11 对正反向全速稳态"]
    S2["阶段 A 离线拟合（Stage 0–4，20 kHz 全闭环）<br/>等效电感 L、双端油脂流变、O2/O4 运动学、电角采样偏置、Jm/Kt 不变量"]
    S3["阶段 B 采集：单摆重力带载 12 工况（约 7 min）<br/>CAD 核验 TauG = 50%–115% 额定：5 对满圈四象限稳态 + 2 组高重力急停换向"]
    S4["阶段 B 离线联合拟合（Stage L1–L5，20 kHz 全闭环）<br/>绝对 s_Kt 与真实 Jm、低扭矩刚度精修(锁 k3)、随速刚度、四象限啮合损耗、HMS/阻尼/松弛/柔顺模态"]
    S5["全 39 工况冻结盲测验收<br/>15 组未见留出工况 + 8 张诊断对比图 → 同步至 parameters/models/"]
    S6["多轴整臂装机精修（按需）<br/>单轴约 25 s 空载快扫锁定第 2 级个体差异 + 实际作业轨迹核验"]

    S0 --> S1 --> S2 --> S3 --> S4 --> S5 --> S6
```

---

## 二、参数四级分层与可观测性 / 跨速比边界

`parameters/models/*.json` 中 35+ 项纯机理参数按**获取方式、个体离散度、空/带载可观测性及跨速比迁移能力**分为四级（详见 [knowledge/PARAMETER_CALIBRATION_TIERS_zh.md](../knowledge/PARAMETER_CALIBRATION_TIERS_zh.md)）：

| 分级 | 参数清单（变量名与单位） | 个体离散与跨速比属性 | 获取 / 识别路径 |
|---|---|---|---|
| **第 0 级**<br>直读与规格真值 | `N`、`Nkin = N + 1`、`pole_pairs`、`R` (`Ω`)、标称 `Kt` (`N·m/A`)、`psi_f` (`V·s/rad`)、`EncRes / LoadEncRes`、`Vdc` (`V`)、`MEncMUFilt / LEncMUFilt` (`5/6`)、`motor_mpc / load_mpc`、三环伺服增益与 Q16 `VelFilt`、板端 `TPPosPWL / TPNegPWL`（4→2 刚度初版）、CAD 整机质量惯量 | 100% 确定，免拟合 | **阶段 0 板端只读快照 + 规格书 / CAD** |
| **第 1 级**<br>同机座基础可迁移项 | 闭环等效电感 `phys.L` (`H`)、绝对转矩比例 `current_to_torque_gain_scale` (`s_Kt`)、真实转子惯量 `Jm` (`kg·m²`)、`Jl = 3·Jm`、输出端轴承/油封摩擦 `fric.l.{Tc, Ts, low_speed_boost}` 与 `phys.Bl` | 同机座（同电机/同交叉滚子轴承）跨速比基本保持稳定 | `L` 由阶段 A 电流阶跃辨识；`s_Kt` 与真实 `Jm` 由阶段 B 重力锚定；`fric.l / Bl` 由空载双编扭角辨识 |
| **第 2 级**<br>个体强差异、空载可精准辨识 | 波发生器 `O2 / O4` 运动学幅相（`rest_error_amp_rad`、`rest_error_phase_rad`、`rest_error_o4_sin/cos`）、满圈双编装配零偏 `delta_zero`、高速端库仑摩擦 `fric.m.Tc`、油脂触变与剪切稀化拐点（`fric.m.low_speed_boost`、`low_speed_w_eps`）、高速黏性阻尼 `phys.Bm`、惯量比 `Jm / Kt`、电角一阶电流采样偏置 `obs.current_sampling`（`pole_pairs × θ_m`）、负载一阶偏心 `load_o1` | **不可跨台借用**（`O2` 相位在 `[−π, π]` 随机分布，低速油脂阻力个体差可达 3–4 倍） | **阶段 A 空载 27 工况**（或整臂装机单轴 ~25 s 快扫） |
| **第 3 级**<br>空载不可观测，必须带载辨识 | 绝对 `s_Kt`（打破与 `Jm`/摩擦的共同尺度）、非对称三段刚度低/过渡段（`k1, k2, h1, h2`，严格锁板端高扭矩 `k3`）、随速刚度增益 `speed_gain`、四象限受载啮合损耗 `mesh_quadrant_loss`（`mu_sym, mu_quad, preload_Nm`）、载荷相关 `O2` 漂移与 `2×` 刚度调制（`rest_error_abs_*`、`stiffness_mod_*`）、4 支路 `trans.hms` 预滑移滞回、体阻尼 `bulk_damping` 与局域啮合阻尼 `damping`、2 支路广义 Maxwell 松弛 `relaxation_branches`、动态柔顺模态 `compliance_modes` | **强依赖减速比 `N`**；空载完成后必须显式标记 `not_identified` | **阶段 B 单摆重力带载 12 工况** |

> **热漂参数说明（`thermal_compensation_candidate`）**：常规 12 分钟采集温升仅 `ΔT ≈ 3–6 °C`，黏度/转矩温漂系数（`gamma_eta_per_K`, `alpha_kt_per_K`）无法独立分离，默认保持 `enable: false`；仅在专项大温差试验（如 `15 °C → 45 °C`）中开启辨识。

---

## 三、工况矩阵：需要采集哪些工况？各识别什么参数？

### 3.1 阶段 0：上电只读快照（不动电机，`< 2 s`）

通过标准通讯接口（`CANopen` / `EtherCAT` / 驱动器录波接口，详见 [communication/README_zh.md](../communication/README_zh.md)）读取并记录以下现场基准：
- **模组身份与传动比**：序列号、精确运动学传动比 `GearRatio`（`Nkin = N + 1`，如 `-100` 为 `101`、`-120` 为 `121`）、极对数 `PolePrs`、双端编码器分辨率 `EncRes / LoadEncRes`。
- **现场状态与滤波配置**：实测母线电压 `VBus`（闭环仿真直接注入实测值）、功率温度 `PwrTemp`、故障字与编码器滤波阶数 `MEncMUFilt / LEncMUFilt`（`5` 或 `6`）。
- **板上三环伺服与 Q16 滤波器**：当前生效的 `PosGain / VelGain / VelKi / CurrGain / CurrKi / Velffwfactor` 及二阶速度滤波器 Q16 系数（`VelFilt_fb_Q16`、`VelFilt_out_Q16`）。
- **板端预存刚度初版（4→2）**：直读板端四象限刚度表 `TPPosPWL / TPNegPWL`，将正/负方向各两套刚度表按下列精确公式换算并平均为两套 `asym_pwl3` 刚度初版：
  $$k\ [\text{N}\cdot\text{m/rad}] = \frac{\text{raw}_k}{\frac{2\pi}{\text{LoadEncRes}}\cdot 1000\cdot 65536}, \qquad h\ [\text{rad}] = \text{raw}_h \cdot \frac{2\pi}{\text{LoadEncRes}\cdot 256}$$

### 3.2 阶段 A：空载标准 27 工况（约 `6 min`）

所有工况使用驱动器内部同步 4 通道录波（阶跃/动态 `2000` 点，稳态 `1200` 点），采样率为 `20 kHz / RecGap`：

| 子批次 | 控制模式 | 工况明细（17 训练 / 10 冻结盲测） | 采样率与窗长 | 激励特征 | 专门用于识别 / 验证的参数 |
|---|---|---|---|---|---|
| **A1. 电流阶跃**（4 组） | 电流模式 (`mode = 3`) | **训练 3 组**：低 / 中 / 高三档对称电流脉冲（如 `eRob142` 用 `±4 / ±6 / ±8 A`）<br>**盲测 1 组**：更高未见幅值（如 `±10 A`）<br>通道：`MotorEncPos, SpdActual, MotorCurr, CurrRef` | **`20 kHz`**<br>(`RecGap = 1`, `0.10 s`, 2000 点) | 对称短脉冲：`0 → +I (6–8 ms) → 0 → -I (6–8 ms) → 0` | 1. **闭环等效电感 `phys.L`**（固定规格 `R`，拟合电流上升/下降边沿）<br>2. **惯量不变量 `Jm / Kt`**（在 `1.0–4.8 ms` 平稳加速窗对解卷绕 `MotorEncPos` 做二次拟合求 $\alpha_m$，此时 $J_m N^2$ 占总惯量 `95%–99.9%`） |
| **A2. 空载动态换向**（1 组） | 电流模式 (`mode = 3`) | **全程冻结盲测 `dyn_rev_h1`**（中档幅值，如 `±4.5 A`）<br>通道：`MotorEncPos, LoadEncPos, MotorCurr, CurrRef` | **`2 kHz`**<br>(`RecGap = 10`, `1.0 s`, 2000 点) | 4 次连续正负方波换向（`+I → -I → +I → -I → 0`）+ 末尾 `0.45 s` 自由惯性滑行 | **不参与任何拟合**；独立检验 `Jm`、静/动摩擦起动切换、过零死区与滑行减速波形 |
| **A3. 低中速正反向稳态**（14 组，7 对） | 速度模式 (`mode = 2`) | **训练 4 对**：`±1k, ±3k, ±10k_r1, ±20k cnt/s`<br>**留出 2 对**：`±5k, ±30k cnt/s`<br>**末段复测 1 对**：`±10k_r2 cnt/s`（核查温漂重复性）<br>通道：`MotorEncPos, LoadEncPos, MotorCurr, SpdActual` | `182–500 Hz`<br>(`RecGap = 40–110`, 1200 点) | 稳速等待 `≥ 1.4 s` 后触发录波；每档确保覆盖 `≥ 1.1` 电机整圈 | 1. 输出侧库仑摩擦 `fric.l.{Tc, Ts}`（由 `±1k/±3k` 极低速物理扭角锚定）<br>2. 输入侧库仑 `fric.m.Tc` 与油脂剪切稀化平台/拐点（`low_speed_boost`, `low_speed_w_eps`）<br>3. 无重力偏置下的干净空载 `O2 / O4` 运动学幅相<br>4. 电角一阶电流采样偏置 `obs.current_sampling`（`pole_pairs × θ_m`） |
| **A4. 高速满圈稳态**（8 组，4 对） | 速度模式 (`mode = 2`) | **训练 3 对**：`±45k, ±60k, ±120k cnt/s`<br>**留出 1 对**：`±80k cnt/s`<br>通道同 A3 | `98–256 Hz`<br>(`RecGap = 78–205`, 1200 点) | 每档确保覆盖 `≥ 1.02` 负载整圈（约 `0.54–1.44 rad/s`） | 1. 满圈双编装配零偏 `delta_zero`（消除非整圈 `O2` 波峰截断偏置）<br>2. 高速线性黏性阻尼 `phys.Bm / Bl`<br>3. 核验标称 `iC-MU FILT 5/6` 随速群延迟<br>4. 负载一阶偏心 `load_o1` |

### 3.3 阶段 B：单摆重力带载标准 12 工况（约 `7 min`）

在输出法兰安装经 CAD 精确核验质量与质心的单摆重力工装（确认 360° 无干涉净空），选取配重使峰值重力矩 $\tau_G = M g R_{\mathrm{com}}$ 达到**额定扭矩的 `50%–115%`**（跨过三段刚度两处拐点 `h1 / h2` 进入高载段 `k3`，且远低于启停容许峰值与母线限流阈值）：

| 子批次 | 控制模式 | 工况明细（7 训练 / 5 冻结盲测） | 采样率与窗长 | 激励特征 | 专门用于识别 / 验证的参数 |
|---|---|---|---|---|---|
| **B1. 满圈四象限稳态**（10 组，5 对） | 速度模式 (`mode = 2`) | **训练 3 对**：`±10k, ±40k, ±80k cnt/s`<br>**盲测 2 对**：`±25k, ±60k cnt/s`<br>通道：`MotorEncPos, LoadEncPos, MotorCurr, SpdActual` | `36–286 Hz`<br>(`RecGap = 70–550`, 2000 点) | 每组覆盖 `≥ 1.05` 负载整圈，连续扫过 `-τ_G → 0 → +τ_G` 全部四象限（驱动/倒拖）；`±40k` 令波发生器 `2×` 激励扫过负载-柔轮扭振固有频率 $f_n$ | 1. 绝对转矩比例 `s_Kt` 与重力零相位 `theta_g0`<br>2. 真实物理惯量 `Jm = s_Kt · (Jm/Kt)`<br>3. 非对称三段刚度低/过渡段精修（`±10k` 偶部扭角，严格锁板端 `k3`）<br>4. 随速刚度增益 `speed_gain`（三速拟合、`25k/60k` 盲测）<br>5. 四象限受载啮合损耗 `mu_sym, mu_quad, preload_Nm`<br>6. 受载 `O2` 漂移与 `2×` 刚度调制 |
| **B2. 高重力急停振铃与换向**（2 组） | 位置/速度切换（记录 `PosRef`） | **训练 1 组 `dyn_stopgo_pos_train`**：在 **`+τ_G` 水平悬臂处**做急启/急停/驻留/换向（如 `±45k`, `a = 120k`）<br>**盲测 1 组 `dyn_stopgo_neg_ho`**：在 **`-τ_G` 反向悬臂处**采用**不同速度与更高加速度**（如 `±55k`, `a = 150k`）<br>通道：`MotorEncPos, LoadEncPos, MotorCurr, PosRef` | **`500 Hz`**<br>(`RecGap = 40`, `4.0 s`, 2000 点) | 强激发 `10–30 Hz` 柔轮扭振自由衰减振铃、`0.04–0.4 s` 驻留蠕变松弛与满载过零预滑移滞回 | 1. 扭转体阻尼 `bulk_damping` 与局域啮合阻尼 `damping` 解耦<br>2. 4 支路 `trans.hms` 预滑移滞回权重 `W`<br>3. 2 支路广义 Maxwell 黏弹性松弛（`τ = 0.04 s, 0.40 s`）<br>4. 零直流偏置动态柔顺模态 `compliance_modes` |

> **带载安全收口**：全部 12 组采完后，先按 `±10k` 拟合出的重力零位将配重臂缓慢导回**底部垂直零重力平衡位**（`|ActualTorque| ≈ 0`），归零速度 → 抱闸失能 → 恢复原加减速限制。

---

## 四、分阶段 20 kHz 全闭环拟合算法链

正式候选参数全程在**完整 20 kHz / 40 kHz 闭环仿真核**内优化产出（注入现场实测 `VBus`、伺服增益、Q16 `VelFilt` 与标称 `iC-MU FILT 5/6`），不以简化开环拟合直接定稿。

### 4.1 阶段 A：空载 5 步递进辨识（Stage 0–4）

1. **Stage 0（闭环等效电感 `phys.L`）**：固定规格 `R` 与实测 `VBus`，在 3 组训练电流阶跃的上升/下降边沿窗内做对数粗扫 + 线性精扫，最小化 `iq_meas` 边沿 RMSE，并用第 4 组更高幅值阶跃盲测。
2. **Stage 1（双端油脂剪切稀化流变）**：
   - 从 `±1k / ±3k` 奇部扭角扣除标称 `FILT 5/6` 群延迟 $\Delta\delta_{\mathrm{filt}} = \omega_l(\tau_l(\omega_l) - \tau_m(\omega_m))$，在板端刚度上直接锚定输出侧库仑摩擦 `fric.l.Tc`；
   - 用 $I_{\mathrm{odd}}(\omega_l) = I_c + I_{\mathrm{thix}}\tanh(\omega_l / \omega_k) + I_v \omega_l$ 求代数初值后，在 7 对训练稳态上运行 20 kHz 闭环 `least_squares`，优化 `[Tc_m, low_speed_boost, low_speed_w_eps, Bm]`（约束 `Ts = 1.2 · Tc`）。
3. **Stage 2（`O2 / O4` 谐波、`menc_o2` 防过拟合核查与 `5×θ_m` 采样偏置）**：
   - 在满圈训练集上提取相对啮合相位 `2(θ_m - θ_l)`、`4(θ_m - θ_l)` 与负载 `1×` 偏心，再于 20 kHz 闭环中精修 `O2 / O4`；
   - **`obs.menc_o2` 双指标淘汰门**：仅当开启后扭角 AC RMSE 改善 `> 3 μrad` 且电流 AC RMSE 不恶化（`Δiq_ac ≤ +0.015 A`）时才启用，防止虚假电角扰动污染速度环；
   - 由低速训练对提取电角一阶（`pole_pairs × θ_m`）采样偏置并统一以 `iq_meas` 对标实测电流。
4. **Stage 3（`Jm / Kt` 与 `L` 最终抛光）**：固定摩擦与观测链，在 3 组训练阶跃 `1.0–4.8 ms` 加速段对解卷绕 `MotorEncPos` 做二次拟合，20 kHz 闭环锁定不变量 `Jm / Kt`（派生 `Jl = 3 · Jm`），随后在精确反电动势下对 `L` 复精修。
5. **Stage 4（空载 27 组全量验证）**：对全部 10 组未见空载盲测工况做同口径闭环回归并出图核验。

### 4.2 阶段 B：带载联合 5 步递进辨识（Stage L1–L5）

先由空载高速满圈训练对（`±45k / ±60k / ±120k`）锁定满圈双编装配零偏 $\delta_{0,\text{full}}$，消除非整圈 `O2` 截断偏差。

1. **Stage L1（绝对 `s_Kt` 与重力相位 `theta_g0`）**：将 `±10k / ±40k / ±80k` 正反向满圈电流按负载角 360 等分重采样，取**偶部** $I_{\mathrm{even}}(\theta_l) = \frac{1}{2}(I_+ + I_-)$（精确抵消全部奇对称摩擦与啮合损耗），拟合基波幅值 $I_{\mathrm{amp}}$ 与峰值角 $q_{\mathrm{pos}}$：
   $$s_{K_t} = \frac{\tau_G}{I_{\mathrm{amp}} \cdot N_{\mathrm{kin}} \cdot K_{t,\mathrm{nom}}}, \qquad \theta_{g0} = q_{\mathrm{pos}} - \frac{\pi}{2}$$
   同时按 $s_{K_t}$ 等比例将 `Jm / Jl / Bm / Bl / low_speed_boost` 还原至真实物理单位，确保空载 27 组波形严格不变。
2. **Stage L2（板端 4→2 刚度精修与 `speed_gain`）**：
   - 由 `±10k` 偶部扭角扣半隙，**严格锁定高扭矩斜率 `k3` 为板端基线**，仅在低/过渡扭矩段存在实测偏差时精修 `(k1, k2, h1, h2)`；
   - 按训练三速基波扭角比 $g(v) = \delta_{\mathrm{amp}}(10\text{k}) / \delta_{\mathrm{amp}}(v)$ 拟合 `speed_gain`，用盲测 `25k / 60k` 验证。
3. **Stage L2B & L3（受载 `O2` 与四象限啮合损耗闭环精修）**：
   - 在全部 6 组带载训练满圈上以归一化坐标运行 20 kHz 闭环 `least_squares`，同步精修 `[s_Kt, mu_sym, mu_quad]`（多档负载时联合优化 `preload_Nm`），最小化 1–3 阶四象限电流包络误差，并强制执行**空载总库仑严格守恒约束**：
     $$T_{c,m}^{\text{new}} = \frac{s_{K_t}\big(N_{\mathrm{kin}} T_{c,m}^{(v12)} + T_{c,l}^{(v12)}\big) - T_{c,l} - \tau_{\mathrm{preload}}\cdot \mu_{\mathrm{sym}}}{N_{\mathrm{kin}}}$$
   - **单档负载共线边界（`mu_sym` 与 `preload_Nm`）**：在仅有空载与单一重力负载档位（`0` 与 `τ_G`）时，`mu_sym` 与 `preload_Nm` 强共线（`r ≈ +0.975`），数据只能唯一锁定两者合起来的损耗曲线而无法独立拆分。单档负载脚本默认将 `preload_Nm` 固定在额定力矩约 `25%` 的先验值并放宽 `max_nfev` 使优化器自然收敛；若需独立辨识 `preload_Nm`，需补充多档位负载数据并开启轻正则化联合优化（`--free-preload`）。
4. **Stage L4A & L4B（受载 `O2` 与 8 维动态机理联合精修）**：在 `+τ_G` 急停振铃训练集与 `±40k` 共振带上，以归一化坐标联合优化 `bulk_damping`、`mesh_damping`、4 支路 `hms`、2 支路 Maxwell 松弛与动态柔顺模态（直接由实测 `PosRef(t)` 驱动闭环）。
5. **Stage L5A & L5B（全 39 工况冻结盲测验收）**：无修改回放全部 12 组带载与 27 组空载工况，确认空载零退化、全部 15 组冻结盲测达标。

---

## 五、验收标准与多轴装机延伸

- **冻结盲测验收准则**：
  1. 空载未见电流阶跃：电机角加速度增益误差 `< 3%`，电流上升/下降沿 RMSE 大幅收敛；
  2. 空载未见稳态速度对：奇部电流 RMSE `< 2%` 额定电流，且并入带载模型后零退化；
  3. 带载未见四象限满圈：1–3 阶电流包络 RMSE `< 2%` 峰值电流，`speed_gain` 跨速盲测误差 `< 1%`；
  4. 反向高重力急停盲测：相电流、双编扭角与输出轴位置跟踪误差三项同步下降，无虚假相位超前/滞后。
- **多轴机械臂装机个体精修（阶段 6）**：台架已固化同型号第 1、3 级机理参数后，装机到多轴整臂时无需拆臂重做重力摆实验，仅对各轴执行**约 25 s 的空载正反向快扫**即可锁定第 2 级个体差异（`O2` 幅相、装配零偏与油脂低速阻力）。
