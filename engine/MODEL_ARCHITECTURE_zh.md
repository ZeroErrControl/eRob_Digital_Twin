# 仿真结构与 Newton 接入说明

**[English](MODEL_ARCHITECTURE.md)** | **简体中文**

## 单个关节

本产品对所有 44 个模组型号与整臂装配采用同一套纯物理机理闭环仿真结构，不同型号与装机个体仅通过参数集区分；未标定或未启用的扩展项在参数集中显式置零或禁用（`"harmonic_mechanics": {"enable": false}`）。

型号表位于 [parameters/models](../parameters/models)。按型号、速比和已知硬件版本建立唯一条目。44 份档案中，`eRob70-100 V4`、`eRob70-100 V5`、`eRob80-100 V5`、`eRob80-100 V6`、`eRob90-100 V6`、`eRob110-120 V4`、`eRob110-120 V6`、`eRob142-120` 和 `eRob170-120` 共 9 款具备完整的必需参数。其余 35 份保留已知参数，缺项以 `null` 表示，详见[型号缺项表](../knowledge/MODEL_PARAMETER_GAPS_zh.md)。载荷惯量和初始角度属于运行工况，独立于型号固有参数。

位置、速度、电流给定进入同一个伺服模型。位置模式输入负载角度（rad），速度模式输入负载角速度（rad/s），电流模式输入电机 q 轴电流（A）。三种模式均通过电流闭环驱动电机，减速器动力学计算传给负载的扭矩。

型号表给出电气、转子、传动弹性、摩擦、编码器、时延和控制器参数。伺服周期为 50 µs（20 kHz），机械积分步为 25 µs（40 kHz）。位置环使用负载反馈，速度环使用电机速度反馈，电流环计算电机电压。电流与有效转矩常数决定电磁转矩。传动与损耗机构由以下统一物理机理组成：
1. **非对称刚度、齿隙与多尺度预滑移滞回**：正反向非对称分段线性扭转刚度（`k_pos_scale`、`k_neg_scale`、`k_high_pos_scale`、`k_high_neg_scale`、`h1_scale`）、输出侧齿隙单边接触（`backlash_arcsec`）、多支路 Prandtl-Ishlinskii HMS 滞回（`hms_multi_W_Nm`、`hms_multi_r_arcsec`）、增量柔轮串联模态（`order2_flex_series`）、齿面啮合阻尼（`mesh_damping_Nm_s_per_rad`）与体阻尼（`bulk_damping_Nm_s_per_rad`）；
2. **波发生器 O2/O4 几何运动学补全**（[runtime/harmonic_mechanics.py](runtime/harmonic_mechanics.py)）：在齿面接触时按守恒端口力偶补全 `(1 - w)` 份二倍频与全权重四倍频运动学传递误差（`rest_error_amp_rad`、`rest_error_phase_rad`、`rest_error_o4_sin/cos_rad`），齿隙空行程内自动归零；
3. **广义 Maxwell 黏弹性松弛、内部动态柔度、双端润滑脂流变与四象限啮合摩擦**（`harmonic_mechanics` 与输入/输出双端流变参数）：
   - **三时间尺度广义 Maxwell 松弛**：主支路 `transmission_relaxation` 叠加两支路 `relaxation_branches`（快/中/慢时间常数），刻画谐波齿面微滑移与减速器停留蠕变；
   - **零静态偏置 Port-Hamiltonian 内部动态柔度**（`compliance_modes`）：由等效惯容 `inertance_kg_m2`、阻尼 `damping_Nm_s_per_rad` 与刚度 `stiffness_Nm_per_rad` 组成无源二阶支路，在稳态零频不引入静态误差，精确描述急停换向及中频振动传递；
   - **输入端 + 输出端双端谐波润滑脂流变与唯一受载齿面摩擦**：高速输入端（波发生器轴承与内壁，作用于 $\omega_m$：`input_grease_thixotropic_Nm`、`input_grease_knee_rad_s`、`input_viscous_scale`）与低速输出端（交叉滚子轴承与刚柔轮啮合腔，作用于 $\omega_l$：`output_grease_thixotropic_Nm`、`output_grease_knee_rad_s`、`output_viscous_Nms_per_rad`）分别建模；受载损耗统一收敛至无源四象限齿面啮合摩擦 `mesh_quadrant_loss`（满足 `mu_sym >= |mu_quad| >= 0`），不设独立标量效率参数。支持单机独立的单参数温度流变修正候选 `thermal_compensation_candidate`（默认关闭）。

同一型号在整机上的个体差异由 [装机参数](../assembly/installed_axes.json) 绑定，同时用于单关节工作台（[joint_workbench.pyw](../joint_workbench.pyw)）与六轴整臂回放。其中哪些参数可跨同型号个体大致通用、哪些受随机装配相位或预紧公差影响必须单台空载/带载标定，以及刚性四层分化特性，详见 [参数通用性与标定分级指南](../knowledge/PARAMETER_CALIBRATION_TIERS_zh.md) 及 `installed_axes.json` 顶层 `parameter_generality` 字段。

## 六轴装配

1. [装配数据](../assembly/robot.json) 给出每个安装变换、输出轴、外壳归属、质量、质心与质心惯量张量。按各轴安装位置换算模组本地正方向，J1、J2 的外壳随下游连杆运动。整模组质量先归属外壳，再分配转子和输出轴自转惯量，防止重复计入。
2. [Newton 装配](arm_flexible_spatial.py) 建立 34 个广义坐标，分别为 6 个电机转角、6 个输出转角、12 个法兰倾覆坐标（110 V4 为 180000 N·m/rad，70 V4 为 86000 N·m/rad），以及 2 根连续变截面连杆的 10 个弯曲、剪切与扭转坐标。支持 `structural` 结构刚度倍率与材料阻尼 `damping_time_s`。
3. 每一拍先由 [六轴伺服](arm_servo_ports.py) 算出电气驱动、流变摩擦、多支路滞回与接触刚度，再由 [闭环求解内核](csp_replay_kernel.py) 在 20 kHz 同拍叠加几何 O2/O4 谐波、广义 Maxwell 松弛、内部动态柔度与四象限啮合损耗，并由 [耦合积分](runtime/coupled_mechanics.py) 推进电机、负载和弹性自由度。新状态经 iC-MU 编码器滤波链反馈到下一控制拍。该装配采用 R8 笔座，法兰安装面到笔座前端 23.0 mm，笔尖再伸出 20.5 mm。
4. [同步 CSP 回放](arm.py) 每 25 拍为六轴同时更新一个 800 Hz 指令组；关节内部按 20 kHz 插补、位置滤波与速度前馈执行，全部位置、电流与末端预测均直接由闭环仿真输出。

### 换成自己的机械臂或重新标定

先确定每根轴的拓扑顺序、外壳归属、正方向和编码器零位，录入质量、质心、惯量张量与工具 TCP，再按相同 JSON 结构填写或导入各轴参数（`assembly/installed_axes.json`）。通过[标定分级指南](../knowledge/PARAMETER_CALIBRATION_TIERS_zh.md)判断哪些参数可在同型号间复用。[eRob142-120 V4 台架示例](../calibration/erob142_120_v4/README_zh.md)展示了怎样用实测数据拟合参数并验证。

## 如何读输出

| 输出 | 定义 |
|---|---|
| `xyz`、`predicted_xyz` | 20 kHz / 40 kHz 闭环仿真与柔性正运动学得到的 TCP，基座坐标，m（两者等价） |
| `q` | 闭环输出转角，装配右手坐标，rad（`predicted_delta_q` 恒为零） |
| `load`、`motor`、`predicted_load` | 两端观测角的本地计数，以 2π/524288 rad/count 表示各自轴端转角；`motor` 为电机端计数（除以速比换算为输出等效计数） |
| `current`、`predicted_current` | 闭环模拟板端采样的 q 轴电流，A |
| `torque_peak_Nm` | 每轴机械积分子步中传动机构实际传递转矩绝对峰值，N·m |
| `current_demand_peak_A`、`torque_demand_peak_Nm` | 电流限幅前需求绝对峰值（A），及其按装机有效转矩常数、运动学速比换算的输出侧等效驱动转矩（N·m） |
| `current_clipped_ticks`、`voltage_clipped_ticks` | 每轴指令段内发生电流或电压饱和的伺服拍数 |

末端预测采用受力变形后的连杆、法兰和未压缩笔尖位置。动力学内核调用 Newton 1.7.0 的关节树和逆动力学内核。两幅完整实例见[规划与优化](../examples/README_zh.md)。
