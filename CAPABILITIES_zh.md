# 产品覆盖范围

**[English](CAPABILITIES.md)** | **简体中文**

| 内容 | 产品提供什么 |
|---|---|
| 型号选择 | 每个控制型号或版本一份参数（共 44 份）。六轴应用示例的 J1～J3 为 eRob110T V4、120 减速比，J4～J6 为 eRob70T V4、100 减速比。 |
| 仿真 | 44 份型号共用同一套纯机理闭环仿真结构（20 kHz 伺服 + 40 kHz 柔性机械 + O2/O4 几何补全 + 广义 Maxwell 黏弹性松弛 + 多支路 HMS 滞回 + 内部动态柔度 + 剪切稀化流变与四象限啮合损耗），支持位置、速度、电流三种量产控制模式。对参数完整并完成实机标定的模组，可预测其在不同指令与负载下的位置、速度、电流和输出扭矩响应。`eRob70-100 V4`、`eRob70-100 V5`、`eRob80-100 V5`、`eRob80-100 V6`、`eRob90-100 V6`、`eRob110-120 V4`、`eRob110-120 V6`、`eRob142-120` 和 `eRob170-120` 共 **9 款**可运行完整动态仿真。其余 **35 份**档案仍缺少基础物理参数，详见[各型号缺项](knowledge/MODEL_PARAMETER_GAPS_zh.md)。 |
| 交互工程台 GUI | 独立单关节仿真工程台 [joint_workbench.pyw](joint_workbench.pyw)，支持**中 / 英 / 日三语实时切换**（默认中文，顶部 `Language` 按钮切换），提供 6 种激励波形、三环 PID 与滤波器调节、分级机理参数编辑、基线 A/B 波形叠绘与机电效率等 8 项 KPI。 |
| 参数标定与通用性分级 | 逐项标注[哪些参数同型号大致通用、哪些需单机空载或带载标定（含刚性四层分化说明）](knowledge/PARAMETER_CALIBRATION_TIERS_zh.md)，并配套开放独立[参数标定标准流程](calibration/CALIBRATION_WORKFLOW_zh.md)与 **`eRob142-120 V4` 全 39 组实机可复现标定示例**（归一化 CSV、20 kHz 闭环拟合脚本及 15 组冻结盲测报告），详见 [calibration/](calibration/README_zh.md)。 |
| 通信 | 提供 CANopen 与 EtherCAT 标准协议，Python 接口与 AI 控制工具包共用同一套 `X5072917X` 量产正式字典：CANopen 250 项（EDS V1.5 222 项 + 量产固件 CAN 离线诊断/恢复配置与通信中断反应 28 项）、EtherCAT 236 项（ESI V3.2.0）。详见 [通信资料](communication/README_zh.md)；Custom-CAN 专有协议资料可按申请提供。 |
| 三维与质量 | 提供 18 个结构型号的原厂三维模型下载链接。每个型号均含带刹车、无刹车两组质量、重心与法兰原点惯量矩阵，共 36 组。[型号与官网下载入口](mechanics/cad_downloads.html) |
| 运行状态 | 支持通过 `communication/device.py` 或命令行工具 `communication/ai_control_toolkit/scripts/zeroerr.py` 经 CANopen / EtherCAT 读取模组状态；客户主站可按同一总线的同步周期保存各轴反馈。[多轴反馈的时间对齐](communication/README_zh.md#多轴反馈的时间对齐) |
| 应用示例与实机验证 | [Newton 整臂轨迹规划](examples/README_zh.md)演示从目标、逆解、闭环仿真到 CSP 指令优化的全过程，并附机甲与海浪两幅原版指令的**实机落纸位置/速度/电流三通道对齐图、720p 实机演示视频与纯实测数据**（`real_alignment.png` / `real_demo_720p.mp4` / `real_measurement.npz`，相对理想刚体位置/速度/电流精度分别提升 4.7～5.0×、9.7～12.8×、5.9～6.3×）。 |
| 报错 | 6 个来源、396 个编号均有中文含义（含 34 个手册排查案例），可通过 `communication/fault_lookup.py` 离线查码。17 个专用编号解释到部件类别，2 个编码器故障的原厂定义存在冲突，5 个告警的上报通道待确认。[报错字典](communication/reference/faults.json) |
