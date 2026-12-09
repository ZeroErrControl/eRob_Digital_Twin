# 模组使用与报错查询

**[English](USAGE_AND_DIAGNOSTICS.md)** | **简体中文**

1. **选择型号。** 在[型号索引](models.json)选控制型号。Newton 装配示例使用前三轴 110T V4、后三轴 70T V4。
2. **查使用条件。** [可检索的逐页正文](manual_pages.json)共 115 页，完整原厂 PDF 手册请前往 [ZeroErr 官网资料下载页](https://www.zeroerr.cn/download/eRob.html) 获取新版。查接线看原手册第 22、33 页起，刹车看第 44 页起，编码器看第 50 页起，启动和带载 PID 看第 65、66 页起，机械安装看第 76 页起，STO 看第 81 页起，扭矩与速度曲线看第 91 页起，故障看第 103～109 页，刚度看第 110～111 页。曲线、表格与插图以官网原版 PDF 为准。
3. **查指令和量纲。** 从 [通信资料](../communication/README_zh.md)查实际总线、固件对应的对象、读写权限、数组范围及单位。量产模组的多轴 CSP 通过所选 CANopen 或 EtherCAT 主站同步施加各轴目标。
4. **读当前状态。** 调用 [communication/device.py](../communication/device.py) 中的 `read_status(...)`（选择 `canopen` 或 `ethercat` 及对应节点），顺序读取位置、速度、电流、状态字和故障信息，用于观察当前状态。由于单次顺序 SDO 读取依次访问多个对象，分析毫秒级换向先后、双编码器变形或多轴末端误差时，应使用支持共同同步周期的 CANopen SYNC / EtherCAT DC 周期 PDO 反馈。
5. **查报错。** 驱动读取 ErrorCode（CANopen / EtherCAT 对象 `0x603F`），根据十六进制值查驱动错误码。控制器 ConFlt、WarnCode、CANopen EMCY、EtherCAT AL 和 SDO 中止码各有独立的查询入口。可通过 [communication/fault_lookup.py](../communication/fault_lookup.py) 离线查码，完整定义见[报错字典](../communication/reference/faults.json)。

### 怎么读仿真输出

单关节模型可观察 `theta_l`（输出角，rad）、`omega_l`（输出角速度，rad/s）、`iq`（q 轴电流，A）和 `tau_tr_l`（传动模型输出扭矩，N·m）。电机电磁力矩由电流产生，传动输出扭矩是减速器传给负载的扭矩。

[33 个仿真信号的工程定义](signals.json)列出量纲、正方向、参考轴和采样时刻。单关节工作台（[joint_workbench.pyw](../joint_workbench.pyw)）中的阶跃响应从零给定切到目标，从第一个到达目标幅度 10% 的采样点到第一个到达 90% 的采样点计算上升时间，正、反向使用同一定义。超调为沿阶跃方向超出目标的最大幅度占比，RMS 统计阶跃后的跟踪误差，末段峰峰值取阶跃后最后 10% 时间。用外载造成的初始偏置或很短的观测窗口作图时，应结合完整波形解读。

评估连续轨迹时按相同时刻和同一坐标求误差，单列换向附近局部峰值，保留单位、反馈采样源与频率。
