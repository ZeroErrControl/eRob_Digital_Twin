# 模组通信与 AI 实机控制（CANopen / EtherCAT）

**[English](README.md)** | **简体中文**

本公开版提供 **CANopen** 和 **EtherCAT** 两种工业标准协议接口，基础固件版本为 `X5072917X`，按节点的固件与总线接线选择接口。Custom-CAN 专有协议资料、板内 Recorder 工具与专用运行库不随公开仓库分发，可按客户申请另行提供。

## AI 实机标准协议控制工具包（V2.1.0）

本目录内置面向 AI Agent 与命令行的标准协议实机控制工具包 [ai_control_toolkit/](ai_control_toolkit/README_zh.md)（**V2.1.0，2026-11-09 正式版**），与 Python API（[device.py](device.py)、[fault_lookup.py](fault_lookup.py)）共用 `reference/` 下的同一套量产固件 `X5072917X` 标准协议字典与设备描述文件（CANopen 250 项 + EDS V1.5、EtherCAT 236 项 + ESI V3.2.0）。支持本机自检（`selfcheck`）、单位换算（`units`）、GCAN-212 网关直连（`gateway-check`）、只读发现与逐轴完整身份读取、多段/多轴 PP/PV/PT 作业（立即更新握手 `0x2F→0x3F→0x2F`、`bit12` 完整清零/置位/释放核对及 CANopen `0x6062`/`Pos` 轨迹启动确认与有界补发，解决连发多段 PP 卡 `bit12` 问题）、EtherCAT 有限周期样本（`cyclic-run` CSP/CSV/CST）、临时 PDO 采集恢复与离线 `virtual` 模拟：

- **AI 技能入口**：[ai_control_toolkit/SKILL_zh.md](ai_control_toolkit/SKILL_zh.md)（Agent 英文技能定义文件为 `ai_control_toolkit/SKILL.md`）
- **统一命令行入口**：`python communication/ai_control_toolkit/scripts/zeroerr.py detect`（路由支持 `canopen` / `ethercat` / `selfcheck` / `units` / `gateway-check`）

## 选用资料

| 接口 | 随包文件 | 覆盖 |
|---|---|---|
| CANopen | [对象字典](reference/canopen.json) · [原厂 EDS V1.5](<reference/ZeroErr Driver_V1.5.eds>) | 250 个索引/子索引（原厂 EDS 222 项 + 量产固件 CAN 离线诊断/恢复配置与通信中断反应 28 项），含数据类型、访问权限、位宽、PDO 映射属性。 |
| EtherCAT | [CoE 对象字典](reference/ethercat.json) · [原厂 ESI V3.2.0](<reference/ZeroErr Driver_V3.2.0.xml>) | 236 个索引/子索引，含 CoE 数据类型、位宽、访问权限、PDO 映射属性。 |
| 故障诊断 | [错误码与诊断](reference/faults.json) | 覆盖驱动、控制器、告警及总线通信六类，共 396 个按来源区分的编号，含正常状态。34 个驱动码附手册排查方法和原版 PDF 页码。 |
| 原厂手册 | [ZeroErr 官网资料下载页](https://www.zeroerr.cn/download/eRob.html) | 大体积原厂手册 PDF（`eRob 机器人关节模组用户手册`、`eRob CANopen and EtherCAT 用户手册 v1.10`）不在 Git 仓库中重复存放，请从官网或对应 Release 下载最新版。 |

## 查看一台模组的当前状态

通过 Python API（[device.py](device.py) 中的 `read_status(protocol, node, ...)`）或统一命令行工具（`python communication/ai_control_toolkit/scripts/zeroerr.py`）指定协议（`canopen` / `ethercat`）和节点即可读取实机状态：

- **CANopen**：在 Windows 下使用 GCAN USB-CAN 适配器时，需先安装 GCAN 设备驱动，并按 [GCAN 运行库安装指引](vendor/README_zh.md) 从 GCAN 官网下载与 Python 位数一致的 ECanVCI DLL 放入 `communication/vendor/windows/{x64,x86}/`（或设置环境变量 `ZEROERR_ECAN_DLL`）。默认设备类型为 4，适配器索引 0，通道 0，位率 1 Mbit/s。macOS 或其他适配器可在命令行工具中使用 `slcan` / `gs_usb` 等 `python-can` 后端。
- **EtherCAT**：使用专用有线网卡和 Npcap（Windows 勾选 WinPcap 兼容模式；macOS 使用系统 BPF），按物理顺序选择从站（从 1 起）。探测会初始化主站并使总线进入配置状态。已有主站运行时，请从该主站读取。
- EtherCAT 和离线仿真均可直接跳过 GCAN 安装。

`device.py`（`read_status()`）依次读取各对象并记录主机 UTC 完成时间（`timestamp_utc`，`sampled_together=False`）。CANopen / EtherCAT 返回 CiA402 状态字（`0x6041`）、实际模式（`0x6061`）、位置（`0x6064`）、速度（`0x606C`）、电流（`0x6078`）和错误码（`0x603F`），并通过 [fault_lookup.py](fault_lookup.py) 解析驱动故障说明。顺序 SDO 轮询用于查看状态；分析高频或同步多轴波形时请采用周期同步 PDO 采集。

## 量产模组的多轴 CSP

机甲和海浪示例仅用于演示轨迹规划、优化和离线回放。仿真假定每 1.25 ms 六轴同时采用下一组位置目标。实机部署时，由客户按所选工业标准总线设计主站的周期同步通信代码，两种总线任选其一：

| 总线 | 怎样让各轴在约定周期采用同一组目标 |
|---|---|
| CANopen | 将目标位置 `0x607A` 映射到各轴的同步接收 PDO（RxPDO）。主站先发齐本组各轴目标，再广播 SYNC，让各轴在同一个 SYNC 更新目标。周期按总线位率、轴数和每周期收发的帧数确定。 |
| EtherCAT | 将 `0x607A` 映射到各轴 RxPDO，启用分布式时钟（DC），配置从站的 SYNC0 周期和相位。主站在对应的 SYNC0 前把本组目标送达各轴。 |

示例文件里的 `sequence_relative` 和 `apply_tick` 描述离线目标的顺序和预期生效时间。主站按设备支持的周期实现这些时序。若周期与示例的 1.25 ms 不同，先按实际周期重新生成指令并回放。现场核对的是驱动采用目标的时刻，电脑的发送时间只说明报文何时发出。

配置详见 [ZeroErr 官网](https://www.zeroerr.cn/download/eRob.html) 提供的《eRob CANopen and EtherCAT 用户手册 v1.10》第 3.7.1 节（PDO 传输类型）、第 4.5 节（DC 与 SYNC0）和第 5.5 节（CSP）。

## 多轴反馈的时间对齐

客户主站按同步周期保存各轴反馈，回读时按周期号和节点取数。例如同一周期六轴的位置各占一列，后续计算末端位置时直接读取这一行。

- **CANopen**：主站周期广播 SYNC，各节点的 TxPDO 传输类型设为 1（每收到一个 SYNC 发送一次）。主站在该同步窗口内收齐各节点对应的 PDO，归入同一周期。CAN 帧依次上总线；位置、电流等量在驱动内的实际采样时刻由固件决定。
- **EtherCAT**：主站启用分布式时钟（DC），各从站采用 SYNC0，按统一周期和采样相位配置。主站把该周期的 TxPDO 输入按轴保存。传感器采样相位还受从站输入延时影响。

[device.py](device.py)（`read_status()`）或命令行 SDO 顺序读取会依次查询选中节点的对象并记录主机读取完成时间，适于状态观察；周期性连续采集请使用命令行的 `capture`（PDO / SDO）命令。同步配置见原厂通信手册中 CANopen 的“传输类型”和 EtherCAT 的“DC Mode”。

## 发送指令与解释反馈（CiA402）

| 运动量 | CANopen / EtherCAT（CiA402） |
|---|---|
| 位置 | PP 模式 1，`0x607A` 为绝对目标，`0x6081/6083/6084` 为轮廓速度、加减速度。通过控制字 bit4 上升沿触发，bit12 确认。CSP 模式 8 以 PDO 周期写 `0x607A`。 |
| 速度 | PV 模式 3 或 CSV 模式 9，速度目标为 `0x60FF`。 |
| 电流/转矩 | PT 模式 4 或 CST 模式 10，`0x6071` 的转矩给定经驱动器换算为电流给定，量产模组闭环控制电流。`0x6078` 的实际电流原值乘 `0x6075` 额定电流（mA）再除以 1000 才得到 mA。 |

CiA402 的 `0x6060/0x6061` 是请求/实际模式，`0x6040/0x6041` 是控制字/状态字。在失能状态配置模式和初始给定，然后依次申请 `0x0006 → 0x0007 → 0x000F`，依据状态字确认每步完成。故障读 `0x603F`。通信中断、驱动故障、Controlword 操作和抱闸状态分别监测。PDO 映射/启动、控制模式限制和驱动抱闸时序见原厂手册。CANopen 的 SDO 请求/应答 ID 分别为 `0x600+节点` 和 `0x580+节点`，标量按小端传输。EtherCAT 的对象访问使用 CoE SDO，循环数据通过持续收发的 RxPDO/TxPDO。

## 故障和资料适用范围

先选报错来源，再按数值查表。驱动 `ErrorCode` 及总线协议状态各用各自的编号。例如读取驱动 `0x603F` 得到 `0x8500`，意思是位置跟踪误差超过设定限值。可通过 [fault_lookup.py](fault_lookup.py)（`explain()` / `explain_drive()`）按来源查表，或在 [device.py](device.py)（`read_status()`）返回结果中直接获取当前故障状态与错误码含义。

| 在哪里读到编号 | 查什么 | 编号数 |
|---|---|---:|
| ErrorCode / 0x603F | 驱动错误 | 213 |
| ConFlt | 控制器故障 | 78 |
| WarnCode | 驱动告警 | 9 |
| CANopen EMCY | CANopen 紧急报文 | 9 |
| EtherCAT AL Status Code | 从站应用层状态 | 53 |
| SDO 中止码 | CANopen 或 EtherCAT CoE 对象访问结果 | 34 |

**同码示例。** 负载编码器报 `0x730F`，同次 `ConFlt=3110` 表示多圈保持电池电压低，`ConFlt=3116` 表示多摩川编码器返回的数据长度错误。[fault_lookup.py](fault_lookup.py) 查码时会同时返回这两个判别条件。

**原厂定义的范围。** `0x5114～0x5119`、`0x5441～0x5445` 和 `0x5454～0x5459` 共 17 个专用编号只定义到供电轨、触点或熔断器类别。`0x7304`、`0x7308` 的具体故障部位需要结合实际使用的编码器确认。`0xFF03～0xFF07` 已有含义，当前固件的告警上报通道待确认。

Python 运行依赖见[产品运行依赖](../requirements.txt)。ZeroErr 和 GCAN 保留其各自文件与软件的权利。[ZeroErr 资料下载](https://www.zeroerr.cn/download/eRob.html)
