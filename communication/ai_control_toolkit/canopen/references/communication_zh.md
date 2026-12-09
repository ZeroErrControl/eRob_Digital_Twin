# CANopen 通讯参考

**[English](communication.md)** | **简体中文**

## 常用公开对象

| 对象 | 别名 | 单位／用途 |
|---|---|---|
| 0x1018:1 / :2 / :3 | VendorId / ProductCode / RevisionNumber | 设备身份 |
| 0x6040 / 0x6041 | Controlword / Statusword | CiA402 控制字与状态字 |
| 0x603F | ErrorCode | 驱动故障码 |
| 0x6060 / 0x6061 | OperationMode / ModeDisplay | PP=1，PV=3，PT=4 |
| 0x6064 / 0x606C | Pos / SpdActual | 用户位置 count、速度 count/s |
| 0x607A / 0x60FF | TargetPosition / Speed | 目标位置、目标速度 |
| 0x6081 / 0x6083 / 0x6084 | ProfileVelocity / Accel / Decel | count/s、count/s²、count/s² |
| 0x6071 / 0x6077 / 0x6078 | TargetTorque / TorqueActual / CurrentActual | 额定电流千分比 |
| 0x6075 | RatedCurrent | 额定电流 mA |
| 0x6079 | VBus | 母线电压 mV |
| 0x2240 / 0x2241 | MotorEncPos / DualEncoderDifference | 电机编码器位置／双编码器差值 |
| 0x1010:1 | StoreParameters | 写入 ASCII save；手册定义状态 1=执行中，2=完成 |

EDS 中没有 0x1008/0x1009/0x100A 和 0x1018:4，不将 EtherCAT 字符串身份对象直接套用到 CANopen。对象字典与 `communication/device.py` 共用量产固件 `X5072917X` 正式表 [canopen.json](../../../reference/canopen.json)（共 250 项：原厂 EDS V1.5 的 222 项 + 量产固件新增的 `0x2F00`～`0x2F02` CAN 离线诊断/恢复配置与 `0x6007` 通信中断反应共 28 项），可通过 `dictionary` 命令或直接查阅该文件获取。

## 收发与运动

- 标准 11 位 CAN 帧；SDO 请求 0x600+Node ID，响应 0x580+Node ID；索引、子索引、数据按 CANopen 格式编码。
- 设备发现读取 0x1018:1；不发送 NMT Reset。每次事务只使用指定 Node ID。
- CiA402 失能后设置模式与零目标，再按 0x0006、0x0007、0x000F 使能；等待状态字完成。使能/失能间隔大于 300 ms，新使能后至少 500 ms 再发运动目标，依据通讯手册第 41–42 页。
- PP 使用 bit4 上升沿，检查 bit12 确认；相对运动由当前用户位置加位移构造绝对目标。PV/PT 使用驱动内置轮廓，不需 Python 生成毫秒级位置轨迹。
- `stop` 设置控制字 bit8（Halt），按驱动轮廓减速，再读取 SpdActual 与 Pos 确认停止。返回 `halt_sent`、`stopped`、确认耗时与最终状态；Halt 写入成功与停止确认分别报告。默认确认窗口 5 秒、速度绝对值 ≤10 count/s、连续 0.2 秒位置范围 ≤2 count。`disable` 撤销使能；`fault-reset` 使用 bit7，错误持续时读取 0x603F 并查官方手册。

## 采集

4 个 TxPDO 分别由 0x1800–0x1803 和 0x1A00–0x1A03 配置，每帧 64 bit。`pdo-config` 在失能、NMT Pre-operational 下按要求映射字段，设置异步事件周期，再转 Operational；只改 RAM，不自动保存。

传输类型 255 的发送可能由数据变化触发，Event Timer 单独设置不能限制最高发送频率。周期 P ms 同时写入子索引 5（Event Timer）=P、子索引 3（Inhibit Time）=10P，后者单位为 100 μs；默认 P=10。运动采集保持 Pre-operational 完成映射读取、元数据读取和订阅后，再进入 Operational 并启动运动。

PDO 的映射条目必须按显式槽位写入：停用 PDO、映射数置 0、写入条目、写回数量、启用 PDO。公开 EDS 将映射定义为 ARRAY；数量为 0 时不能用动态数组长度去枚举待写条目。

`capture --method pdo` 读取现有映射并订阅接收，不重配正在运行的节点。不同 PDO 按各自接收时刻记录；主机收到同一帧不等于所有物理量具有相同内部采样延迟。GCAN 时间戳使用主机接收时刻；SDO 逐对象记录读取耗时，无法保证高频多通道同步。

## 采集结果与错误上下文

逐字段 CSV 保留对象原值、时间和读取耗时；`.frames.csv` 按收到的 PDO 帧或 SDO 轮询组排列，跨 PDO 字段留空。0x6077/0x6078 的电流等效值为原值 × RatedCurrent / 1000，单位 mA，不是负载端 Nm。

`.meta.json` 包含额定电流、请求工况、初始驱动设置、最终状态、实际采集时长，以及每通道覆盖、频率、边界缺口与内部最大缺口。覆盖参考为两倍周期以内的边界缺口、三倍周期以内的内部缺口；频率相对配置周期的 ±20% 单独标记。评价在采集结束后执行。中断或覆盖不完整文件保留 `.partial` 名称；完整性和物理停止为两个独立结果。

错误包含 `stage`、`can_id`、`object`、`operation` 与 `current_state`，其中最近读取状态附带 `age_s`。发现流程报告检查范围、无响应节点及异常节点；异常长度的 SDO 回包记录后继续其它节点，适配器失效则标记该端点扫描未完成。

## 故障处理与工况扩展

无响应先看适配器驱动、总线速率、终端电阻、Node ID 和模块电源。SDO abort code 是协议对象访问错误；0x603F 是驱动故障，两者分开解释。0x730F / 十进制 29455 对应负载编码器多圈电池低电量，按手册处理电池与编码器报警。

官方 EDS 位于 `communication/reference/ZeroErr Driver_V1.5.eds`；完整原厂通讯手册与模组用户手册请前往 [ZeroErr 官网资料下载页](https://www.zeroerr.cn/download/eRob.html) 获取，资料清单见 [SOURCES_zh.md](../../SOURCES_zh.md)。设计新工况时先确定模式、目标单位与采集通道，复用同一 Session；需要新对象时以官方 EDS 和手册为依据。
