# ZeroErr EtherCAT 通讯参考

## 常用对象

| 对象 | 别名 | 含义、单位 |
|---|---|---|
| 0x1008 | DeviceName | 设备名称 |
| 0x1009 / 0x100A | HardwareVersion / SoftwareVersion | 硬件/软件版本字符串 |
| 0x1018:1～4 | VendorId、ProductCode、SerialNumber 等 | 身份记录 |
| 0x2422 | FirmwareVersion | 数值固件版本 |
| 0x6040 / 0x6041 | Controlword / Statusword | CiA402 控制字/状态字 |
| 0x603F | ErrorCode | 故障码，十六进制解释 |
| 0x6060 / 0x6061 | OperationMode / ModeDisplay | 请求/反馈模式：1 PP、3 PV、4 PT、8 CSP、9 CSV、10 CST |
| 0x6064 / 0x606C | Pos / SpdActual | 用户位置 count、速度 count/s |
| 0x607A / 0x60FF | TargetPosition / Speed | 目标位置 count、速度 count/s |
| 0x6081 / 0x6083 / 0x6084 | ProfileVelocity / Accel / Decel | 轮廓速度、加速度、减速度 |
| 0x6071 | TargetTorque | 目标电流，占额定电流的千分比 |
| 0x6077 / 0x6078 | TorqueActual / CurrentActual | 实际电流，占额定电流的千分比 |
| 0x6075 | RatedCurrent | 额定电流 mA |
| 0x6079 | VBus | 母线电压 mV |
| 0x20A0 | AuxiliaryPosition | 辅助位置 count |
| 0x2240 / 0x2241 | MotorEncPos / DualEncoderDifference | 电机编码器位置 / 双编码器差值 |
| 0x1010:1 | StoreParameters | 写入 `0x65766173` 保存；状态 1 执行中、2 完成 |

原始字典的读取类型由 ESI 提供；字符串按现场返回长度解码。CAN 私有通讯编号不能直接当作 EtherCAT CoE 索引。

## 通讯经验

- 一个网口由一个持续服务负责 PDO 和 CoE；运动中通过该服务查参，保持周期报文。
- Windows 默认采用 Free-run，配置 0x1C32:1 和 0x1C33:1 为 0。配置 PDO 后持续收发并请求 OP；OP 转换请求发一次，等待状态完成。DC 模式对主机周期精度有要求，Windows 调度抖动可能触发 0x001A 同步错误。
- 模式切换顺序为目标归零、失能、选择模式、确认模式、CiA402 使能；模式切换完成后再下发非零目标。
- 本驱动失能时，0x6041 先变化，内部抱闸和关电随后完成。切换模式时读取 0x60FE bit0 的抱闸输出状态，并完成驱动所需的 300 ms 关电间隔后重新使能；0x4602 是释放抱闸命令，不是实际抱闸状态。
- PP 使用绝对位置命令，bit4 上升沿触发。`--relative` 在主机侧把当前位置与位移相加，再下发绝对位置。
- `fault-reset` 使用 0x6040 bit7。0x730F / 十进制 29455 表示负载编码器多圈电池低电量；若复位后重现，应处理电池与编码器报警，不能当成停机残留码。
- 采集和实时显示完成后保持运动。实际驱动故障或连续 PDO 通讯失败时，服务撤销运动输出并返回故障。
- 主机 CSV 按实际接收时间记录；高频谐波分析需要先确认采样率、时间抖动和观测通道是否满足测量要求。

## 官方资料

- **CANopen / EtherCAT 通讯手册 v1.10**：请前往 [ZeroErr 资料下载页](https://www.zeroerr.cn/download/eRob.html) 或 [官网直链](https://www.zeroerr.cn/d/file/download/eRob%20CANopen%20and%20EtherCAT%E7%94%A8%E6%88%B7%E6%89%8B%E5%86%8Cv1.10.pdf) 获取 PDF。
- **机器人关节模组用户手册**：逐页检索文本见 [manual_pages.json](../../../../knowledge/manual_pages.json)，完整最新版 PDF 请前往 [ZeroErr 资料下载页](https://www.zeroerr.cn/download/eRob.html) 获取。
- **EtherCAT 设备描述文件（ESI）**：本包唯一共用 XML 位于 [ZeroErr Driver_V3.2.0.xml](<../../../reference/ZeroErr Driver_V3.2.0.xml>)，整理后的 CoE 字典位于 [ethercat.json](../../../reference/ethercat.json)；原始压缩包可在 [ZeroErr 官网](https://www.zeroerr.cn/download/eRob.html) 下载。
- [ZeroErr 资料下载页](https://www.zeroerr.cn/download/eRob.html)：查找当前官网提供的手册和设备描述文件。
- [PySOEM 文档](https://pysoem.readthedocs.io/en/stable/)。
- [Npcap 下载与许可](https://npcap.com/)。

## Agent 按需查阅详细资料

已有命令直接调用。遇到本包未覆盖的通讯错误，或任务需要新的工况、采集通道时，Agent 优先查随包的 [报错字典](../../../reference/faults.json)、[官方 ESI](<../../../reference/ZeroErr Driver_V3.2.0.xml>) 与 [逐页用户手册文本](../../../../knowledge/manual_pages.json)。需要完整 PDF 手册或新版资料时，打开 ZeroErr 资料下载页，从“通讯手册”栏目下载 **eRob CANopen and EtherCAT 用户手册**及 **EtherCAT设备描述文件**。

| 当前需求 | 查阅内容与处理路径 |
|---|---|
| 通讯失败、无法进入 OP、PDO 中断 | 用本次返回的从站状态、AL 状态码、WKC 和异常文本定位；在通讯手册中检索 EtherCAT 状态机、同步、PDO、SDO 及对应错误码。PySOEM 接口与异常含义查其官方文档。 |
| 驱动故障或无法使能 | 按 0x603F 错误码查通讯手册的报错原因与处理方法，结合 0x6041 状态字、0x6040 控制字判断动作。驱动错误码与 EtherCAT AL 状态码分别解释。 |
| 自行设计运动与采集 | 查所用 PP/PV/PT 或同步模式的目标量、单位、控制字时序；查目标通道的索引、子索引、类型、位长、PDO 映射属性及周期要求。搜索关键词：SDO、PDO、0x1C12、0x1C13、RxPDO、TxPDO、对象字典。 |

工况用已支持的运动和采集命令组合执行。需要扩展固定 PDO 通道时，依据手册与 ESI 在现有持续通讯服务内修改映射、编解码及 CSV 字段，沿用同一个主站；完成实际采集后再报告该通道已可用。下载链接变化时，从官网资料页按上述资料名称查找。
