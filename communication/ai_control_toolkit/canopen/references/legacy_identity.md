# 旧单关节型号、序列号与参数快照接口

识别已连接的一个或多个关节，优先使用 [逐轴完整身份入口](full_identity_and_pdo.md)：完整型号、SN、每台 LoadEncRes 两遍核对。本页描述保留兼容的 inspect 接口；其中 vendor_identity.ok 只保证型号/SN，不能代替刻度完整状态。

标准节点发现后，用原有 CANopen 连接参数执行 `inspect --output <新结果文件.json>`。
已确认只连接一个关节时加 `--single-joint`，会追加厂家型号和序列号查询。
这只选择只读协议，不是使能或运动授权；多关节不加该选项。
GCAN-212 用已确认的网关参数，子命令相同，不加控制许可。

## 读取结果

- 0x1008、0x1009、0x100A：设备名称、硬件版本、固件版本。
- 原始 EDS 中216个可读整数对象：逐项保留原始应答、读值或失败原因。
  检查 coverage 和 all_documented_parameters_read，不能将流程完成当作全部字段受支持。
- 厂家身份：1005硬件的eTuner V13.80主命令表路径，读取0x0201的
  CustomArray[1,2,5,6,7,8,9]；型号由[2],[5]解码，序列号由[1],[2]解码。
  不使用铭牌、EDS默认值或参数估型代填。
- 厂家参数：电流限制、极对数、编码器分辨率、多圈标志、电子传动比、扭矩字段，
  原始字段名与数值均保留；字段单位和语义需按对应手册解释。
- control_readiness 是读取到的前置条件，不是运动验收。

## 依据与边界

来源为官网下载的eTuner V13.80：

- 主命令表SHA256：22ce12c1c9434b7e3b01978e65929445852b3d9b5a6466eba80c8ecbaa4908f3。
- ZeroErrServo.exe SHA256：a5841c8b073b02743d7e8fc7d06f06221a38c3f0f3014fdf787eb41b9670f9e5。
- DataRefresh.GetModuleSerialNumber / GetModuleModel规定身份位域；
  ZeroErrStringToByte.ConvertString / BuildCanMessage规定只读帧。
- 0x0001[3],[4]先与标准CANopen的硬件、固件号核对。超时、额外回复、格式异常或身份不一致时停止，不重发。
- 旧0x0201路径与新版eRunner手册0x0232路径不同，不能把0x0232固件门槛套给旧路径。
- 厂家回复不回显对象索引，COB-ID与高编号CANopen节点重叠；
  本页旧 inspect 路径用于已确认单关节、节点1..63、硬件1005；新批量入口允许已核实的完整独占低地址总线。其他条件保留标准读取结果，不能据此判定硬件不支持。
- CustomArray[8],[9]为零时模组版本未知；旧ModuleVersion[2..5]不替代铭牌版本。
- GearRatio为电子传动字段，不能直接当机械减速比；型号解码中的reduction_ratio是另一独立字段。

2026-10-26单台70F只读联调已取得型号、序列号和公开参数。
其他型号、Mac、GCAN-212新增读取路径和真实运动仍需各自实测。
