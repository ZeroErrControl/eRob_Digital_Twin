---
name: zeroerr-module-communication
description: Discover and control ZeroErr joint modules through CANopen or EtherCAT on Windows and macOS. Use for connected-module identification, parameter access, motion, and data capture with this standard-protocol toolkit.
---

# ZeroErr 模组标准协议通讯（CANopen / EtherCAT）

用户说接好线时，运行 `python -B scripts/zeroerr.py detect`。入口只读探测已连接有线网口及 CAN 适配器，CANopen 默认扫描 Node ID 1–64；按 `selected.command_prefix` 和 `next_command` 执行后续任务，复用已知地址。

## 选择连接

- `ready`：唯一连接地址已确定，沿用返回地址执行任务，不重复扫描。
- `select_device`：多个地址或多条线路有响应，请用户指定控制对象。CANopen 与 EtherCAT 不凭型号猜测为同一台设备。
- `ethercat_setup_required`：按返回 `requirements` 配置环境。Windows 缺少 Npcap 时提供 https://npcap.com/#download，提示启用 WinPcap 兼容模式；安装由用户确认。macOS 使用 BPF 权限，不安装 Npcap。
- `can_setup_required`：处理适配器驱动/依赖（Windows GCAN 适配器需按 [GCAN 安装指引](../vendor/README.md) 从官网下载对应位数 DLL）；SLCAN 串口候选由用户确认，不能把任意 USB 串口当作 CAN。
- `no_device`：按本次接口错误、供电、布线、波特率排查。网口 Up 只表示链路连通，收到从站响应才确认 EtherCAT。

## 操作入口

| 路由 | 能力与资料 |
|---|---|
| `scripts/zeroerr.py canopen` | 共用量产 CANopen 字典（250 项）、官方 EDS V1.5、CiA402、SDO/PDO 采集；读 [README](README.md#canopen) 和 [通讯参考](canopen/references/communication.md) |
| `scripts/zeroerr.py ethercat` | 官方 ESI V3.2.0、CoE、持续 PDO、运动与采集；读 [EtherCAT 说明](ethercat/README.md) |

一个适配器/网口只由一个接收者占用；发现阶段串行运行协议探测，运行时使用选定路由，不在控制过程中自动切协议。已有 EtherCAT 服务复用它，不重复连接。

两种协议的对象字典、控制入口和采集参数各自独立。任务转换时依据对应字典及官方手册；采集结束动作按用户意图和各入口说明显式处理。CANopen 的 `--after stop|preserve` 必填。

运行环境、接线与示例见 [README.md](README.md)。源码与资料范围见 [SOURCES.md](SOURCES.md)。保存参数须显式执行；故障复位走 CiA402 bit7，不调用固件 Reset。
