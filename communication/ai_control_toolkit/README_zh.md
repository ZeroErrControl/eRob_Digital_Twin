# ZeroErr 模组标准协议通讯工具包（Agent 版）

**[English](README.md)** | **简体中文**

集成 Windows / macOS 的 **CANopen、EtherCAT** 标准工业协议：自动发现连接与协议、查询和修改参数、运动控制、数据采集。与本仓库 Python 通讯模块（`../device.py`、`../fault_lookup.py`）共用同一套量产固件 `X5072917X` 标准协议字典与设备描述文件（`../reference/canopen.json` 250 项、`../reference/ZeroErr Driver_V1.5.eds`、`../reference/ethercat.json` 236 项、`../reference/ZeroErr Driver_V3.2.0.xml`）。Mac 使用有线网口连接 EtherCAT，CANopen 使用 SLCAN / gs_usb 兼容适配器。

> Custom-CAN 专有协议与板内 Recorder 工具不在本公开工具包内；如需相关资料，请向 ZeroErr 单独申请。

## 用户说“接好线了”时

Agent 直接运行一次：

```powershell
python -B scripts/zeroerr.py detect
```

程序检查有线网口和 CAN 适配器，CANopen 默认扫描 ID 1–64，读取 CANopen 身份对象（`0x1018:1`）以确认模组；EtherCAT 探测有线网口上的从站。Windows 默认使用 GCAN USB-CAN 通道（需按 [GCAN 安装指引](../vendor/README_zh.md) 放置官方 DLL）；Mac 自动枚举 `gs_usb`，SLCAN 使用明确指定的串口。协议探测串行进行，每次只有一个接收者。发现阶段只读取设备，不发送运动、使能、保存或重启命令。

两条线路或多个地址响应时，由用户指定目标；不把不同线路默认为同一台模组。

- `ready`：已找到唯一设备。按 `selected.command_prefix` 和 `next_command` 继续用户任务，使用返回的地址，不重复扫描。
- `ethercat_setup_required`：有线网口已连通，按 `requirements` 安装 PySOEM 或处理权限。Windows 缺少 Npcap 时，从 [Npcap 官网](https://npcap.com/#download) 安装并勾选 **WinPcap API-compatible Mode**。macOS 使用 BPF，不安装 Npcap。
- `can_setup_required`：指定 SLCAN 串口，或安装 `gs_usb` / GCAN 运行库依赖；串口列表只是候选，不自动向其他串口设备发送 CAN 命令。
- `select_device`：多个设备响应，向用户询问控制哪台设备。
- `no_device`：查看本次返回的接口错误、设备供电和连接。

普通网络的网口连通与 EtherCAT 从站响应分别报告；只有收到从站响应，才确认 EtherCAT。已有本工具的 EtherCAT 服务时复用该服务查询状态，保持运动。

## 运行环境

- 共用：64 位 Python 3.11+（Windows x64 或 macOS Intel / Apple Silicon 原生 Python 环境）。
- Windows CANopen（GCAN）：安装 GCAN USB-CAN 系统驱动，并按 [GCAN 运行库安装指引](../vendor/README_zh.md) 从 [GCAN 官网](https://www.gcan.com.cn/3d05/222b/fb1d/f582/3816) 下载与 Python 位数一致的官方 ECanVCI DLL（`ECanVci64.dll` + `CHUSBDLL64.dll` 或 32 位版本），默认 type 4、index 0、channel 0、1 Mbps。
- macOS CANopen：SLCAN（如 Lawicel 协议固件）或 `gs_usb`/candleLight 兼容适配器；`gs_usb` 另需 `libusb` 与 `canopen/requirements-gs-usb.txt`。原 Windows GCAN DLL 不适用于 macOS。
- EtherCAT：`pysoem>=1.1.12`；Windows 另需 Npcap，macOS 需有线网口及 BPF 访问权限。

```powershell
python -m pip install -r requirements.txt
```

Npcap 由使用者单独安装，部署数量与再分发按 [官方许可](https://npcap.com/oem/) 执行。

### macOS 安装和连接

#### 连接方式与官方资料

[ZeroErr 官网资料页](https://www.zeroerr.cn/download/eRob.html)提供 CANopen / EtherCAT 通讯手册、EDS/ESI 和接线说明；下载的 eTuner 标注为 Windows。当前公开下载页未提供 macOS 专用上位机、USB-CAN 驱动或 Mac 推荐连接方案。

本工具包基于官方公开 EtherCAT 对象与接线定义实现 Mac 入口，使用支持 macOS 的 [PySOEM](https://pypi.org/project/pysoem/)。连接顺序为：**Mac 有线网口 → EtherCAT IN → EtherCAT 型模组**。没有内置网口时使用 macOS 支持的 USB-C/雷电有线网卡；模组另接规定电源。直连模组，不接 Wi-Fi、路由器或普通交换机，不需要给模组配置 IP。CAN 型模组仍需 CAN 适配器，不能只换网线使用 EtherCAT。

SLCAN / `gs_usb` 是可选兼容后端，并非 ZeroErr 官网推荐的适配器。

#### EtherCAT 快速开始

在工具包目录执行；有线网卡应先被 macOS 识别为 `enX`：

```bash
python3 -m venv .venv
.venv/bin/python -m pip install -r requirements.txt
.venv/bin/python scripts/zeroerr.py detect
```

EtherCAT 提示 BPF 权限不足时，使用 `sudo "$(pwd)/.venv/bin/python" scripts/zeroerr.py detect`。启动通讯服务的 `connect` 同样使用这个带 `sudo` 的 Python；服务运行后，普通用户可调用本机 `state`、运动、采集和 `close` 命令。

```bash
# en5 是示例，使用 detect 返回的实际网口
sudo "$(pwd)/.venv/bin/python" scripts/zeroerr.py ethercat --interface en5 --slave 1 connect
.venv/bin/python scripts/zeroerr.py ethercat --slave 1 state read Pos ErrorCode
.venv/bin/python scripts/zeroerr.py ethercat --slave 1 close
```

#### 可选 macOS CANopen 连接

使用已确认支持 SLCAN 或 `gs_usb` 的适配器，再安装可选依赖；仅使用 EtherCAT 时不需要这些依赖。

```bash
brew install libusb  # 仅 gs_usb 需要
.venv/bin/python -m pip install -r canopen/requirements-gs-usb.txt

# SLCAN：明确指定适配器的串口路径，再发现 CANopen 节点
.venv/bin/python scripts/zeroerr.py detect --can-interface slcan --can-channel /dev/cu.usbmodemXXXX
# gs_usb：设备序号以 canopen adapters 的返回为准
.venv/bin/python scripts/zeroerr.py canopen adapters
.venv/bin/python scripts/zeroerr.py canopen --interface gs_usb --channel 0 --can-id 3 state read ProductCode Statusword
```

CANopen 接口可通过 `ZEROERR_CAN_INTERFACE` 和 `ZEROERR_CAN_CHANNEL` 环境变量复用。SLCAN 的串口速率用 `--serial-baud` 指定，与 CAN 总线 1 Mbps 分开。

macOS EtherCAT 通讯已验证通过；macOS CANopen 因无兼容 macOS 的 USB-CAN 适配器而尚未实机验证。两种系统均保留采集实际时间戳，普通桌面系统不承诺硬实时周期。

## 使用返回的连接

统一入口会把后续命令直接交给相应通讯程序，沿用各协议的单位和命令参数。

```powershell
# CANopen：以返回的适配器与 CAN ID 为准
python scripts/zeroerr.py canopen --interface ecan --channel 0 --can-id 3 state read ProductCode Statusword SpdActual

# EtherCAT：以发现的网卡 GUID 和从站序号为准
python scripts/zeroerr.py ethercat --interface '{网卡GUID}' --slave 1 connect
python scripts/zeroerr.py ethercat --slave 1 state read Pos SpdActual RatedCurrent ErrorCode
python scripts/zeroerr.py ethercat --slave 1 motion velocity --speed 10000
python scripts/zeroerr.py ethercat --slave 1 capture --seconds 5 --output results/run.csv
python scripts/zeroerr.py ethercat --slave 1 stop
python scripts/zeroerr.py ethercat --slave 1 close
```

发现连接后沿用对应命令前缀，按用户任务执行。EtherCAT 采集默认保持当前运动，结束停机用 `--stop-after-capture` 或 `stop` 命令；CANopen 的采集和定时运动要求显式 `--after stop` 或 `--after preserve`。保存和故障复位使用对应协议入口，不调用固件 Reset。

## CANopen

对象名称、索引和单位来自共用官方 EDS 与量产固件字典（`../reference/ZeroErr Driver_V1.5.eds` + `../reference/canopen.json`）。

```powershell
python scripts/zeroerr.py canopen dictionary SpdActual
python scripts/zeroerr.py canopen --interface ecan --channel 0 --can-id 3 state read VendorId ProductCode Statusword Pos
# 速度模式运行 5 秒并停止；若用户要求保持运行，指定 --after preserve
python scripts/zeroerr.py canopen --interface ecan --channel 0 --can-id 3 motion velocity --speed 10000 --seconds 5 --after stop --output results/canopen.csv
# 仅采集已有运动，保留原状态
python scripts/zeroerr.py canopen --interface ecan --channel 0 --can-id 3 capture --seconds 5 --after preserve --output results/read.csv
python scripts/zeroerr.py canopen --interface ecan --channel 0 --can-id 3 stop
```

位置模式使用 `motion position --target 10000 --relative --speed 10000 --seconds 5 --after stop`；电流模式使用 `motion current --ma 100 --seconds 1 --after stop`。故障复位为 `fault-reset`，持久保存为 `save`，普通参数 `state write NAME=VALUE` 写入 RAM 并读回。

`capture --method sdo` 轮询对象；`--method pdo` 采集已有 PDO 映射。需要更换映射时，在用户授权的失能配置阶段运行 `pdo-config`，参考 [CANopen 通讯](canopen/references/communication_zh.md)。不同 SDO/PDO 帧保留各自时间戳。

`0x6071/0x6077/0x6078` 采用额定电流千分比，不直接代表负载端 Nm。位置和速度采用驱动用户坐标。只读 Python 示例：[basic_canopen.py](examples/basic_canopen.py)。

## 验证状态

| 系统 | CANopen | EtherCAT |
|---|---|---|
| Windows | 已通过 | 已通过 |
| macOS | 尚未开展（缺兼容适配器） | 已通过 |

上述实机结果未逐项覆盖所有适配器型号和工况；标准协议统一入口另提供完整离线单元测试。

## 功能与资料

| | CANopen | EtherCAT |
|---|---|---|
| 查参、写参、速度/位置/电流控制 | 共用量产 CANopen 字典（250 项，EDS + X5072917X） | 官方 ESI / CoE 字典（236 项） |
| 持续读数与采集 | SDO / PDO、CSV | 持续 PDO、CSV |
| 运动对象 | 显式 Node ID | 单从站 |

- [CANopen 通讯参考](canopen/references/communication_zh.md)、[共用 CANopen 量产字典](../reference/canopen.json)、[官方 EDS V1.5](<../reference/ZeroErr Driver_V1.5.eds>)、[只读示例](examples/basic_canopen.py)。
- [EtherCAT 使用说明](ethercat/README_zh.md)、[CoE 通讯参考](ethercat/references/communication_zh.md)、[共用 EtherCAT 字典](../reference/ethercat.json)、[官方 ESI V3.2.0](<../reference/ZeroErr Driver_V3.2.0.xml>)、[基本控制示例](ethercat/examples/basic_communication.py)。
- [Agent 使用入口](SKILL_zh.md)、[资料与软件来源](SOURCES_zh.md)、[第三方依赖说明](THIRD_PARTY_zh.md)、[GCAN 官方运行库安装指引](../vendor/README_zh.md)。
- 发现结果在终端以 JSON 返回；采集数据写到指定 CSV。

## 自主排错与官方手册

已有功能直接调用。遇到未覆盖的通讯错误或需查阅详细参数定义时，优先查随包的 [报错字典](../reference/faults.json)、EDS/ESI 与 [逐页用户手册文本索引](../../knowledge/manual_pages.json)；完整原厂 PDF 手册（`eRob CANopen and EtherCAT 用户手册 v1.10`、`eRob 机器人关节模组用户手册`）请前往 [ZeroErr 官网资料下载页](https://www.zeroerr.cn/download/eRob.html) 获取。

## 离线测试

```powershell
python -B -m unittest discover -s tests -v
python -B -m unittest discover -s canopen/tests -v
python -B -m unittest discover -s ethercat/tests -v
```
