# ZeroErr EtherCAT 模组通讯工具包（Agent 版）

通过 Windows 或 macOS 有线网卡连接 ZeroErr EtherCAT 模组，提供发现从站、CoE 参数读写、速度/位置/电流控制、实时显示和 PDO 数据采集。运动服务持续运行，采集完成后保持当前运动；使用 `stop` 停止运动，`disable` 失能，`close` 停止并关闭连接。

## 安装

1. 安装 Python 64 位。
2. Windows 从 [Npcap 官网](https://npcap.com/) 安装 Npcap，选中 **WinPcap API-compatible Mode**；macOS 使用系统 BPF，不安装 Npcap。
3. 在工具包目录运行：

```powershell
python -m pip install -r requirements.txt
```

Npcap 由使用者按其许可单独安装；本包提供安装链接。免费版通常有同一主体 5 台系统的数量限制，批量部署或随产品分发参阅 [OEM 许可](https://npcap.com/oem/)。

网线连接电脑有线网口与模组 **EtherCAT IN**。本入口的运动与 PDO 采集适用于单从站；`discover` 与离线 CoE 字典查询可列出多个对象。

[ZeroErr 官网](https://www.zeroerr.cn/download/eRob.html)公开提供 EtherCAT 通讯手册与 ESI，eTuner 下载标注为 Windows。本工具的 macOS 实现基于这些公开协议与 PySOEM，不依赖 eTuner 或 USB-CAN。Mac 没有内置网口时使用系统支持的 USB-C/雷电有线网卡，直连 EtherCAT IN；模组单独供电，无需配置模组 IP。

macOS（Intel / Apple Silicon）使用原生 Python 3.10+ 和 `enX` 网口名。先运行 `python scripts/zeroerr_ethercat.py adapters`，按描述选择有线网卡。BPF 权限不足时，用 `sudo` 加虚拟环境 Python 的绝对路径执行 `discover`、`connect` 或 `serve`；已经启动服务后的其他命令可由普通用户执行：

```bash
sudo /绝对路径/.venv/bin/python scripts/zeroerr_ethercat.py --interface en5 discover
sudo /绝对路径/.venv/bin/python scripts/zeroerr_ethercat.py --interface en5 --slave 1 connect
python scripts/zeroerr_ethercat.py --slave 1 state read Pos ErrorCode
python scripts/zeroerr_ethercat.py --slave 1 close
```

`en5` 使用实际发现的名称。Windows 和 macOS 的 EtherCAT 通讯均已由用户确认验证通过；具体验证网卡、控制模式和采集工况未逐项记录。默认 Free-run，请求周期与实际周期都记录，桌面系统不承诺硬实时。

## 最短使用路径

```powershell
# 列出网卡，从中选择接模组的有线网卡名称或 GUID
python scripts/zeroerr_ethercat.py adapters

# 发现从站；EtherCAT 使用拓扑序号，不使用 CAN ID
python scripts/zeroerr_ethercat.py --interface '{网卡GUID}' discover

# 启动后台持续通讯，默认 Free-run，请求周期 2 ms
python scripts/zeroerr_ethercat.py --interface '{网卡GUID}' --slave 1 connect

# 查参数
python scripts/zeroerr_ethercat.py --slave 1 state read FirmwareVersion Pos SpdActual RatedCurrent ErrorCode

# 速度模式，数值为 0x60FF 的 count/s
python scripts/zeroerr_ethercat.py --slave 1 motion velocity --speed 10000 --accel 100000 --decel 100000

# 采集 5 秒；采集结束后继续运行
python scripts/zeroerr_ethercat.py --slave 1 capture --seconds 5 --output results/pv.csv

# 明确要求停机
python scripts/zeroerr_ethercat.py --slave 1 stop

# 停止、失能并关闭通讯服务
python scripts/zeroerr_ethercat.py --slave 1 close
```

省略 `--accel`、`--decel` 时保持模组现有参数。`--port` 默认 8792，连接服务仅监听本机。`serve` 可代替 `connect` 在当前终端前台保持通讯。所有在线命令经同一个服务串行执行。Windows 默认采用驱动支持的 Free-run 模式，内部运动控制仍由驱动器执行；主机负责周期交换目标和反馈。`--sync dc` 供具备相应周期精度的环境使用。

## 其他命令

```powershell
# 读取、写入普通参数；写入含现场读回，默认只修改 RAM
python scripts/zeroerr_ethercat.py --slave 1 state read Accel Decel
python scripts/zeroerr_ethercat.py --slave 1 state write Accel=100000 Decel=100000
python scripts/zeroerr_ethercat.py --slave 1 state read 0x1018:1 0x1018:4

# 查询字典：别名、名称、索引均可检索
python scripts/zeroerr_ethercat.py dictionary position

# 绝对位置；或在当前实测位置上增加 10000 count
python scripts/zeroerr_ethercat.py --slave 1 motion position --target 100000 --speed 10000
python scripts/zeroerr_ethercat.py --slave 1 motion position --target 10000 --relative --speed 10000

# 轮廓转矩模式，输入为目标电流 mA
python scripts/zeroerr_ethercat.py --slave 1 motion current --ma 500

# 显示 5 秒，不改变运动
python scripts/zeroerr_ethercat.py --slave 1 monitor --seconds 5 --interval-ms 100

# 指定采集结束停机
python scripts/zeroerr_ethercat.py --slave 1 capture --seconds 5 --output results/run.csv --stop-after-capture

# 当前状态、失能、标准 CiA402 故障复位
python scripts/zeroerr_ethercat.py --slave 1 status
python scripts/zeroerr_ethercat.py --slave 1 disable
python scripts/zeroerr_ethercat.py --slave 1 fault-reset

# 用户明确要求保存时调用；返回保存状态 2 后完成
python scripts/zeroerr_ethercat.py --slave 1 save
```

## 输出

- 命令结果：终端 JSON，包含 `ok`、现场数值或具体错误。
- `capture`：指定位置的 CSV；记录位置、速度、实际电流、0x6077、辅助位置、模式、状态字、错误码、目标量、主机时间和 WKC。
- `valid=1` 表示该帧 WKC 与预期一致；`valid=0` 行保留时间及命令值，不填造实测值。
- `host_time_s` 是主机收到 PDO 的时间；`cycle_interval_s` 是主机通讯间隔。请求 2 ms 不等于每个样本都严格间隔 2 ms，CSV 保留实际时间。
- `Pos`、`SpdActual`、`Speed` 为模组 CoE 用户坐标的 count、count/s；`MotorEncPos` 为独立电机编码器计数，可用 `state read` 读取。辅助位置与电机位置的对象不同。
- `CurrentActual`（0x6078）与 `TorqueActual`（0x6077）按官方手册均为额定电流千分比，不能直接当作 Nm。`CurrentActual_mA = CurrentActual × RatedCurrent / 1000`。
- CSV 来自持续 PDO 采集；FoE 固件升级及多从站运动尚未提供。

## 通讯排错与自行设计工况

现有能力直接使用本包命令。遇到未覆盖的通讯错误，或需要新增运动/采集能力时，Agent 按[详细资料查阅指引](references/communication.md#agent-按需查阅详细资料)优先查本包随附的官方 ESI、故障码字典与逐页手册文本索引，需要完整原厂 PDF 手册时前往官网下载页获取。

## 文件

- `scripts/zeroerr_ethercat.py`：命令入口。
- `examples/basic_communication.py`：连接、读取、运行、采集、停止示例。
- `../../reference/ZeroErr Driver_V3.2.0.xml`：共用官网原始 ESI。
- `../../reference/ethercat.json`：共用整理后的 CoE 索引、子索引、类型、访问属性和别名。
- `references/communication.md`：常用对象、通讯处理经验与官方资料链接。
- `tests/test_toolkit.py`：无需模组的离线测试。

```powershell
python -B -m unittest discover -s tests -v
```
