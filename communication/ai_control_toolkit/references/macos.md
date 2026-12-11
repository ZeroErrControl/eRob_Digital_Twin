# macOS 接线、安装与权限

工具包 V2.1.0-rc3-gcan212-identity 工程候选已增加GCAN-212双接口身份辅助读取，见[可选CAN身份入口](../ethercat/references/communication.md#可选-can-身份读取)。该入口固定六条只读查询，不开放控制权限。**Mac 到手先运行 `selfcheck`**（见下文安装步骤）。Mac＋CAN 采用 **GCAN-212 网口接入**，步骤见 [GCAN-212 接入说明](gcan212.md)；原CANopen控制命令的逐条 `--gcan-allow-control` 规则保持。Mac分支、网卡绑定和新辅助入口只做过离线验证，尚未在真实Mac接机测试。原有 SLCAN/gs_usb 路径保留；不要把 GCAN-212 网口当作 EtherCAT 网口探测。

## 选择连接方式

| 接口 | 连接方式 | 软件条件 |
|---|---|---|
| EtherCAT | Mac 有线网口或系统支持的 USB-C/雷电有线网卡 → 模组 EtherCAT IN | 64 位原生 Python、PySOEM、BPF 访问权限 |
| CANopen / GCAN-212 | Mac 有线网口 → GCAN-212 → 模组 CAN | `canopen/requirements.txt`；网关推荐预配置 `169.254.212.10/16`，有线网口保持自动获取地址即可直连 |
| CANopen / SLCAN | Mac USB → 支持 SLCAN 的 USB-CAN 适配器 → 模组 CAN | python-can、pyserial，按适配器要求安装串口驱动 |
| CANopen / gs_usb | Mac USB → gs_usb 兼容 USB-CAN 适配器 → 模组 CAN | python-can、gs_usb、libusb |

EtherCAT 和 CANopen 是独立入口。模组另行供电；EtherCAT 使用有线以太网原始帧，不设置模组 IP、不经 Wi-Fi。网卡名采用实际发现的 `enX`，不能认定 `en0` 就是有线网口。包内 Windows DLL 不能在 Mac 使用。

## 安装

在工具包根目录执行（zip 解压出的 `zeroerr-canopen-ethercat-toolkit`，含 `requirements.txt` 的那一层）。使用原生架构的 Python 3.10+：Apple 芯片用 arm64，Intel 用 x86_64，Python 与所装库保持同一架构（Rosetta 转译运行的 Python 会被 `selfcheck` 判为 fail）。

```bash
python3 -m venv .venv
.venv/bin/python -m pip install -r requirements.txt
.venv/bin/python scripts/zeroerr.py selfcheck
.venv/bin/python scripts/zeroerr.py selfcheck --ethercat
.venv/bin/python scripts/zeroerr.py selfcheck --gateway 169.254.212.10
```

只用 EtherCAT 可改装 `-r ethercat/requirements.txt`。pip 报编译工具缺失时，由用户确认后安装 Xcode Command Line Tools（`xcode-select --install`）。`selfcheck` 只读，不安装、不改设置：逐项给 Python 版本与架构、依赖、有线网卡、BPF 权限，`--ethercat` 时 pysoem、BPF、有线网卡改为必需，`--gateway` 时附带 GCAN-212 直连检查。首次访问 GCAN-212 时 macOS 可能弹出“允许查找并连接本地网络上的设备”，请点允许；拒绝过就在 系统设置 → 隐私与安全性 → 本地网络 中打开所用终端。

## EtherCAT：一次启动服务，后续普通用户操作

```bash
.venv/bin/python scripts/zeroerr.py ethercat adapters
.venv/bin/python scripts/zeroerr.py detect
```

`adapters` 列出网卡，`detect` 默认只读已有 EtherCAT 服务，不初始化新总线。先按接线选网口；下列 `discover` 会初始化整条链的站址和 AL 状态，`connect` 另会改 PDO/Sync 配置并持续发送控制输出，均不是纯读取。取得操作者对这条链的初始化授权后，才在用户终端执行；`en5` 换成实际有线网口。sudo 仅解决 BPF 权限，不代替初始化授权；密码由用户在终端输入。

```bash
sudo "$(pwd)/.venv/bin/python" scripts/zeroerr.py ethercat --interface en5 --allow-init discover
sudo "$(pwd)/.venv/bin/python" scripts/zeroerr.py ethercat --interface en5 --allow-init connect
```

`connect` 启动后台持续 PDO 服务（整条链），返回后服务继续运行。之后用普通用户复用它（默认本机端口 8792）：

```bash
.venv/bin/python scripts/zeroerr.py ethercat --interface en5 status
.venv/bin/python examples/basic_ethercat.py --interface en5 --slave 1
.venv/bin/python scripts/zeroerr.py ethercat --interface en5 --slave 1 state read Pos SpdActual ErrorCode
```

按用户指定的速度、加减速度、停稳窗口和结束动作执行工况。下例速度运动 2 秒后停止并确认停稳（`--stop-window 291` 约 0.2°、`--stop-speed-window 291` 约 0.2°/s，按 524288 count/圈示例，由操作者给出），再关闭服务：

```bash
.venv/bin/python scripts/zeroerr.py ethercat --interface en5 --slave 1 motion velocity --speed 2913 --accel 2913 --decel 2913 --seconds 2 --after stop --stop-window 291 --stop-speed-window 291
.venv/bin/python scripts/zeroerr.py ethercat --interface en5 --slave 1 capture --seconds 5 --output output/run.csv --after preserve
.venv/bin/python scripts/zeroerr.py ethercat --interface en5 close
```

`--after` 必须显式选择（`motion` 也一样）；`motion --after stop` 还要给 `--seconds`、`--stop-window` 和 `--stop-speed-window`，`capture --after stop` 还要给 `--stop-window` 和 `--stop-speed-window`。停稳确认一律同时检查位置与速度：凡给了 `--stop-window`，以及 move-wait、sequence、queue、multi-move 等位置作业（停稳窗口默认取稳定阈值），都必须给 `--stop-speed-window`（count/s，无默认值；0.2°/s 在每圈 524288 count 时约 291，分辨率由操作者按型号确认），缺了在发任何命令前拒绝（见 EtherCAT 通讯参考）。`close` 失能并关闭服务，下次连接重新取得 BPF 权限。`--port` 可指定其它本机端口，后续命令都用同一端口。全部命令见 [EtherCAT 通讯参考](../ethercat/references/communication.md)。

服务只监听本机 127.0.0.1，由本机客户端控制；它不是有身份认证的多用户或远程控制服务，不要向网络转发该端口，避免同时启动第二个 EtherCAT 主站。CSV 由服务进程写出，通过 sudo 启动的服务可能生成 root 所有的文件，读取后把分析结果写到用户可写目录。

## CANopen：GCAN-212 或 USB-CAN

GCAN-212（网关已预配置为 169.254.212.10 时，有线网口保持自动获取地址；出厂 192.168.1.10 时照 `gateway-check` 的 `setup_guide` 由用户本人设置）：

```bash
.venv/bin/python scripts/zeroerr.py gateway-check --gateway 169.254.212.10
.venv/bin/python scripts/zeroerr.py canopen --interface gcan212 --channel 169.254.212.10:4001 gateway-probe
.venv/bin/python scripts/zeroerr.py canopen --interface gcan212 --channel 169.254.212.10:4001 --can-ids 1,2 identity --expect-count 2
```

SLCAN（`--serial-baud` 是电脑到适配器的串口速率，`--bitrate` 是 CAN 总线速率，两者不同；按实际设备填写）：

```bash
.venv/bin/python scripts/zeroerr.py canopen adapters
.venv/bin/python scripts/zeroerr.py canopen --interface slcan --channel /dev/cu.usbmodemXXXX --serial-baud 115200 --bitrate 1000000 discover
.venv/bin/python scripts/zeroerr.py canopen --interface slcan --channel /dev/cu.usbmodemXXXX --serial-baud 115200 --bitrate 1000000 --can-id 3 state read ProductCode Statusword Pos
```

gs_usb（已有 Homebrew 时用它安装 libusb，由用户确认）：

```bash
brew install libusb
.venv/bin/python -m pip install -r canopen/requirements-gs-usb.txt
.venv/bin/python scripts/zeroerr.py detect --can-interface gs_usb --can-channel 0
.venv/bin/python scripts/zeroerr.py canopen --interface gs_usb --channel 0 --can-id 3 state read ProductCode Statusword Pos
```

Node ID 使用实际发现值，默认扫描 1–64。设备存在但无响应时检查总线速率、CAN_H/CAN_L、终端电阻、供电和适配器占用。串口候选可能是传感器，确认是 SLCAN 适配器后才打开。

## 不接硬件先演练

```bash
.venv/bin/python scripts/zeroerr.py detect --can-interface virtual --can-channel 1
.venv/bin/python scripts/zeroerr.py ethercat --interface virtual:2 discover --expect-count 2
```

离线模拟不需要 pysoem、BPF 或网卡，结果带 `simulated: true`，不能当实机记录。更多演练见 README 第 8 节。

## 区分权限来源

| 提示 | 对应处理 |
|---|---|
| BPF / 原始网口 permission denied | 同一个虚拟环境 Python 通过 `sudo` 执行首次 `discover` / `connect`；后续复用服务。Mac 不安装 Npcap。 |
| sudo 后找不到 pysoem | 使用上面的虚拟环境 Python 绝对路径，避免切换到系统 Python。 |
| 本地网络访问被拒（GCAN-212 连不上、TCP 超时） | 系统设置 → 隐私与安全性 → 本地网络，允许所用终端。 |
| 桌面、下载、文稿目录访问提示 | 系统设置 → 隐私与安全性 → 文件与文件夹，给实际运行命令的终端或宿主应用授权。[Apple 说明](https://support.apple.com/guide/mac-help/control-access-to-files-and-folders-on-mac-mchld5a35146/mac)。 |
| 每条命令被 Agent 宿主询问确认 | 由宿主应用的执行审批设置管理，与 BPF 权限分开。本包不添加逐命令审批界面。 |

本包不安装开机提权服务、不修改 sudoers、系统权限或网络设置。网口、OP/PDO、同步与驱动故障排查见 [EtherCAT 通讯参考](../ethercat/references/communication.md)；资料来源见 [SOURCES.md](../SOURCES.md)。
