# GCAN-212 接入

GCAN-212 是 Ethernet TCP→CAN 网关：电脑有线网口 → GCAN-212 → CAN1 → 关节。它不是 EtherCAT 转接器，不要对这条网线做 EtherCAT 探测。Windows＋USB-CAN 仍用原 `ecan` 入口；GCAN-212 入口在 Windows 和 Mac 上都可用（Mac 未经真实设备实测）。

V2.1.0-rc3新增[单关节双接口身份辅助读取](../ethercat/references/communication.md#可选-can-身份读取)：适用于标准CoE只返回通用名称、且同一唯一关节的EtherCAT和CAN均已连接的情况。先停旧master；以活体CoE锚点核对六条厂家CAN读取，返回完整型号/SN/LoadEncRes。始终只读，不加 `--gcan-allow-control`；原CANopen入口规则保持。新辅助分支仅离线验证，Mac接机实测待执行。

## 1. 默认只读，控制逐条放开

- **默认只读**：允许 `gateway-probe`、`discover`、`identity-state`、`identity`、`monitor`、`inspect` 和 `state read`。标准路径只上传公开EDS可读整数对象及身份字符串，分段上传有长度和次数限制。已确认单关节时，`inspect --single-joint` 可追加严格按顺序、限时的厂家身份及参数读取（只发白名单2/4字节请求），详见 [厂家身份读取](../canopen/references/legacy_identity.md)。这些路径不写对象、不改NMT。
- **控制模式**：写入、运动、停止、失能、复位、保存、PDO 配置、capture，只有在身份与接线核对完成、操作者确认后，才在**每条**命令上显式加 `--gcan-allow-control`。它只对这一条命令生效，不会保存成默认。读电流等不在只读范围的对象也需要它。
- 非法帧、断线、部分发送失败会停止该连接，不自动重连重发。本程序不是急停装置，现场异常按现场流程处置。

## 2. 网关地址方案

| 方案 | 做法 | 电脑侧 |
|---|---|---|
| 推荐：网关预配置 `169.254.212.10/16` | 由负责人确认后，用厂家配置工具（CANet-Wifi-Config-V5）预先设置网关 IP | 有线网口保持默认的自动获取地址（DHCP）；直连没有 DHCP 时，Windows 约 1 分钟内自动分配 169.254.x.x，macOS 自分配 169.254.x.x，与网关同网段，**无需改电脑设置** |
| 出厂地址 `192.168.1.10` | 不改网关 | 需要客户本人确认后，给有线网口做一次临时静态地址设置（管理员权限），测试后恢复自动获取。步骤和命令照 `gateway-check` 输出的 `setup_guide`，工具只给说明，从不执行 |

`169.254.212.10` 是项目约定的推荐地址，尚未在实物网关上配置验证，以网关实际配置为准。Wi-Fi 也覆盖网关网段时，工具不会选用 Wi-Fi，并在 `warnings` / `other_covering` 中提示。

## 3. 按顺序操作

```text
python scripts/zeroerr.py selfcheck --gateway 169.254.212.10
python scripts/zeroerr.py gateway-check --gateway 169.254.212.10
python scripts/zeroerr.py gateway-check --gateway 192.168.1.10:4001 --gateway-channel 1 --no-connect
```

`gateway-check` 只读列出本机有线网卡，找出与网关同网段的唯一有线地址，在该网卡上做一次不发数据的 TCP 连接测试（`--no-connect` 跳过），`changes_made` 恒为 false。端口不写时默认 4001（CAN1 出厂值，CAN2 为 4002）。只有 `ready` 时退出码为 0。

| status | 含义与下一步 |
|---|---|
| `ready` | 找到唯一可用有线地址（TCP 测试通过或已跳过）；运行 `next_command_text`（带实际地址和网卡序号的 `gateway-probe`） |
| `no_wired_link` | 没有已连通的有线网卡；按 `setup_guide` 检查网线、网关供电、网卡是否启用 |
| `no_matching_address` | 有线网卡没有与网关同网段的地址；169.254 方案等待自动分配后重查，出厂地址方案按 `setup_guide` 由客户本人设置 |
| `ambiguous` | 多块有线网卡都匹配；拔掉不用的，或从 `wired_matches` 选一项运行其命令 |
| `unreachable` | 地址匹配但 TCP 不通；核对网关 IP、端口、TCP Server 模式，关闭占用该通道的程序（每通道只接受一个 TCP 连接） |
| `environment_error` | 查不到本机网卡信息 |

随后（示例节点 1–3，按实际替换）：

```text
python scripts/zeroerr.py canopen --interface gcan212 --channel 169.254.212.10:4001 gateway-probe
python scripts/zeroerr.py detect --can-interface gcan212 --can-channel 169.254.212.10:4001 --can-gateway-channel 1 --can-candidates 1-64
python scripts/zeroerr.py canopen --interface gcan212 --channel 169.254.212.10:4001 --can-ids 1,2,3 identity --expect-count 3 --labels 1=J1,2=J2,3=J3 --observe-seconds 10
python scripts/zeroerr.py canopen --interface gcan212 --channel 169.254.212.10:4001 --can-id 1 monitor --seconds 10 --interval-ms 100
python scripts/zeroerr.py canopen --interface gcan212 --channel 169.254.212.10:4001 --gcan-allow-control --can-id 1 move-wait --target 4369 --relative --speed 2913 --accel 2913 --decel 2913 --position-window 728 --stable-seconds 1 --wait-timeout 10 --after stop
```

- 不给 `--local-address`（或写 `--local-address auto`）时，工具只读查询本机网卡，自动选出能直达网关的唯一有线地址，结果写在输出的 `gcan_binding`（`local_address`、`interface_index`、`interface_name`、`method`、`candidates`、`warnings`）。没有或有多个候选时报错并建议运行 `gateway-check`。`--local-address auto` 与 `--interface-index N` 同给时，自动选出的序号必须等于 N。
- 自动选择只按各地址自身前缀判断；“/32 地址 + 单独路由”这类配置识别不了，此时显式给 `--local-address <本机IPv4> --interface-index <序号>`（序号从 `gateway-check` 的 `wired_interfaces` 或系统只读命令获得，不能照抄别的电脑）。
- `gateway-probe` 成功只证明 TCP 和报文格式可用，不证明关节回应；`serial_suffix` 是网关序列号尾部，不是关节序列号。`detect` 的 `scan_complete: true` 只表示扫描结束，不等于发现成功。
- 标准 `identity` 逐节点给身份、状态和映射表，识别数量与 `--expect-count` 不符则 `ok: false`；默认 `full_joint_model` 为null，因为公开EDS没有完整型号字符串或可靠的产品代码映射。符合各自前提时，可选用[厂家完整身份读取](../canopen/references/full_identity_and_pdo.md)或[双接口辅助读取](../ethercat/references/communication.md#可选-can-身份读取)取得型号、SN与LoadEncRes；这些是不同读取路径，不能把标准字段为null解释为所有路径均不可读。可选读取仍失败时保留未知项，再与厂家核对。
- CAN 速率由网关配置决定，命令里的 `--bitrate` 对 GCAN-212 无效（输出 `can_bitrate: null`）。用厂家配置工具核对网关 CAN1 速率与关节一致；不要因为无响应就复位网关或改关节参数。

## 4. 遇到问题看哪一层

| 结果 | 含义与下一步 |
|---|---|
| 本机源地址不属于指定接口 | 参数或网卡配置不符，程序尚未连接；先运行 `gateway-check` |
| 网络不可达 / 10051 | 指定接口缺少到网关的 IPv4 路由；处理本机配置，不绕到 Wi-Fi |
| 拒绝连接 / 立即断开 | 核对 IP、TCP Server 模式、端口和是否有其他程序占用 |
| TCP 连接但没有有效状态通知或 CAN 记录 | 只证明 TCP 连接；核对通知配置和当前设备协议，未发送 CAN 读取 |
| 状态通知正常、全部节点无响应 | CAN 速率、接线、供电、终端电阻、节点范围均待核，不能直接判关节或网关坏 |
| 部分对象读取失败 | 保留对象索引、原始响应及错误，与设备版本和公开字典核对 |
| “GCAN-212 默认只读，连接前拒绝” | 该命令需要控制模式；核对身份与接线、经操作者确认后再加 `--gcan-allow-control` |

## 5. 实测记录与验证边界

2026-10-20 Windows直连早期验证到TCP及CAN1状态通知，CANopen扫描未获得有效节点回应。同日后续经授权将CAN1改为1 Mbps并保存后，厂家自定义CAN实际读得80H100样机型号和状态，重新上电后也确认了速率保存。该次记录保留型号字段与固件协议不一致、初始化报警的发现，当时原因未定，未据此改固件或清故障。早期无回应不能概括为后续所有读取均失败；这项Windows厂家自定义CAN读数也不等于CANopen、Mac或运动验收。

本版新增GCAN双接口辅助身份入口仍仅离线验证。尚待实测的条件包括真实Mac接入、各CANopen/控制命令工况、`gateway-check` 对真实网关的TCP测试、`--local-address auto` 的真实绑定及SDO轮询实际频率。离线测试覆盖帧编解码、TCP拆包/粘包、读取窗口、接口约束与旧入口回归；不能用历史Windows厂家读取成功替代这些验证。本版辅助入口本身不修改网关配置。

## 6. 依据

- 广成官方《GCAN-212 用户手册》V3.11：§4 配置、§5.5 状态通知、附录 A 数据流格式。[官网下载页](https://www.gcan.com.cn/1d49/c5ae/db4c/e37b)。出厂参数：IP `192.168.1.10`、TCP Server、CAN1 端口 4001（CAN2 4002）、CAN 速率 250 kbps；实际配置可能改过，以核对为准。
- Windows 接口约束：[IP_UNICAST_IF](https://learn.microsoft.com/en-us/windows/win32/winsock/ipproto-ip-socket-options)。Mac 接口约束：[Apple IP_BOUND_IF 定义](https://github.com/apple-oss-distributions/xnu/blob/main/bsd/netinet/in.h)。169.254.0.0/16 链路本地地址：[RFC 3927](https://www.rfc-editor.org/rfc/rfc3927)。
- 关节字段使用包内 `ZeroErr Driver_V1.5.eds`。
