# ZeroErr EtherCAT 通讯参考

2026-10-30新增 `cyclic-run` 的CSP8/CSV9/CST10有限样本、`after=disable`和独立停止结果见 [周期样本入口](cyclic.md)。以下旧PP/PV/PT命令继续沿用原接口。

## 初始化与读取边界（V2.0.1）

真实网口新建 `Connection` 会调用 `config_init`，枚举整条链、配置站址并改变 AL 通信状态。无服务时的 `discover`、`state read/write`、`param-roundtrip` 都属于此路径，须操作者先授权该网口整条链初始化，再在子命令前给 `--allow-init`。`--slave` 不是初始化范围限制。

`connect/serve` 在此基础上还写 PDO/Sync 配置、请求 OP，周期输出控制字 0、模式 3、零速度和零力矩；不使能、不恢复旧目标，但不是纯读取。已有服务的查询不重新初始化，服务原有周期输出仍继续。底层 Python `Connection(interface, allow_init=True)` 同样需要明确授权；`Client` 不建主站。离线 `virtual:...` 无实物副作用。

## 可选 CAN 身份读取

标准 CoE 的通用名称不是完整型号。本入口用于已确认唯一关节、且同一关节的 EtherCAT 与 CAN 线均已接好的场景。默认使用 Windows ECanVCI 适配器、设备索引0、所选通道、1 Mbps；也支持GCAN-212。先停止旧 EtherCAT master 和其他 CAN 主站，确认关节已失能，再按已有授权执行：

```text
python ethercat/scripts/identity_debug_can.py --interface <已确认网口> --allow-init --unique-same-joint-confirmed --service-port <旧owner端口> --output <新结果.json>
```

GCAN-212在Windows和Mac使用同一命令结构（Mac的python使用本机虚拟环境解释器）：

```text
python ethercat/scripts/identity_debug_can.py --can-interface gcan212 --gateway <实际IPv4:TCP端口> --gateway-channel <1或2> --local-address auto --interface <EtherCAT网口> --allow-init --unique-same-joint-confirmed --output <新结果.json>
```

`--interface`是直连关节的EtherCAT网口；GCAN的TCP连接由 `--local-address auto` 选择唯一匹配的有线网卡，也可用 `--local-address <本机IPv4> --interface-index <网卡序号>` 明确绑定。两条线不可混用；网关不是EtherCAT转接器。网关须事先设好TCP Server、实际端口/通道及与关节匹配的CAN速率，建议开启通道状态通知以便连接核对，见[GCAN接入说明](../../references/gcan212.md)。本入口不修改这些配置，结果的 `CanSource.bitrate` 与 `gateway.can_bitrate` 为null，不能据此说速率已实读。

`--toolkit` 默认本包根目录，`--service-port` 默认8792；旧ECan的 `--channel` 为0或1，`--device-type` 默认4。`--can-interface` 默认ecan。`--allow-init` 必填，许可 EtherCAT `config_init` 整链枚举及ECan路径的USB-CAN初始化；GCAN只建立TCP连接，不配置网关。两条路径都不配置 PDO、不请求 OP、不发使能、失能、运动或参数写入。程序发现 Operation Enabled 会拒绝读取，不替操作者自动失能。程序开始和 CAN 就绪后各检查一次同一服务端口，不能替代对其他程序/端口的物理独占确认。

默认立即读取。若需 CAN 先就绪、再给关节上电，同时提供新的 `--ready <文件>` 与 `--continue-file <文件>`：程序写 ready 后只接收等待，操作者完成上电再创建 continue 文件，最多等待300秒，并在等待后重查 owner。两个参数必须成对；输出和触发路径必须不同且事先不存在，已有结果拒绝覆盖。

读取先以活体 CoE 厂商/HW/FW为锚点，将0x100B作为候选CAN地址，再核对CAN HW/FW，仅发送六条固定厂家只读查询。当前命令表适用HW1005；不盲扫、不重试、不猜型号或刻度。结果包含 `CanSource`、`coe_anchor`、原始 `frames`、逐字段 `rows`、`parameter_sources` 及解码结果；失败保留已得证据。厂家回复不回显索引，间隔检查不能排除任意迟到回复，输出保留此关联限制。无辅助CAN或读取失败时说明未知项，原生count控制仍按自身条件使用。本入口不产出 CANopen `--identity-record` 格式，也不提供跨连接自动缓存。

GCAN始终保持只读，仅在CoE锚点通过后打开固定六条查询窗口；不需要也不接受 `--gcan-allow-control`。结果另含 `gateway.trace` 的13字节TCP记录与错误上下文；窗口、连接在结束或失败后关闭，不重连重发。GCAN分支和Mac导入/绑定分支仅经离线验证，真实Mac接线与设备回应尚待实测。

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
| 0x6064 / 0x606C | Pos / SpdActual | 输出端位置 count、速度 count/s |
| 0x607A / 0x60FF | TargetPosition / Speed | 目标位置 count、速度 count/s |
| 0x6081 / 0x6083 / 0x6084 | ProfileVelocity / Accel / Decel | 轮廓速度、加速度、减速度 |
| 0x6071 | TargetTorque | 目标电流，占额定电流的千分比 |
| 0x6077 / 0x6078 | TorqueActual / CurrentActual | 实际电流，占额定电流的千分比 |
| 0x6075 | RatedCurrent | 额定电流 mA |
| 0x6079 | VBus | 母线电压 mV |
| 0x20A0 | AuxiliaryPosition | 辅助位置 count |
| 0x2240 / 0x2241 | MotorEncPos / DualEncoderDifference | 电机编码器位置 / 双编码器差值 |
| 0x1010:1 | StoreParameters | 写入 `0x65766173` 保存；状态 1 执行中、2 完成 |

原始字典的读取类型由 ESI 提供；字符串按现场返回长度解码。单位与每圈 count 见 [单位说明](../../references/units.md)。

## 通讯经验

- 一个网口由一个持续服务负责整条链的 PDO 和 CoE；运动中通过该服务查参，保持周期报文。服务只监听 127.0.0.1，默认端口 8792。
- Windows 默认采用 Free-run，配置 0x1C32:1 和 0x1C33:1 为 0。配置 PDO 后持续收发并请求 OP；DC 模式对主机周期精度有要求，Windows 调度抖动可能触发 0x001A 同步错误。
- 模式切换顺序为目标归零、失能、选择模式、确认模式、CiA402 使能；完成后再下发非零目标。
- 使能/失能之间等待大于 300 ms（任何原因掉使能后再使能都补足，工具取 0.31 s）；每次新使能后等待至少 500 ms 再发运动目标，依据通讯手册第 41–42 页。0x60FE bit0 是数字输出控制，不用于判断抱闸已动作。
- PP 按手册 V1.10 §5.6.1 握手：等状态字 bit12=0 再拉高 bit4，等 bit12=1 后改发 0x2F 释放 bit4；两步各最多等 2 s（工具策略），超时以“设定点未确认”失败并 Halt。`--relative` 在主机侧把当前位置与位移相加，再下发绝对位置（手册写明 bit6 相对运动不支持）。
- Halt（0x6040 bit8）按 0x605D 停止选项减速，手册默认值 1 为按减速斜坡停止，驱动仍处于运行使能；需要断开使能用 `disable`。ESI V3.2.0 没有 0x605D，工具读不到该值。撤销 Halt 会继续旧目标：从站处于 Halt 且旧目标离当前位置超过到位窗口时拒绝运动，先 `disable` 再运行。
- `fault-reset` 使用 0x6040 bit7。0x730F / 十进制 29455 表示负载编码器多圈电池低电量；若复位后重现，应处理电池与编码器报警。
- 主机 CSV 按实际接收时间记录；同一行字段来自同一 PDO 帧，free-run 下各从站内部采样不同步。

## 命令与示例

运动、停止、失能、复位、参数读写类命令必须写 `--slave`（拓扑序号，从 1 开始），没有对象不发命令；`serve` / `connect` 只需 `--interface`。前缀 `python scripts/zeroerr.py ethercat --interface en5`（Windows 换成 NPF 名称）。数值按 S/M 型号每圈 524288 count 举例（3° = 4369、2°/s = 2913、0.5° = 728、0.2° = 291、6° = 8738）。

```text
python scripts/zeroerr.py ethercat adapters
python scripts/zeroerr.py ethercat dictionary Pos
python scripts/zeroerr.py ethercat --interface en5 --allow-init discover --expect-count 3
python scripts/zeroerr.py ethercat --interface en5 --allow-init connect
python scripts/zeroerr.py ethercat --interface en5 status --expect-count 3
python scripts/zeroerr.py ethercat --interface en5 --slave 1 state read DeviceName SoftwareVersion Statusword ErrorCode Pos
python scripts/zeroerr.py ethercat --interface en5 --slave 1 state write Accel=2913 Decel=2913
python scripts/zeroerr.py ethercat --interface en5 observe --seconds 10 --slaves 1,3 --output out/observe.json
python scripts/zeroerr.py ethercat --interface en5 --slave 1 monitor --seconds 5 --interval-ms 500
python scripts/zeroerr.py ethercat --interface en5 --slave 1 motion position --target 4369 --relative --speed 2913 --accel 2913 --decel 2913 --seconds 1 --after stop --stop-window 291 --stop-speed-window 291
python scripts/zeroerr.py ethercat --interface en5 --slave 1 motion velocity --speed 2913 --accel 2913 --decel 2913 --seconds 2 --after stop --stop-window 291 --stop-speed-window 291
python scripts/zeroerr.py ethercat --interface en5 --slave 1 motion velocity --speed 2913 --accel 2913 --decel 2913 --after preserve
python scripts/zeroerr.py ethercat --interface en5 --slave 1 motion current --ma 100 --seconds 1 --after stop --stop-window 291 --stop-speed-window 291
python scripts/zeroerr.py ethercat --interface en5 --slave 1 move-wait --target 4369 --relative --speed 2913 --accel 2913 --decel 2913 --position-window 728 --stable-seconds 1 --stable-window 291 --timeout 10 --after stop --stop-speed-window 291 --output out/move.json
python scripts/zeroerr.py ethercat --interface en5 --slave 1 sequence --point q0+4369::1 --point q0-4369::1 --point q0::1 --rounds 3 --speed 2913 --accel 2913 --decel 2913 --position-window 728 --stable-seconds 1 --timeout 10 --after stop --stop-speed-window 291 --output out/seq.json
python scripts/zeroerr.py ethercat --interface en5 --slave 1 velocity-run --speed 2913 --accel 2913 --decel 2913 --duration 2 --rest 1 --reverse --rounds 2 --limit 8738 --measure-start 1.5 --measure-end 2 --after stop --stop-window 291 --stop-speed-window 291 --output out/vel.json
python scripts/zeroerr.py ethercat --interface en5 queue --slaves 1,2,3 --point q0+4369 --point q0 --rounds 3 --speed 2913 --position-window 728 --stable-seconds 1 --timeout 10 --after stop --stop-speed-window 291 --record-output out/queue.csv --record-sources Pos,SpdActual,CurrentActual_mA,Statusword --record-interval-ms 100
python scripts/zeroerr.py ethercat --interface en5 multi-move --lane 1=q0+4369,q0 --lane 2=q0-4369,q0 --rounds 2 --total-timeout 45 --speed 2913 --position-window 728 --stable-seconds 1 --timeout 10 --after stop --stop-speed-window 291
python scripts/zeroerr.py ethercat --interface en5 job-result <job_id>
python scripts/zeroerr.py ethercat --interface en5 job-cancel <job_id> --reason 现场取消
python scripts/zeroerr.py ethercat --interface en5 --slave 1 stop --stop-window 291 --stop-speed-window 291 --stop-seconds 1 --stop-timeout 5
python scripts/zeroerr.py ethercat --interface en5 stop-all --stop-window 291 --stop-speed-window 291
python scripts/zeroerr.py ethercat --interface en5 --slave 1 disable
python scripts/zeroerr.py ethercat --interface en5 disable-all
python scripts/zeroerr.py ethercat --interface en5 --slave 1 fault-reset --reset-timeout 3 --observe-seconds 5
python scripts/zeroerr.py ethercat --interface en5 --slave 1 param-roundtrip --object ProfileVelocity --value 2913 --output out/param.json
python scripts/zeroerr.py ethercat --interface en5 capture --slaves 1,2 --seconds 10 --interval-ms 100 --after stop --stop-window 291 --stop-speed-window 291 --output out/capture.csv
python scripts/zeroerr.py ethercat --interface en5 --slave 1 save
python scripts/zeroerr.py ethercat --interface en5 close
```

要点：
- **作业**：move-wait、sequence、velocity-run、queue、multi-move、observe 和带 `--seconds` 的 motion 是服务内异步作业（`motion --after preserve` 不带 `--seconds` 时不建作业），CLI 自动轮询到结束；`job-result <job_id>` 查询，`job-cancel <job_id>` 取消（`job_id` 取作业输出或 `status` 的 `jobs[].job_id`，形如 `1792668127714882400-3`）。同一从站同时只允许一个作业，作业期间对该从站的 `motion` 被拒绝。
- **结束动作**：五个运动作业、motion 和 capture 都必须给 `--after stop|preserve`。motion `--after stop` 必须同时给 `--seconds`、`--stop-window` 和 `--stop-speed-window`，到时 Halt 并确认停稳；motion `--after preserve` 可以不给 `--seconds`，此时下发后立即返回、运动保持，结果 `completion_action: "preserve"`、`left_running: true`，附说明“需另行 stop / stop-all 停止”。命令行和服务端做同样的检查，不合规在动驱动之前就拒绝；motion 不接受 `--record-output`。位置作业 stop = 成功后对全部作业从站 Halt 并确认停稳，未确认则 `ok: false`；preserve = 保持目标与使能。velocity-run preserve = 最后一段到时不 Halt，位置限位随作业结束失效。
- **速度阈值须明显小于运动速度**：位置作业（`move-wait`、`sequence`、`queue`、`multi-move`，比较对象是轮廓速度 `--speed`，且 `--speed` 须为正）、`velocity-run`、`motion velocity/position`（给了 `--stop-speed-window` 时）中，`--stop-speed-window` ≥ |运动速度| 时在发任何命令前拒绝（命令行、服务端、`Client` 三处），提示“速度阈值不小于运动速度，停稳判据无效”；速度为 0 不比较。工具只拦截“≥”，阈值接近运动速度时判据同样无效，按测试计划取运动 2913、阈值 291 count/s。
- **取消与超时**：作业任一段超时、故障、掉使能、PDO 中断、越界、非目标从站超出 `--others-window`，或被 stop/disable/fault-reset/capture `--after stop`/`job-cancel` 取消时，对作业内全部从站发 Halt 并逐台确认停稳。CLI 按 Ctrl+C 或轮询超时会请求 `job-cancel`；Ctrl+C 发生在启动请求途中（还没有作业号）时，对命令里点名的从站逐个 stop。每个周期检查作业内全部从站（含已走完和排队中的）。
- **停稳判定**：Halt 后保持期间每帧位置极差 ≤ `--stop-window` 且 |SpdActual| ≤ `--stop-speed-window`（count/s），连续保持 `--stop-seconds`（默认 0.2 s）；有一帧超出就重新计保持时间；`--stop-timeout`（默认 3 s，最大 10 s）内未满足则 `stopped: false`，因速度未降下来时原因写明当前速度和阈值。
  - **停稳确认一律同时检查位置与速度**：速度阈值没有默认值，凡有停稳窗口就必须给 `--stop-speed-window`，缺了在发任何命令前拒绝，提示“停稳确认需要同时给出位置窗口与速度阈值（--stop-speed-window）”。只看位置极差或只看确认那一帧速度，都不能区分仍在减速的轴，因此不作为停稳依据。按测试计划“连续 1 秒速度 ≤ 0.2°/s、位置变化 ≤ 0.2°”时写 `--stop-window 291 --stop-speed-window 291 --stop-seconds 1 --stop-timeout 5`（0.2°/s 用 `units --counts-per-rev 524288 --deg-per-s 0.2` 换算约 291 count/s；每圈 count 须由操作者按型号确认，换算见 README 第 6 节）。
  - 窗口与速度阈值：位置作业（move-wait、sequence、queue、multi-move）窗口默认取稳定阈值，`--after stop` 和 `preserve` 都要给 `--stop-speed-window`（出错、取消时也要确认停稳）；velocity-run、capture `--after stop`、motion `--after stop` 必须给 `--stop-window` 和 `--stop-speed-window`；motion `--after preserve` 给了 `--stop-window` 也须给速度阈值。`stop`/`stop-all` 两者都不给时只发 Halt，结果 `ok: false`、`confirmed: false`、顶层 `stopped: null`（stop-all 另在 `slaves[]` 逐台给出）。`stop`/`stop-all` 只给其中一个时被拒绝，提示写明“未发 Halt，轴保持原状态”：要立即停下先运行不带窗口的 `stop`/`stop-all`，再补齐两项确认停稳。`--stop-speed-window` 不能为负或 NaN，单给速度阈值不给窗口也拒绝；以上都在发任何命令前检查。不带停稳窗口的定时 motion `--after preserve` 被取消时只发 Halt，停稳结果 `stopped: null`（未确认）。
  - 结果：每个停稳结果（`stops[]`、`segments[].stop`、`stop` 命令的 `stop_check`）带 `speed_rule: "stop_speed_window"`、`speed_window_count_s`、`speed_limit_count_s`、`speed_count_s` 和中文 `criterion`。
  - 作业的顶层 `stopped` 取全部停稳确认的“并且”：段内首次确认失败后，作业级复查通过也不会把它改成 true。另分别给 `stopped_segment`（段内首次确认）和 `stopped_job`（作业级复查），两者不一致时附 `stop_note`。
- **到位与时间戳**：`|Pos−目标| ≤ --position-window`，连续 `--stable-seconds` 内位置极差 ≤ `--stable-window`，且这段时间每帧 |SpdActual| ≤ `--stop-speed-window`（停稳口径一致：只看位置极差会把仍在穿过宽窗口的轴判成到位）；结果 `criteria.arrival_rule` 写明该判据，`segments[].max_abs_speed_in_hold` 给出保持期间最大 |速度|。`--after preserve` 成功时顶层 `stopped` 按此判据并核对结束帧速度（`--stable-seconds 0` 时为 null）；`arrival_s` 与单段超时 `--timeout` 从触发帧起算，另给 `setpoint_acknowledged`。velocity-run 的 t0 取速度指令实际下发帧，静止从停稳确认后起算，最后一段之后不静止。
- **点位**：`目标[:abs|rel|q0][:停留秒]`，`q0+4369` 与 `4369:q0` 等价；`queue`/`multi-move` 用 `--slaves` + `--point`（各轴相同），或每轴一条 `--lane 从站=点位,点位`。负数开头用 `--point=-4369:rel`。queue 前一轴到位、稳定并停留结束后才下发下一轴；multi-move 各轴独立规划、同一周期下发，不是同步插补，`timing` 给出各轴时间差。
- **记录**：作业加 `--record-output`、`--record-sources`、`--record-interval-ms`（0 为每帧）在服务内按帧记录，列名前缀 `s{n}_`；一直记到作业结束，包括 Halt 与停稳确认段。
- **fault-reset**：只复位、不使能、不续跑；`ok` 等于 `--reset-timeout` 内故障位清除；`--observe-seconds` 观察中出现使能则 `ok: false`。
- **参数往返**：需失能；备份→写测试值→读回→恢复→再读回，不保存；任一步失败或 Ctrl+C 都尽力恢复原值。
- **输入与文件**：拒绝 NaN/inf；`--output`、`--record-output`、capture 输出文件已存在则拒绝，并在作业开始前检查。
- **HTTP 超时**：单次请求 12 s 内没有应答时，该请求作废：未执行的运动、参数、采集、复位类请求不再执行；执行途中被放弃的作业取消并 Halt。作废记录见 `status` 的 `abandoned_requests`。queue/multi-move 在一次请求内逐轴使能，约 0.6–1 秒/轴。
- **掉线**：WKC 属于整帧，PDO 连续丢失时所有从站撤销目标；`bus_fault.suspects` 与各从站 `bus_error.suspect` 按 EtherCAT 状态/AL 码标出疑似节点。重新 `connect` 需整链初始化授权，会改通信/控制状态：初始控制字为 0、目标为当前位置，不使能、不恢复旧目标。服务内没有失联从站的自动恢复（恢复后停在 SAFE-OP+ERROR），实机恢复须先确认现场与整链初始化授权，再 `close` 并 `--allow-init connect`。

主要 JSON 字段：move-wait 的 `target`、`position`、`final_error_count`（结束时 position − target，即剩余偏差，不是移动距离；`distance` 是同一个值的旧字段名，保留兼容）；discover 的 `slaves[].state`（EtherCAT AL 状态数值）与 `state_name`（INIT / PRE-OP / BOOT / SAFE-OP / OP，带错误位时加 `+ERROR`）。作业 `completion_action`、`criteria`、`requested_profile`、`profile`（作业开始时 SDO 读回）、`q0`、`segments[]`（`reference`、`command`、`setpoint_acknowledged`、`arrival_s`、`error_count`、`result`：ok、timeout、fault、bus、limit、setpoint、others、cancelled、aborted）、`completed_rounds`、`max_position_error_count`、`elapsed_s`、`halt_sent`、`halts[]`（`time` 含实际控制字）、`stopped`、`stopped_segment`、`stopped_job`、`stop_note`、`stops[]`、`failed_slaves`、`non_target[]`、`cancelled`、`cancel_reason`、`left_running`、`recording`。`halts[]` 与 `stops[]` 汇总作业内全部 Halt 和停稳确认，motion、velocity-run 段内的也在里面；每条带 `stage`（`segment` 段内 / `job` 作业级）、`round`、`index`，各段的明细仍在 `segments[].halt` / `segments[].stop`。velocity-run 的 `runs[]`（command/halt 时间戳、`mean_speed_count_s`、`speed_error_ratio`、`stop`、`rest_actual_s`）与 `max_excursion_count`、`limit_exceeded`；multi-move 的 `timing`、`synchronized: false`；observe 的 `any_became_enabled`、`any_fault`、`any_outputs_changed`；stop 的 `confirmed`、`stop_check`；不带 `--seconds` 的 motion preserve 的 `completion_action`、`left_running`、`note`；capture 的 `target_rate_hz`、`actual_rate_hz`、`max_gap_ms`、`stopped`；fault-reset 的 `fault_cleared`、`auto_enable`、`observation`。

## Python 公开接口（J12）

在 `ethercat/scripts` 下 `from ethercat_runtime import Client`：`Client(port=8792, interface=...)` 的 `status(slave)`、`move_wait(slave, target, *, speed, position_window, stable_seconds, timeout, after, stop_speed_window=..., relative=False, ...)`、`motion(slave, mode, *, after, seconds=None, stop_window=None, stop_speed_window=None, ...)`、`run_job(action, *, after, ...)`、`stop(slave, stop_window=..., stop_speed_window=...)`、`call(动作, **字段)`、`save_log(path, overwrite=False)`。`after` 只能用关键字给出，没有默认值；`motion` 的 `after='stop'` 需要 `seconds`、`stop_window` 和 `stop_speed_window`，`after='preserve'` 不给 `seconds` 时下发后立即返回。停稳确认同样一律同时看位置与速度：给了 `stop_window`、或调用位置作业（move-wait、sequence、queue、multi-move，停稳窗口默认取稳定阈值）而没给 `stop_speed_window`（count/s，无默认值）时，`Client` 在发任何请求前抛 `ValueError`；`stop(slave)` 两者都不给时只发 Halt，结果 `ok: false`。

`run_job` 到时、轮询失败或 Ctrl+C 先发 `job-cancel`，结果只写确实知道的事：
- 取消请求因通信异常未获确认：`cancel_delivered`、`cancelled`、`halt_sent`、`stopped` 都为 null，不断言请求一定未送达；明确的服务回应保留其确认。保留原错误，并提示“取消请求未获有效确认……立即 stop/stop-all 并用 status 核对”。
- 服务返回 `halt_sent: true` 才写“已发 Halt”；返回 false 时写“Halt 未确认送出”。服务回 pending 时继续轮询 `job-result`（最多约 15 秒）。服务自己的错误原文放在 `job_error`。
- Ctrl+C 处理完后抛出 `Interrupted`，它是 `KeyboardInterrupt` 的子类，`.result` 是上面的结果。

服务不在时返回 `ok: false`，不抛连接异常。日志已存在默认拒绝。完整示例见 `examples/j12_ethercat_client.py`。

## 离线模拟

`--interface "virtual:N[;选项]"` 使用 `virtual_ethercat.py`，不需要 pysoem 和网卡；`virtual:empty` 为空链。选项：`lost=K@t1[-t2]`（从服务打开起算，t1>0；给 t2 则恢复）、`fault=K:码[:persist]`、`trip=K:码@秒`（按打开后时间计，只触发一次）、`pos=K:初值`、`ackdelay=K:秒`。结果顶层带 `simulated: true`、`simulation_note`（包括 `connect`、`serve` 的输出）；身份 DeviceName 为 "VIRTUAL eRob (simulated)"、ProductCode 0x56495254。

模拟取舍：每次 `connect` 都是一组新上电的从站，进程间不共享；只模拟节点 K 本身失联，下游一起断用 `lost=2@8,3@8`；撤销 Halt 后继续原指令；bit5=0 未模拟；CSP/CSV/CST 只减速停住；0x6083/0x6084/0x6085 用模拟值 524288 count/s²（手册默认 0），0x6075、0x6079、0x6502 为模拟值；SAFE-OP 下 WKC 的处理是推断，未在实机核对。演练命令见 README 第 8 节。

## 按返回信息排错

| 返回或现象 | 处理 |
|---|---|
| Windows 缺 Npcap 或 wpcap.dll | 从 Npcap 官网安装并选择 WinPcap API-compatible Mode；使用当前虚拟环境的 64 位 Python。`selfcheck --ethercat` 可先检查。 |
| macOS BPF 权限不足 | 参照 [macOS 指南](../../references/macos.md) 通过 sudo 启动一次服务，后续普通用户复用。 |
| 网口有链路、discover 无从站 | 链路不等于 EtherCAT 响应；核对实际有线接口、模组供电、IN 口及当前固件协议。EtherCAT 不使用 CAN ID 或模组 IP。 |
| 持续通讯服务不可用 | 先运行 `connect`（`--interface`、`--port` 与后续命令一致）在后台启动服务；`serve` 是前台常驻命令，会占住终端，不要直接运行。 |
| 已有服务或网口被占用 | 使用同一 `--interface`、`--port` 的 `status`；需要换网口时明确 `close` 原服务，再连接。其它主站占用时先在其软件内断开。 |
| 请求网卡与服务连接网卡不同 | 命令的 `--interface` 与 `connect` 时不同；改用相同网卡名。 |
| 进入 OP 失败 | 保留实际 AL 状态码，核对从站 ESI、固定 PDO 映射和同步模式；默认 `--sync free`，不要仅为消除错误任意切到 DC。 |
| 周期中断、WKC 不足 | 检查实际周期与有效行、线缆/供电/网卡状态及主站独占；错误消除后 `close` 再 `connect`。 |
| SDO abort | 以对应 ESI 的索引、子索引、数据类型、权限和设备状态定位；不是 CiA402 故障码。 |
| 无法使能或运行中故障 | 读取 ErrorCode、Statusword、ModeDisplay，按公开手册解释；`fault-reset` 复位后重现时处理对应物理或配置原因。 |
| 设定点未确认 | bit12 握手超时；核对模式为 PP、从站处于运行使能、没有故障。 |

缺依赖时先执行安装；字典检索、示例 `--help`、离线模拟和离线测试可不连接硬件运行。

## 官方资料

- [CANopen / EtherCAT 通讯手册 v1.10（本地 PDF）](official/eRob_CANopen_EtherCAT_v1.10.pdf)：[官网原文件](https://www.zeroerr.cn/d/file/download/eRob%20CANopen%20and%20EtherCAT%E7%94%A8%E6%88%B7%E6%89%8B%E5%86%8Cv1.10.pdf)。
- [机器人关节模组用户手册 v3.44（本地 PDF）](official/eRob_User_Manual_v3.44.pdf)：[官网原文件](https://download.zeroerr.cn/static/download/eRob机器人关节模组用户手册_V3.44.pdf?=20260823)。
- [EtherCAT 设备描述文件（官网原始 ZIP）](official/EtherCAT_ESI.zip)：[官网下载](https://www.zeroerr.cn/d/file/download/EtherCAT设备描述文件.zip)。程序当前使用的 XML 位于 [esi/ZeroErr Driver_V3.2.0.xml](<esi/ZeroErr Driver_V3.2.0.xml>)。
- [ZeroErr 资料下载页](https://www.zeroerr.cn/download/eRob.html)：查找当前官网提供的手册和设备描述文件。
- [PySOEM 文档](https://pysoem.readthedocs.io/en/stable/)。
- [Npcap 下载与许可](https://npcap.com/)。

## Agent 按需查阅详细资料

已有命令直接调用。遇到本包未覆盖的通讯错误，或任务需要新的工况、采集通道时，优先查上方附带的本地通讯手册与 ESI；接线、指示灯和供电问题查本地关节模组用户手册。需要新版资料时，由用户确认后从 ZeroErr 资料下载页“通讯手册”栏目获取 **eRob CANopen and EtherCAT 用户手册**及 **EtherCAT设备描述文件**，放在当前工作目录的 `references/downloads/` 并复用。

| 当前需求 | 查阅内容与处理路径 |
|---|---|
| 通讯失败、无法进入 OP、PDO 中断 | 用本次返回的从站状态、AL 状态码、WKC 和异常文本定位；在通讯手册中检索 EtherCAT 状态机、同步、PDO、SDO 及对应错误码。 |
| 驱动故障或无法使能 | 按 0x603F 错误码查通讯手册的报错原因与处理方法，结合 0x6041 状态字、0x6040 控制字判断动作。驱动错误码与 EtherCAT AL 状态码分别解释。 |
| 自行设计运动与采集 | 查所用模式的目标量、单位、控制字时序；查目标通道的索引、子索引、类型、位长、PDO 映射属性及周期要求。 |

工况用已支持的运动和采集命令组合执行。需要扩展固定 PDO 通道时，依据手册与 ESI 在现有持续通讯服务内修改映射、编解码及 CSV 字段，沿用同一个主站；完成实际采集后再报告该通道已可用。
