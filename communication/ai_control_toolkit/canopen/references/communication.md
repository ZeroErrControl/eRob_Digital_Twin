# CANopen 通讯参考

## 运动中的报警检查

运动准备、每段目标下发前和运行轮询均读取 Statusword、ErrorCode、ErrorRegister。状态字故障位置位、故障码非零、错误寄存器非零或任一读取失败时，不继续运动目标；运行中的失败进入既有 Halt 与停稳确认。0x1001=0x11 含一般性错误与通信错误位，即使0x603F=0也不能当成全部无异常；不自动清码、复位或清错误历史。

Halt、停稳确认和失能仍可在有报警时尝试。SDO轮询不是硬实时安全保护，检测存在轮询与超时延迟；通信丢失时不能保证停止指令送达。结果分别报告 Halt 已发送与已确认停稳，未知就保留未知。静止休息期间的报警会在下一段目标前拦截，不宣称休息中即时检出。

## 常用公开对象

| 对象 | 别名 | 单位／用途 |
|---|---|---|
| 0x1018:1 / :2 / :3 | VendorId / ProductCode / RevisionNumber | 设备身份 |
| 0x6040 / 0x6041 | Controlword / Statusword | CiA402 控制字与状态字 |
| 0x603F | ErrorCode | 驱动故障码 |
| 0x6060 / 0x6061 | OperationMode / ModeDisplay | PP=1，PV=3，PT=4 |
| 0x6064 / 0x606C | Pos / SpdActual | 输出端位置 count、速度 count/s |
| 0x607A / 0x60FF | TargetPosition / Speed | 目标位置、目标速度 |
| 0x6081 / 0x6083 / 0x6084 | ProfileVelocity / Accel / Decel | count/s、count/s²、count/s² |
| 0x6071 / 0x6077 / 0x6078 | TargetTorque / TorqueActual / CurrentActual | 额定电流千分比 |
| 0x6075 | RatedCurrent | 额定电流 mA |
| 0x6079 | VBus | 母线电压 mV |
| 0x2240 / 0x2241 | MotorEncPos / DualEncoderDifference | 电机编码器位置／双编码器差值 |
| 0x1010:1 | StoreParameters | 写入 ASCII save；手册定义状态 1=执行中，2=完成 |

公开EDS未列0x1008/0x1009/0x100A，但70F样机已实际返回这些字符串。identity/identity-state会按标准SDO尝试有界上传（最长128字节、19段），支持分段；不支持、超时、格式异常分别记录。超时不重发、不清错、不升级固件。0x1018:4仍未纳入本版公共身份接口。对象类型、权限、位长与 PDO 属性来自原始 EDS；用 `dictionary` 或 `objects.json` 查询。单位与每圈 count 见 [单位说明](../../references/units.md)。

## 收发与运动

- 标准 11 位 CAN 帧；SDO 请求 0x600+Node ID，响应 0x580+Node ID。设备发现读取 0x1018:1；不发送 NMT Reset。每次事务只使用指定 Node ID。
- CiA402 失能后设置模式与零目标，再按 0x0006、0x0007、0x000F 使能；使能/失能间隔大于 300 ms，新使能后至少 500 ms 再发运动目标（通讯手册第 41–42 页）。
- PP 按手册 V1.10 §5.6.1 握手：等 0x6041 bit12=0 后拉高 bit4，等 bit12=1 后释放 bit4。相对运动在主机侧用当前位置加位移构造绝对目标（手册写明 bit6 相对运动不支持）。PV/PT 使用驱动内置轮廓。
- Halt（0x6040 bit8）按 0x605D 停止选项减速；手册默认 1 为按减速斜坡停止并保持使能。撤销 Halt 会继续旧目标，所以处于 Halt 且旧目标离当前位置超过窗口时，作业拒绝运动（`stale_target`），先 `disable` 再运行。
- 停止确认：Halt 后持续读 SpdActual 与 Pos，`--stop-timeout` 内连续 `--stop-stable-seconds` 速度绝对值 ≤ `--stop-speed-tolerance`、位置极差 ≤ `--stop-position-tolerance` 才 `stopped: true`。保持期间每次读取都要同时达标，任一次速度超限或位置极差超限就重新计时。缺省 5 s、0.2 s、10 count/s、2 count 是工具策略，不是设备参数；按测试计划时显式传入。计划“最多观测 5 秒，连续 1 秒速度 ≤ 0.2°/s、位置变化 ≤ 0.2°”按 524288 count/圈换算（`units --counts-per-rev 524288 --deg-per-s 0.2 --window-deg 0.2`）为 `--stop-timeout 5 --stop-stable-seconds 1 --stop-speed-tolerance 291 --stop-position-tolerance 291`。
- 每条命令是一次独立连接，命令结束即断开（不失能、不发 NMT）；重连不使能、不重放旧命令。
- GCAN-212 默认只读，见 [GCAN-212 接入说明](../../references/gcan212.md)；`--gcan-allow-control` 逐条放开控制。

## 命令与示例

前缀 `python scripts/zeroerr.py canopen --interface ecan --channel 0`（下表写作 `CO`；复制时换成完整前缀）。`--can-id`、`--can-ids`、`--gcan-allow-control`、`--timeout`（SDO 超时，默认 0.5 s）等根参数写在子命令之前。数值按 S/M 型号每圈 524288 count 举例（3° = 4369、2°/s = 2913、0.5° = 728、0.2° = 291）。

| 命令 | 作用 |
|---|---|
| `dictionary`、`adapters` | 查公开字典、列适配器候选，不连设备 |
| `gateway-probe`、`identity-state` | GCAN-212 专用：只收网关通知；逐项读身份与状态 |
| `discover` | 扫描 Node ID（读 0x1018:1） |
| `state read/write` | 读写公开对象，写入返回写前值与读回值 |
| `monitor` | 只读周期读取，单节点或多节点 |
| `identity` | 多节点识别与映射表（M01） |
| `motion position/velocity/current` | 定时运动 `--seconds` 后按 `--after` 结束，可边动边采集 |
| `move-wait`、`sequence` | PP 到位等待；点位序列（J03/J09/J10） |
| `velocity-run` | 速度分段运行（J04） |
| `axis-move`、`queue`、`multi-move` | 只动一轴（M02）、逐轴顺序（M03）、同一任务多轴（M05） |
| `stop`、`stop-all`、`disable`、`disable-all` | Halt 并确认停稳；失能 |
| `fault-reset` | bit7 复位故障，可只读观察 |
| `param-roundtrip` | 失能下参数往返（J07），不保存 |
| `pdo-config`、`capture`、`save` | 配置 TxPDO；采集；显式保存参数 |

完整示例（每条可直接运行）：

```text
python scripts/zeroerr.py canopen dictionary Pos
python scripts/zeroerr.py canopen adapters
python scripts/zeroerr.py canopen --interface gcan212 --channel 169.254.212.10:4001 gateway-probe
python scripts/zeroerr.py canopen --interface gcan212 --channel 169.254.212.10:4001 --can-id 1 identity-state
python scripts/zeroerr.py canopen --interface ecan --channel 0 discover
python scripts/zeroerr.py canopen --interface ecan --channel 0 --can-id 1 state read ProductCode Statusword ErrorCode Pos SpdActual
python scripts/zeroerr.py canopen --interface ecan --channel 0 --can-id 1 state write Accel=2913 Decel=2913
python scripts/zeroerr.py canopen --interface ecan --channel 0 --can-ids 1,2 monitor --seconds 10 --interval-ms 100 --sources Statusword,ErrorCode,Pos,SpdActual --output out/monitor.csv
python scripts/zeroerr.py canopen --interface ecan --channel 0 --can-ids 1,2,3 identity --expect-count 3 --labels 1=J1,2=J2,3=J3 --observe-seconds 10
python scripts/zeroerr.py canopen --interface ecan --channel 0 --can-id 1 motion position --target 4369 --relative --speed 2913 --accel 2913 --decel 2913 --seconds 1 --after stop
python scripts/zeroerr.py canopen --interface ecan --channel 0 --can-id 1 motion velocity --speed 2913 --accel 2913 --decel 2913 --seconds 2 --position-guard 8738 --mean-window-start 1.5 --mean-window-end 2 --after stop
python scripts/zeroerr.py canopen --interface ecan --channel 0 --can-id 1 motion current --ma 100 --seconds 1 --after stop
python scripts/zeroerr.py canopen --interface ecan --channel 0 --can-id 1 move-wait --target 4369 --relative --speed 2913 --accel 2913 --decel 2913 --position-window 728 --stable-seconds 1 --stable-tolerance 291 --wait-timeout 10 --after stop --output out/move.json
python scripts/zeroerr.py canopen --interface ecan --channel 0 --can-id 1 sequence --point q0+4369::1 --point q0-4369::1 --point q0::1 --rounds 3 --speed 2913 --accel 2913 --decel 2913 --position-window 728 --stable-seconds 1 --stable-tolerance 291 --wait-timeout 10 --after stop --output out/seq.json
python scripts/zeroerr.py canopen --interface ecan --channel 0 --can-id 1 velocity-run --speed 2913 --accel 2913 --decel 2913 --run-seconds 2 --rest-seconds 1 --reverse --rounds 2 --position-guard 8738 --mean-window-start 1.5 --mean-window-end 2 --after stop --output out/vel.json
python scripts/zeroerr.py canopen --interface ecan --channel 0 --can-ids 1,2,3 axis-move --axis 2 --point q0+4369 --point q0 --rounds 2 --other-tolerance 291 --speed 2913 --accel 2913 --decel 2913 --position-window 728 --stable-seconds 1 --wait-timeout 10 --after stop
python scripts/zeroerr.py canopen --interface ecan --channel 0 --can-ids 1,2,3 queue --point q0+4369 --point q0 --rounds 3 --speed 2913 --accel 2913 --decel 2913 --position-window 728 --stable-seconds 1 --wait-timeout 10 --after stop --record-sources Pos,SpdActual,CurrentActual,Statusword --record-interval-ms 100 --record-output out/queue.csv
python scripts/zeroerr.py canopen --interface ecan --channel 0 --can-ids 1,2 multi-move --plan 1=q0+4369,q0 --plan 2=q0-4369,q0 --rounds 2 --total-timeout 45 --speed 2913 --accel 2913 --decel 2913 --position-window 728 --stable-seconds 1 --wait-timeout 10 --after stop
python scripts/zeroerr.py canopen --interface ecan --channel 0 --can-id 1 stop --stop-timeout 5 --stop-speed-tolerance 291 --stop-position-tolerance 291 --stop-stable-seconds 1
python scripts/zeroerr.py canopen --interface ecan --channel 0 --can-ids 1,2,3 stop-all
python scripts/zeroerr.py canopen --interface ecan --channel 0 --can-id 1 disable
python scripts/zeroerr.py canopen --interface ecan --channel 0 --can-ids 1,2,3 disable-all
python scripts/zeroerr.py canopen --interface ecan --channel 0 --can-id 1 fault-reset --reset-timeout 3 --observe-seconds 5
python scripts/zeroerr.py canopen --interface ecan --channel 0 --can-id 1 param-roundtrip --object ProfileVelocity --value 2913
python scripts/zeroerr.py canopen --interface ecan --channel 0 --can-id 1 pdo-config --sources Pos,SpdActual,CurrentActual,Statusword --interval-ms 10
python scripts/zeroerr.py canopen --interface ecan --channel 0 --can-id 1 capture --seconds 10 --method sdo --interval-ms 100 --sources Pos,SpdActual,CurrentActual,Statusword --after stop --output out/capture.csv
python scripts/zeroerr.py canopen --interface ecan --channel 0 --can-id 1 save
```

要点：
- 点位 `目标[:abs|rel|q0][:停留秒]`：`q0`、`q0+N`、`N:q0` 是相对作业起点的绝对目标，`N:rel` 相对本段起点；负数写 `--point=-4369:rel`。`queue`/`multi-move` 用 `--point`（各轴相同）或 `--plan 节点=点位,点位`（逐轴）。
- 到位：`|Pos−目标| ≤ --position-window`，进入窗口后连续 `--stable-seconds` 位置极差 ≤ `--stable-tolerance`（默认等于窗口），且这段时间每次读数 |SpdActual| ≤ `--stop-speed-tolerance`（与停稳确认同一速度阈值，缺省 10 count/s 为工具策略；运动段每个轮询周期因此多读一次 SpdActual），`criteria.speed_tolerance_count_s` 与 `segments[].max_abs_speed_in_hold` 给出所用阈值与实测最大值；单段超时 `--wait-timeout`，可加作业总时长 `--total-timeout`。
- 速度阈值须明显小于运动速度：位置作业（含 `axis-move`）、`velocity-run`、`motion velocity/position --after stop` 中，`--stop-speed-tolerance`（含缺省 10 count/s）≥ |运动速度| 时在打开适配器前拒绝（`move_to` 公开接口同样抛 `ValueError`），提示“速度阈值不小于运动速度，停稳判据无效”；速度为 0 不比较。工具只拦截“≥”，阈值接近运动速度时判据同样无效，按测试计划取运动 2913、阈值 291 count/s。
- `--after` 必填。作业中任一段超时、故障、掉使能、通讯异常或 Ctrl+C：对作业内全部轴 Halt（失败轴最后），逐轴确认停稳；命令行按 Ctrl+C 时输出结果 JSON，退出码 1；每个轮询周期检查作业内全部轴，含已走完和排队中的。`axis-move` 非目标轴超过 `--other-tolerance` 时只 Halt 运动轴，不向非目标轴发任何命令。
- `velocity-run`：t0 取速度指令实际下发时刻，`--run-seconds` 到时 Halt；静止 `--rest-seconds` 从停稳确认完成起算，最后一段之后不静止；`--after preserve` 时最后一段到时不 Halt，位置限位随作业结束失效。
- `param-roundtrip` 需失能；拒绝控制/运动目标对象和通讯参数区；任一步失败或 Ctrl+C 都尽力恢复原值（`cancelled`、`restored`、`restored_readback`），不写 0x1010。
- `fault-reset` 只复位：`ok` 等于故障位在 `--reset-timeout` 内清除；`--observe-seconds` 观察期出现使能则 `ok: false`。
- `--record-*` 记录覆盖整个作业：运动阶段，以及结束或出错后的 Halt 与停稳确认阶段，直到作业返回（结果 `recording.coverage` 写明）。停止阶段读取失败只把该节点记进 `recording.lost_nodes`（标 `recording_phase`），总线错误记为 `recording.stop_phase_error`，都不会打断 Halt 或停稳确认。
- `stopped` 不为 true 时结果带 `error` 原文，`motion`/`capture --after stop`、`stop`、`stop-all` 与作业措辞一致：“Halt 已发送，节点 N 在 X s 内未确认静止”或“Halt 未送达节点 N（原因）”；作业本身已出错时追加在原 error 后面。`stop` 遇 Halt 未送达时输出 `halt_sent: false`、`stopped: false`、`halt_error`，不只抛原始异常。
- `--output`、`--record-output` 文件已存在则拒绝。

主要 JSON 字段（`halt_sent` / `stopped` 在 `stop` 下，不在顶层；EtherCAT 在顶层。`--after preserve` 成功时没有 `stop`，看 `final_state`）：点位作业 `criteria`、`profile`（读回的 ProfileVelocity/Accel/Decel）、`q0`、`segments[]`（`target`、`setpoint_sent`/`setpoint_acknowledged`、`arrival_s`、`error_at_arrival`、`result`）、`completed_rounds`、`max_abs_position_error`、`total_elapsed_s`、`stop.halt_sent`/`stop.stopped`/`stop.axes[]`、`failure{kind, can_id}`、`cancelled`、`commands_by_node`、`recording.channels[]`（实际频率、最大缺口）、`recording.coverage`、`error`（未确认停稳或 Halt 未送达时）；`axis-move` 另有 `other_axes[]`；`multi-move` 有 `timing[]` 与 `sync_note`（不是同步控制）；`velocity-run` 每段 `halt_to_standstill_s`、`standstill_rest_s`；`monitor` 有 `start_snapshot`/`end_snapshot`、`summary[]`、`node_errors`、`commands_sent`（应为 0）；`identity` 有 `identified_count`、`unresponsive_ids`、`mapping`。离线模拟时顶层另有 `simulated`、`simulation_note`。

## Python 公开接口（J12）

`canopen/scripts/motion_jobs.py`：`connect(interface, channel, can_id, **根参数)` 只建立通讯；`read_state(s, can_id)` 只读快照；`move_to(s, can_id, target, *, speed, position_window, stable_seconds, wait_timeout, after, relative=False, ...)`，`after` 无默认值；`stop_axes(s, [ids])` Halt 并确认；`save_log(s, path, overwrite=False)` 保存全部调用记录，已存在默认拒绝；`s.close()` 断开。完整示例见 `examples/j12_canopen_client.py`。

Ctrl+C：公开接口先 Halt 并确认停稳，再把中断抛给调用方，客户程序的循环不会继续下发下一段。
- `move_to`：作业先对节点 Halt、做停稳确认，把完整结果（`cancelled`、`stop.halt_sent`、`stop.stopped`）写进调用记录，再抛出 `motion_jobs.Interrupted`。它是 `KeyboardInterrupt` 的子类，`.result` 是完整结果。
- `stop_axes`：Ctrl+C 不会让任何节点漏掉 Halt（被打断的那个节点会补发一次）；没做完的停稳确认记为 `confirm_interrupted`、`stopped: false`，不当作已停稳，处理完同样抛 `Interrupted`。
- `read_state` 只读，Ctrl+C 直接传给调用方。
- 命令行入口不变：输出结果 JSON，退出码 1。

## 采集

4 个 TxPDO 分别由 0x1800–0x1803 和 0x1A00–0x1A03 配置，每帧 64 bit。`pdo-config` 在失能、NMT Pre-operational 下映射字段，设置异步事件周期，再转 Operational；只改 RAM，不自动保存。

传输类型 255 的发送可能由数据变化触发，Event Timer 单独设置不能限制最高发送频率。周期 P ms 同时写入 Event Timer=P、Inhibit Time=10P（单位 100 μs）；默认 P=10。运动采集在 Pre-operational 完成映射读取和订阅后，再进入 Operational 并启动运动。PDO 映射条目按显式槽位写入：停用 PDO、映射数置 0、写入条目、写回数量、启用 PDO。

`capture --method pdo` 读取现有映射并订阅接收，不重配正在运行的节点；`--method sdo` 轮询，每通道单独记录时刻与读取耗时，不保证同步。`monitor` 与作业 `--record-*` 都是按节点、按 `time.perf_counter` 节拍的 SDO 轮询（作业记录在 Halt 与停稳确认阶段也继续采样）；`capture` 与 `motion` 的采样也用 `time.perf_counter` 固定节拍，落后的节拍跳过、不补采。GCAN-212 TCP 上的实际速率未实测，以结果中的实际频率和缺口为准。

## 采集结果与错误上下文

逐字段 CSV 保留对象原值、时间和读取耗时；`.frames.csv` 按收到的 PDO 帧或 SDO 轮询组排列，跨 PDO 字段留空。0x6077/0x6078 的电流等效值为原值 × RatedCurrent / 1000，单位 mA，不是负载端 Nm。`.meta.json` 包含额定电流、请求工况、初始与最终状态、实际时长、每通道覆盖、频率与缺口；中断或覆盖不完整文件保留 `.partial` 名称；完整性和物理停止分别报告。

错误包含 `stage`、`can_id`、`object`、`operation` 与 `current_state`（附 `age_s`）。发现流程报告检查范围、无响应节点及异常节点。

## 离线模拟

`--interface virtual --channel <通道>`：`empty`、`1,2,3`，分号后加 `lost=2[@秒]`、`lost=2@1-6`（可恢复）、`fault=1:0x2310[:persist]`、`trip=1:0x2310@秒`（按运行使能累计时间）、`pos=1:1000`、`vendor=2:0x12345678`、`stall=2@3`（第 3 次被接收的设定点只确认不启动，演练启动确认与补发）、`share=名称`（仅同一进程）。语法全文见 `canopen/scripts/virtual_drive.py` 文档字符串。结果带 `simulated: true`，身份 ProductCode=0x56495254（"VIRT"），数值为模拟值；EDS 默认加减速度 200 count/s²，演练时传 `--accel/--decel`。每条命令是新进程，模拟驱动从上电开始，前后命令不共享状态：运动结果以该命令自己的 JSON 为准，不要用下一条 `state read` 读回来核对（结果的 `simulation_note` 也写明这一点）。

## 故障处理与工况扩展

无响应先看适配器驱动、总线速率、终端电阻、Node ID 和模块电源。SDO abort code 是协议对象访问错误；0x603F 是驱动故障，两者分开解释。0x730F / 十进制 29455 对应负载编码器多圈电池低电量，按手册处理电池与编码器报警。

0x7314 / 十进制 29460 表示检测到多圈计数电池重新接入的记录。CANopen/EtherCAT 用户手册 v1.10 §7.2.16 列出的可能原因包括更换电池后未复位负载端编码器、接口松动；不能仅凭此码判定当前电池没接、没电或固件损坏。按用户手册 V3.44 §9.4 和第十章，处理涉及负载端编码器复位及重新确认设备零点。只读任务先报告报警，不能自动进行复位；若之后要处理，应另行确认现场条件及复位授权。本工具包在 ErrorCode 非零时拒绝进入运动准备，这一软件保护判定不等于已验证硬件在所有情况下都会拒绝使能。

手册位于工具包根目录的 `ethercat/references/official/`；文件清单与官网下载入口见根目录 `SOURCES.md`。设计新工况时先确定模式、目标单位与采集通道；需要新对象时以官方 EDS 和手册为依据。

## V2.0.1 作业收尾

正常 `--after preserve` 保持目标与使能。末次状态读取有任何节点失败，或最后记录回调、记录文件关闭发生异常/Ctrl+C，作业 `ok=false`，保留原始错误并尝试对相关全部节点 Halt。`final_state` 可含失败前的部分读数；不要把它当作 Halt 后状态，停稳证据看 `stop`。`halt_sent` 与 `stopped` 分别表示命令送达与反馈确认；通信失败不能保证停下。若收尾再次停止，先前停止记录保留在 `earlier_stop_attempts`，不会把作业改判成功。

## 可选身份信息

每个nodes条目新增device_name、hardware_version、firmware_version、optional_identity_reads、optional_identity_complete和firmware_details。仅成功读得的值才出现；已有ok/identified仍表示标准节点身份/状态读取成功，不代表完整型号或所有可选字段齐全。完整型号始终不由ProductCode、EDS默认值或历史标签拼出。固件日期解析来自eRob用户手册V3.44图19-1；厂家0x0232型号字段的支持门槛见eRunner Ver1.7第50页（X5061715X）。不带--full-identity的标准identity不发送厂家帧；inspect --single-joint在已确认单关节时使用经核实的旧0x0201路径，详见legacy_identity.md。不能把新版0x0232门槛套用于旧路径。


## V2.1.0-rc1 完整身份、PP 与临时 PDO

identity 新增 --full-identity / --isolated-low-id-bus / --output，旧标准读取接口保持兼容。capture-many 与单轴 --temporary-pdo 提供实际备份、应用、停止失能和恢复读回；详细状态与合同见 [完整身份与临时 PDO](full_identity_and_pdo.md)。

PP 在 bit4 上升前置 bit5，使用 0x002F → 0x003F → 0x002F，并等待 bit12 低/高/低。每次准备写前读取 Controlword、Statusword、TargetPosition、Pos；只有 Halt 且旧目标超出调用方位置窗口时阻止清 Halt。bit10 为零本身不禁止正常活动目标更新；握手成功不等于运动或到位。多轴 Halt 命令和异常归属按节点保存。

V2.1.0-rc4（2026-11-04）起，多段位置作业（move-wait、sequence、axis-move、queue、multi-move、Python `move_to`）只用上述立即更新握手，并逐段确认轨迹已启动：设定点确认后，0x6062 内部规划位置从发送前的值朝目标方向变化，或实际位置朝目标前进超过 max(稳定阈值, 20 count)，即为已启动；1 秒内未启动，按同一绝对目标补发，最多 2 次，只在离原段超时还剩至少 1 秒、轴仍在到位窗口外时补发。补发前读控制字，处于 Halt 或已不是运行命令时不补发、不改写（判 `halted`/`control_changed`）；`pp_setpoint(..., deadline=)` 保证补发的 bit4 上升沿不晚于原段期限。补发不新增失败期限：仍按原段超时判失败，从未启动的记 `pp_not_started`；补发握手本身失败当场判 `pp_not_started`（带 `resend_error`）；失败时对全部轴 Halt；不去使能，不重跑已完成的段。段内位移不超过到位窗口时不做启动确认；0x6062 被设备拒读时只用实际位置判断（加速度很低时健康关节可能被多补发一次）。每段结果带 `start_check` 与 `pp_retriggers`，作业结果带 `pp_retriggers_total`，多轴时间差表在有补发的行另加标注。依据是 10-29 实机现象（设定点被确认但 0x6062 停在上一目标、关节不动；非立即更新到位后 bit12 不释放），回程根因尚未确定，这是主机侧兼容处理，实机效果待复测。低层 `pp_setpoint(immediate=False)` 与 `poll_pp_handoff` 保留，仅供诊断对照，作业不再使用。
