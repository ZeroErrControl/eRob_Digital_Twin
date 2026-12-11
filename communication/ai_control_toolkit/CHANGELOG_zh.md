# 修改记录

## V2.1.0（2026-11-09）正式版

- 代码与 V2.1.0-rc4-can-pp-start-check（2026-11-04）逐文件相同；只改版本号与状态说明：VERSION、README.md、SKILL.md、本文件，以及 tests/test_release_fixes.py 的版本口径，并重算 MANIFEST.txt。
- rc4 代码的实机测试：Mac＋CANopen（GCAN-212 网关）与 Mac＋EtherCAT 两套全部用例，Windows＋CANopen 双关节用例；Windows＋EtherCAT 主要在 EtherCAT 代码与 rc4 相同的 rc3 r2 上测试，第二台 70F、三台组与离线项直接用 rc4。结果见《eRob 关节工具包测试报告》（2026-11-09）。

## V2.1.0-rc4-can-pp-start-check（2026-11-04）工程候选

- 只改 CANopen 多段位置作业（`move-wait`、`sequence`、`axis-move`、`queue`、`multi-move`，Python `move_to`）。起因是 10-29 实机两种回程卡住：立即更新（rc1）偶发"设定点已被确认（bit12 置位后释放），但 0x6062 停在上一目标、关节不动"，双关节 8 段坏 1 段；非立即更新（pp-discrete r2/r3）到位后 bit12 一直不释放，第一趟回程就发不出，连试三次三次卡住。回程根因尚未确定。
- 作业一律改回立即更新握手（0x002F → 0x003F → 0x002F，手册 V1.10 §5.6.1），作业不再使用非立即方式。低层 `pp_setpoint(immediate=False)` 与 `poll_pp_handoff` 保留，仅供诊断对照。
- 每段增加启动确认：设定点确认后，0x6062 内部规划位置从发送前的值朝目标方向变化，或实际位置朝目标前进超过 max(稳定阈值, 20 count)，即为已启动（20 count 高于 10-29、11-04 实测的 3–7 count 静止抖动）。1 秒内未启动，按同一绝对目标补发，最多 2 次；只在离原段超时还剩至少 1 秒、轴仍在到位窗口外时补发。目标是绝对位置，补发不会多转。
- 补发的安全边界：补发前读控制字，处于 Halt 或已不是运行命令（不是本作业写入的）时不补发、不改写控制字，判 `halted`/`control_changed`，所以补发不会清除 Halt；`pp_setpoint` 新增可选 `deadline`，补发的 bit4 上升沿不会晚于原段期限。
- 失败判定：补发不新增失败期限，段仍按原段超时判失败，从未启动的记 `pp_not_started`；补发握手本身失败（例如关节不回确认）当场判 `pp_not_started`，结果带 `resend_error`，与首次发目标握手失败一样立即结束。失败时对全部轴 Halt；不去使能，不重跑已完成的段。段内位移不超过到位窗口时不做启动确认。
- 结果新增：每段 `start_check`（是否需要、依据、确认时刻、上一段目标）与 `pp_retriggers`（每次补发的发现时刻、位置、0x6062、状态字、补发前控制字、准备快照、发送/确认/握手完成时刻，失败时的错误）；各轴 `pp_retriggers`，作业 `pp_retriggers_total`、`pp_handshake`、`pp_start_check`；多轴时间差表在有补发的行加 `pp_retriggers` 和说明（时间差仍按首次发送计）。
- CANopen 模拟器新增 `stall=节点@序号`：指定第几次被接收的设定点只确认、不启动，复现 10-29 现象，用于离线验证；不代表实际固件原因。
- 已知限制：0x6062 被设备拒读时只按实际位置判断，加速度很低时健康关节可能被多补发一次（同一绝对目标，无多转）；立即更新握手的每次等待仍是单线程、最长 3 秒（与 rc1 相同，实测正常约 80 ms），等待期间其他轴不做健康检查。
- 测试：新增 `canopen/tests/test_pp_start_check.py` 23 项（补发一次或两次后走完；从未启动按原超时记 pp_not_started 并 Halt；慢速长行程不误补发；窗口内小位移不检查；只补卡住的那段；0x6062 拒读时用位置；两轴中一轴卡住不影响另一轴；剩余不足 1 秒不补发；短超时下补发仍在期限前；期限后不拉高 bit4；补发不被确认判 pp_not_started；外部 Halt 不被补发清除（含目标在窗口内）；控制字被外部改动不改写；静止抖动不算启动；位置兜底的慢启动可能多补发；时间差表标注补发；作业不发 bit5=0 触发；模拟器选项解析；两条命令行离线演练）。随作业弃用非立即方式，退役 7 项作业级旧用例（`test_pp_discrete`：manual_ack_after_positioning、arrival_before_late_ack、axes_independent_with_one_ack_stuck；`test_pp_ack_rearm`：settled_stuck_ack_rearms、persistently_high_ack、rearm_reads_crossing_deadline、ack_completion_crossing_deadline），另改写 4 项为立即方式写法（越期限用例保留预置到位历史）；这 11 项中有 4 项在 rc3 r2 原包中本来就不通过。修正 rc3 r2 原包其余测试漂移：`test_alarm_guard` 两项桩缺节点、`test_upgrade_regressions` 一项内存模型缺 0x6062、`test_motion_jobs` 一项按立即方式重新对上、顶层版本一致性用例按本版更新。低层非立即入口用例保留。`MANIFEST.txt` 按本版全部文件重新生成（rc3 r2 的清单漏了 rc2/rc3 新增的 5 个文件）。
- 只做了离线验证；实机复测待做。EtherCAT、单次 `motion` 命令与其余入口未改。本版由 Claude 单家修改，另有一个独立 Claude 子代理做反例审查（无阻断问题，3 项应修已改）；Codex 交叉复核待补，不是两家同版验收。

## V2.1.0-rc3-gcan212-identity（2026-10-30）工程候选

- 同一辅助身份入口新增GCAN-212，复用已有TCP协议及Windows/Mac网卡绑定；Windows ECan默认参数保持。GCAN分支不导入Windows驱动。
- 新增固定六条、限定节点/顺序/时限的只读窗口，保留原完整厂家白名单，不开放allow_control。结束、超时或错误均关闭窗口和连接。
- 输出保留传输来源、绑定、13字节TCP帧及错误上下文；网关速率明确未读，网关配置不修改。仅完成离线验证，真实Mac与GCAN辅助读取待接机实测。

## 2026-10-30 EtherCAT cyclic 工程候选增量

- 增加同一owner内的有限单轴 `cyclic-run`：CSP8/count偏移、CSV9/count/s、CST10/mA；样本由调用AI生成，最多50000点、总预算最多600秒。只允许 `after=disable`。
- 启动前核对能力、单位、完整样本和新鲜失能位置；逐帧更新真实目标，首无效反馈即封住样本。取消、启动应答丢失、stop/disable/close和owner退出走独立去使能路径，分别报告实际发送、停稳与失能确认。
- 逐帧记录请求/编码目标、有效反馈和发送计数；CST允许小数mA并记录量化。扩展虚拟8/9/10及离线反例，不把PV轮廓或零力矩当作周期控制/制动证明。
- CANopen源文件和原PP/PV/PT入口保持；同版离线验证不能代替新增模式的实机支持、停止或精度验收。完整接口见 [周期样本入口](ethercat/references/cyclic.md)。
- 修复接收异常时逐帧记录误用下一帧清零输出的问题，保留实际发送副本与 `output_sent`；公共disable/disable-all/close按最终去使能和周期作业停稳证据判定成功，服务关闭请求单列。
- 增加可选的单关节双接口只读身份辅助入口 `ethercat/scripts/identity_debug_can.py`，显式初始化授权、两次owner检查、原始帧和参数来源留存。复用既有CAN底层及解码器，不宣称纯CoE完整身份；单位说明采用本机实读LoadEncRes与V3.44 §9.1–9.2。

## V2.1.0-rc1-pp-discrete（2026-10-29）非立即更新PP工程候选

- 逐段Mover按手册5.6.2使用bit5=0；实际到位与ACK低并行确认，二者完成才推进。原截止、窗口、速度和停止流程保留。
- 删除已被新M04现象否证为充分修复的demand-start等待路径。低层默认立即更新保持；不加重发、固定延时、失能重使能。
- 仅作针对状态机的离线验证，待受控实机确认，不宣称真实回程已修复。

## V2.1.0-rc1-return-handoff（2026-10-29）离散 PP 衔接兼容候选

- 前段已到位后的新段以 0x6062 需求推进决定何时释放 bit4，之后非阻塞确认 ACK 低。初次段与底层默认调用不变；沿用原段超时、参数和到位/停止判据，无盲重发或固定启动延时。
- 各轴 pending 独立，终止后失效；释放前检查当前 CW/SW，保留其余控制位，避免迟到回调清掉 Halt。组停止先使目标轴 pending 失效。
- 新增真实 SDO 字节内存模型及定向反例测试。模型中的提前释放失败可复现；真实固件根因和实机修复效果仍待确认。

## V2.1.0-rc1-return-diagnostic（2026-10-29）回程故障诊断候选

- SDO 下载初始化应答校验命令、索引和子索引；分段 abort 按原始事务对象校验。实际消费帧携带接收元数据，后到帧不覆盖命令证据。
- 分段下载流发生错误后停止该流的隐式尾段发送，保留原错误；新的显式停止事务仍可执行。
- 新增可选 --pp-diagnostics-output，记录实际原始 SDO 收发、消费、解码与 PP 阶段；默认关闭，不新增握手读写或延时。显式只读快照读取需求位置/速度等，0x60FC 缺少 EDS 定义不读取。
- 回程根因未确定；同对象任意迟到帧不可绝对识别。该候选不承诺关节固件行为或实机回程修复，不改变目标、速度、判据或停止策略。

## V2.1.0-rc1（2026-10-29）多关节候选，待实机

- 新增 `identity --full-identity`：在已核实的完整独占低地址总线上，逐轴读取完整型号、序列号与 LoadEncRes；两遍不同顺序核对、逐字段原始帧及 acquisition_id。失败后停止并使同连接的相关身份事务失效；不把软件节点表或静默观察当作物理普查。
- 新增完整身份 JSON 输出与 `--identity-record` 运动前绑定；新连接重新读取标准身份、型号、序列号及每轴刻度。保留旧标准 identity 和单关节 inspect 的 ok 范围，新增显式状态字段。
- 修复多轴停止报告引用最后一轴 Halt 命令的问题，保留异常发生时的节点归属。PP 在 bit4 前准备 bit5，确认 bit12 低/高/低；每次准备前记录状态并拒绝释放带未完成旧目标的 Halt。真实连续 PP 回程根因仍待实测。
- 新增实际临时 TPDO 事务及 `capture-many`、单轴 `--temporary-pdo` 入口：写前快照、映射复用、组 COB-ID 冲突检查、逐轴停稳失能与恢复读回、失败/取消后的有界清理。默认 exact 在原零槽不可保证恢复时拒绝；显式 effective 分开报告有效还原与残留，不自动降级，不复位或永久保存。
- README、随包 AI 说明和参考文档给出完整身份入口、节点地址建议与恢复合同。Windows/CANopen 原有入口、厂家 DLL 和 EtherCAT 实现保留。离线回归不能替代实机、Mac 或网关验收。

## V2.0.3-preflight.3（2026-10-26）前置联调候选

- CANopen运动准备、运行、应答等待和每段新目标前，统一读取状态字、故障码和错误寄存器；非零报警或读取失败阻止继续动作，进入既有停止收尾。
- 修复状态字故障位未置位时漏检错误码/通信标志的情况。停止与失能本身不被报警检查挡住；不自动清码、复位或重连。
- 参数快照同时报告错误寄存器；不能把故障码为0解释为全部异常清除。采样受SDO轮询和超时限制，不是硬实时保护，通信中断时无法保证Halt送达。
- 保留原Win＋CAN入口和厂家DLL。本版离线核对不代替实机运动验收，Claude复核仍待补。

## V2.0.3-preflight.2（2026-10-26）前置联调候选

- 新增 inspect：逐项读取原始EDS的216个公开整数参数，区分读值、不支持、长度冲突和通信失败。
- 已确认单关节时加 --single-joint：通过旧eTuner 0x0201读取并解码型号、序列号；当前限1005硬件、节点1..63。
- 标准身份或厂家查询失败后停止相关后续读取，不自动重试、复位或升级；GCAN-212追加严格只读帧序列。
- 运动开始前检查当前故障码，即使状态字故障位未置位，也不带报警进入使能。
- 原Win＋CAN入口和四个厂家DLL保留。70F实际只读型号与序列号和铭牌一致；运动未实测，Claude复核待补。

## V2.0.3-preflight.1（2026-10-26）前置联调候选

- 新增CANopen可选设备名称、硬件和固件字符串实读，支持有界分段上传。EDS未列出不再直接判为不支持；不以RevisionNumber代替固件号。
- GCAN-212默认只读支持上述限定上传及有界分段请求，写入许可规则保持。
- Windows自检实际加载SDK，区分缺SDK、位数错误与运行库问题；初始化原生日志转至stderr，保留stdout JSON。原Win＋CAN命令和四个厂家DLL保持。
- 首次只读以自动发现/读取优先，不让用户先填软件可读信息。完整型号不足仍如实标明。
- 目前为前置联调；正式用例与运动、Mac、多关节结果不在此宣称通过。Claude本轮门禁拒绝派发，复核待补。

## V2.0.2（2026-10-26）测试候选

- EtherCAT 运动启动请求的应答丢失时，CLI/Python 客户端尝试停止请求涉及的从站；客户端序列化失败、明确的服务端参数拒绝及只读查询失败不追加运动停止指令。
- EtherCAT CLI 作业轮询出现普通通信异常时，同超时/取消一样进入取消处理，并保留原失败原因；取消应答丢失不宣称已取消。已有 Halt 确认后后续轮询失败，保留已知确认、停稳状态保持未知。
- 多从站停止期间再次 Ctrl+C 时，继续尝试其余从站；取消轮询及等待间隔内的 Ctrl+C 保留中断并避免重复取消。停止发送和停稳分别保留 true/false/null，未收到应答写 null，不凭异常退出宣称已停止；未获取消确认也不宣称请求一定未送达。
- GCAN-212 部分 TCP 记录发送遇 Ctrl+C、SystemExit 或其他异常时锁定当前连接故障，不续发或重放；等待发送锁的调用在持锁后再次检查连接故障/关闭状态。
- 原 Win＋CAN 入口与 DLL 保持原字节；GCAN-212 默认只读和 EtherCAT 显式初始化授权保持。没有执行实机动作；本次 Fable/max 调用仍在分析前返回额度不足，Claude复核待补。

## V2.0.1（2026-10-23）测试候选

- 修复 CANopen preserve 作业末次状态读取失败仍报成功：失败结果保留节点与原错误，尝试停止全部目标节点。
- 修复作业最后记录回调及记录文件关闭的 Ctrl+C/异常没有进入停止处理；preserve 末次采样使用严格回调，停机期间的记录错误不阻断其他轴停止。保留既有失败及早先停止尝试，正常 preserve 不改。
- EtherCAT 真实总线首次发现/新建主站改为显式初始化许可，已有服务查询继续复用；默认 detect 不再隐式逐网口初始化，明确报告未探测。
- 原 Win＋CAN 的 ecan 参数、默认适配器及随包 DLL 保留。GCAN-212 读/写权限规则保持。
- 本轮只运行离线测试；真实 Windows/Mac、GCAN-212 与多关节结果仍待实测。Claude本次调用返回额度耗尽，未完成新增复核；此包不是实机验收或两家终审通过版。

以下 V2.0 条目为历史验证记录，不代表其收尾路径没有缺陷；上述问题由后续审查发现并在本候选修复。

## V2.0（2026-10-22）测试包

状态：离线验证通过，尚未实机联调；联调通过后登记为正式测试包，后续修改另记版本。离线验证指三组离线测试全部通过（模拟驱动、内存总线、127.0.0.1 回环），不含任何实机结果。

### 相对原包的改动（按功能）

| 功能 | 改动 |
|---|---|
| 入口与环境 | 统一入口 `scripts/zeroerr.py`；新增 `selfcheck` 本机自检（Python 版本与架构、虚拟环境、依赖、有线网卡、Npcap / BPF）、`units` 角度与 count 换算、`gateway-check` GCAN-212 直连检查。下一条命令 `next_command` 用绝对路径，Windows 另给 PowerShell 与 cmd 两种写法。 |
| 输出 | 终端 JSON 改为纯 ASCII（中文为 `\uXXXX` 转义），中文 Windows 默认代码页下也能解析；`--output` 文件仍为 UTF-8。子命令 `--help` 显示 `zeroerr.py canopen` / `zeroerr.py ethercat`。 |
| CANopen 作业 | 新增 `monitor`、`identity`、`move-wait`、`sequence`、`velocity-run`、`param-roundtrip`、`axis-move`、`queue`、`multi-move`、`stop-all`、`disable-all`；`--can-ids` 多节点；作业内记录 `--record-*`；Python 公开接口 `motion_jobs`。 |
| EtherCAT 作业 | 一个服务管整条链；新增 `observe`、`move-wait`、`sequence`、`velocity-run`、`queue`、`multi-move`、`param-roundtrip`、`job-result`、`job-cancel`、`stop-all`、`disable-all`；`discover/status --expect-count` 带身份；Python 公开接口 `Client`。 |
| 到位与停稳 | 两种协议的停稳确认都同时看位置与速度；位置作业的到位稳定期也要求每次读数速度不超过停稳速度阈值（EtherCAT `--stop-speed-window`，CANopen `--stop-speed-tolerance`），宽窗口下仍在运动的轴不再判为到位或停稳。EtherCAT 停稳速度阈值无默认值，缺了在发命令前拒绝。 |
| 安全口径 | 运动 / 采集结束动作 `--after stop\|preserve` 一律必填；出错、超时、取消（含 Ctrl+C）对作业内全部轴 Halt 并确认，`halt_sent` 与 `stopped` 分开报告；重连不使能、不重放；拒绝 NaN / inf；证据文件已存在则拒绝写。`stop` / `stop-all` 停稳参数不全时拒绝，并写明未发 Halt。 |
| GCAN-212 | 默认只读范围加入 `identity`、`monitor`；`--gcan-allow-control` 逐条放开控制；`--local-address auto` 自动选有线网卡。 |
| 离线模拟 | CANopen `--interface virtual`、EtherCAT `--interface virtual:...`，结果顶层带 `simulated: true`（含 Ctrl+C 中断途中由客户端拼出的结果）。 |
| 文档 | SKILL 首次使用补上建虚拟环境与安装、输出编码、EtherCAT 先 `connect`、两协议结果字段位置；README 第 6 节证据文件按协议区分（`_co` / `_ec`）；新增本文件。 |

### 本轮收尾修复（2026-10-22 复核）

- EtherCAT 位置作业 `--after preserve` 成功时，顶层 `stopped` 不再只凭位置极差判 true（轴仍在运动也会报 true）。
- CANopen 位置作业的到位稳定判定同样加上速度条件。
- 自检不在虚拟环境中时先给建 `.venv` 的命令，不再建议装进系统 Python；只装 EtherCAT 依赖时 `selfcheck --ethercat` 不再判失败。
- 服务不可用提示改为“先运行 connect”；`connect` 失败退出码为 1；前台 `serve` 被 close 时不再打印半截线程异常。
- EtherCAT move-wait 增加 `final_error_count`（旧名 `distance` 保留，同值）；discover 增加 `state_name`；`stop-all` 顶层补 `stopped`。
- macOS：`setup_guide` 优先填已连通的有线口；BPF 不足时 `sudo detect` 之后给出的 `connect` 也带 sudo。
- 版本口径统一为本文件抬头；`references/units.md` 不再指向不随包发布的纯文本目录。
- 速度阈值不小于运动速度时停稳判据无效（复现：EtherCAT `move-wait --speed 3000 --stop-speed-window 5000 --after preserve` 报 `stopped: true` 而轴仍在动）：两协议的位置作业、`velocity-run`、`motion --after stop` 在发任何命令前拒绝（命令行、EtherCAT 服务与 `Client`、CANopen `move_to`），CANopen 缺省 10 count/s 同样比较。
- `selfcheck --ethercat`（未给 `--gateway`）不再提醒 pyserial；`detect` 缺 pysoem 时的安装命令改为与 `selfcheck` 一致（不在虚拟环境先建 `.venv`、用 `.venv` 解释器安装 `ethercat/requirements.txt`）。
- 速度为 0（无运动）时不做阈值比较（原先被拒，且提示无法照做）；EtherCAT 位置作业 `--speed` 须为正，与 CANopen 一致（原先速度 0 会使能轴、等到超时才报未到位）。

### 已知限制

- 全部新增功能只做过离线测试；原包的 Windows CANopen、Windows EtherCAT、macOS EtherCAT 通讯由用户确认通过，未逐项记录工况。GCAN-212 经网关读写关节、真实 Mac 接入均未实测。详见 README 第 9 节。
- 到位判据含速度后，实机静止时速度读数抖动若超过阈值会判“未到位”超时；CANopen 未给 `--stop-speed-tolerance` 时沿用工具缺省 10 count/s，按测试计划显式给出。
- `--help` 与参数错误仍是 UTF-8 文本，中文 Windows 默认 PowerShell 5.1 下需先切换控制台编码才能正常显示（JSON 不受影响）。
- `next_command_text` 在 Windows 只给 PowerShell 与 cmd 写法，其它 shell 按 `next_command` 数组调用。
- 停稳窗口、速度阈值与 0.2 s / 3 s / 5 s 等时长是工具策略或由调用者给出，资料没有静止抖动量；HS/HM 型号每圈 count 资料未给出。
- 速度阈值只拦截“≥ 运动速度”；阈值接近运动速度时停稳判据同样无效，须由调用者取明显更小的值（测试计划：运动 2913、阈值 291 count/s）。
