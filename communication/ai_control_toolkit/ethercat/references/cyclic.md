# EtherCAT 有限周期样本：cyclic-run

适用版本：2026-10-30 cyclic 工程候选。这个入口在已有 EtherCAT owner 内逐帧更新单个从站，使用 CSP=8、CSV=9、CST=10。它不生成运动曲线；调用 AI 根据客户原提示词、已知设备单位和工况生成有限样本。SDK 不内置某台关节、测试幅度、次数或动作答案。

已有 `motion position/velocity/current` 仍是 PP1/PV3/PT4；已有 CANopen 程序不变。新入口不把 PP 当 CSP，也不把模式可设置当作设备已支持或精度已验收。原测试仍按同一对话、一项一条原提示词执行并记录。

## 输入

```text
python ethercat/scripts/zeroerr_ethercat.py --port <现有服务端口> --slave <从站>
  cyclic-run --mode <csp|csv|cst> --trajectory <样本JSON文件> --after disable
  --limit-count <相对起点的行程边界count> --max-step <外部样本相邻步长上限>
  --stop-window <停稳位置极差count> --stop-speed-window <停稳实际速度count/s>
  [--position-window <CSP终点误差count>] [--max-target <CSV或CST目标幅值上限>]
  [--stop-seconds <连续停稳时间>] [--stop-timeout <停稳确认时限>]
  [--max-cycle-ms <最大发送间隔>] [--total-timeout <整个作业最长时间>]
  [--record-output <逐帧CSV>] [--output <结果JSON>]
```

以上换行只是展示；执行时组成一个命令。参数由 AI 从提示词及已知条件填写，客户无需逐项手填。缺少可验证的角度尺度时，不用默认每圈计数补成读数；明确保留未知，不能把 count 运行冒称原角度任务完成。

JSON 对象结构是 `{"period_ms": 周期毫秒数, "samples": 有限数值数组}`。CSP 可另写 `"reference":"q0"`，省略也按 q0；本版不接受绝对 CSP 样本。

| 模式 | samples 单位与首末要求 | 必要边界 |
|---|---|---|
| CSP8 | 有符号整数 count 偏移，首样本0；基准为启动时实际反馈位置 | limit_count、max_step、position_window |
| CSV9 | 有符号整数 count/s，首末均0 | limit_count、max_step、max_target |
| CST10 | 有限 mA，可有小数，首末均0 | limit_count、max_step、max_target |

`max_step`、`max_target` 使用表内外部单位，`limit_count` 始终为相对起点的实际位置行程。CST 启动前实读正的 RatedCurrent，按 `round(mA*1000/RatedCurrent)` 换为0x6071的 int16 目标；结果及CSV保留请求值、编码值和量化后有效值。无有效额定电流、编码溢出或量化后超过明确幅值时拒绝。CSP/CSV 检查 int32，q0 相加也检查溢出。

最多50,000样本；样本数×周期不超过600秒；整个作业的 `total_timeout` 默认600秒且不能超过600秒，含启动与收尾，临近截止会预留去使能确认时间。长轨迹须留足启动/停稳预算。CLI样本文件最多8MiB。这些是SDK资源边界，不是电机额定能力。

样本周期必须匹配当前 owner（比较秒值的绝对容差1e-12），不重新配置周期、sync 或0x60C2。`max_cycle_ms` 默认 `max(5*period_ms,100ms)`，调用方显式覆盖不能小于 owner 周期。每个实际发送帧最多消费一个样本；正常 Windows 时序波动会记录，超出明确间隔才失败，不追赶补发。没有默认或必填的运行期跟随误差切断；最大跟随差仅作诊断。

## 启动与结束

启动前检查0x6502对应支持位、适用的前馈偏移为零、所有样本及输出路径。CSP/CSV均要求0x60B1速度偏移和0x60B2力矩偏移为零；CST要求0x60B2为零，拒绝隐式叠加。该检查会读取SDO，故拒绝其他运动作业、现有采集或其他仍使能轴；原从站输出不被修改。作业运行期间仅接受快照/结果查询及停止、去使能、取消、关闭，避免阻塞SDO打断周期。

目标轴先撤销使能并以新鲜PDO确认停稳，再以实际Pos预置目标。q0与发送使能前的安全种子来自同一有效反馈帧，保留帧号；不用遗留TargetPosition。沿6→7→15和既有等待时序启动；首样本前再核对当前Pos/实际速度位于明确静止窗口。即便已处于同一模式，也不跳过这些步骤。

正常末段：CSP保持末位置并检查终点误差；CSV保持零速度；CST保持零电流。三者均以连续位置极差和每帧实际速度确认停稳，再发送控制字0并核对新鲜去使能状态，随后再观察停稳窗口。CST零电流不保证制动；持续滑动则失败，不把卸载、去使能或抱紧混为一谈。

首个无效/截短PDO、模式错配、故障、超时、行程越界或取消都会停止消费样本、清速度/力矩目标并发送控制字0，有界确认去使能和停稳。不依赖PP握手或Halt。`job-cancel`、`stop`、`disable`、`close`、请求遗弃与owner退出均封住后续样本。停止失败仍保持撤销输出，不自动重新使能。无法通信时只报告发送尝试与未确认状态。

## Python 与记录

```python
from ethercat_runtime import Client

# trajectory、limits 由调用程序根据已确认任务和单位准备；与CLI使用同一校验。
result = Client(port=existing_port).run_job(
    "cyclic-run", slave=slave, mode=mode, after="disable",
    trajectory=trajectory, record_output=csv_path, **limits)
```

仍使用 `job-result`、`job-cancel` 与 `Client.run_job` 的轮询/中断机制。启动应答给出 `max_duration_s`；启动应答丢失、还不知道job_id时，客户端向明确从站发送 `disable`，不把Halt当作周期模式的可靠停止。

结果中的 `samples_sent` 只计 `send_processdata` 实际返回后的样本；`samples_valid` 是这些发送帧对应收到完整有效反馈的数量，不证明驱动已经执行目标。`frames_valid` 还包括准备和收尾帧。录制固定逐帧，保留全部原始PDO字段和输出，另有 `cyclic_sample_index`、`target_input`、`target_encoded`、`target_effective`、`feedback_valid` 和发送时间，样本行数可与结果对账。

每帧在发送前冻结输出副本。`output_sent=true` 表示本机发送调用已成功返回；之后接收失败或为下一帧清零，不改变这帧记录的目标与控制字。发送调用本身失败时 `output_sent=false`，这帧的发送目标字段为空；这表示未获发送成功确认，不能据此保证总线上没有任何输出。

`disable_sent` 表示主机实际发送过控制字0；`disable_confirmed` 表示有新鲜设备状态确认，`stopped` 是去使能后的连续位置/速度判据。无新鲜反馈用null或未确认；此前确认快照另存 `disable_confirmation`，不会冒充当前反馈。`halt_sent` 对新作业固定null。原失败不会因后续成功去使能而变成ok=true；CSV保存失败也使新作业失败。

`disable`、`disable-all`、`close` 的 `ok` 根据最终去使能确认及所涉及周期作业的停稳结果计算，必要确认缺失时为false。`control_cleanup_confirmed` 单列控制收尾是否完整；`close` 的 `service_close_requested=true` 只说明服务关闭已请求，即使控制收尾未确认也会关闭，不表示关节已停稳。

## 验证边界

离线测试检查三模式真实PDO字节、能力位/模式反馈、非零位置种子、失效反馈/长周期、取消及公共退出路径、客户端启动与轮询故障、录制和旧PP/PV/PT回归。虚拟CSP直接消费位置，CSV直接消费速度而不套PV轮廓；CST是无阻尼惯性积分，刻意保留零电流后滑动。虚拟去使能仍使用理想化模型；离线通过不证明实物支持、物理制动、硬实时、同步精度或机械安全。
