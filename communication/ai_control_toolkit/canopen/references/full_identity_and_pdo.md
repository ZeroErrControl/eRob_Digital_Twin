# 多关节完整身份与临时 PDO

本页适用于 V2.1.0-rc1。新能力待实机验证；离线模拟不能证明真实回程或固件恢复行为。

## 给接手 AI 的入口

用户说“识别已连接的关节”时，应在已有授权范围内自行检查环境、发现节点，并读取每一台的完整型号、SN 和 LoadEncRes。不要要求用户填写技术开关、节点清单或型号表。节点号由标准 CANopen 只读发现取得；物理台数、总线是否独立以及是否有其他主站，来自用户场景或明确接线事实。缺少这些物理事实时只询问缺项，仍可完成标准只读状态读取。

完整身份的前提是已核实的独占、隔离总线，清单覆盖全部物理参与者，节点均为 1..63，当前命令表适配硬件 1005。发现结果必须按同一适配器/通道分组；同一总线上多个节点不是要用户任选一个的歧义。可用 `detect --can-candidates 1-63` 或带原连接参数的 `discover --candidates 1-63` 取得实际响应列表。不要主动扫描高地址来“证明”不存在冲突；发现范围不能替代物理范围确认，也无法发现静默同号设备。

AI 根据实际响应与物理台数填入下列参数。示例 3/4/10/11 仅表示一种既有配置，不是默认节点：

```text
python scripts/zeroerr.py canopen <原连接参数> --can-ids 3,4,10,11 identity --expect-count 4 --full-identity --isolated-low-id-bus --output identity.json
```

GCAN-212 此身份命令仍为只读，不加 `--gcan-allow-control`。高节点与厂家通道重叠：例如 0x640+3 等于节点 67 的 SDO 请求地址。节点超出范围或物理隔离事实不足时，保留标准结果并说明完整身份尚未读得，不自动改号、不猜型号或刻度。

每轴依次进行两遍读取，第二遍先核对标准硬件/固件锚点，再反序读取其余字段；两遍全部字段的状态和值都须一致。对已声明节点的厂家回复通道进行观察，另查其已启用的 PDO 是否占用厂家通道。观察范围不是整个总线，也不证明排除了其他主站。协议不回显索引/事务号，任意迟到回复的绝对归属不能由软件证明；一致的两遍结果仍依赖物理前提。

超时、额外回复、格式异常或两遍不一致即停止本批后续请求；相关节点当前连接被标记失效，拒绝同连接重采。发现窗口外/其他节点回复时整批完整身份失效。原始帧、请求序列、两遍结果和失败原因保留。未测得厂商最大响应延迟，因此不提供“等若干秒即可安全重试”的保证；查明原因、重新核实物理范围后才另行开始新连接的读取。

## 状态契约与刻度绑定

| 输出 | 明确含义 |
|---|---|
| 旧 `identity.ok` / `ok_scope=standard_identity_count` | 标准身份识别数量满足期望；不证明完整型号或刻度已取得 |
| 旧 `inspect --single-joint` 内 `vendor_identity.ok` / `ok_scope=legacy_model_and_serial` | 旧接口兼容：型号与 SN 解码成功，LoadEncRes 可缺失 |
| `scale_read` | 当前厂家事务确实读得正整数 LoadEncRes；不是可跨连接复用许可 |
| `vendor_identity.identity_fields_complete` | 单遍型号、SN 与 LoadEncRes 完整；不代表两遍核对成功 |
| `vendor_identity.identity_complete` | 由新批次入口在两遍一致后设置；旧单遍接口始终为 false |
| 旧 `inspect.ok` / `ok_scope=parameter_acquisition` | 参数采集未因传输错误中止；不代表全部参数可读或完整身份成功 |
| 新 `identity --full-identity` 顶层 `ok` | 标准身份数量满足且所有声明节点通过两遍完整读取 |
| `nodes[].identity_complete` / `full_identity_count` | 各轴完整读取状态与数量；失败节点的公开型号/SN/刻度为 null，原始证据仍在 |
| `standard_identity_ok` | 新完整入口中独立保留旧标准数量结果 |

不根据同型号、ProductCode、铭牌或其他轴推算本轴 LoadEncRes。`units --counts-per-rev N` 是显式数值计算器，不自动验证设备身份，也不自动乘机械减速比。

对于基于身份记录换算角度的 CANopen 运动，AI 要按每轴 LoadEncRes 分别换算，并在原运动命令的子命令前加 `--identity-record identity.json --isolated-identity-bus`。运动连接在任何使能/临时 PDO 配置前重新读取该记录的完整物理清单；逐轴核对 CAN ID、标准 0x1018 已支持的身份字段、硬件/固件、完整型号、SN、LoadEncRes，并在结果中保存来源和当前 acquisition_id。失败时不运动。0x1018:4 尚未纳入公共接口；SN 来自已适配厂家字段。

Python 同一 Session 可调用 `identity_binding.ensure_identity_binding(session, args, motion_ids)`；它只在同一连接内复用已成功绑定的记录。换连接必须重读。旧不带该选项的运动入口仍接受原始 count，不因此宣称完成角度身份绑定。此实现不提供跨 EtherCAT/CANopen 的刻度缓存。

## 临时 TPDO 的实际入口

只读监控优先用 `monitor`。需要临时 PDO 采集且已获配置/停止/失能授权时，在全部目标轴已经失能、完整物理范围已核实为独占的条件下使用：

```text
python scripts/zeroerr.py canopen <原连接参数及必要控制许可> --can-ids 3,4,10,11 capture-many --seconds 5 --interval-ms 100 --sources Pos,SpdActual --exclusive-pdo-bus --after stop --output-directory capture_run_01
```

单轴现有 `capture` / `motion --method pdo` 可加 `--temporary-pdo --exclusive-pdo-bus --pdo-evidence <新目录>`，并用 `--after stop`。单轴入口只适用于已核实的单轴完整物理总线范围；多轴范围用 `capture-many`。Python 公共接口为 `temporary_pdo.TemporaryPdo(session, ids, fields, period_ms, evidence_directory, restore_contract="exact", exclusive_bus=True)`，调用 `prepare()`、`activate()`，并在 `finally` 中 `close()`，或用上下文管理器。原 `pdo-config` / `--configure-pdo` 仍是原有显式配置行为，**不会自动恢复**，不能当作临时事务使用。

执行器先读每轴四个 TPDO 的通信子项 1/2/3/5、映射计数及全部八槽，共 52 项，另读四个 RPDO COB-ID 与状态字；快照不完整即零配置写入。写前保存 before.json、plan.json，并再次读回验证原值与失能状态。先复用已有有效映射或非零连续槽，只在需要时修改。配置选用 0x181..0x57F 内的标准 11-bit COB-ID，避开本批其他默认 PDO 与已用通道，保证组内唯一；未知总线参与者仍依赖物理范围前提。

默认 `exact` 要求这 52 项逐值相同。原零槽写入新非零映射后，部分固件拒绝写零，故默认在写前拒绝这种计划；不会尝试复位、保存或改成 effective。用户明确接受残留后才可选 `--pdo-restore-contract effective`：要求通信参数、计数及有效映射相同，禁用范围内的非零槽残留逐项列出。对本版尚未支持的零槽还原能力，如实报告不支持。

每次写入之前标记 touched，并保存对象、字节、时间与尝试状态；发送后异常也按可能已写处理。结束、异常或取消时先对已触及轴逐轴尝试 Halt，再逐轴失能和确认停稳；某轴失败不跳过其他轴。只有自身已确认安全的轴继续恢复。恢复顺序为停用 PDO、需要改映射时计数置零、还原非零原槽、原计数、通信参数、核对有效配置、最后还原原 COB-ID（含 bit31）。逐字段读回后分类；读取失败为 unknown，不是恢复成功。失败 PDO 尝试保持停用，其他 PDO/轴继续有界清理。

结果分别给 `prepare_ok`、`cleanup_ok`、`restoration[].exact_restored`、`effective_restored`、`inactive_residue` 和 `restore_contract_met`。采样失败但恢复成功，顶层仍失败。`exact` 只覆盖上述 52 项；结束保留失能/PRE-OP，不恢复原运行状态或未纳入快照的其他对象。断电、进程强杀、无法通讯或无法确认停稳时，软件无法保证恢复；落盘快照与日志供后续人工审查，不自动重连或重放。

## 节点地址建议

CANopen 有效节点为 1..127，同一总线每台必须唯一，同型号也一样。手册未要求连续；现有 3/4/10/11 可保留。新系统 1/2/3/4 只是便于记忆。1..63 仅是本工具包旧厂家身份通道的兼容建议。发现重复地址时按手册单独接入改号后再组网，工具不会自动改号。依据：用户手册 V3.44 §6.2、§26.1.2 与 CANopen 手册 V1.10 §8.2.10。
