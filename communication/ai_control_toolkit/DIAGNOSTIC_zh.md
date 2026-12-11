# 离散 PP 衔接兼容候选与诊断

> **V2.1.0-rc4（2026-11-04）更新：** 作业已不再使用下文"本次逐段 PP 行为"所述的非立即更新方式（10-29 实机三次都卡在到位后 bit12 不释放），改为立即更新握手＋逐段启动确认与有界补发，规则见 [CHANGELOG](CHANGELOG.md) 与 `canopen/references/communication.md` 末节。下文诊断入口（`--pp-diagnostics-output`、快照）照常可用；其余内容保留为 10-29 历史记录。

版本 V2.1.0-rc1-pp-discrete。修正已复现的 SDO 应答缺陷并补证据；节点 11 的实机回程停滞根因尚未确定。本包不自动发运动或重试失败动作。

## 使用入口

保留原命令，在动作子命令之前加 `--pp-diagnostics-output <本次独立JSON绝对路径>`。默认关闭。诊断记录开关本身不产生总线请求，也不插入睡眠。下面的衔接策略属于候选运动软件行为，不由诊断开关控制。采集有本地执行开销，不能声称时序完全无扰动。

关闭会话时自动保存；也可显式调用 `session.save_pp_diagnostics(path)`。保存失败会写标准错误并保留 `session.pp_diagnostics.io_error`；调用方须检查证据文件确实存在且可读取，不能把运动结果当成诊断已完成。

记录实际 `Network.send_message` 入参及 `Network.notify` 接收回调字节，不从高层值反推 CAN 帧。TX 提交/返回不等于驱动已收到。保留 host 时间、回调携带时间、PP 阶段、实际消费的 SDO 帧和解码值。接收时的主机阶段不保证归属该事务。

## 内部需求与只读快照

`session.pp_diagnostic_snapshot(label)` 显式读取当前节点的 Controlword、Statusword、TargetPosition、Pos、0x6062、0x606B、SpdActual、0x60F4、CurrentActual、ErrorCode、ErrorRegister、ModeDisplay。读取顺序和每项时间均保留，非同时采样。0x60FC 不在随包 EDS 中，明确未读取。失败时保存已读项并停止后续诊断读取；不得为取证推迟故障 Halt。

快照不会自动插入 PP 握手，握手内调用被拒绝。连续过程数据可在原 `--record-sources` 中显式加入上述必要字段；新增读取会降低实际采样率，须使用实际记录时间，不承诺名义频率。

独立保存快照及对应原始帧的 API 示例（在调用方已获授权并选定节点之后使用）：

```python
import json
from pathlib import Path

snapshot = session.pp_diagnostic_snapshot("after_handshake")
events = session.pp_diagnostics.report()["events"]
first, last = snapshot["first_event_sequence"], snapshot["last_event_sequence"]
evidence = {"snapshot": snapshot,
            "events": [row for row in events if first <= row["sequence"] <= last]}
Path(snapshot_output).write_text(json.dumps(evidence, ensure_ascii=False, indent=2), encoding="utf-8")
```

## 判断边界

- 已消费帧与最后收到帧分开，下载初始化应答要求命令 0x60、索引/子索引匹配；分段 abort 要求原始事务对象匹配。错误立即返回，不悄悄寻找一条合意应答。
- 分段流失败后不继续隐式发送尾段；后续显式 Stop/Halt 不受全局禁发限制。
- 同对象旧帧没有请求序号，不能绝对识别。bit12 握手完成不代表已发生运动或到位。
- 只有故障发生时的需求位置/速度才可辅助区分轨迹发生与执行阶段；失能后的零需求不能追溯故障原因。
- 原始帧覆盖默认 SDO COB-ID 0x580..0x67F，不是全总线排他证明。缓冲容量 100000 事件，溢出时 `complete_history=false` 并报告丢弃数。
- 继续原失败项时保留原目标、速度、到位和停稳条件、非目标轴保护及失败收尾，不自动增加延时、盲重试或放宽判据。

## 本次逐段 PP 行为

按厂家CANopen/EtherCAT手册V1.10第5.6.2节，Mover逐段运动明确使用非立即更新：0x0F→新目标写入/读回→0x1F→ACK高→清bit4到0x0F。ACK低可以直到当前段定位完成才出现，软件在原运动轮询中等待，不用固定3秒的同步ACK释放等待阻塞运动。

实际位置、速度与稳定时间的原到位判据继续逐轮计算；只有ACK低和实际到位同时成立才推进下一段。原段截止从0x1F提交时刻计算，不重置、不追加启动时限、不重发目标、不插入固定延时或失能重使能。低层pp_setpoint默认与运动中改目标仍使用立即更新。

各轴ACK事务独立。Halt、失能、关闭、同轴新命令、超时或轮询异常均使旧事务失效；组停止先使目标轴全部失效。清bit4前核对实际CW/SW，遇Halt/失能/事务取消则拒绝清位。之后的ACK轮询只读，不再写控制字。

先前“等0x6062推进后才清bit4”的试验路径已从本候选移除。新M04证据在持续保持bit4时仍无需求推进，说明该等待不能解决本次未生成轨迹的问题。非立即更新有厂家协议依据，但其真实关节兼容效果仍待同一句任务的受控实测；不能称已修复。

继承原诊断包的同对象迟到SDO、通用输出防覆盖与分段外部取消限制。客户不需要提供技术开关或重复排障步骤。
