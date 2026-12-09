# 有界预排 movement stream v1

状态：D134-0—D134-3 已完成；D134-4 组件和发布门禁尚未开始。

依据：[D134 决定](../decisions/0134-execute-bounded-scheduled-movement-stream.md)和[客户端首效窗口架构 v2](client-first-effect-window-and-safe-default-v2.md)。

## 1. 它是什么

`ScheduledMovementStreamV1` 是一段已经由 Python proof 选定的短输入序列。客户端按绝对 movement tick 原样执行。它解决连续单拍命令无法逐条往返交付的问题。

它不负责搜索动作，也不判断地形安全。proof、路线、风险和伤害判断仍由 Python 完成。

## 2. 数据合同

概念结构如下：

```text
ScheduledMovementStreamV1
  generation_id
  request_sequence
  first_effect_window = [S, S]
  commands[1..40]
    movement_tick_id
    command_index
    movement
  safe_default
  remaining_budget
  wall_deadline
```

固定不变量：

- 第一条 `movement_tick_id == S`；
- 后续 tick 每次加 1；
- `command_index` 从 0 连续递增；
- 包只含 movement；
- 包内所有边界共享同一种 fallback movement；
- safe default 从最后一条主命令的下一拍开始；
- 序列化 action 和 receipt 各自不超过 16 KiB。

## 3. 所有权

stream 的身体责任仍属于创建它的 `ActionRouteExecutor`。`VerifiedMotionExecutor` 维护 proof command index，并核对客户端逐条回执。

客户端只拥有“按已接纳包执行”的责任。它不能修改命令、选择另一路线或根据世界状态分支。

一个会话同时最多有一个 pending 或 active stream。generation 在派发前变化时，host 不发送旧包；包一旦送到客户端，pending 期间也不再接受替换或取消。异常到达的第二个包会先消费它自己的 request identity，再以 `stream_overlap` 在首应用前拒绝，原包继续到 safe default。

正式 transport 仍是单次 `send → receive`。旧请求的 receipt ready 前，客户端不会读取第二个请求。因此“客户端用更高 generation 替换 pending 包”在当前 transport 上不可达。若以后需要它，必须另写决定处理多个在途请求和多个相关 response，不能只改调度器。

## 4. 客户端生命周期

状态保持最小：

```text
EMPTY -> PENDING -> ACTIVE -> DEFAULT -> COMPLETE
              \-> REJECTED
```

- `PENDING`：包已接纳，S 尚未到达；
- `ACTIVE`：按 tick 读取命令数组；
- `DEFAULT`：主命令结束，执行包级安全默认；
- `COMPLETE`：主命令和 default 已完成；
- `REJECTED`：首效前发现合同错误，整包零应用。

`PENDING` 不接受 replacement。收到重叠包时，旧包状态不变，新包零应用。

状态只由客户端线程修改，不新增跨线程锁。

## 5. 每 tick 工作

movement tick 热路径只做：

1. 比较当前 tick 与 S；
2. 计算 `index = tick - S`；
3. index 在主命令范围内时读取数组元素；
4. 主命令结束后读取唯一 default；
5. 记录实际 generation、index、tick 和 movement。

热路径不解析 payload，不计算哈希，不查询 proof，不运行物理。

action 使用 `mc2p.client_action.v3`，receipt 使用 `mc2p.client_action_receipt.v5`。v5 对每条主命令记录 generation、command index、tick 和实际 movement。safe default 通过 `fallback_armed`、`default_active` 和 `default_exhausted` 事件记录，不再重复写 1—20 条 legacy application。这样 40 条主命令加 20 拍 default 的最大代表 receipt 为 12,492 B，低于 16 KiB。

## 6. Python ledger

ledger 为每个包保存一个外层请求记录和逐条 application 事实：

- 外层记录决定包是否接纳、拒绝或取消；
- application 事实推进 command index；
- 同一个 request sequence 不拆成多个伪请求；
- generation 或 index 不连续时，整个执行责任进入 unresolved；
- 包尾真实观察用于核对 proof 出口。

正式调用只接受 `CommittedScheduledStreamDispatch`。它把 committed proof token、generation、owner、ledger、world session、movement intent 和 stream 绑在一起。Session 生成 proposal，driver 原样转交，Runtime 在最终仲裁后再次核对这些身份。只有这些条件仍成立时，Runtime 才把普通首条 movement action 改成一个 v3 包并调用 backend 一次。

v5 receipt 返回主命令和 default 已执行完的事实。它不代表 release witness 已经发生。executor 会继续用既有 Python 命令路径发出下一拍 witness，并用真实观察核对 proof 出口。

## 7. 明确失败后的退场

若第 N 条命令明确零应用，executor 先核对 0..N-1 的真实 application，再选择 proof 在 N 边界已有的 fallback。只有 fallback 输入和终态都被真实证据确认后，才可结束身体责任。

这里的“已有 fallback”必须是即时 fallback，即 `recovery_boundary_index == N`。若 tail 还要求继续执行 N..M 的 main suffix，它不能修复第 N 条命令已经零应用的事实，executor 必须保持 unresolved。

以下情况不能释放：

- 回执 ambiguous；
- transport loss；
- application 数量不明；
- 命令部分应用；
- dependency 或 world session 改变；
- health 或 damage 事实不完整；
- 终态不在 fallback 出口范围。

## 8. 取消与修订

包派发前，generation 变化可以阻止旧包发送。包一旦送到客户端，取消或目标修订只能阻止后续包。当前包继续到安全边界或 default。

该规则保持“任务终止不等于身体责任终止”。

## 9. 扩展边界

第一版只支持 strict movement proof。新增动作若能提供相同的逐 tick movement 和共享 fallback，可以复用该协议。需要 look、operation、条件分支或多包队列的动作必须另写决定。
