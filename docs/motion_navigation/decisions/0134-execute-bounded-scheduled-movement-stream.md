# D134：执行有界的预排运动流，并在明确边界失败后安全退场

日期：2026-10-23。状态：**ACCEPTED／IMPLEMENTATION AUTHORIZED**。

依据：[D133 验收](../acceptance/d133-scheduled-delivery-lead.md)、[D099](0099-adopt-game-first-risk-graded-short-open-loop-control.md)、[D101](0101-clarify-short-open-loop-timing-and-lifecycle.md)和[客户端首效窗口架构](../architecture/client-first-effect-window-and-safe-default-v2.md)。

## 要解决的问题

D133 已证明首命令可以提前到达客户端，并在唯一的 `S` tick 生效。后续 committed 命令仍然逐条发送。客户端只有一个 pending 槽，Python 又必须等上一条请求返回后才能发送下一条，所以第二条命令无法稳定赶上 `S+1`。

首个有效 Fabric smoke 的时间线为：

| 事件 | tick |
|---|---:|
| live anchor `T` | 26 |
| 父动作首效 `S` | 38 |
| 提前派发边界 `D` | 34 |
| request 14 首次应用 | 38 |
| request 15 的唯一窗口 | 39 |
| request 15 进入 pending | 39 |
| request 15 判定 missed | 40 |

tick 39 实际采样的是 request 14 租约耗尽后的中性输入。request 15 application 为 0。身体着地、health 20→20、零伤害，但任务 80 帧内没有结束，driver source 没有释放。

这不是动作求解或物理误差。当前“每个 proof tick 发一条请求”的交付结构无法执行连续的单拍精确命令。延长相同输入的 lease 只能推迟问题；遇到“起跳后一拍松开跳跃”这类输入变化时仍会失败。

## 决定

### 1. 分两条轨道推进

D134 包含两条互不依赖的轨道：

1. 先处理 committed 任意边界明确零应用后的安全退场；
2. 再实现一个受限的预排 movement stream。

轨道 1 不依赖新协议。即使轨道 2 止损，正式链也不能在证据完整的安全失败上永久占有身体。

### 2. 明确零应用失败时，执行 proof 已有的 fallback

当 committed 命令在第 N 个边界失败时，只有以下事实全部成立，executor 才能离开 `UNRESOLVED`：

- 第 0 到 N-1 条命令均有身份完整的真实 application；
- 第 N 条命令由客户端明确报告 `window_missed` 或等价拒绝；
- 第 N 条命令 application 为 0；
- 没有 ambiguous、transport loss、漏样本或部分应用；
- proof 在该边界提供安全 fallback；
- 实际采样的输入等于该 fallback 所要求的输入；
- fallback 的依赖、world session、health 和 damage budget 没有变化；
- fallback 完成后的真实状态落在证明出口范围内。

满足后，executor 以 `INPUT_LOST` 有界结束，通过现有 `body_handoff` 释放 driver source。任何事实不完整时继续保持 `UNRESOLVED`。

实施澄清：这里的 fallback 必须能从失败边界立即开始，即 `recovery_boundary_index == N`。要求先执行后续 main suffix 的 deferred tail 不满足这一条件。D120 的边界 15—25 属于这种情况，因此继续 unresolved；该限制不需要新增 proof 类型。

不能把“着地且没掉血”当作通用释放条件。

### 3. 新增受限的 `ScheduledMovementStreamV1`

新的 v3 action 只承载已经通过正式路线接纳的 strict motion proof。一个包包含：

- `generation_id`：复用现有 `StreamGeneration.generation_id`；
- 外层 request sequence；
- 唯一首效窗口 `[S,S]`；
- 1—40 条 movement 命令；
- 每条命令的绝对 `movement_tick_id`、连续 `command_index` 和 `MovementV1`；
- 一个包级 `SafeDefaultV1`；
- wall deadline 和现有 remaining budget。

完整 proof、轨迹和摘要继续只在 Python 侧。客户端只接收已经选定的输入和身份。

包序列化后不得超过现有 16 KiB action 上限。receipt 也不得超过该上限。

### 4. 客户端只保存一个活动流

Java 在接收包时一次性验证：

- schema、episode、sequence 和 generation 合法；
- tick 严格连续，第一条 tick 等于 S；
- command index 从 0 连续递增；
- 命令数在 1—40；
- 没有 look、operation 或非 movement 字段；
- safe default 紧接主命令结束；
- deadline、budget 和 payload 大小合法。

验证失败时整包零应用。通过后，movement tick 热路径只按数组下标取当前输入，复杂度为 O(1)。热路径不解析 JSON、不读取 proof、不做物理推演。

客户端同时最多保存一个 stream。第一版不实现通用队列。

### 5. 回执逐条报告真实应用

每条 application 必须记录：

- episode 和外层 request sequence；
- `generation_id`；
- `command_index`；
- 实际 movement tick；
- 实际 movement；
- applied、missed、default 或 disallowed 的 typed 状态。

Python ledger 新增包级记录，但不能把一个外层 request sequence 伪装成 40 个独立请求。executor 只根据逐条真实 receipt 推进 proof command index。

### 6. 取消和目标修订不破坏已承担的身体责任

- 包尚未派发：取消或修订使 generation 失效，禁止派发；
- 包已发送、尚未开始：不支持替换或取消；异常收到的重叠包在首应用前以 `stream_overlap` 拒绝，原包继续；
- 包已开始：取消和修订只阻止后续包，当前包继续到证明过的安全边界或 safe default；
- transport 在派发后断开：客户端仍执行已经接收的包和 default；host 因缺少终态证据保持 unresolved。

第一版不增加中途撤销协议。

实施时确认，正式 Fabric transport 在 pending request 的 receipt ready 前不会读取下一条请求。原计划中的“更高 generation 替换 pending 包”只有调度器单测可达；真正支持它需要多在途请求或跨反馈节点，命中本阶段止损条件。因此 D134 v1 把 generation 失效边界收回到派发前。以后若要支持客户端 replacement，必须另写决定。

### 7. 包只跨越无需新观察的区间

包必须在下一个需要现实反馈的关键节点前结束。Python 在包结束后，用真实观察核对 proof 的出口范围。发生地形变化、外力或状态误差时，从真实状态重新规划。

Java 不复制 Python 物理模型。客户端只记录实际 tick、generation、command index 和 movement。

高动态或高风险环境不使用这条短开环路径。上层应等待、换路或先处理威胁。

### 8. fallback 变化处必须切包

第一版要求一个包内所有边界共享同一种已证明安全的 fallback movement。若 fallback movement 在中途变化，必须在变化前切包。

不能为每个边界携带一条完整轨迹，也不能把多个 default 塞进一个包。

## 不做的事

- 不实现通用客户端调度器；
- 不允许多个活动包或包间重叠；
- 不支持分支、循环或条件执行；
- 不支持 look、attack、place、inventory 或其他 operation；
- 不允许没有 proof 绑定的调用方使用 v3；
- 不改变普通地面 `FixedRouteController`；
- 不扩大 `[S,S]`；
- 不提高 D133 的 L；
- 不把 ambiguous、断线、漏样本或部分应用当作安全结束；
- 不在组件、Windows、Java 和独立发布门禁通过前运行 Fabric；
- 不在有效 smoke 3／3 前运行 matrix。

## 通过条件

- D133 request 14→15 的时间线成为稳定 RED；
- D120 的 26 条固定命令逐条 tick、内容、index 和 generation 一致；
- 命令之间没有中性空档；
- 整包早到后只在 S 开始，晚于 S 到达时整包零应用；
- 重排、重复 tick、漏 index、错 generation、超过 40 条和超过 16 KiB 全部在首应用前拒绝；
- safe default 在固定 tick 激活并完整执行；
- 包派发前的取消／修订使包失效，派发后的取消／修订等待当前包安全收尾；
- 任意 committed 边界明确零应用时，使用证明过的 fallback 有界释放；
- ambiguous、transport loss 和部分应用继续 unresolved；
- Java 每 tick 选择为 O(1)，解码和接纳在 S 前完成；
- D133 场景到达终态，driver source 在 Runtime close 前释放；
- health 不下降，damage events 为空；
- 独立复核通过后才允许 Fabric smoke 3／3；
- matrix 只在有效 smoke 3／3 后另行授权。

## 收敛顺序

- 独立复核以只读为主，只允许少量定向检查，不重复完整发布门禁；
- 复核通过后直接运行 smoke 3／3；
- smoke 失败只围绕失败时间线定位根因；
- 只有生产代码发生实质变化才重跑完整发布门禁，非生产收尾只运行受影响检查；
- smoke 3／3 通过后只运行一次 matrix。
