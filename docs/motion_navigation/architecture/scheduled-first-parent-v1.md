# 预约首个父动作 v1

状态：D130-1—D130-4 已实现，K=11。Fabric smoke 已启动，但两次都在父动作派发前暴露夹具组装缺口；有效结果仍为 0／3，matrix 禁止。

## 1. 时间关系

设 live source anchor 的 movement tick 为 `T`，中性前奏长度为 K：

- 前奏覆盖 `T+1 ... T+K`；
- 动作入口状态位于 `T+K`；
- 父动作首效窗口为单拍 `[S,S]`，其中 `S=T+K+1`；
- 接纳使用 `S-1` 的真实观察和输入账本；
- 客户端只在 S 首次采样父动作。

K 可以为 0。K 大于 0 时，proof 必须携带正式 `VerifiedMotionPreparation`。不能只把 `anchor_movement_tick_id` 改成 `T+K` 后丢掉 T。

当前正式试验首动作使用 K=11。这个值来自 Windows 上 100 个 T 后热路径样本的 P99，再加两 tick 余量。它只用于没有前序动作可供准备的首动作，不是所有动作的固定等待，也不是其他设备永久不变的常量。重新测量时仍受 20 tick 阶段上限约束。

## 2. 前奏证明

每个前奏 tick 都必须满足：

- movement 是中性输入，look 不改变动作要求的朝向；
- 身体着地，Y 不变，没有水平碰撞；
- session、ruleset、state schema 和 input projection 不变；
- 状态由 1.21 计算器逐 tick 推演；
- 读取的世界事实进入父证明依赖；
- 输入账本能证明同一 tick 的实际采样值。

世界变化、输入缺失、非中性输入、外力位移或状态不匹配都会使预约失效。系统保持安全中性输入，并返回有类型的失败；不得继续播放旧父动作。

## 3. 接纳与派发

重放和后继绑定可以在 T 之后、S-1 之前完成。S-1 的控制帧只做有界检查：

- proof、route、goal、owner 和 generation 仍是当前值；
- source anchor 到当前 anchor 的前奏已由输入账本证明；
- 当前 PhysicsState 与预约入口相符；
- dependency history 完整且相关事实未变化；
- 父动作和后继绑定仍在同一 world session。

检查通过后，父请求以 `[S,S]` 派发。超过 S 才到达客户端时必须 `window_missed`。上层把本次预约记为 `scheduled_start_missed`，不得扩大窗口补救。

## 4. 试验启动与连续运动的边界

预约前奏只解决“试验的第一个动作没有前序动作可供后台准备”的启动问题。正常连续路线应在前一动作执行期间准备后继，并在真实动作边界交接。不得把预约等待复制到每个动作。

## 5. 共同 runner

runner 保存一份与 backend 无关的 trial 状态机。计算器适配器和 Fabric 适配器只提供：

- 当前 observation 和 movement tick；
- 推进一个控制帧；
- 建立或清理夹具；
- 传送与稳定起点；
- 原始证据流。

计算器实时模式使用注入时钟。`sync_to_clock()` 在下一次控制交互前补齐经过的空闲 tick。测试使用手动时钟，因此相同输入总是产生相同 tick 序列。

## 6. 证据边界

组件通过只能证明代码路径和时序规则可执行。Fabric smoke 才能证明 Java 采样点、真实 movement tick 和 Python runner 对齐。没有有效 smoke 时，不能宣称产品通过或失败。

当前 Fabric adapter 还有一条未解决的边界：D120 固定父证明由现有动作模板无法表达的 14 tick 助跑精确重放建立，不能再交给普通模板搜索来恢复。若继续使用该父证明，必须增加正式的预约固定证明重放入口。该入口仍要从 live anchor 证明 K tick 前奏并重放原命令，不能把旧 proof 的绝对 tick 直接平移。若改用普通可搜索场景，则验收只能覆盖预约启动，不能宣称已经验证 D120 固定父证明。
