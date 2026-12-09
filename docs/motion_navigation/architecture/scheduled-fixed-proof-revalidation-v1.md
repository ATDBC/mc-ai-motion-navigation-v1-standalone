# 预约固定证明重验证 v1

状态：D131 已完成组件实现和发布门禁；当前为 PARTIAL／STOPPED，Fabric smoke 在正式接纳 committed main suffix 时命中产品门槛并停止。

## 1. 这个接口做什么

预约固定证明重验证用于一种明确场景：系统已经有一份经过校准的动作证明，现在取得了新的 live anchor，需要确认原输入在当前世界里仍然成立，并把动作预约到未来的单拍窗口。

它不选择动作。它只重放旧证明中的固定命令。

```text
旧固定证明 ─┐
live anchor ─┼─> K tick 中性前奏 ─> 固定命令完整重放 ─> 新证明
当前世界 ───┘
```

## 2. 时间关系

设 source anchor 为 `T`，首效窗口为 `[S,S]`：

- `K=S-T-1`；
- 前奏覆盖 `T+1 ... T+K`；
- 动作入口状态位于 `T+K`；
- 固定动作从 S 开始；
- K 只能是 0—20。

K=11 是当前 D130 Fabric smoke 使用的预约长度。20 是这个专用入口的上限，不改变普通重验证和 prepared solve 的 5 tick 上限。

## 3. 证明内容

新证明包含两部分。

第一部分是 `VerifiedMotionPreparation`：

- 原始 live anchor；
- 每个中性前奏命令；
- 每个 tick 的投影输入和物理状态；
- 前奏读取的世界依赖；
- 前奏产生的资源事实。

第二部分是固定动作的重新证明：

- 命令与旧证明逐项相同；
- 从新的预测入口重新计算输入、轨迹、碰撞和落地；
- 重新计算安全放手点、fallback、伤害和依赖；
- 使用新的观察序号、movement tick 和 source state。

旧证明只提供固定命令和动作合同。它的旧 anchor、轨迹、依赖版本和摘要不能直接复制成新事实。

## 4. 身份和依赖

进入重放前先检查静态身份。live anchor 与 live world 必须属于同一个当前会话；旧 proof 可以来自另一个已冻结的离线会话，因为它只提供固定命令和动作合同：

- world session；
- ruleset；
- state schema；
- input projection version；
- 动作类型和固定命令类型。

求解阶段记录当前世界读取。S-1 正式接纳时，再由 world owner 使用 proof 保存的 dependency versions 调用 `dependency_changes()`：

- `UNCHANGED` 才能继续；
- `CHANGED` 拒绝；
- `HISTORY_INCOMPLETE` 拒绝；
- 没有 live owner 时拒绝。

纯观察时间戳刷新不能冒充地形变化。

## 5. 与现有接口的关系

新入口复用 `_prepare_air_transition(..., revalidate_proof=proof)` 或等价的正式公共路径。它只放宽这一条调用的前奏上限到 20，并额外要求精确单拍窗口。

现有接口保持原语义：

- `revalidate_air_transition()`：当前入口或最多 5 tick 的普通前缀；
- `solve_prepared_air_transition()`：搜索短前缀后的新动作；
- `solve_scheduled_air_transition()`：在预约入口搜索模板能表达的新动作；
- `revalidate_scheduled_air_transition()`：在预约入口重放已有固定动作。

## 6. 正式调用路径

组件和 Fabric 共用下面的顺序：

1. anchor 前建立夹具、已知地图、route、worker 和固定 D120 case；
2. 取得 live anchor T；
3. 建立 `[S,S]`；
4. 调用预约固定证明重验证入口；
5. 用结果绑定固定后继；
6. S-1 经过正式 `RouteAdmitter`；
7. S 派发父动作；
8. 父动作执行期间准备后继；
9. 汇总 request、receipt、F-TICK、physics、health 和资源释放。

adapter 只负责取得平台事实和驱动 Runtime。它不能自己重放物理，也不能改 proof 时间。

## 7. 失败边界

重验证失败表示旧输入在当前前提下没有得到证明。系统保持安全输入并结束本次预约。

它不表示动作在所有入口上无解，也不能触发扩大搜索。上层如果需要另一条动作，应建立新的任务或规划请求，不能在这个接口内隐式完成。
