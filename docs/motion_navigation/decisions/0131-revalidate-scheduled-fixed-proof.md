# D131：预约后重验证固定动作证明

日期：2026-10-23。状态：**ACCEPTED／IMPLEMENTATION AUTHORIZED**。

依据：[D130 计划](../stages/d130-scheduled-first-parent-plan.md)、[D130 验收](../acceptance/d130-scheduled-first-parent.md)、[D120 验收](../acceptance/d120-momentum-entry-calibration.md)和[预约首个父动作架构](../architecture/scheduled-first-parent-v1.md)。

## 要解决的问题

D130 已能从 live anchor 预约首个父动作，但 Fabric adapter 仍用模板搜索重建父证明。正式 smoke 使用的是 D120 已校准的固定父证明。这份证明包含 14 tick 的精确输入，现有模板最多表达 6 tick 前置输入，因此搜索必然耗尽预算。

这不是需要扩大搜索的问题。D120 已经回答了“哪串输入可行”。当前只需要回答另一件事：在新的 live anchor 和世界事实下，原输入是否仍然成立。

## 决定

### 1. 增加正式的预约固定证明重验证入口

新增一个窄接口，概念签名如下：

```python
revalidate_scheduled_air_transition(
    proof,
    anchor,
    world,
    execution_window,
) -> SolveResult
```

参数含义：

- `proof` 是已有的完整 `VerifiedMotionResult`；
- `anchor` 是当前 Runtime 从真实观察和输入账本建立的 live anchor；
- `world` 是当前正式世界视图；
- `execution_window` 必须是未来的单拍窗口 `[S,S]`。

实现必须复用现有固定命令重放路径。它不得枚举动作模板，也不得搜索新的输入序列。成功结果的 `commands` 必须与旧证明逐项相同，`candidates_evaluated` 必须为 0。

### 2. 从真实 anchor 重新证明前奏和动作

设 live anchor 的 movement tick 为 `T`，窗口为 `[S,S]`。接口从两者推导 `K=S-T-1`：

- `K` 必须位于 0—20；
- `T+1 ... T+K` 使用中性、固定视角输入；
- 前奏的状态、依赖和资源事实进入新的 `VerifiedMotionPreparation`；
- 在预测入口上完整重放旧证明的固定命令；
- 结果使用新的 source anchor、观察序号、movement tick、轨迹、依赖和摘要。

这一步是重新计算，不是改写旧 proof 的 tick。harness 不得平移 proof、摘要、轨迹或窗口。

### 3. 旧入口保持原限制

20 tick 上限只属于新的预约固定证明入口。以下行为不变：

- `revalidate_gap_motion(..., entry_prefix=...)` 仍最多 5 tick；
- `solve_prepared_air_transition()` 仍最多 5 tick；
- `solve_scheduled_air_transition()` 继续用于搜索可由模板表达的新父动作；
- 普通连续路线仍在前一动作执行期间准备后继，不增加固定等待。

### 4. 固定后继继续走现有绑定和接纳

新的父证明生成后，后继仍使用 `bind_fixed_successor()`。S-1 接纳继续经过正式 `RouteAdmitter`，并检查：

- 输入账本完整覆盖中性前奏；
- 当前状态与前奏出口相符；
- proof、route、goal、owner 和 generation 仍是当前值；
- dependency history 完整且相关事实未变化；
- 父证明和后继属于同一 world session。

组件和 Fabric 必须调用同一个新入口。Fabric adapter 不得保留一条专用重放实现。

## 拒绝条件

以下情况必须返回有类型的失败：

- 窗口不是单拍、位于 anchor 之前，或需要超过 20 tick 前奏；
- proof、anchor、world 的 session、ruleset、schema 或输入投影不一致；
- 中性前奏离地、碰撞、缺少世界事实或产生不允许的资源变化；
- 固定命令在当前入口上无法重放；
- 世界依赖已经变化，或依赖历史不完整；
- S-1 的真实状态、输入账本或 owner 身份不匹配；
- 请求在本地或客户端错过 S。

拒绝后继续使用现有安全中性输入和资源收尾。不得扩大窗口、退回模板搜索或悄悄换一条输入序列。

## 不做的事

- 不实现通用 proof retime 或相对时间证书；
- 不修改 Java、wire、Session 状态、证明对象或 worker 管线；
- 不新增动作模板，不扩大候选预算；
- 不让测试夹具读取或修改 motion solver 私有字段；
- 不用简单可搜索场景替换 D120 固定父动作；
- 不在独立复核通过前运行 Fabric；
- 不在有效 smoke 3／3 前运行 matrix。

## 通过条件

- D120 固定父证明在四方向和 K=11 下成功重验证，固定命令逐项不变；
- K=0、1、11、20 通过，K=21 有类型拒绝；
- 窗口、身份、前奏、入口、依赖和历史 mutation 全部被拒绝；
- 新入口不调用模板枚举，`candidates_evaluated=0`；
- 组件和 Fabric adapter 共用新入口；
- 发布门禁和独立复核通过后，才允许 Fabric smoke 3／3；
- 任一有效 smoke 出现产品时序、协议、身份或安全失败时立即停止；
- matrix 只在有效 smoke 3／3 后另行授权。
