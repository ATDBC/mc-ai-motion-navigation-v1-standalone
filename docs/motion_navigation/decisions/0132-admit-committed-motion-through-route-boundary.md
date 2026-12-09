# D132：通过正式路线边界接纳 committed 动作

日期：2026-10-23。状态：**ACCEPTED／IMPLEMENTATION AUTHORIZED**。

依据：[D131 验收](../acceptance/d131-scheduled-fixed-proof-revalidation.md)、[D131 架构](../architecture/scheduled-fixed-proof-revalidation-v1.md)和[动作连续性架构](../architecture/action-continuity-v1.md)。

## 要解决的问题

D131 的正式 Fabric smoke 已从 live anchor 生成预约固定证明，也已经绑定后继。随后，S-1 的正式 `RouteAdmitter.admit_verified_motion()` 拒绝这份证明，原因为 `committed_main_suffix_execution_not_enabled`。

底层并不缺少执行能力：

- `MotionCandidateAdmitter.admit_committed()` 已能检查 committed executor；
- `VerifiedMotionExecutor` 已能执行 main、committed suffix、fallback 和 release witness；
- `AdmittedMotionCandidate` 已能携带同一个 executor；
- `ActionRouteExecutor` 安装候选时已会采用候选携带的 executor。

缺口位于正式路线接纳边界。现有 `RouteAdmitter` 只有普通入口，始终调用普通 admission。D121 的组件测试直接调用底层 `admit_committed()`，因此没有覆盖这条正式链。

## 决定

### 1. committed executor 归当前 ActionRouteExecutor

当前 `ActionRouteExecutor` 是父动作的身体控制者。它负责创建 committed executor，并在接纳成功后继续持有同一个对象，直到 main、committed suffix、fallback 和 release witness 结束。

新增一个窄接口，让活动的 `ActionRouteExecutor` 提供一个全新的 `VerifiedMotionExecutor`。该 executor 必须满足：

- 状态为 `IDLE`；
- 没有 prepared handle；
- 对应当前 route 和当前 action；
- 当前 action 尚未安装或启动其他 verified controller；
- 当前 executor 没有处于运行、恢复或停止收尾。

接口不得预先把 executor 写入活动字段。接纳成功后，executor 随 `AdmittedMotionCandidate` 进入现有 `install_verified_motion()`；接纳失败时，这个尚未启动的对象直接失效，不留下预留状态。

### 2. RouteAdmitter 增加显式 committed 入口

新增一个明确命名的正式入口，概念签名如下：

```python
admit_committed_verified_motion(
    candidate,
    route,
    anchor,
    *,
    executor,
    candidate_revision,
    intended_start_tick,
    changed_cells,
    damage_budget,
    world,
    input_ledger,
) -> MotionCandidateAdmission
```

它必须复用普通入口的全部检查：

- planning request、generation、goal 和 route identity；
- route revision、action index 和 candidate revision；
- damage budget、health 和 absorption；
- dependency versions、history 和 changed cells；
- input ledger 与中性前奏；
- exact execution window；
- live anchor、入口状态、ruleset、schema 和输入投影。

只有最后一步不同：普通入口调用 `MotionCandidateAdmitter.admit()`，committed 入口调用现有的 `MotionCandidateAdmitter.admit_committed()`，并传入 `ActionRouteExecutor` 提供的 executor。

实现应提取共享的私有检查或共享的单一内部入口，不能复制两份路线接纳规则。

### 3. 普通入口继续默认拒绝

`RouteAdmitter.admit_verified_motion()` 遇到 `allow_committed_main_suffix=true` 的 proof 时，必须继续返回 `committed_main_suffix_execution_not_enabled`。

系统不能根据 proof 标志自动切换入口。只有当前路线执行器显式提供 executor，调用方显式选择 committed 入口，才允许接纳。

这条边界防止普通动作在没有身体责任所有者时误入 committed 执行。

### 4. 同一个 executor 贯穿接纳和执行

接纳成功后：

1. `MotionCandidateAdmission.candidate` 携带该 executor；
2. `ActionRouteExecutor.install_verified_motion()` 安装候选；
3. 当前动作激活时，`ActionRouteExecutor` 使用候选中的同一个 executor；
4. executor 从 main 继续推进 committed suffix、fallback 和 witness；
5. 完成安全释放后，现有监督者才允许交出身体控制权。

不得在接纳后重新创建 executor，也不得把 committed proof 转成普通 proof。

### 5. 拒绝路径必须释放 driver source

接纳失败后，正式 driver 必须沿现有停止请求和 `body_handoff` 路径有界收尾：

- 不派发父动作；
- 不安装候选或 controller；
- 不留下 executor 预留；
- driver source 在 Runtime close 之前显式释放；
- Session、worker、prewarm 和 Runtime 继续按现有生命周期关闭。

不得直接清空 source，不得靠 Runtime close 冒充正式释放。

## 不做的事

- 不修改 proof、solver、Java、wire 或客户端协议；
- 不新增 Session 状态、worker 管线或第二套 executor；
- 不让普通接纳入口自动放行 committed proof；
- 不在夹具中直接调用 `MotionCandidateAdmitter.admit_committed()`；
- 不清除 `allow_committed_main_suffix`；
- 不扩大执行窗口、重写 proof tick 或改动 D120 固定命令；
- 不在发布门禁和独立复核通过前运行 Fabric；
- 不在有效 smoke 3／3 前运行 matrix。

## 通过条件

- 普通 `RouteAdmitter` 对 committed proof 继续拒绝；
- 正式 committed 入口接受 D120 预约固定证明；
- 普通与 committed 入口对 route、risk、dependency、ledger、window 和 identity 的拒绝结果逐项一致；
- 非空闲 executor、有 prepared handle、错误 action 或错误 route 均拒绝；
- 接纳候选携带的 executor 与 `ActionRouteExecutor` 最终启动的是同一对象；
- 接纳失败后 driver source 有界释放，不能只靠 Runtime close；
- 正式组件链不直接调用底层 `MotionCandidateAdmitter.admit_committed()`；
- 发布门禁和独立复核通过后，才允许 Fabric smoke 3／3；
- 任一有效 smoke 出现产品时序、协议、身份、安全或资源释放失败时立即停止；
- matrix 只在有效 smoke 3／3 后另行授权。
