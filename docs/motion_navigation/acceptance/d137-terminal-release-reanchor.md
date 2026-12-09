# D137 终端释放重锚验收

## 最终状态

D137 的生产实现已撤回，状态为 **WITHDRAWN／STOPPED**。本页以下定向结果属于已撤回候选，不能代表当前生产能力。

正式 Windows source-forward 共运行 231 个模块：214 个通过、13 个失败、4 个错误。它暴露了两条共同生产根因：

- 输入责任未知时，停止链会尝试构造没有 control group 的空 `ActionIntentV1`；
- successor 明确失败后，incumbent fallback 的证明和应用历史没有随交接保留，安全落地后仍无法形成释放证据。

完整归因和原始报告保存在 `evidence/motion_navigation/d137-terminal-release-reanchor-v1/release-gates/`。逆序、standalone、Java、overlay、Fabric smoke 和 matrix 没有继续运行。所有 D137 生产、脚本和测试改动已经恢复到 D136 停止提交 `ab3424fd` 的字节；根因、失败证据和 D137-R 候选方案继续保留。

撤回后运行 D127、D134 和 D136 的 50 项小型基线，49 项通过。唯一失败是 `test_d133_second_request_red_uses_fallback_and_releases_before_close`：恢复后的旧 runner 仍把安全有界失败写成 `INVALID_HARNESS/fixture/legacy_successor_summary`。该问题存在于 `ab3424fd`，候选期曾修正，但修正随 D137 一并撤回；本次不夹带重新实现。

## D137-0 只读探针

D136 原始 Fabric 记录中的 tick 69 是着地、潜行、水平速度为零的边缘稳定状态。用同一固定世界和 1.21 计算器执行一拍中性松潜行后，位置、速度、yaw、碰撞和着地状态与真实 tick 70 零误差。支撑比例为 `0.0009188063983892967`，前后均为 `FEASIBLE`，依赖集合不变，health 保持 20，absorption 保持 0，request 15 的中性输入在 tick 70 得到正式回执。

计算器不负责客户端姿态选择，因此它保留 `crouching/1.5m`；真实客户端报告 `standing/1.8m`。D137 把实际姿态和实际身体几何作为观察事实，并重新检查支撑，不伪造计算器姿态，也不扩大共用状态误差。

证据：`evidence/motion_navigation/d137-terminal-release-reanchor-v1/d137-0-probe.json`。

## 组件与正式链

定向检查覆盖：

- D136 的 `1.186e-6` 终端位置尾差可以生成一拍 neutral release witness；
- 正式 `Runtime → driver → Session → ActionRouteExecutor → VerifiedMotionExecutor` 链完成重锚并释放 source；
- 世界依赖或健康变化拒绝重锚；
- 支撑不足不发送释放输入；
- 只有窗口内完整 `APPLIED` 和匹配的下一拍观察可以释放；
- `APPLIED_OUTSIDE_WINDOW`、`REJECTED`、`EXPIRED`、`IN_FLIGHT`、`AMBIGUOUS` 和 `PARTIALLY_APPLIED` 均不会错误释放；
- transport timeout／channel loss 继续使 Runtime 报告 `BODY_RESPONSIBILITY_UNRESOLVED`，driver 进入不可逆 `UNRESOLVED`；
- 普通空提案仍按原合同发送 neutral，没有被本轮特殊处理；
- 既有精确释放、D134 Runtime stream 和 Supervisor 相邻行为保持通过。

本阶段没有运行完整发布门禁、Fabric 或矩阵。这些工作要等独立审查通过后再授权。

Windows 定向与相邻检查共 `147/147` 通过，包含在线锚点、motion residual、D132、D133、D134、D136、Supervisor、PlayerRuntime、既有 transport 未决边界和 D137 正式链。原始输出和哈希在本阶段证据目录中。

最后两项语义校正后，D137 模块与两条正式 transport 未决门槛又完成 `18/18` 定向复跑。该次结果见 `final-scope-tests.txt`；按本轮授权没有重跑完整 147 项。

扩大到整个 D127 transport 模块时，两个“明确未应用后八拍内释放 source”的旧断言仍失败。用干净的 `c4d30103` 归档只跑这两项，得到相同的 2 个失败，因此它们不是本轮范围收窄引入的退步。本轮不改写断言，也不把它们算入通过数；命令和输出边界见 `known-adjacent-failures.txt`。

## Windows 定向性能

语义重锚预热 40 次后测 200 次：P50 `0.2826 ms`、P95 `0.3059 ms`、P99 `0.3663 ms`、最大 `0.3710 ms`，低于本阶段 `8 ms` 定向门槛。证据见 `evidence/motion_navigation/d137-terminal-release-reanchor-v1/performance.json`。

## 独立审查后的范围收窄

现有 Fabric backend 是严格的 action→observation 请求响应。它没有只读 poll，也不允许重复 request sequence。只保留 source 而不调用 backend，会永久复用旧观察，因此不能作为 D137 的恢复机制。

本轮用普通 revert 撤回了这条扩展，提交历史和审查过程仍保留。D137 现在只签署“真实终端观察重锚、一拍 neutral 见证、窗口内完整 `APPLIED`、下一拍真实观察确认”这条路径。`APPLIED_OUTSIDE_WINDOW` 是责任明确但证明失败，正式链继续显式 `sneak=true`，owner 不变，执行器进入恢复且绝不 `RELEASED`。`REJECTED／EXPIRED` 同样属于责任明确的失败。健康链中的 `IN_FLIGHT／AMBIGUOUS／PARTIALLY_APPLIED` 只是不进入 D137 成功，D137 不为它们补发动作，也不声称 driver 已进入 `UNRESOLVED`。只有真实 transport timeout／channel loss 使用 Runtime 的 `BODY_RESPONSIBILITY_UNRESOLVED` 边界。

`StateAnchor` 现在携带当前观察的伤害事件编号和丢弃计数，`MotionResidualTracker` 每次从 `ObservationSnapshotV3` 写入。执行器一旦在终端或见证阶段看到任何伤害事件，或丢弃计数大于零，就锁存并拒绝 release；事件列表在下一拍清空也不会放行。

已有 D134 单测的失败归因到旧 runner：D134 v3 已不再生成 legacy successor summary，但 runner 在处理安全有界失败前强制要求该 summary，因此把产品的 `bounded_failure` 错报成 `INVALID_HARNESS/fixture/legacy_successor_summary`。修复只调整测试 runner 的判定顺序；生产行为不变，原测试恢复通过。

最终定向命令和结果保存在 `evidence/motion_navigation/d137-terminal-release-reanchor-v1/directed-tests.txt`。本轮没有运行完整发布门禁、Fabric 或矩阵。
