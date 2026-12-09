# D132 实施计划：正式接纳 committed 动作

日期：2026-10-23。状态：**D132-0—D132-3 PASS；D132-4 PARTIAL／STOPPED**。

依据：[D132 决定](../decisions/0132-admit-committed-motion-through-route-boundary.md)、[D132 架构](../architecture/committed-motion-route-admission-v1.md)和[D132 验收](../acceptance/d132-committed-route-admission.md)。

## 范围

本阶段只补正式路线边界对 committed executor 的接纳和拒绝收尾。

不改 proof、motion solver、Java、wire、Session 状态、worker 管线、动作模板或执行窗口。

## D132-0：冻结正式链 RED

状态：**已完成。** RED 分别复现普通正式入口拒绝 committed proof，以及 D131 关闭时 driver source 未释放。两项原因独立记录。

先把 D131 Fabric 产品失败变成正式组件 RED：

- 使用 D120 固定父证明和 D131 预约重验证结果；
- 通过 `RouteAdmitter.admit_verified_motion()` 时继续得到 `committed_main_suffix_execution_not_enabled`；
- 正式组件链不能直接调用 `MotionCandidateAdmitter.admit_committed()`；
- 接纳拒绝后 driver source 必须在有界 tick 内释放。

同时冻结普通入口继续拒绝、executor 状态和“同一个对象被安装”的检查。

通过条件：RED 能分别指出“缺少 committed 路线入口”和“拒绝后 source 没有释放”，不能把两者合并成一个原因。

## D132-1：增加 executor 提供接口和 committed 路线入口

状态：**已完成组件实现和审查修正。** `ActionRouteExecutor` 创建并暂存唯一的空闲 executor；复用前重新检查全部资格。普通 candidate 先安装时会丢弃同动作的未启动预留，已启动对象不会被这条路径强制停止。两条路线入口复用同一个内部检查；成功 candidate、安装后的 controller 和运行对象是同一个实例。普通入口仍拒绝 committed proof。

交付：

- `ActionRouteExecutor` 提供新的空闲 `VerifiedMotionExecutor`；
- `RouteAdmitter` 增加显式 committed admission；
- 普通和 committed 入口共用 route、risk、dependency、ledger、window 和 entry 检查；
- 接纳成功的 candidate 携带该 executor；
- 安装与启动使用同一个对象。

测试顺序：

1. 普通入口继续拒绝 committed proof；
2. committed 入口接受 D120 预约固定证明；
3. route／goal／generation／revision／risk 逐项 mutation；
4. dependency changed／history incomplete／no owner；
5. ledger 漏 tick、错误输入、错窗口和入口偏移；
6. executor 非 `IDLE`、带 prepared handle、错误 action 和错误 route；
7. admission candidate、installed controller 和 running controller 是同一个 executor。

止损：若需要新增 Session 状态、第二个 executor owner、worker 协议或自动 proof 分流，停止并报告。

## D132-2：接入正式协调链并关闭拒绝尾巴

状态：**已完成组件实现和审查修正。** `MotionRouteCoordinator` 只通过窄接口取得 executor，并显式选择 committed 路线入口。接纳拒绝会丢弃尚未启动的预留。正式拒绝测试使用 `allow_committed_main_suffix=true` 的 proof；adapter、协调器、executor、Session 和 driver 全部来自同一个真实 trial。协调入口以 `world_dependency_changed` 拒绝后，同一 driver 经过 `stop()` 和同一 Session 的 `body_handoff`，在 Runtime close 前释放 source。测试没有切换 Session、直接注销 source 或覆盖原拒绝原因。

`MotionRouteCoordinator` 和当前 `ActionRouteExecutor` 通过窄接口把 executor 交给 `RouteAdmitter`。正式组件链必须从 route binding 走到接纳和安装，不能调用底层 admission。

拒绝矩阵至少覆盖：

- 普通入口拒绝；
- committed executor 不可用；
- dependency、ledger、window、risk 和 identity 变化；
- route 被替换或取消；
- 接纳发生前目标修订；
- 接纳拒绝后 driver source、Session、worker 和 Runtime 的有界收尾。

通过条件：父动作没有派发时，driver source 在 Runtime close 前显式释放；原始接纳原因保留；零强制清空 source、零遗留 controller、零身体责任空档。

## D132-3：发布门禁和独立复核

状态：**RELEASE GATES PASS；独立复核 PASS。** 首次源码正序在第 104 个已完成模块发现正式 D122 预检仍绕过 D132 executor 所有权边界，因此按规则停止；原失败证据保持不变。限定迁移完成后，发布门禁从起点重新运行并全部通过。独立复核随后通过，并只授权 D132-4 smoke；D132-4 的产品时序失败见后文。

限定迁移状态：**COMPONENT PASS。** `_FabricExecutionCase` 已改用当前 coordinator 的显式 committed 入口。它传入 live anchor、world、ledger、candidate revision、exact start tick 和 changed cells；接纳 candidate 携带的 route-owned executor 由当前 `ActionRouteExecutor` 安装。四方向 D122 正式组件入口全部通过，父动作、后继作业和 identity 断言不变。首次源码正序停止记录不回写；完整发布门禁仍需从源码正序重新开始。

执行：

- 受影响与相邻检查；
- Windows 源码树正序、逆序完整分片；
- fresh standalone 导出、校验和正序、逆序完整分片；
- Java 相邻检查和 Gradle overlay；
- production／harness 语义哈希、证据 manifest、公开完整性和行尾检查。

环境、工具和旧冻结记录问题保留原始结果，修正后从头重跑对应门禁。不得删除测试、放宽断言或改写 D131 产品失败。

独立 reviewer 通过后，只授权 Fabric smoke 3／3，不自动运行 matrix。

### D132-3 结果

源码正序选择 221 个模块。前 103 个模块通过；第 104 个模块 `tests.motion_nav.test_d122_fabric_timing` 在四个方向都以 `committed motion executor is not owned by this route` 报错。门禁随即停止，源码逆序、standalone、Java／overlay 均未运行。

首次运行的失败来自正式 D122 Fabric 预检路径。当时 `_FabricExecutionCase` 直接调用底层 `MotionCandidateAdmitter.admit_committed()`，并把一个独立创建的 executor 安装到当前 `ActionRouteExecutor`。这违反 D132 已冻结的 route-owned executor 规则，不能作为环境、工具或旧冻结记录修正。D132-3 因此保持 PARTIAL／STOPPED；Fabric 和 matrix 均未运行、未授权。原始证据见 `evidence/motion_navigation/d132-committed-route-admission-v1/d132-3/`。

该根因现已由一次限定迁移关闭：依赖表不再加载 `MotionCandidateAdmitter`、`VerifiedMotionCandidate` 或 `VerifiedMotionExecutor`；D122 模块 18／18，组合相邻 117／117。这组结果只作为重启 D132-3 的前提，发布结论来自下述从头重跑。

限定迁移后的正式重跑结果：

- 定向与关键旧失败路径 15／15；
- Windows 源码树正序、逆序各 221 个模块、2886 项，零失败、错误、超时、跳过和清理失败；
- fresh、非递归 standalone 选择 3779 个源码文件，校验 3780 项；同一快照正序、逆序各 220 个模块、2862 项，零失败、错误、超时、跳过和清理失败；
- Java 相邻检查在源码树和快照各 10／10；Gradle overlay 两侧均通过；
- 原 D132-3 集成失败、源码 current-semantics 旧合同缺口、standalone 运行环境装配错误和 overlay 临时启动目录错误全部保留原始记录，修正后均从对应门禁起点重跑；
- Minecraft／Fabric 和 matrix 均未运行。

D132-3 后续独立复核已通过，并只授权 D132-4 Fabric smoke。D132-4 已按下节记录的产品时序失败停止；matrix 没有运行或授权。

## D132-4：Fabric smoke

状态：**PARTIAL／STOPPED。** 独立复核通过后，正式 offline preflight 为组件 smoke 3／3、矩阵 36／36。第一个有效 Fabric smoke 取得 live anchor `T=25` 和预约 tick `S=37`。D131 固定证明重验证与 D132 committed 路线接纳均成功，parent request 16 也已正式派发；客户端在 movement tick 37 仍采样旧的中性 request 15，在 tick 38 才收到 request 16，并记录 `window_pending`、`window_missed`。request 16 的 application 为 0，运行以 `scheduled_start_missed／remote_window_missed` 结束。

这是 proof 生成之后、正式接纳和派发之后发生的产品时序失败，计入 1 次有效产品失败。身体保持着地，health 20→20，damage events 为空；source、Session、worker、prewarm 和 Runtime 已关闭，但 driver source 未释放。按本阶段冻结规则，另外两次 smoke 立即停止，matrix 未运行、未授权。原始证据位于 `evidence/motion_navigation/d132-committed-route-admission-v1/fabric-smoke-v1/`。

继续使用 D120 固定父动作、D131 预约重验证和 K=11。每次有效 smoke 必须证明：

- committed route admission 成功；
- admission candidate 与实际 controller 使用同一个 executor；
- parent 在唯一 `[S,S]` 采样；
- main、committed suffix、fallback／witness 的 phase 连续；
- 后继 identity、receipt、F-TICK 和 physics 连续；
- health 不下降；
- driver source、Session、worker、prewarm 和 Runtime 全部释放。

环境、工具或首个 movement trial 前的夹具失败按 D129 保存，修复后重试。任一有效 smoke 出现产品时序、协议、身份、安全或资源释放失败时立即停止。

只有有效 smoke 3／3 后，才能另行授权一次 matrix。本计划不自动运行 matrix。

## 整体止损

- 需要修改 proof、solver、Java、wire、Session 状态或 worker 管线时停止；
- 需要普通入口自动放行 committed proof 时停止；
- 需要夹具直接调用底层 admission 或清除 proof 标志时停止；
- 两轮限定修正后仍有清单外产品阻塞时停止；
- 测试不再使用 D120 固定父动作时停止并重新决定验收含义。
