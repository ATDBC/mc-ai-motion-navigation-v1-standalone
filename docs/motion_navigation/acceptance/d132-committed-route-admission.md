# D132 验收：正式接纳 committed 动作

日期：2026-10-23。状态：**D132-0—D132-3 PASS；D132-4 PARTIAL／STOPPED**。

依据：[D132 决定](../decisions/0132-admit-committed-motion-through-route-boundary.md)和[实施计划](../stages/d132-committed-route-admission-plan.md)。

## 1. 冻结基线

- 当前提交基线：`5156df15`；
- D131-0—D131-3 已完成并通过独立复核；
- D131 正式 offline preflight 为组件 smoke 3／3、矩阵 36／36；
- 第一个有效 Fabric 运行取得 `T=26`、`S=38`；
- D131 预约固定证明和 fixed successor 已成功建立；
- S-1 正式接纳返回 `committed_main_suffix_execution_not_enabled`；
- parent 未派发，身体着地，health 20→20；
- driver source 未释放，其余资源已释放；
- 有效完成 0／3，产品失败 1；matrix 未运行、未授权。

## 2. 验收表

| 阶段 | 门槛 | 结果 |
|---|---|---|
| D132-0 RED | 正式 RouteAdmitter 链重复 D131 拒绝；拒绝后 source 尾巴单独可见 | PASS；两项失败原因分别冻结 |
| D132-1 普通入口 | committed proof 继续有类型拒绝 | PASS |
| D132-1 committed 入口 | D120 预约固定证明经过全部路线检查后接纳 | PASS |
| D132-1 executor 所有权 | admission、candidate、installed controller 使用同一个对象 | PASS |
| D132-1 反例 | route、risk、dependency、ledger、window、entry、executor mutation 全拒绝 | PASS |
| D132-2 正式链 | 不直调底层 admission；父动作能从 S-1 接纳进入 S 派发 | PASS；组件范围 |
| D132-2 拒绝收尾 | driver source 在 Runtime close 前显式释放，原原因保留 | PASS；组件范围 |
| D132-3 发布 | 源码与 standalone 正逆全绿；Java／overlay／verify 通过 | PASS：源码各 221 模块／2886 项；快照各 220 模块／2862 项；Java 各 10／10；overlay 两侧 PASS |
| D132-3 复核 | 独立 reviewer PASS | PASS；随后授权 smoke 3／3 |
| D132-4 smoke | 有效 Fabric 3／3，零伤害、身份完整、资源释放 | PARTIAL／STOPPED：有效完成 0／3；首个有效运行发生 1 次产品时序失败 |
| matrix | 只在有效 smoke 3／3 后另行授权 | 禁止 |

## 3. 组件证据

每个正式组件场景至少记录：

- route、goal、generation 和 candidate revision；
- proof identity、`allow_committed_main_suffix` 和 successor binding；
- executor 对象身份、初始状态和 prepared handle；
- RouteAdmitter 使用的入口；
- dependency history、changed cells 和 input ledger；
- admission status、reason 和 admitted candidate；
- 安装后的 controller 对象身份；
- main、committed suffix、fallback 和 witness phase；
- source、driver、Session、worker 和 Runtime 的释放结果。

测试若直接调用 `MotionCandidateAdmitter.admit_committed()`，只能作为底层单元检查，不能计入 D132 正式链通过数。

## 4. Fabric 证据

每个有效 smoke 至少记录：

- live anchor T、K、S 和 exact window；
- committed RouteAdmitter 入口与 executor identity；
- parent request／receipt／application tick；
- 每个 committed phase 的开始、结束和命令序号；
- successor expected／submitted／admitted／applied identity；
- F-TICK 与 physics 连续性；
- 起止 health 和 damage events；
- source、driver、Session、worker、prewarm 和 Runtime 的关闭结果。

## 5. 失败分类

- 环境、工具和首个 movement trial 前的夹具失败按 D129 保存，不产生产品结论；
- 正式 proof 已生成后，committed 接纳、executor ownership、dispatch、receipt 或释放失败属于产品结果；
- 普通入口拒绝 committed proof 是预期负例，不是产品失败；
- committed 入口在前提完整时拒绝 D120 proof 是产品失败；
- 不能用夹具直调底层 admission、清除 proof 标志或强制释放 source 来宣称通过。

## 6. 组件结果

- D132 专项：13／13；
- D121、D130、D131、D132 组合相邻：117／117；
- 普通 admission、prepared handoff 和正式 driver 的更广相邻检查另行记录在本阶段证据目录；
- 当前 production semantic record 在 D131 后追加 3 个生产文件，没有改写 D131 记录；
- 没有运行 Fabric 或 matrix。

正式链成功场从 D120 固定父证明开始，经 D131 预约重验证、fixed successor binding、`MotionRouteCoordinator`、`RouteAdmitter.admit_committed_verified_motion()` 和当前 `ActionRouteExecutor`。测试没有直接调用底层 `MotionCandidateAdmitter.admit_committed()` 来代替正式链。

拒绝矩阵覆盖 planning request、generation、goal、route revision、candidate revision、damage budget、dependency changed、history incomplete、owner 缺失、ledger、window、entry 和 executor 状态。接纳拒绝不安装 controller，也不留下 executor 预留。

审查修正另覆盖两条相邻竞争：建立 committed 预留后，普通 candidate 若先安装到同一个 action，预留会被丢弃，provider 也不会再次返回它；provider 复用预留前会重新检查 controller、cancel、当前 candidate、prepared 状态和 route／action 所有权。测试还保留一个已启动对象，确认资格失效不会强制中止它。

拒绝释放测试不再用普通 Calculator proof 代替 committed proof，也不在拒绝后切换 Session。它先在一个真实 trial 中建立 driver、source、Session、route、executor 和 coordinator，再只替换 candidate 绑定结果为 `allow_committed_main_suffix=true` 的正式绑定。adapter 确实调用同一个 coordinator 的 `admit_committed_verified_motion()`；该入口建立预留后以 `world_dependency_changed` 拒绝，并立即清理预留。随后同一个 driver 调用 `stop()`，同一个 Session 执行 `body_handoff`。Runtime 的 `close()` 入口另有断言，确认此时 source 已经释放。最终结果继续保留原拒绝原因。

## 7. D132-3 发布门禁结果

源码正序选择 221 个模块。前 103 个模块通过；第 104 个模块 `tests.motion_nav.test_d122_fabric_timing` 的四个方向都报 `committed motion executor is not owned by this route`。分片报告在错误确认后人工中止，因此原始 JSON 保持 `running`；`stop.json` 记录止损结论。

失败路径是正式 D122 Fabric 预检组装。它直接调用底层 committed admission，并创建不属于当前 route 的 executor，随后尝试安装到当前 `ActionRouteExecutor`。D132 组件测试迁移了 D121 和 D130／D131 路径，但漏掉这条正式预检路径。该结果属于正式集成门禁失败。

一次限定迁移已关闭该路径缺口。`_FabricExecutionCase` 现在通过同一 Session 的 coordinator 调用 `admit_committed_verified_motion()`，并传入 live anchor、world、input ledger、candidate revision、exact start tick 和 changed cells。四个方向分别断言 committed 入口调用一次，admitted candidate、route-owned executor 和已安装 controller 是同一个对象；父动作窗口、后继作业 revision、proof dependencies 和 fixture identity 保持原值。D122 模块 18／18，D121／D130／D131／D132 组合 117／117。

本次没有重跑完整源码正序，因此首次停止记录不回写。该迁移只解除“可以重启发布门禁”的阻塞，不签署 D132-3。

源码逆序、standalone 导出与正逆分片、Java 相邻检查、Gradle overlay 均未运行。Minecraft／Fabric 和 matrix 也没有运行。D132-3 不能签署，smoke 继续禁止。

### 7.1 限定迁移后的发布重跑

首次停止记录没有改写，仍位于 `evidence/motion_navigation/d132-committed-route-admission-v1/d132-3/`。限定迁移后，D132-3 从定向检查和源码正序第 1 项重新开始，不从第 105 项续跑。

正式结果如下：

- 定向检查：15／15；
- 源码正序：221 个模块、2886 项；
- 源码逆序：221 个模块、2886 项；
- fresh standalone：选择 3779 个源码文件，校验 3780 项；原始 D132-3 与本轮 raw 日志均被结构性排除，快照不递归包含自己的运行证据；
- standalone 正序：220 个模块、2862 项；
- standalone 逆序：220 个模块、2862 项；
- 四次完整分片均为零失败、错误、超时、跳过和清理失败；
- Java 相邻检查：源码树 10／10，快照 10／10；
- Gradle `compileJava processResources`：源码树与快照均通过；
- Fabric 和 matrix：未运行。

重跑期间另保留三类非产品失败：源码 current-semantics 链最初遗漏 D132 production record；fresh 快照运行环境最初漏装忽略态 native DLL并误用系统 Python；overlay 临时启动器最初在仓库根目录调用 Gradle。三项均未改变生产行为，修正后分别从源码正序、standalone 正序和 overlay 门禁起点重跑并通过。

D132-3 现为 **RELEASE GATES PASS**，下一道门槛是独立复核。独立复核通过前不授权 Fabric smoke；matrix 继续禁止。

## 8. 证据边界

D132-0—D132-2 完成组件实现。D132-3 首次门禁在源码正序第 104 个模块停止，原始报告和结论保持不变。限定迁移后，源码与同一 fresh standalone 快照的正逆完整分片、Java 相邻和 Gradle overlay 已全部重跑并通过，独立复核也已通过。

## 9. D132-4 Fabric smoke 结果

正式启动前，D132 offline preflight 再次通过：组件 smoke 3／3、矩阵 36／36。运行使用 D128 仓库 JDK 绑定、K=11、D120 固定父证明、D131 预约重验证和 D132 正式 committed 路线入口。

首个有效运行的时间线如下：

- live anchor `T=25`，预约 tick `S=37`；
- D131 固定证明重验证成功，D132 committed 路线接纳成功；
- parent request 16 携带唯一首效窗口 `[37,37]`，并已正式派发；
- movement tick 37 实际采样的是旧中性 request 15；
- 客户端在 tick 38 收到 request 16，并回报 tick 37 `window_pending`、tick 38 `window_missed`；
- request 16 的 application 为 0，终态为 `scheduled_start_missed／remote_window_missed`。

这不是环境、工具或首个 trial 前的夹具失败。正式 proof、committed admission 和 dispatch 已经发生，因此按第 5 节计为产品时序失败。D132 已解决 D131 的接纳阻塞，但当前 `S-1` 到客户端在 `S` 采样前没有留下足够的交付余量。

安全与清理结果：身体始终着地，health 20→20，damage events 为空；source、Session、worker、prewarm 和 Runtime 均关闭，driver source 未释放。后两次 smoke 按止损规则没有运行，matrix 未运行、未授权。有效完成 0／3，产品失败 1，无效 pretrial 0。

## 10. 最终证据边界

D132-0—D132-3 的组件、发布和独立复核结论保持有效。D132-4 只运行了一个有效 Fabric smoke；它证明固定 proof、route-owned committed admission 和正式 parent dispatch 已经连通，但没有证明 exact-window 输入在客户端按时生效。继续需要新决定处理接纳后到客户端采样之间的时间余量，并同时处理 driver source 未释放。不得扩大窗口、临时改变 K、清除 committed 标志或重跑剩余 smoke 来覆盖本次结果。
