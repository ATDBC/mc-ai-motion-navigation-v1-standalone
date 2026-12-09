# D131 验收：预约固定证明重验证

日期：2026-10-23。状态：**PARTIAL／STOPPED；FABRIC SMOKE 产品门槛失败**。

依据：[D131 决定](../decisions/0131-revalidate-scheduled-fixed-proof.md)和[实施计划](../stages/d131-scheduled-fixed-proof-revalidation-plan.md)。

## 1. 冻结基线

- 当前提交基线：`f3135274`；
- D130-0—D130-4 已完成并通过独立复核；
- Fabric smoke 有效结果 0／3，matrix 未运行；
- D130 Fabric run-1：`INVALID_PRETRIAL_RUN/fixture-assembly`，初始 movement tick 缺口已修；
- D130 Fabric run-2：live anchor `T=24`、预约 `S=36`，父动作派发前 `fixture/solve/budget_exhausted`；
- run-2 身体着地、health 20→20、parent 未派发、资源全部释放；
- D120 固定父证明依赖 14 tick 精确命令；当前模板最多表达 6 tick 前置输入；
- 当前预约搜索使用一个候选，不能替代固定证明重放；
- D130 K=11，专用预约上限 20；普通 prepared／revalidation 上限仍为 5。

## 2. 验收表

| 阶段 | 门槛 | 结果 |
|---|---|---|
| D131-0 RED | D120 固定父证明不能由当前模板搜索重建；新入口需求可重复 | 通过：26 条固定命令，前 14 tick 助跑；旧搜索稳定不能替代 |
| D131-1 API | K=0／1／11／20；四方向固定重放；零候选搜索 | 通过：四方向命令逐项不变，`candidates_evaluated=0` |
| D131-1 反例 | 窗口、身份、前奏、入口、依赖和固定命令 mutation 全拒绝 | 通过：含跨 session 正例在内共 9／9；anchor／world session 不一致仍拒绝 |
| D131-2 共享链 | 组件与 Fabric wrapper 调用同一个新入口 | 通过：Fabric 使用预热保留的 D120 proof；计算器使用自己的固定 proof |
| D131-2 矩阵 | 四方向、交付、依赖、账本、收尾全部有界 | 通过：K=11 组件矩阵 19／19；D121／D130 相邻 119／119 |
| D131-3 发布 | 源码与 standalone 正逆全绿；Java／overlay／verify 通过 | 通过：源码各 220 模块／2871 项；standalone 各 219 模块／2847 项；Java 各 10／10；overlay 通过 |
| D131-3 复核 | 独立 reviewer PASS | 通过；授权 smoke 3／3，不授权 matrix |
| D131-4 smoke | 有效 Fabric 3／3，零伤害、身份完整、资源释放 | 失败并停止：正式证明已生成，S-1 接纳以 `committed_main_suffix_execution_not_enabled` 拒绝；有效完成 0／3，产品失败 1 |
| matrix | 只在有效 smoke 3／3 后另行授权 | 禁止 |

## 3. 必须记录的字段

每个组件或 Fabric trial 至少记录：

- source observation sequence 和 movement tick T；
- K、S 和 exact window；
- 旧 proof identity 与新 proof identity；
- 固定命令数量、逐项摘要和 `candidates_evaluated`；
- preparation 的每个 tick、输入、状态和依赖；
- parent request／receipt／application tick；
- successor expected／submitted／admitted／applied identity；
- F-TICK 与 physics 连续性；
- 起止 health、damage events 和 terminal；
- source、driver、Session、worker、Runtime 的关闭结果。

## 4. 失败分类

- 环境、工具和首个 movement trial 前的夹具失败按 D129 保存，不产生产品结论；
- 父请求派发前发现 adapter 没有调用正式 API，属于夹具失败；
- 正式 API 已返回已证明父动作后，窗口、协议、身份或安全失败属于产品结果；
- 不能把 `budget_exhausted` 改名成重验证不支持，也不能用简单场景替换 D120 case 后宣称关闭。

## 5. 证据边界

本轮证据覆盖组件、相邻检查和完整发布门禁。源码树正序／逆序用时 1894.905／1890.128 秒；standalone 正序／逆序用时 1853.876／1856.439 秒。四次分片均无跳过和 cleanup 失败。fresh standalone 导出与 verify 通过；源码树和 standalone 的 Java 相邻检查各 10／10，Gradle overlay 均通过。

发布过程中保留了三项非产品失败：一次误用 `unittest discover`，两次 Gradle 缓存路径绑定错误。完整镜像仓库固定 OpenJDK 21 和正确缓存位置后，正式 standalone 正逆从头运行并全绿。

D131 已运行一次正式 Fabric smoke。三次 pretrial 命令错误在 Minecraft 启动前结束，按 D129 保留且不计 attempt。正式运行取得 `T=26`、`S=38`；预约固定证明成功生成，但正式接纳拒绝 committed main suffix。身体着地、health 20→20，parent 未 dispatch；driver source 未释放。该结果是产品失败，不得改写成无效夹具运行。后续 smoke 与 matrix 均未运行。

`evidence/motion_navigation/d131-scheduled-fixed-proof-v1/d131-1/component-matrix.json` 记录 K=11 的 19 项组件结果，字段 `fabric_ran` 为 `false`。

历史 D130 原始运行和停止结论保持不变。D131 后续结果只能新增证据，不能回写旧结果。

## 6. Fabric smoke 停止结果

正式运行使用 D120 固定父动作和 K=11，没有改用简单场景。D131 新入口已经完成自己的职责：它从 live session 重建固定父证明，保留 26 条命令，候选数为 0。阻塞发生在下一层：proof 保留 `allow_committed_main_suffix=true`，而正式 `RouteAdmitter.admit_verified_motion()` 没有提供持有身体责任的 committed executor，底层门禁因此拒绝接纳。

这条拒绝发生在 proof 建立之后，属于协议与所有权问题。下一步必须先决定：哪一个正式 executor 对 committed main suffix 负责，以及 RouteAdmitter 如何在不绕过依赖、风险、账本和身份检查的前提下调用 committed admission。不得由测试夹具直接调用底层私有入口，也不得把 proof 标志改成 false。

原始证据位于 `evidence/motion_navigation/d131-scheduled-fixed-proof-v1/fabric-smoke-v1/`。有效 smoke 完成 0／3，产品失败 1，matrix 未运行、未授权。
