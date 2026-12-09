# D133 验收：预约动作交付余量与明确拒绝收尾

日期：2026-10-23。状态：**D133-0—D133-4 PASS；D133-5 PARTIAL／STOPPED**。

依据：[D133 决定](../decisions/0133-dispatch-scheduled-motion-with-proven-lead.md)和[D133 实施计划](../stages/d133-scheduled-delivery-lead-plan.md)。

## 1. 冻结基线

- 当前基线提交：`6cbff16a`；
- D132-0—D132-3 已通过组件、发布门禁和独立复核；
- D132 offline preflight：组件 smoke 3／3、矩阵 36／36；
- 首个有效 Fabric smoke：T=25、S=37；
- D120 fixed proof、D131 revalidation、D132 committed admission 和 request 16 dispatch 均成功；
- tick 37 采样旧 request 15，tick 38 才收到 request 16；
- request 16 为 `window_missed`，application=0；
- 身体着地，health 20→20，damage events 为空；
- driver source 未释放；
- 有效完成 0／3，产品失败 1；后续 smoke 和 matrix 未运行。

## 2. 验收表

| 阶段 | 门槛 | 结果 |
|---|---|---|
| D133-0 样本 | 至少 100 个身份完整请求；量尺可重复 | 276 个，通过 |
| D133-0 lead | 按冻结公式计算；`1<=L<=min(K,5)` | `L=4`，通过 |
| D133-0 旧结构 | 登记延迟下稳定 `window_missed` | 50／65／99／100 ms 通过 RED |
| D133-1 提前接纳 | D 时通过正式门禁并派发 `[S,S]` | 四方向 exact S 应用，通过 |
| D133-1 短开环 | 剩余前奏与 incumbent lease 完整绑定 | 通过；缺 lease mutation 拒绝 |
| D133-1 executor | `SCHEDULED_PRESTART` 只在真实首应用后进入 MAIN | 通过 |
| D133-1 反例 | ledger／lease 变化 dispatch 前拒绝 | 通过；其余进入 D133-3 |
| D133-2 明确拒绝 | 零应用且身体安全时 `INPUT_LOST` | 组件通过 |
| D133-2 不确定结果 | ambiguous、transport loss、部分应用继续 unresolved | 既有合同不放宽 |
| D133-3 组件 | 四方向正式后继链和安全 fallback | 4／4 completed；fallback 有界安全失败 |
| D133-4 发布 | 源码／快照正逆、Java、overlay、verify 全绿 | 通过；源码各 223／2904，快照各 222／2880 |
| D133-4 复核 | 独立 reviewer PASS | 通过 |
| D133-5 smoke | 有效 Fabric 3／3，零伤害、身份和释放完整 | 0／3；首个有效运行命中产品失败并停止 |
| matrix | 只在有效 smoke 3／3 后另行授权 | 禁止 |

## 3. 量尺证据

D133-0 至少记录：

- 来源 trace、提交和运行身份；
- observation、dispatch、client receive 和 application 的单调时间；
- controller→dispatch、dispatch→receive、controller→receive 的 P50／P95／P99／最大值；
- 手动时钟注入值与实际 movement tick；
- 机器状态校准和排除样本理由；
- 公式输入、计算出的 L 和 5 tick 上限结论。

不同机器、缺身份、被截断或含 dropped samples 的 trace 不进入正式 L。

## 4. 组件证据

每个场景至少记录：

- T、K、S、L、D；
- 已观察前奏 ledger 覆盖范围；
- 剩余中性前奏和 incumbent lease 身份；
- route、goal、generation、revision、dependency、risk 和 owner；
- committed admission 和 executor identity；
- request dispatch、window pending、application 或 missed；
- executor phase；
- terminal reason；
- source、driver、Session、worker 和 Runtime 的关闭结果。

底层 helper 通过不能替代共享 trial runner 和外层汇总结果。

## 5. Fabric 证据

每个有效 smoke 至少保存：

- request／receipt／F-TICK／physics／health 原始流；
- observation→dispatch→client receive→application 的时间线；
- D 到 S 的 incumbent 身份和实际采样；
- S 的唯一首应用；
- committed main／suffix／fallback／witness phase；
- 后继 expected／submitted／admitted／applied identity；
- 起止 health、damage events；
- source、driver、Session、worker、prewarm 和 Runtime 释放。

## 6. 失败分类

- 环境、工具和首 trial 前夹具失败按 D129 保存，不产生产品结论；
- dispatch 前门禁拒绝属于有类型的安全失败，不得写成完成；
- proof、接纳和 dispatch 成功后的 missed／协议／身份／安全／释放失败属于产品失败；
- future pending 期间没有 observation 是本决定接受的有界短开环，不得伪造中间观察；
- ambiguous、transport loss 和部分应用不能按明确零应用释放；
- 历史 D132 产品失败保持原样，不回写为 D133 通过。

## 7. 当前结论

D133-0 从 6 份原始流取得 276 个身份完整请求。`dispatch→receive` P99 为 `47.7939 ms`，`observation→receive` P99 为 `49.2939 ms`。确定性 admission 边界按 `100 ms` 计，公式得到 `required_ms=147.7939`、`L=4`。该 admission 值是冻结的保守边界输入。D133-3 已用 100 个 Windows 正式热路径样本补上实测，结果见下文。

D133-1 已在共享 runner 和正式 Runtime／driver／Session／route executor 链上，于 `D=S-4` 完成 scheduled committed admission，派发仍为 `[S,S]` 的请求。四个方向都在 S 首次应用父命令，身体安全，资源关闭完整。提前派发路径没有伪造 S-1 observation。父请求真实应用后，driver 先消费正式回执和观察，再用当前 candidate revision 通过既有 prepared API 提交后继。四方向的后继均及时应用并完成，request、receipt 和 owner 连续。后继不交付的负例安全有界结束。

D133-2 的组件检查证明：首命令明确 `REJECTED`、application=0、身体仍匹配安全入口时，executor 进入 `INPUT_LOST` 并放下 committed 责任；`AMBIGUOUS` 继续保持 unresolved。

D133-3 在 Windows 运行 100 个正式 admission→dispatch 热路径样本，P50／P95／P99／最大值为 1.5244／1.5635／1.6000／1.7572 ms。和历史 dispatch→receive P99 47.7939 ms 合并后，公式最低结果为 2 tick；项目继续采用已冻结的 `L=4`，不降低也不提高。四方向完整组件链均为 completed，安全 fallback 负例保持有界失败。

D133-4 发布门禁已经通过。Windows 源码树正序和逆序各运行 223 个模块、2904 项；同一个 fresh、非递归 standalone 快照正序和逆序各运行 222 个模块、2880 项。四次完整分片均为零失败、错误、超时、启动错误、跳过和清理失败。源码树与快照的 Java 相邻检查各 10／10，Gradle overlay 两侧均 `BUILD SUCCESSFUL`。最终公开快照、语义哈希、manifest 和公开完整性检查也已通过。

独立复核已通过。D133-5 随后按授权运行，结果见下一节。D133 当前状态为 `PARTIAL／STOPPED`；matrix 继续禁止。

## 8. D133-5 Fabric smoke

正式入口在启动 Fabric 前发现 wrapper 仍使用默认 `L=1`。该问题不属于产品动作失败，但会让组件量尺和 Fabric 入口不一致。修复只增加冻结常量 `L=4` 并在正式 wrapper 显式传入。第一次启动又在首个 movement trial 前发现 Fabric adapter 读取计算器专用的 `realtime` 字段。修复只在正式 driver tick 前记录 Fabric dispatch 时刻；计算器路径继续使用原有 `before_step`。两次失败均按 D129 保存，不消耗有效 attempt。修复后的相邻检查 50／50，第二次正式 offline preflight 为组件 3／3、36／36，Java／overlay 通过。

首个有效 smoke 的时间线如下：

- live anchor `T=26`，预约 tick `S=38`，冻结 `L=4`，因此 `D=34`；
- parent request 14 在 tick 34 记录 `window_pending`，tick 38 唯一 `window_applied`；
- observation 14 的原因是 `committed_scheduled_prestart`，observation 15 转为 `committed_main`；
- 下一条 committed request 15 要求 `[39,39]`；tick 39 只记录 pending，实际输入是 request 14 的 `lease_exhausted` 中性输入；
- tick 40 记录 request 15 `window_missed`，正式链随后报告 `committed_input_rejected`；
- 80 个后续控制帧均为中性输入，任务未到终态，driver source 在 close 前没有释放；
- 身体最终着地，health 20→20，damage events 为空。

因此 D133 只解决了首命令的提前派发，没有为 committed suffix 提供同等的交付余量。产品失败发生在 D120 fixed proof、D131 revalidation、D132 committed admission、D133 提前派发和首应用全部成功之后，不能归为夹具问题。后续 smoke 按门槛停止：有效完成 0／3、产品失败 1；matrix 没有运行，也没有授权。

原始 request／receipt、F-TICK、physics、health、owner 决策、cleanup、启动身份和逐文件 manifest 位于 `evidence/motion_navigation/d133-scheduled-delivery-lead-v1/fabric-smoke-v1/`。继续需要新决定同时处理两件事：在 S 前让后续 committed 命令具备可证明的交付余量；后续命令明确拒绝时，让任务和 driver source 有界退场。
