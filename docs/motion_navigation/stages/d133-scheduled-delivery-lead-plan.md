# D133 实施计划：预约动作交付余量与明确拒绝收尾

日期：2026-10-23。状态：**D133-0—D133-4 PASS；D133-5 PARTIAL／STOPPED**。

依据：[D133 决定](../decisions/0133-dispatch-scheduled-motion-with-proven-lead.md)、[D133 架构](../architecture/scheduled-delivery-lead-v1.md)和[D133 验收](../acceptance/d133-scheduled-delivery-lead.md)。

> 实施时使用子 agent 逐项完成并独立复核。每个任务先写 RED，再做最小实现；任何清单外产品失败都停止扩大范围。

## 范围

本阶段只处理两件事：

1. 在 `D=S-L` 提前完成 scheduled committed admission 和 future request 派发；
2. 首命令明确零应用拒绝且身体仍安全时，有界结束并释放 driver source。

不改 Java、wire、proof 类型、worker、Session 状态、普通地面控制器或单拍窗口。

## 重点复核

- future request pending 时 Python 没有新 observation，不能暗中按闭环实现；
- lease 身份或覆盖范围不足时必须在 dispatch 前拒绝；
- executor 不能在 D 提前进入 MAIN 或比较 S-1 entry；
- 明确零应用与 ambiguous／transport loss／部分应用必须保持不同结论；
- L 的量尺不能混入不同机器状态、无身份 trace 或单个 D132 样本。

## D133-0：量尺和旧结构 RED

**修改／新增：**

- 新增 D133 只读量尺脚本和测试；
- 新增 `tests/motion_nav/test_d133_scheduled_delivery_lead.py`；
- 证据写入 `evidence/motion_navigation/d133-scheduled-delivery-lead-v1/d133-0/`。

步骤：

- [x] 从 6 份 Windows／Fabric 原始流提取 276 个身份完整、零 dropped event 的请求。
- [x] 用手动时钟注入 0、49、50、65、99、100 ms。
- [x] 冻结旧 `S-1`：0／49 ms 可应用，50／65／99／100 ms 稳定 `window_missed`。
- [x] 按冻结公式得到 `L=4`，满足 `L<=5`、`L<=K=11`。
- [x] 记录 P99、样本身份、源文件哈希和排除原因。

通过：样本量足够，量尺可重复，L 不超过 5。否则停止，不进入代码实现。

## D133-1：提前接纳与 scheduled-prestart

**预计修改：**

- `mc2p/motion_nav/motion_candidate.py`；
- `mc2p/motion_nav/motion_coordination.py`；
- `mc2p/motion_nav/route_admission.py`；
- `mc2p/motion_nav/action_route_executor.py`；
- `scripts/d130_scheduled_trial.py`；
- D133 定向测试。

步骤：

- [x] 写 RED：旧结构在 50／65／99／100 ms 下错过 S。
- [x] 为 scheduled committed admission 增加显式 lead 参数；普通接纳规则不变。
- [x] 在 D 检查 T+1..D 的 ledger、D+1..S-1 的中性 proof 与 incumbent lease。
- [x] 增加 `CommittedExecutionPhase.SCHEDULED_PRESTART`。
- [x] 让 executor 在 D 登记首命令 `[S,S]`，只在真实首应用后进入 MAIN。
- [x] 复核 full successor preparation 的迁移边界：不能在 D 伪造 S-1 anchor；父请求真实应用后，使用真实回执、观察、当前 candidate revision 和既有 prepared 接口在父动作期间准备后继。
- [x] 运行 0／49／50／65／99／100 ms、lead 上限和四方向父应用检查。

必须拒绝：漏 ledger tick、非中性剩余前奏、lease 到期早于 S-1、竞争 future request、dependency/history/risk/owner 变化、deadline 不足、L 超限、非单拍窗口。

## D133-2：明确零应用后的有界释放

**预计修改：**

- `mc2p/motion_nav/motion_candidate.py`；
- `mc2p/motion_nav/action_route_executor.py`；
- `mc2p/runtime/player_runtime_v1.py` 或现有正式 not-applied 上报边界；
- D133 生命周期测试。

步骤：

- [x] 用 D132 raw 时间线建立首命令 `window_missed`、application=0、driver source 不释放的 RED。
- [x] 只对正式 ledger 的明确 `REJECTED`、零应用结果进入安全入口复核。
- [x] 身体着地、低速、状态匹配、health 和依赖不变时结束为 `INPUT_LOST`。
- [x] 复用现有 stop／handoff；四方向外层 trial 均在 Runtime close 前释放 driver source。
- [x] `AMBIGUOUS` mutation 保持 `BODY_RESPONSIBILITY_UNRESOLVED`；其余 transport／部分应用反例留给 D133-3 正式矩阵。

通过：明确零应用安全场景在 Runtime close 前释放 source；所有不确定场景继续报告 `BODY_RESPONSIBILITY_UNRESOLVED`。

## D133-3：组件矩阵和 Windows 性能

组件矩阵至少覆盖：

- 四方向 timely；
- L-1、L、L+1；
- 0／49／50／65／99／100 ms；
- dispatch 前各类拒绝；
- exact S 应用、remote missed、明确拒绝、ambiguous 和 transport loss；
- cancel／目标变化在 D 前；
- source、executor、Session、worker 和 Runtime 生命周期。

Windows 记录 admission→dispatch 的 P50／P95／P99／最大值。正式值必须符合 D133-0 冻结的 L；不能用提高 L 修性能退步。

- [x] 100 个 Windows 正式热路径样本：P50／P95／P99／最大值为 1.5244／1.5635／1.6000／1.7572 ms。
- [x] 冻结公式的最低结果为 2 tick；继续保留 `L=4`，不降低也不提高。
- [x] 四方向父请求在 S 应用，后继由真实首应用后的回执和观察提交，全部 completed。
- [x] request／receipt／candidate revision／owner 连续；后继不交付时安全有界失败。

## D133-4：发布门禁和独立复核

执行：

- 受影响与相邻检查；
- Windows 源码树正序、逆序完整分片；
- fresh、非递归 standalone 导出、校验和正序、逆序完整分片；
- Java 相邻检查和 Gradle overlay；
- production／harness 语义哈希、manifest、公开完整性、JSON、Python 编译和行尾检查。

环境、工具和旧合同失败保留后修正重跑。产品行为失败停止。独立 reviewer 通过后，只授权 smoke 3／3。

发布门禁已经完成：Windows 源码树正逆各 223 个模块／2904 项；同一个 fresh、非递归 standalone 快照正逆各 222 个模块／2880 项。四次完整分片的失败、错误、超时、启动错误、跳过和清理失败均为 0。源码树与快照的 Java 相邻检查各 10／10，Gradle overlay 两侧均 `BUILD SUCCESSFUL`。没有运行 Fabric 或 matrix，也没有提前授权 smoke；下一道门槛仍是独立复核。

## D133-5：Fabric smoke

继续使用 D120 固定父动作、D131 重验证、D132 committed RouteAdmitter 和 D133 冻结的 L。

每次有效 smoke 必须证明：

- D 时正式接纳并派发；
- request 在 S 前到达并保持 pending；
- 客户端只在 S 首次应用父动作；
- executor 从 `SCHEDULED_PRESTART` 转到 MAIN；
- committed suffix、fallback／witness 和后继身份连续；
- health 不下降，damage events 为空；
- driver source、Session、worker、prewarm 和 Runtime 全部释放。

环境、工具或首 trial 前夹具失败按 D129 修复重试。任一有效产品失败立即停止。只有有效 smoke 3／3 后，才能另行授权 matrix；本计划不自动运行 matrix。

执行结果：独立复核通过后启动正式 smoke。正式入口先暴露两项首 trial 前问题：wrapper 未显式传入冻结的 `L=4`，以及 Fabric adapter 读取计算器专用的 `realtime` 字段。两项都保留原始失败，写 RED 后做最小修复，并重跑正式 offline preflight；最终为组件 3／3、36／36，Java／overlay 通过。

首个有效 smoke 取得 `T=26`、`S=38`、`D=34`。父 request 14 在 D 到达并保持 pending，在 S 唯一首应用；executor 从 `SCHEDULED_PRESTART` 进入 MAIN。下一条 committed request 15 的窗口是 `[39,39]`，但 tick 39 只记录 pending，客户端实际执行 request 14 的 `lease_exhausted` 中性输入；tick 40 记录 `window_missed`。Session 随后进入 `committed_input_rejected`，80 帧内没有到达终态，driver source 未释放。身体着地，health 20→20，damage events 为空。

该失败发生在 fixed proof、重验证、committed admission 和首应用之后，属于有效产品失败。按本计划停止后续 smoke；有效完成 0／3、产品失败 1，matrix 未获授权且没有运行。继续需要新决定解决 committed suffix 的提前交付和拒绝后的有界退场，不能扩大 `[S,S]`、提高 L 或把后续命令改成无窗口输入。

## 止损

- 量尺要求 L>5；
- 需要扩大 `[S,S]`、增加 K 或修改 Java／wire；
- 需要新 Session 状态、proof 类型或 worker 管线；
- remaining lease 无法被正式身份和 tick 范围证明；
- future pending 期间仍要求 Python 取得逐 tick observation；
- 明确零应用释放必须放宽到 ambiguous、transport loss 或部分应用；
- 两轮限定修正后仍有清单外产品失败。
