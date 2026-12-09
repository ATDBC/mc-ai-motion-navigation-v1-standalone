# D130：预约首个父动作并统一正式试验入口

日期：2026-10-22。状态：**ACCEPTED／IMPLEMENTATION AUTHORIZED**。

依据：[D123 验收](../acceptance/d123-proof-dependency-and-transport-loss.md)、[D129](0129-classify-pretrial-environment-failures.md)和[客户端首效窗口架构](../architecture/client-first-effect-window-and-safe-default-v2.md)。

## 要解决的问题

D123-3 的两次 post-submit 运行都没有测到产品行为。夹具先取得 live anchor，再同步重放父动作、绑定后继并接纳路线，却把父动作窗口固定为 `anchor + 1`。Windows 上仅重放和绑定就要约 67 ms，已经超过一个 50 ms movement tick。run-10 和 run-11 因此都在客户端收到请求前错过窗口。

组件门禁没有发现这个问题。计算器后端只在收到请求时推进 tick，不随经过的时间推进；组件和 Fabric 还使用了不同的 trial 执行类。

公开 standalone 另有一个独立工具缺陷：D129 的完整 manifest 绑定本地 `.log`，导出规则又排除 `.log`，导致公开仓库自己的 D129 validator 无法运行。计算器与 Java 对同一拍的 `default_exhausted`、`window_applied` 顺序也不一致。

## 决定

### 1. 首个父动作使用预约的单拍窗口

从 live source anchor `T` 开始，先证明 K tick 的中性前奏，再证明父动作只在 `S = T + K + 1` 开始。窗口严格为 `[S,S]`，不得扩大成多拍窗口。

预约不是把旧 proof 的 tick 整体改写。正式证明必须同时保存：

- 原始 source anchor；
- T+1 到 S-1 的中性输入、逐 tick 状态、依赖和资源事实；
- S-1 的动作入口状态；
- 从 S 开始的父动作、回退、后继绑定和摘要。

实现优先扩展现有 `VerifiedMotionPreparation`，不新增第二套证明对象。接纳发生在 S-1，只接受输入账本逐 tick 证明前奏已实际应用、当前状态匹配入口、世界依赖未变化的候选。

### 2. K 由新的 Windows 热路径决定

K 不预先固定为 20。先把与 anchor 无关的快照封存、Session／driver／route 构造、worker 启动和用例加载移到 anchor 之前，再在 Windows 上测量“取得 anchor 到父请求完成正式 dispatch”的分布。

候选值按 `ceil(P99 / 50 ms) + 2` 计算，并受计划冻结的上限约束。启动等待时间单独报告。预约只用于第一个试验父动作；连续动作仍在前一动作执行时准备，不得给每个动作增加固定等待。

错过 S 是有类型的 `scheduled_start_missed`。在校准合格且夹具身份完整时，它属于产品时序结果；环境、工具或夹具破坏前提时仍按 D129 保存为无效运行，修复后重试。

### 3. 组件与 Fabric 共用 trial runner

两边共用以下流程：

1. 建立静态夹具与已知地图；
2. 完成 anchor 无关的预热；
3. 取得 live anchor；
4. 生成预约证明并绑定后继；
5. 在 S-1 接纳，在 S 派发父动作；
6. 在父动作执行期间准备后继；
7. 汇总 request、receipt、F-TICK、physics、健康和 owner 证据。

只允许 backend、服务器建图和传送适配器不同。组件后端增加可注入单调时钟；在下一次交互前按经过的 50 ms 区间推进空闲 tick。单元测试使用手动时钟，不依赖真实机器速度。Windows 另做真实墙钟性能测量。

旧结构在 anchor 后注入 380 ms／1.4 s 时必须稳定得到 `window_missed`。新结构将原有 anchor 无关工作移到 anchor 前；若在 anchor 后另注入超过预约额度的延迟，必须得到 `scheduled_start_missed`，不能冒充通过。

### 4. 先修工具，再判断产品

- 为 D129 生成公开分类 manifest。它只绑定分类所需的 raw 文件，并绑定完整本地 manifest 的哈希。原完整 manifest 和日志不改写。
- 主项目可额外验证完整 manifest；standalone 必须能仅凭公开分类 manifest 重算结论。
- 计算器客户端先报告已耗尽的安全默认，再激活同拍 pending，与 Java `ClientTimingSchedule.prepare()` 保持一致。

这两项属于工具和模型问题。修复后必须重跑对应检查，不能把原失败算作产品失败。

## 不做的事

- 不实现 proof retime 或相对时间证书；
- 不扩大首效窗口；
- 不修改 Java／wire；
- 不新增 Session 状态、worker 管线或动作类型；
- 不在组件门禁通过前运行新的 Fabric；
- 不把 K=20 或 Linux 毫秒数写成正式门槛。

## 通过条件

- 公开 standalone 能运行 D129 validator；缺少或篡改任一公开分类证据时失败；
- 计算器和 Java 的默认耗尽／pending 生效顺序一致；
- 预约 proof 保留原始 anchor，漏掉任一前奏 tick、输入、依赖或状态变化时拒绝；
- 组件与 Fabric 调用同一个 trial runner；
- 手动时钟能让旧结构稳定复现 run-10／run-11 的窗口错过；
- 四方向 timely、remote reject、local not dispatched 和超预约延迟都有唯一身份和有界终态；
- 完成上述门禁并通过独立复核后，才允许新的 Fabric smoke。matrix 仍要求有效 smoke 3／3。
