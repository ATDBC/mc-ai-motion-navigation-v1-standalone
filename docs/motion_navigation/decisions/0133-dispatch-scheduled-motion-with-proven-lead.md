# D133：用已证明的交付余量提前派发预约动作

日期：2026-10-23。状态：**D133-0—D133-4 PASS；D133-5 PARTIAL／STOPPED**。

依据：[D132 验收](../acceptance/d132-committed-route-admission.md)、[D099](0099-adopt-game-first-risk-graded-short-open-loop-control.md)、[D101](0101-clarify-short-open-loop-timing-and-lifecycle.md)和[客户端首效窗口架构](../architecture/client-first-effect-window-and-safe-default-v2.md)。

## 要解决的问题

D132 的第一个有效 Fabric smoke 已通过固定证明重验证和 committed 路线接纳，也成功派发父请求。请求仍然错过了单拍窗口。

时间线为：

| 事件 | 时间 |
|---|---:|
| controller 收到 tick 36 的 observation | `202038258.0477 ms` |
| 完成接纳并派发 request 16 | `202038323.7729 ms` |
| 客户端在 tick 37 采样旧 request 15 | `202038305.4759 ms` |
| 客户端收到 request 16 | `202038357.1863 ms` |
| tick 38 判定 `[37,37]` 已错过 | `202038363.5349 ms` |

controller 从观察到派发用了约 65.73 ms。客户端又在派发后约 33.41 ms 收到请求。该次运行的 25 个请求中，派发到客户端收到的中位数为 45.56 ms，最大值为 50.85 ms。现有结构等到 `S-1` 才接纳，然后要求请求在 S 生效，时间上无法稳定完成。

增加 K 不能解决这个问题。S 向后移动时，接纳点也跟着移动到新的 `S-1`，交付余量始终只有一拍。

Java v2 已能提前接收未来的精确窗口。future request 会保持 pending，S 之前继续执行 incumbent。缺口在 Python：正式接纳只能接受 `anchor+1`，executor 也没有“已接纳、等待预约起点”的局部阶段。

## 决定

### 1. 授权一个有界的中性短开环前奏

设：

- T：live source anchor；
- K：D130 已证明的中性前奏长度；
- `S=T+K+1`：父动作唯一首效 tick；
- L：交付余量；
- `D=S-L`：正式接纳和派发 tick。

系统在 D 完成 scheduled committed admission，并在同一控制帧派发窗口仍为 `[S,S]` 的请求。D 到 S 之间，客户端继续执行已经证明的中性 incumbent。

future request pending 期间，一问一答 transport 不会返回新的观察。因此这段时间是有界短开环。它只允许用于当前已知地图、稳定支撑、无已登记外力或动态威胁的首动作启动。高风险场景由上层换路、等待或先处理威胁，不能自动采用本路径。

本决定不采用“两阶段预排后在 S-1 再确认”的方案。那需要新的客户端条件激活协议，超出当前范围。

### 2. L 由证据计算，固定上限为 5 tick

D133-0 先冻结三类 Windows 数据：

- 有效历史 Fabric trace 的 controller 收到观察到请求派发；
- 同一请求从 Python 派发到 Java 客户端收到；
- 手动时钟组件中 0、49、50、65、99、100 ms 的延迟扫描。

至少使用 100 个身份完整的历史请求。历史样本不足时，D133-0 停止，不用单个 smoke 推导正式值。

计算：

```text
required_ms = max(
    P99(历史 observation → client receive),
    P99(Windows admission → dispatch) + P99(历史 dispatch → client receive),
)
L = ceil(required_ms / 50 ms) + 1
```

正式上限为 5 tick。L 还必须满足 `1 <= L <= K`。若计算结果超过 5，或校准不合格，本阶段停止；不能提高上限、扩大窗口或只取更好看的样本。

这个上限对应 D099 的短开环范围。它不是所有设备永久使用的常量。设备或运行环境变化时，需用同一量尺重新校准。

### 3. D 时刻的正式接纳条件

接纳继续复用 D132 的显式 committed 入口。新增的 scheduled lead 检查必须同时证明：

- T+1 到 D 的前奏已由输入账本逐 tick 确认；
- D 的真实状态匹配 `VerifiedMotionPreparation` 中同 tick 的状态；
- D+1 到 S-1 的 proof 输入全部为中性 movement、固定 look、无 operation；
- 当前客户端 incumbent 也是同一中性输入，lease 覆盖到 S-1；
- 没有另一个 future request 或 owner 竞争这些 tick；
- route、goal、generation、candidate revision、session 和 executor owner 未变化；
- dependency history 完整，相关地形和物理事实未变化；
- risk、health、absorption 和 damage budget 未变化；
- 请求 deadline 覆盖派发、等待和 S 的首效窗口。

任一条件不满足时，在网络派发前有类型地拒绝。不得先发请求，再等待 S-1 的检查结果。

### 4. executor 增加局部 scheduled-prestart 阶段

`VerifiedMotionExecutor` 增加一个 committed 局部阶段 `SCHEDULED_PRESTART`。它不是新的 Session 状态。

在 D：

1. executor 接受 D132 已接纳的同一 candidate；
2. 它登记首命令的未来 `[S,S]` 窗口；
3. Runtime 派发一次 future request；
4. executor 保持身体责任，但不把 D 的身体与 S-1 的入口状态比较。

客户端回执确认首命令在 S 应用后，executor 才进入 `MAIN`，并从真实 application tick 锚定后续命令。`window_pending` 不是应用事实，不能启动 main。窗口错过、明确拒绝或应用内容不符时，进入已有输入失联处理。

### 5. 后继准备不占用派发热路径

父证明仍保留 D120 的 fixed successor feasibility binding。D 前完成固定证明重验证、binding、route 和 executor 准备。

完整后继作业在父请求真实应用后，使用真实回执、真实观察和当前 candidate revision，于父动作执行期间通过既有 prepared 路径完成。它不能放回 D 的接纳与派发热路径，也不能因为后继未准备好而延迟 `[S,S]`。后继没有及时交付时，继续使用父证明已有的安全 fallback。

### 6. 明确未应用时可以有界释放 source

D132 还暴露了独立的收尾缺口。首命令已经被客户端明确判为 `window_missed／rejected`，application 为 0，身体仍在安全入口，但 executor 进入 `UNRESOLVED`，driver source 无法释放。

只在以下条件全部成立时，允许把该次 committed 执行结束为 `INPUT_LOST`：

- 被拒绝的是首命令；
- 客户端给出身份完整的 `window_missed` 或等价明确拒绝；
- application 数量为 0，没有 `APPLIED_OUTSIDE_WINDOW`；
- transport 通道仍健康，没有 ambiguous、丢样本或交付未知；
- 新观察证明身体着地、低速；
- 身体仍匹配 proof 的安全前奏／入口范围；
- health 未下降，相关依赖未变化。

满足后，executor 通过现有 `body_handoff` 正常释放，driver source 必须在 Runtime close 前消失。该规则不能用于通道失联、回执不明、动作部分应用或身体已经离开安全范围的情况。

## 不做的事

- 不扩大 `[S,S]`；
- 不临时增加 K 或 L 上限；
- 不修改 Java、wire、proof 类型、worker 管线或 Session 状态；
- 不增加通用客户端排程器或两阶段条件激活协议；
- 不把普通地面改成这条严格动作链；
- 不在 D 后假装仍有逐 tick Python 观察；
- 不对 ambiguous、transport loss 或部分应用放宽身体责任；
- 不在发布门禁和独立复核通过前运行 Fabric；
- 不在有效 smoke 3／3 前运行 matrix。

## 通过条件

- 旧 `S-1` 结构在登记延迟下稳定得到 `window_missed`；
- 冻结的 L 能让 future request 在 S 早到 pending，并恰好在 S 应用；
- 窗口始终为 `[S,S]`；
- 漏 ledger tick、非中性剩余前奏、lease 不足、dependency 或 owner 变化全部在 dispatch 前拒绝；
- `SCHEDULED_PRESTART` 不提前启动 main，不在 D 比较 S-1 入口；
- 首应用回执在 S 锚定 main，后续命令连续；
- lead 超预算时有类型地在派发前失败；
- 明确零应用拒绝且身体安全时，以 `INPUT_LOST` 有界释放 source；
- ambiguous、transport loss、部分应用或身体不安全时仍保持责任未解决；
- 发布门禁和独立复核通过后，才允许 Fabric smoke 3／3；
- matrix 只在有效 smoke 3／3 后另行授权。
