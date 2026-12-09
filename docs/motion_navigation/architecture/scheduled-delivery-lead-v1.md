# 预约动作交付余量 v1

状态：D133-0—D133-4 已通过；D133-5 PARTIAL／STOPPED。后续 committed suffix 改由 D134 处理。

## 1. 时间模型

预约父动作使用五个值：

| 值 | 含义 |
|---|---|
| T | live source anchor tick |
| K | 已证明的中性前奏长度 |
| S | 唯一首效 tick，`S=T+K+1` |
| L | 经 Windows 与 Fabric 量尺冻结的交付余量 |
| D | 正式接纳并派发的 tick，`D=S-L` |

必须满足 `1 <= L <= min(K, 5)`。窗口始终为 `[S,S]`。

D133 把接纳点从 `S-1` 前移到 D。它没有移动 proof，也没有改变首效 tick。T、全部前奏状态、S 和父命令仍保留在同一份正式证明中。

## 2. 已观察前奏与短开环前奏

前奏分成两段：

- `T+1 ... D`：Python 已经取得真实 observation，输入账本逐拍确认；
- `D+1 ... S-1`：future request pending，客户端继续执行已证明的中性 incumbent，Python 不会收到新 observation。

第二段是有界短开环。接纳时必须把它完整绑定到：

- preparation 中的中性输入和状态；
- 当前 incumbent request 的身份与 lease；
- route、generation、world dependency 和 owner；
- 单拍 `[S,S]` 请求。

lease 到不了 S-1、当前输入不是中性、存在竞争 future request 或 proof 剩余前奏不是中性时，不得派发。

## 3. 接纳与派发顺序

在 D 的同一个控制帧内：

1. 用真实 D anchor 检查已观察前奏；
2. 检查剩余中性前奏和 incumbent lease；
3. 复核 route、依赖、风险、session 和 executor owner；
4. 通过 D132 的 committed RouteAdmitter 接纳；
5. 安装同一个 route-owned executor；
6. 登记 `[S,S]` 的首命令；
7. Runtime 派发 future request。

任何检查失败都发生在步骤 7 之前。不能先发送，再撤回未通过的动作。

## 4. executor 的 scheduled-prestart 阶段

`CommittedExecutionPhase.SCHEDULED_PRESTART` 表示：candidate 已接纳，future request 已登记，但首命令尚未得到真实应用事实。

该阶段：

- executor 保持身体责任；
- 只允许一个首命令 pending；
- 不推进 command index；
- 不把当前身体与 S-1 entry state 比较；
- 不进入 main、fallback 或 witness；
- 不把 `window_pending` 当作应用。

收到 S 的真实首应用后，executor 才转到 `MAIN`，设置真实 start tick 并推进 command index。收到明确零应用拒绝时走第 6 节；其余不确定结果保持责任未解决。

## 5. 监视和风险边界

D 到 S 之间没有新的 Python observation。安全依据来自：

- Minecraft 规则和 1.21 计算器；
- 已证明的中性前奏；
- Java 对 incumbent lease 和 future exact window 的确定性执行；
- 有界 L；
- 已知、稳定、低风险的起点支撑。

因此本路径不能用于动态威胁、未知支撑、流体、活塞、预期伤害或上层已判定的高风险场景。以后若要在短开环期间响应客户端事件，需要另立客户端自治或两阶段协议决定。

## 6. 明确零应用后的释放

客户端明确报告首命令 `window_missed／rejected` 且 application 为 0 时，executor 先检查新的真实 observation：

- session 和身份仍一致；
- 身体着地并低速；
- 状态仍在安全前奏／入口范围；
- health、依赖和风险未变化。

全部成立时，以 `INPUT_LOST` 结束，并沿现有监督者和 `body_handoff` 释放 source。

缺 observation、transport 不健康、回执 ambiguous、命令部分应用或身体不安全时，保持 `UNRESOLVED`。不能为了释放 source 伪造零应用事实。

## 7. 与既有结构的关系

- D130 继续提供 T、K、S 和同一个 trial runner；
- D131 继续重放 D120 固定父证明；
- D132 继续提供正式 committed 接纳和 route-owned executor；
- D122 Java／wire 继续提供 future exact window、pending 和 `window_missed`；
- D099—D101 提供短开环风险原则；
- Session、worker、proof 对象和普通地面控制器保持不变。

父命令在 S 真实应用后，正式 driver 先消费回执和新观察，再从 executor 取得当前 preparation anchor。固定后继使用当前 candidate revision 和原有 prepared worker 接口提交。整个过程不伪造 S-1 anchor，也不新增消息、worker 或 Session 状态。
