# D137-R 发布门禁修复计划

状态：**候选方案保留，实施已撤回。** 2026-10-24 的未提交实现已经丢弃，生产代码恢复到 `ab3424fd`。后续不得直接续写该实现；必须把 UNKNOWN 责任封存和明确失败后的 fallback 释放拆成两个独立时间盒，分别重新做 RED 和评审。

> 实施时先写 RED，再改生产代码。Windows 是正式平台。每次只跑受影响检查；确认局部闭环后，再继续尚未完成的发布门禁。

## 1. 要解决什么问题

D137 的专用重锚和一拍 release witness 已经解决了 `1.186e-6` 终端位置尾差，但完整 source-forward 暴露了两条未闭合的边界。

第一条是输入责任未知。执行器知道“此刻不能发送新输入”，后续代码却把这件事包装成中性 `RETAIN`。Session 最终尝试创建一个既没有 movement、也没有 look 或 operation 的 `ActionIntentV1`，因此触发合同异常。

第二条是输入责任明确，但主输入已经被拒绝、过期或落在窗口外。客户端已经完整执行过已证明的潜行 fallback，身体也在下一拍真实观察中安全着地。当前代码仍会一直停在 `STOPPING`，没有重新进入 D137 的安全释放流程。

本轮还要迁移旧夹具、当前语义哈希和结构量尺。历史失败和历史哈希保持原样。

只读归因见：

- `evidence/motion_navigation/d137-terminal-release-reanchor-v1/release-gates/source-forward-attribution.md`
- `evidence/motion_navigation/d137-terminal-release-reanchor-v1/release-gates/source-forward-attribution.json`

## 2. 本轮不做什么

本轮不增加 Runtime 的 retain-only 模式，不增加 observation-only poll，不修改 wire 或 Java，不增加 Session 状态，也不扩大共用状态误差。

现有 Fabric backend 是严格的 action→observation 请求响应。没有动作请求就没有新观察。因此“保留 source，但不向 backend 发请求，并继续等待新观察”在当前协议下会永久冻结，不能作为修法。

本轮也不把 `UNKNOWN` 当成安全。输入责任在某一公共帧首次成为 `UNKNOWN` 时，该帧就必须产出有类型的 application unresolved。不得再增加等待 tick，也不得先发送一帧 neutral 或 hold。

## 3. 修复后的通用语义

### 3.1 输入责任未知

这里的“公共帧”指 driver 调用 Session 并取得 `NavigationSessionProposal` 的那一次 prepare；它早于 source 取消、intent 仲裁和 Runtime action→observation。

输入责任第一次在正式公共链中成为 `UNKNOWN` 时，当前帧立即执行以下步骤：

1. `VerifiedMotionExecutor` 产生有类型的“输入责任未决”事实。事实至少包含观察 tick、未决 control sequence 和 `InputApplicationStatus`。
2. `ActionRouteExecutor` 和 `ExecutionSupervisor` 只转交这项事实，不把它改成中性 movement。
3. `NavigationSessionProposal` 可以携带“没有 control frame，但身体责任未决”的有类型结果。Session 不创建 `ActionIntentV1`。
4. `RuntimeNavigationDriver` 在 prepare 阶段消费该结果。消费发生在 cancel source、创建 intent 和调用 `Runtime.control_frame()` 之前。它复用现有 `BodyResponsibilityUnresolvedV1` 证据边界，保存：
   - 当前 owner 和 source episode；
   - 输入账本快照；
   - 当前路线身份；
   - 已承担的 proof responsibility；
   - 这次输入责任未决的 typed 原因。
5. driver 进入不可逆 `UNRESOLVED`，停止提交新动作，并关闭不再需要的本地资源。它不取消原 owner，也不清空账本或 proof 责任。

从发现 `UNKNOWN` 到进入 driver `UNRESOLVED`，新增控制帧数必须为 `0`。这条路径与 transport timeout／channel loss 共用“保留责任快照后停止”的 driver 边界，但来源不同：transport 仍由 `TransportLifecycleFactV1` 触发，健康链中的输入责任未决由新的 typed application fact 触发。两者不能靠 reason 字符串区分。

`BodyResponsibilityUnresolvedV1` 保留现有 `transport_fact` 字段，再新增 `application_fact`。两者必须恰好一个非空：

- transport timeout／channel loss：`transport_fact` 有值，`application_fact` 为空；
- 健康链输入责任未知：`transport_fact` 为空，`application_fact` 有值。

字段顺序和默认值要兼容现有 D127 与脚本消费者。现有只处理 transport 的调用方不需要改写取值方式；公共构造器用 `__post_init__` 拒绝“两者都空”和“两者都有值”。

该路径不会在健康 Runtime 中等待，也不会要求 Runtime 提供不存在的只读 poll。

### 3.2 输入责任明确，但原证明失败

`REJECTED`、`EXPIRED` 和 `APPLIED_OUTSIDE_WINDOW` 都不是 D137 成功条件。它们只说明输入责任已经明确。

状态名称本身不授权 release。执行器必须先证明失败请求和 fallback 的实际输入身份。

对 `REJECTED` 和 `EXPIRED`：

1. 失败请求的 application 数必须为 `0`；
2. fallback 必须绑定原 incumbent parent sequence；
3. `default_samples` 必须覆盖 proof 要求的全部潜行拍；
4. `default_resolved` 必须明确完成，不能用帧数或终态原因代替。

对 `APPLIED_OUTSIDE_WINDOW`：

1. 必须绑定晚到请求的 control sequence、实际 application tick 和实际输入；
2. 其后的 fallback 必须绑定同一个 incumbent parent sequence；
3. 晚到输入与 fallback 的全部 application 要按 movement tick 排序并纳入重锚；
4. 不能只验证 fallback，而忽略窗口外实际生效的输入。

两类路径还必须同时满足：

1. 已绑定的 `SNEAK_EDGE_STABLE` fallback proof 仍是当前 proof；
2. 输入账本证明 fallback 的每一拍都有完整 application，control sequence、movement tick 和输入内容都与 proof 一致；
3. 没有遗漏、重复、部分应用、未知归属或丢弃记录；
4. terminal observation 的 movement tick 晚于所有已纳入的 application tick；
5. 从失败请求到 terminal observation 之间没有任何未归属输入；
6. terminal observation 仍满足着地、潜行、稳定身体、支撑、世界依赖、health、absorption 和 damage latch 条件。

满足这些条件后，以真实终端观察重新锚定，生成一拍中性 release witness。只有 witness 在窗口内完整 `APPLIED`，且下一拍真实观察仍安全，才可以释放 owner。

缺少任何事实时都不得释放：

- 输入责任成为未知时，立即走 3.1 的 typed unresolved 路径；
- 输入责任明确，但 fallback proof 或 application 不完整时，继续提交已经证明的显式 `sneak=true` 保持，并使用现有恢复期限；
- 恢复期限耗尽时，进入 typed unresolved，不能无限停在 `STOPPING`。

这里不放宽 `verified_start_state_matches()`，也不把“客户端大概执行过潜行”当成证据。

## 4. 公共接口改动边界

实现只允许在现有 owner 之间传递 typed 事实：

| Owner | 允许的改动 | 禁止的改动 |
|---|---|---|
| `VerifiedMotionExecutor` | 输出输入责任未决事实；识别完整 fallback application；复用 D137 reanchor／witness | 新动作特判、全局 epsilon、无界等待 |
| `ActionRouteExecutor` | 把 typed 事实放进 `ActionRouteDecision` | 用 reason 字符串决定流程 |
| `ExecutionSupervisor` | 保留 owner，并转交 typed 事实 | 把“没有可提交输入”改成中性 `RETAIN` |
| `NavigationSession` | 把 typed 事实放进 `NavigationSessionProposal`，不构造空 intent | 新状态、等待、重试、动作分支 |
| `RuntimeNavigationDriver` | 复用现有 unresolved snapshot 和资源封存入口 | Runtime retain-only、后台 poll、伪造 RuntimeStepResult |

`BodyResponsibilityUnresolvedV1` 保留 `transport_fact`，新增 `application_fact`，并强制 XOR。owner、ledger、route 和 proof snapshot 仍只有 driver 生成并持有。新增字段不能破坏 D127、D122／D123 runner 和当前发布脚本的直接读取。

## 5. 夹具、哈希和量尺迁移

旧夹具只能通过公共接口迁移：

- D116 timeline wrapper 接受正式 `world` 参数；
- D121 执行夹具通过公开 Observation、World 和 InputApplicationLedger 构造终端事实；
- 禁止读取 `_candidate`、`_pending`、`_committed_phase` 等私有字段；
- 禁止在夹具中手工跳过 reanchor、application 或 witness 阶段。

当前语义记录新增 D137 层。D122、D134、F2 和其他历史记录保持原字节，当前消费者按版本叠加到 D137。standalone export 同步导出新记录。

结构量尺把 `ReleaseResponsibility` 和新的 unresolved cause 登记为生命周期事实。它们不算动作分派。量尺只通过公开 AST／导出入口读取，不依赖生产对象的私有字段。

历史 source-forward 失败、D122／D127 失败和 D134 失败均保留。修复后的结果写入新的 D137-R 证据，不回写旧报告。

## 6. 实施顺序

### D137-R0：冻结 RED

先加入下列失败检查，并确认每项确实走到要保护的正式路径：

1. `AMBIGUOUS`、`IN_FLIGHT`、`PARTIALLY_APPLIED` 第一次到达公共帧时，立即进入 typed unresolved。
2. 同一帧不创建 `ActionIntentV1`，不调用 `Runtime.control_frame()`，不 cancel source，也不生成新的 control sequence。
3. unresolved 证据保存 owner、source episode、完整 ledger、route identity 和 proof responsibility；连续读取不改变快照。
4. 普通“没有 intent”的帧仍走原有 neutral 合同，证明本轮没有改变全局语义。
5. `REJECTED`、`EXPIRED` 各有完整正例：失败请求 application 为 0，fallback 绑定 incumbent parent sequence，`default_samples／default_resolved` 完整，terminal observation 晚于最后 application，最终经 reanchor／witness 释放。
6. `APPLIED_OUTSIDE_WINDOW` 正例绑定晚到请求的实际 tick／input，再按顺序绑定之后的 fallback；terminal observation 晚于全部 application，最终经 reanchor／witness 释放。
7. 对上面三类结果分别破坏一项事实：失败请求有 application、parent sequence 不匹配、default 未 resolved、缺 application、tick 顺序错误、输入不匹配、存在未归属输入、dropped>0、health 下降、damage event、依赖变化或支撑不足。每项都不得释放。
8. 责任明确但证明不完整时，恢复期到上限后不得继续无限 `STOPPING`。

RED 输出保存在 `evidence/motion_navigation/d137-terminal-release-reanchor-v1/release-gates/d137-r-red/`。

### D137-R1：关闭 UNKNOWN 的空 intent

按 3.1 和第 4 节实现 typed 传递。重点断言：

- Session 没有创建空 intent；
- driver 没有调用 Runtime 或 backend；
- ledger sequence 集合不增加；
- owner、source episode、route 和 proof snapshot 保持；
- 首个 UNKNOWN 公共帧结束前 driver 已经是 `UNRESOLVED`，新增控制帧为 0；
- `BodyResponsibilityUnresolvedV1` 的 transport／application XOR 成立，现有 transport 消费者不退步。

### D137-R2：关闭明确未应用后的 STOPPING 活锁

按 3.2 实现 fallback application 验证，并复用现有 D137 reanchor／witness。重点断言：

- 只接受完整的已证明 fallback；
- release witness 仍要求窗口内完整 `APPLIED`；
- 下一拍观察仍是最终释放条件；
- 任何缺失事实都 fail closed；
- D122 explicit reject 和 D127 两条明确未应用路径在既有期限内到达终态并释放 source。

### D137-R3：迁移夹具与当前记录

只按第 5 节修改夹具、哈希消费者、standalone manifest 和结构量尺。每个改动都要先用当前失败证明迁移确有必要。

## 7. 最小门禁

实施前先生成 `direct-consumers.json`。它静态列出本轮会修改的公共类型、字段、构造器和方法，以及源码树中所有直接消费者。至少包含：

- `BodyResponsibilityUnresolvedV1` 的构造、`transport_fact` 读取和 unresolved evidence 读取；
- `NavigationSessionProposal`、`ActionRouteDecision` 和 supervisor 结果的构造与字段读取；
- driver prepare／advance 的直接调用方；
- D122、D123、D127、standalone 与公开导出脚本。

清单在 RED 前冻结。实现后重新扫描；新增或消失的消费者必须逐项说明。17 个已失败模块之外，只要直接消费了改动后的公共接口，也必须进入受影响复跑。

实现后按下面顺序运行：

1. D137-R 新增检查；
2. D137、D132—D136、ExecutionSupervisor、PlayerRuntime 和正式 driver 的受影响检查；
3. source-forward 归因中的 17 个非通过模块；
4. 三个 mutation：跳过首帧 application unresolved、绕过 fallback application 完整性、绕过下一拍安全观察。每个 mutation 必须使对应门禁失败；
5. 独立代码审查。

独立审查通过后，继续尚未完成的 source-reverse、standalone 正逆、Java、overlay、git diff/check 和快照校验。

已经完成的正式 source-forward 不整轮重跑。它通过的 214 个模块作为已完成基线保留。因为生产代码会触及其中的失败模块，只复跑上述 17 个受影响模块和 `direct-consumers.json` 增加的公共接口直接消费者，并把结果附到原 source-forward 报告。

最终生成 `release-composite-manifest.json`。它必须分别列出：

1. 原 source-forward 报告的哈希、214 个已通过模块和 17 个非通过模块；
2. 17 个模块的修复后结果；
3. 静态 direct-consumer 清单、扫描版本和全部直接消费者复跑结果；
4. 独立复核结果；
5. 后续 source-reverse、standalone 正逆、Java、overlay、diff/check 与快照校验结果；
6. 每份原始报告和当前语义记录的 SHA-256。

composite manifest 只能组合已有 source-forward 与受影响复跑，不能把它写成“完整 source-forward 已重新运行”。若静态清单发现生产改动影响了无法由局部复跑界定的公共入口，立即止损，再决定是否重跑整个 source-forward。

本轮不运行 Fabric 或产品矩阵。完整发布门禁结束且独立复核通过后，再另行决定是否恢复 Fabric。

## 8. 止损条件

出现以下任一情况立即停止，保留 RED 和已完成证据：

- 需要新增 Runtime retain-only、observation poll、wire 字段或 Java 逻辑；
- 需要新增 Session 状态、等待、重试、动作分支或作业类型；
- 需要扩大全局状态比较误差；
- 无法从公开账本证明 fallback 的完整 application；
- 无法在 driver 进入 unresolved 前冻结 owner、ledger、route 和 proof snapshot；
- `BodyResponsibilityUnresolvedV1` 不能在保持现有 transport 消费者兼容的前提下实现 transport／application XOR；
- 需要让夹具读取生产对象私有字段才能通过；
- 需要改写历史失败或历史哈希；
- direct-consumer 扫描无法覆盖变更的公共接口，或 composite manifest 无法区分旧门禁与本轮复跑；
- 两轮局部修正后仍存在清单外的 source-forward 退步。

触发止损后，不用新例外继续补洞。先重新评估 transport 或 owner 生命周期的公共合同。
