# D134 实施计划：有界预排运动流与明确边界退场

日期：2026-10-24。状态：**D134-0—D134-4 COMPLETED；D134-5 PARTIAL／STOPPED**。

依据：[D134 决定](../decisions/0134-execute-bounded-scheduled-movement-stream.md)、[D134 架构](../architecture/scheduled-movement-stream-v1.md)和[D134 验收](../acceptance/d134-bounded-scheduled-movement-stream.md)。

> 实施继续使用子 agent。每步先写 RED，再做最小实现。任一阶段出现未登记的协议、安全或生命周期问题时停止，不把失败锁成预期结果。

## 范围

D134 只交付两项能力：

1. 任意 committed 边界明确零应用后的 proof fallback 退场；
2. 单包、单活动流、最多 40 拍的 movement-only v3 协议。

不实现通用调度器，不接入普通地面，不运行新能力矩阵。

## D134-0：只读冻结

状态：**COMPLETED**。

交付：

- 导出 D120 固定父动作的 26 条命令；
- 记录每条命令的 tick、movement 和输入变化点；
- 用现有 `valid_for_ticks` 做最长相同段压缩；
- 证明至少存在一处相邻输入变化，v2 单 pending 无法连续覆盖；
- 冻结 v2 单条消息、拟议 v3 包和逐条 receipt 的字节数；
- 把 D133 request 14→15 时间线做成 RED。

结果：26 条输入可压成 `14 + 1 + 11` 三段，变化点为 command 14 和 15。command 14 只有一拍；等它的回执回来后，command 15 的唯一窗口已经到达，因此 v2 单 pending 仍无法连续表达。拟议 v3 action／receipt 分别为 3639／3874 B，均低于 16 KiB。证据在 `evidence/motion_navigation/d134-bounded-scheduled-movement-stream-v1/d134-0/`。

## D134-1：任意明确边界失败后的 fallback

状态：**COMPLETED（只覆盖 proof 已有即时 fallback 的边界）**。

先不改协议。

RED 至少覆盖：

- 第 0、1、中间和最后边界明确 `window_missed`；
- 先前命令全部应用，第 N 条 application=0；
- fallback movement 正确／错误；
- fallback 终态匹配／偏离；
- ambiguous、transport loss、漏回执和部分应用。

实现复用 proof 已有 fallback 和现有 `body_handoff`。明确安全结果必须在 Runtime close 前释放 driver source。其余结果保持 unresolved。

实施时查明 D120 的边界 0—14 提供即时 fallback；边界 15—25 的 tail 要先执行到边界 26，不能替代已经丢失的 main command，因此保持 `UNRESOLVED`。边界 26 是正常主动作完成后的既有 fallback，不是零应用失败。该边界划分已经写入只读基线和正负例。

executor 只有在以下事实同时成立时才接管即时 tail：0..N-1 的 application 逐条复核；N 为 exact-window、明确拒绝、零 application；失败后每拍真实输入形成 tail 前缀；真实状态、health、session 和依赖均不变。D133 request 15 的等价组件时间线已从永久占有身体变为安全有界结束，并在 Runtime close 前释放 driver source。

## D134-2：v3 wire、Java 和 Calculator

状态：**COMPLETED（协议、Java 和 Calculator 范围）**。

交付：

- 协商 `mc2p.client_action.v3`；
- `ScheduledMovementStreamV1` 的严格编码和解码；
- 单 pending／active stream；
- 1—40 条连续 movement 命令；
- exact `[S,S]`、generation、index、deadline、budget 和 safe default；
- Java 每 tick O(1) 选择；
- CalculatorBackend 使用同一状态表；
- receipt 携带 generation、command index、tick 和实际 movement。

实施补充：正式 transport 是单请求往返。已发送的 pending stream 不支持 replacement；重叠 stream 在首应用前拒绝，原包继续。派发前的 generation 失效留给 D134-3 caller。若要多个在途请求，必须另立决定。

结果：D120 26 条逐项一致；40 条主命令加 20 拍 default 的 action／receipt 分别为 5,553／12,492 B；Java 与 Calculator 的事件顺序一致；v1／v2 相邻行为不变。v3 handshake 已实现，但 `BackendStepResultV1`／Runtime 对 v5 的消费仍明确留到 D134-3。

mutation：重排、重复 tick、漏 index、错 generation、超长、超 16 KiB、多个 default、look／operation、重叠包必须在首应用前拒绝。

Java 和 Calculator 的事件顺序、typed reason 和最终状态逐项一致。

## D134-3：Runtime、ledger 和 executor

状态：**COMPLETED（正式组件链范围）**。

交付：

- proof-bound caller 一次派发整包；
- ledger 保存包级记录并消费逐条 receipt；
- executor 以 generation／index 推进 command；
- 包派发前取消／修订使 generation 失效；
- 包开始后只阻止后续包，当前包执行到安全尾段；
- 包尾真实观察核对 proof 出口；
- transport loss 时客户端执行本地包／default，host 保持 unresolved。

组件正式链必须重放 D120 全部 26 条命令，命令间无中性空档。普通 v1／v2 和地面控制路径逐项不变。

结果：正式出口是 `NavigationSession → RuntimeNavigationDriver → PlayerRuntimeV1` 的 typed dispatch。只有持有 committed proof、当前 owner、当前 ledger 和当前 world session 的 caller 才能构造包。Runtime 在最终仲裁后用一次 v3 request 派发整包；客户端回一份 v5 receipt，ledger 按外层 request／generation 绑定，再逐项核对 command index、tick 和实际 movement。D120 的 26 条命令已通过同一正式组件链，后端只收到一个 action，包内没有 host 逐 tick 请求。

executor 在主命令和 default 完成后仍保留身体责任。包结束的下一拍继续走既有 Python release-witness 命令和真实观察核对，不在 Java 内运行物理或伪造出口状态。派发前取消会让 generation 失效；派发后不 replacement，取消或修订只能阻止后续包。明确零应用继续使用 D134-1；部分 receipt 或 transport loss 保持 `BODY_RESPONSIBILITY_UNRESOLVED`。

## D134-4：组件、Windows、Java 和发布门禁

状态：**COMPLETED；RELEASE GATES PASS／独立复核通过**。

开工前置：

- standalone 的 D134 production semantic 集合必须严格覆盖 D134-3 当前 18 个文件，并全部进入 required/current chain；
- 真实 `NavigationSession` 必须自行从 `propose()` 产生 stream，经 driver 正常 prepare／adopt，不允许测试手工构造最终 proposal；
- D120 26 条必须在同一个 executor 上完成 main、default 和 release witness，source 在 close 前释放；
- stream 派发后的取消或目标修订不能替换当前包，只能阻止后续包。

前置结果：18／18 production 文件已进入 standalone required/current chain，仓库 `.venv` 的完整 45 项结果记录在验收文档。真实 Session 的普通、派发后取消、派发后目标修订三种场景都只派发一个包；当前包 26／26 应用，随后完成 default 和 Python release witness，source 在 close 前释放。

组件矩阵至少覆盖：

- 四方向及时包；
- 早到、恰好到达、晚到整包零应用；
- D133 原失败时间线；
- 每个边界的明确零应用 fallback；
- ambiguous、transport loss 和部分应用；
- cancel／目标修订在包派发前后；
- safe default 正常、耗尽和被合法后继替换；
- source、owner、Session、worker、Runtime 生命周期；
- 1、26、40 条包和 16 KiB 边界。

Windows 报告编码、接纳、每 tick 选择、receipt 生成和 Python 消费成本。每 tick 选择必须为常数工作，且不得进入现有控制帧 8／15／30 ms 门槛的尾部。

发布门禁包括源码和 fresh standalone 正逆完整分片、Java 相邻检查、Gradle overlay、语义哈希、manifest、公开完整性和独立复核。通过后只授权 smoke 3／3。

本轮 D134 生产改动较大，因此完整发布门禁只运行这一轮。之后按下面的收敛顺序推进：

1. 独立复核只读，并只运行少量定向检查；
2. 复核通过后直接运行 smoke 3／3；
3. smoke 失败时只做根因定位和受影响检查；
4. 只有生产代码发生实质变化，才重跑完整发布门禁；文档、证据、夹具、manifest 和语义哈希收尾只跑受影响检查；
5. smoke 3／3 通过后只运行一次 matrix。

完成结果：

- 四方向 early／exact／late 组件矩阵 12／12，定向与相邻 42／42；
- Windows action 编码、Java decode／admit、Java O(1) tick 选择、receipt 解码、ledger 消费和 Runtime 控制帧全部满足冻结门槛；
- 源码树正逆各 228 模块／2932 项；fresh standalone 正逆各 227 模块／2909 项；
- Java 源码树和快照各 13／13，Gradle overlay 两侧通过；
- 原始环境／旧合同失败保留，修正后完整重跑通过；
- Fabric 和 matrix 未运行，smoke 不在本阶段自动授权。

## D134-5：Fabric smoke

状态：**PARTIAL／STOPPED**。有效完成 0／3，产品失败 1；matrix 未运行。

继续使用同一个 D120 固定父 proof。每次有效 smoke 必须证明：

- 整包在 S 前被客户端接纳；
- 26 条命令逐条在声明 tick 应用；
- generation、index、movement 和 receipt 连续；
- 命令之间没有中性空档；
- safe default 和后继交接符合 proof；
- body owner 没有空档；
- health 不下降，damage events 为空；
- driver source、Session、worker、prewarm 和 Runtime 全部释放。

环境、工具和首 trial 前夹具失败按 D129 修复后重试。任一有效产品失败立即停止并只做根因定向。有效 smoke 3／3 后，只运行一次 matrix；不追加探索性 smoke 或重复 matrix。

正式 offline preflight 已通过：组件 3／3、36／36，Java／overlay PASS。首次启动在 Fabric 前遇到已知的 asset 元数据漂移，按 `INVALID_PRETRIAL_RUN/environment-cache-metadata` 保存并用 D129 已验证字节修复，不消耗 attempt。

第一个有效 smoke 在 tick 37 应用了 parent request 13，并观察到 `SCHEDULED_PRESTART→MAIN`。但正式入口仍使用固定请求 action v2 的 `D123FabricBehaviorBackend`。Runtime ledger 因此没有 v3 能力，Session 按合同没有派发 scheduled stream。后续 action 和 F-TICK 均没有 stream generation，正式链走旧 committed 路径并以 `committed_fallback_released` 安全有界结束。health 20→20，damage events 为空，owner 连续，全部 source 和资源释放。

该运行已经进入被测动作，不能归为首 trial 前夹具失败。D134-5 因此在有效产品失败 1 后停止；后两次 smoke 和 matrix 均未运行。继续前必须让正式 D134 Fabric 入口协商 v3，并在 movement trial 前执行可运行的能力门禁，确认 concrete backend 和 Runtime ledger 都具备 v3。只读源码检查不能替代该门禁。

限定修复已在本地完成，未运行 Fabric：D122／D123 默认仍为 v2；只有 D130／D134 formal factory 请求 v3。Runtime reset 后、首 movement trial 前会同时检查 backend 协商结果和 Runtime ledger 能力。concrete offline capability preflight 通过，受影响检查 150／150。历史产品失败和 D134-5 `PARTIAL／STOPPED` 状态不变；下一步需重新授权 smoke。

独立复核通过后，第一次重试因 Fabric trial 仍使用 1 秒 owner deadline 而在首个 stream request 前停止，按无效夹具运行保存；3 秒限定修复定向 21／21。其后第一个有效 v3 smoke 已派发一个 26 条 stream，但正式外层 `DeploymentStepV3` 只能读取深度不超过 5 的 JSON；真实 stream 的 command movement 标量位于深度 6，因此 Java 在返回 receipt 前拒绝整个 step 并断开。该结果计一个有效产品失败。其余 smoke 和 matrix 已停止，D134-5 保持 `PARTIAL／STOPPED`。

D135 已用完整外层 step RED 将 parser 深度边界精确修到 6，depth 7 继续拒绝，定向 19／19。Windows 发布门禁已通过：源码树正逆各 228 模块／2937 项，fresh standalone 正逆各 227 模块／2913 项，Java 两树各 14／14，overlay 两树通过，最终导出 3959 个文件。当前等待独立只读复核；复核通过前不重试 Fabric。

## 止损

- 需要多个活动包、分支、循环或客户端物理模型；
- 需要 look、operation 或通用行为脚本；
- 包超过 40 条或 16 KiB；
- 无法为包内边界提供同一种安全 fallback，也无法在变化处切包；
- v3 影响普通 v1／v2 行为；
- 明确失败退场必须放宽到 ambiguous、断线或部分应用；
- 两轮限定修正后仍有清单外产品失败。
