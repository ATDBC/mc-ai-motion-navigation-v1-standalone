# D134 验收：有界预排运动流与明确边界退场

日期：2026-10-24。状态：**D134-0—D134-4 COMPLETED；D134-5 PARTIAL／STOPPED**。

依据：[D134 决定](../decisions/0134-execute-bounded-scheduled-movement-stream.md)和[D134 实施计划](../stages/d134-bounded-scheduled-movement-stream-plan.md)。

## 1. 冻结基线

- 当前基线提交：`f7d58758`；
- D133-0—D133-4 已通过组件、Windows、发布门禁和独立复核；
- D133 offline preflight：组件 3／3、矩阵 36／36；
- 有效 Fabric smoke：0／3，产品失败 1；
- request 14 在 `S=38` 精确应用，`SCHEDULED_PRESTART→MAIN` 成立；
- request 15 的 `[39,39]` 在 tick 40 `window_missed`，application=0；
- tick 39 实际输入为 request 14 租约耗尽后的中性 movement；
- 80 帧内没有终态，driver source 未释放；
- 身体着地，health 20→20，damage events 为空；
- matrix 未授权、未运行。

## 2. 阶段门槛

| 阶段 | 门槛 | 状态 |
|---|---|---|
| D134-0 命令冻结 | D120 26 条逐项可重复，变化点和消息大小明确 | 通过 |
| D134-0 v2 边界 | 证明单 pending／lease 不能覆盖相邻输入变化 | 通过 |
| D134-1 fallback | proof 有即时 fallback 的明确零应用边界有界退场 | 通过 |
| D134-1 不确定结果 | ambiguous／断线／部分应用继续 unresolved | 通过 |
| D134-2 v3 | Java／Calculator 严格同构，1—40 条、16 KiB 内 | 通过 |
| D134-3 正式链 | 一次派发 26 条，无中性空档，逐条 receipt 连续 | 通过 |
| D134-4 组件／性能 | 矩阵、Windows、Java、发布门禁和独立复核通过 | 通过 |
| D134-5 smoke | 有效 Fabric 3／3，零伤害、身份和释放完整 | PARTIAL／STOPPED：完成 0／3，产品失败 1 |
| matrix | 只在 smoke 3／3 后运行一次 | 未运行；继续禁止 |

## 3. D134-0 证据

必须保存：

- D120 proof、commands 和 tick inputs 的来源哈希；
- 26 条命令的绝对／相对 tick、movement 和变化点；
- `valid_for_ticks` 最大压缩结果；
- v2 单条请求、v3 包和 receipt 的规范 JSON 字节数；
- D133 request 14／15 的原始时间线和身份；
- 证明 v2 无法表达的最短相邻变化。

正式结果：

- command 数：26；
- 相邻变化：14、15；
- 最长相同段压缩：14、1、11 拍；
- v2 代表请求：618 B；
- 拟议 v3 action：3639 B，余量 12745 B；
- 拟议 v3 receipt：3874 B，余量 12510 B；
- D133 RED：request 14 在 tick 38 应用；request 15 的 `[39,39]` 在 tick 40 missed，application=0，80 帧内没有终态，driver source 未释放；
- 原始 D133 `summary.json` 和 `verification.json` 的 SHA-256 已写入 `d134-0/baseline.json`。

### 3.1 fallback 能力边界

D120 start variant 有 27 条 tail：

- 0—14：`recovery_boundary_index == boundary_index`，可以在该 command 明确零应用后立即使用；
- 15—25：都要求先执行到 boundary 26。丢失当前 command 后，该 main suffix 已无法成立，所以这些 tail 不能用于退场；
- 26：主动作正常完成后的既有 fallback。

D134-1 没有改 proof 类型，也没有把 deferred tail 当成即时 fallback。

## 4. D134-1 结果

即时 fallback 的准入同时检查：

1. 0..N-1 的 action identity、窗口、movement 和唯一 application tick；
2. N 的 exact window、明确 `REJECTED`、零 application；
3. 从失败边界到当前观察的每拍真实输入，必须逐项等于 tail 前缀；
4. 当前 PhysicsState 必须等于对应 tail state；
5. world session、proof identity、dependency、health 和 absorption 不变；
6. fallback 后续输入和最终 release witness 继续走现有 receipt 驱动路径。

结果：

- 边界 0—14：15／15 使用即时 tail 并到达 `INPUT_LOST`；
- 边界 26：正常结束 tail 保持通过；
- 边界 15—25：11／11 保持 `BODY_RESPONSIBILITY_UNRESOLVED`；
- missing／wrong input、state 偏离、health 未知、dependency 改变、ambiguous、partial、transport loss、先前 application identity 改变：全部保持 unresolved；
- D133 request 15 等价组件场：第二条 exact command 晚一拍，正式链进入 proof fallback，安全有界结束，driver source 在 Runtime close 前释放；
- D134 定向：11／11；
- D121、D130、D131、D132、D133、D134 相邻：137／137。

本阶段没有运行 Fabric 或 matrix，没有修改 Java、wire、Session、worker 或 proof。

## 5. v3 组件证据

D134-2 已完成 wire、Java 和 Calculator 的协议范围：

- action schema：`mc2p.client_action.v3`；
- receipt schema：`mc2p.client_action_receipt.v5`；
- D120 固定父动作：26／26 command 的 index、绝对 tick 和 movement 逐项一致；
- Java 与 Calculator 事件顺序：`stream_pending → fallback_armed → stream_started → stream_completed → default_active → default_exhausted`；
- 早到时保持 pending，S 开始逐拍执行；晚于 S 到达时整包零 application；
- pending 和 active 期间的第二个 stream 都以 `stream_overlap` 在首应用前拒绝；
- Java movement tick 热路径只做数组下标选择，不解析 JSON、不运行物理；
- 最大代表包为 40 条主命令加 20 拍 default：action 5,553 B，receipt 12,492 B；
- receipt 的主命令逐条携带 generation、command index、tick 和实际 movement；safe default 用 typed 事件记录，不重复写 legacy application；
- Java 和 Calculator 都在接纳前按“到 default 的等待时间 + `wall_budget_ns`”预留预算；包开始后不会因墙钟到期截断已证明的 default；
- receipt 拒绝晚于 `input_samples` 的 application；
- v1／v2 相邻检查保持通过；
- v3 handshake 已接通；`BackendStepResultV1`、Runtime 和 ledger 已在 D134-3 正式消费 v5。

原计划要求客户端用更高 generation 替换尚未开始的 pending 包。正式 transport 在旧 response ready 前不读取第二个请求，因此该路径不可达；支持它需要多个在途请求和多个 response，超出 D134-2。现行合同改为：generation 在派发前失效；包一旦发送便不替换，异常重叠包零应用拒绝，原包继续到 default。

每个场景至少记录：

- episode、request sequence、generation；
- S、包长度和最后主命令 tick；
- 每条 command index、声明 tick、movement；
- 每条实际 application 的 tick、movement 和 typed 状态；
- safe default 激活、耗尽或被替换的 tick；
- cancel／修订发生在包开始前还是开始后；
- executor command index 和 phase；
- proof fallback 边界和出口检查；
- source、owner、Session、worker、Runtime 关闭结果。

底层编码或 Java 单测不能替代正式 Runtime／driver／Session／route executor 链。

## 6. mutation

必须逐项拒绝：

- tick 不连续、重复或倒序；
- command index 缺失、重复或不从 0 开始；
- generation 不匹配；
- 第一条 tick 不等于 S；
- 0 条、41 条或更多命令；
- payload／receipt 超过 16 KiB；
- safe default 激活点不连续；
- 包内多个 default；
- look、operation 或非 movement 字段；
- 活动包重叠；
- 未绑定 proof 的调用方；
- fallback movement 在包内变化但未切包。

这些错误必须在首应用前拒绝，整包 application 为 0。

## 7. 明确失败与不确定失败

明确零应用的退场证据必须同时包含：

- 失败前全部 command 的真实 application；
- 失败 command 的明确拒绝和 application=0；
- 该边界 proof fallback 的输入和依赖；
- fallback 的真实采样；
- 新观察中的 world session、位置、速度、支撑、health 和 damage；
- fallback 出口匹配；
- `body_handoff` 和 driver source 释放。

ambiguous、transport loss、漏样本、部分应用或终态不匹配时，必须保持 `BODY_RESPONSIBILITY_UNRESOLVED`。

## 8. Fabric 证据

每次有效 smoke 至少保存：

- v3 原始 action、receipt、F-TICK、physics、health 和 owner 流；
- 客户端接收、首效、逐条 application 和 default 时间线；
- 26 条命令的 generation／index／tick／movement 对应；
- 包中间不得出现未证明的中性输入；
- 包尾真实观察与 proof 出口；
- committed main／fallback／witness 和后继身份；
- 起止 health、damage events；
- source、driver、Session、worker、prewarm 和 Runtime 释放。

## 9. 失败分类

- 环境、工具和首 trial 前夹具失败按 D129 保存，不产生产品结论；
- v3 合同在首应用前拒绝属于有类型安全失败，不得写成完成；
- 包已开始后的 identity、application、fallback、安全或释放失败属于产品失败；
- 客户端完成本地 default 但 host 失去 transport 时，身体责任仍 unresolved；
- D133 历史产品失败保持原样，不回写为 D134 通过。

## 10. D134-2 检查

- D134 Python／Java 定向：16／16；
- action receipt、D122 timing、Java permission、input、session、observation request、Fabric backend、transport lifecycle、设计量尺和 standalone 导出相邻：162／162；
- standalone 完整导出：45／45；D134 production semantic record 已作为必需文件导出，并在 `current_semantics` 的最后一层严格覆盖当前 10 个生产文件；
- standalone Java、visible equipment 和 Fabric deployment probe：42／42；
- 正式 Fabric overlay：`FABRIC_DEPLOYMENT_BUILD_OK`；
- 当前 HEAD 已存在 `test_unaccepted_cancel_does_not_retire_default` 失败；在未修改的 `873ea862` 独立源码副本中同样失败，确认不是 D134-2 引入；
- Fabric 实机和 matrix：未运行，继续禁止。

## 11. D134-3 正式链结果

- `NavigationSessionProposal.scheduled_streams` 是唯一正式 Session 出口；driver 只转交 typed dispatch；
- Runtime 只在普通仲裁选中同一个 movement intent 后接纳包，并再次核对 proof port、owner、ledger、world session、首条 movement、yaw 和 exact window；
- 一个包只占一个外层 request。ledger 不伪造 26 个 request；
- v5 receipt 必须完整覆盖全部 command。generation、index、tick、episode、request 或 movement 任一不符都会拒绝；重复 receipt 也会拒绝；
- D120 固定父动作的 26 条命令已用一次正式 Runtime 调用完成。后端 action 数为 1，逐条 application index 为 0—25；
- 主命令和 default 完成后，executor 进入既有 `WITNESS`。下一拍由 Python 发送并核对 release witness，Java 不负责物理出口判断；
- 派发前取消使 proposal 失效；pending／active 包不支持 replacement。当前包继续到 default，修订只阻止后续包；
- transport loss 和部分 v5 receipt 都进入 `BODY_RESPONSIBILITY_UNRESOLVED`；明确零 application 继续走 D134-1；
- 普通 v2 action 在 v3 会话中仍用原 ledger 语义，没有进入包路径；
- D134-3 定向：25／25；D102、D121、D133、D134 相邻：79／79；Runtime、Fabric backend、ledger 和 transport lifecycle 相邻：118／118；设计量尺：35／35；
- Fabric 和 matrix：未运行，继续禁止。

证据在 `evidence/motion_navigation/d134-bounded-scheduled-movement-stream-v1/d134-3/`。

## 12. 当前结论

D134-0—D134-4 已完成，发布门禁和独立复核通过。组件链已经证明 v3 能从 committed proof caller 穿过 Session、driver、Runtime、Calculator 和 ledger，再由 executor 消费完整 receipt 并回到既有 release witness。

D134-5 的第一个有效 Fabric smoke 随后证明，正式实机入口没有协商 v3。它仍构造固定 action v2 的 D123 backend，因此 Runtime ledger 没有 v3 能力，Session 正确地没有派发 stream。该运行已进入动作并以安全 fallback 结束，按产品失败停止。组件结论保持有效，但不能据此声称正式 Fabric v3 链已经打通。

## 13. D134-4 开工前置

独立审查指出，D134-3 原证据只用手工 proposal 验证 driver 转发，而且 standalone 仍把 D134 文件集合锁在 D134-2 的 10 个文件。两项都已补齐：

- production semantic record 的 18 个文件现在全部进入 standalone 的严格集合、`current_semantics` 和 `required_paths`；
- 使用仓库 `.venv/Library` Python 跑 standalone 45 项，结果 45／45；
- 新场景使用真实 `NavigationSession`、真实 `RuntimeNavigationDriver.prepare_proposals()` 和 `adopt_result()`；没有 `object.__new__`，没有替换 `adopt_result`，也没有手工构造最终 `NavigationSessionProposal`；
- 普通执行、stream 派发后取消、stream 派发后目标修订共 3／3；
- 每场都只有一个 v3 stream request，26 条 application 的 generation、index、tick、movement、owner 和 ledger identity 连续；
- 当前包完成 main 和 default 后，同一个 executor 继续提交 release witness；source 在 Session／Runtime close 前释放；
- 取消和目标修订没有 replacement，也没有第二个 stream 包。

证据：`d134-3/real-session.txt`、`d134-3/standalone.txt`。这只是 D134-4 的开工前置，不等于 D134-4 的完整组件、性能或发布门禁已经通过。Fabric 和 matrix 仍未运行。


## 14. D134-4 发布门禁结果

- 组件：四方向 × early／exact／late 共 12／12。early 和 exact 均逐条应用 26 条命令，late 均为零应用；定向与相邻检查 42／42。
- 正式聚合：真实 Session 的普通、派发后取消和派发后目标修订 3／3；每场一个外层 request，26 条 main、default 和 release witness 完成后在 close 前释放 source。
- Windows 性能：action 编码 P99 0.2537 ms；Java decode／admit P99 0.1629 ms；Java O(1) tick 选择 P99 0.0015 ms；receipt 解码 P99 0.1391 ms；ledger 消费 P99 0.2414 ms；Runtime 控制帧 P95／P99／最大 7.5539／7.5673／14.5788 ms。
- 体积：40 条 action 5551 B，40 条 receipt 11618 B，均低于 16 KiB。机器校准两轮固定工作中位 63.3418／63.6323 ms，漂移 0.46%；校准只说明运行环境，不作为设备准入。
- 源码树：正序、逆序各 228 模块／2932 项，零失败、错误、超时、跳过、启动错误和清理失败。
- fresh standalone：同一快照正序、逆序各 227 模块／2909 项，零失败、错误、超时、跳过、启动错误和清理失败；最终导出选择 3938 个源码文件，verify 3939，树内 3940。首次 Java 快照检查发现漏导出 `tests/test_d134_java_stream.py`，按旧导出合同修复后只重跑受影响检查，未重复四轮完整门禁。
- Java：源码树和 standalone 各 13／13；Gradle overlay 两侧 `BUILD SUCCESSFUL`。
- 首轮源码正序暴露两处旧合同：D122 preflight 仍把 D133 当作当前语义；D123 frozen source set 仍按 D133 的 34 文件计算。两次原始失败均保留并分类为 `old_contract`，延伸到 D134 36 文件链后完整正逆重跑全绿。Java 首次命令因未绑定仓库 JDK 21 失败，按 `environment` 修正后 13／13。
- Fabric 和 matrix：未运行。发布门禁通过只进入独立复核，不自动授权 smoke。

后续验收按收敛顺序执行：独立复核只读并只做少量定向检查；复核通过后直接 smoke 3／3；失败只做根因定向。只有生产代码发生实质变化才重跑完整发布门禁。文档、证据、夹具、manifest 和语义哈希收尾只跑受影响检查。smoke 通过后只运行一次 matrix。

证据：`evidence/motion_navigation/d134-bounded-scheduled-movement-stream-v1/d134-4/`。

## 15. D134-5 Fabric smoke 结果

正式 offline preflight 结果：

- 组件 smoke：3／3；
- 组件矩阵：36／36；
- Java／overlay：PASS；
- Fabric：尚未启动。

首次启动在 `verify_assets()` 发现 Loom 把 `minecraft-info.json` 刷新到另一份上游 1.21 asset 指针。仓库锁定的 `1.21-17` index SHA-1 仍为 `6ae5eb70fe411facbb5c6c66003475c07a251a76`，3911 个对象校验通过。该运行发生在 Fabric 和首 movement trial 前，按 `INVALID_PRETRIAL_RUN/environment-cache-metadata` 保存，不消耗 attempt。恢复 D129 已验证的元数据字节后，asset 校验通过。

第一个有效 smoke 的时间线：

- live anchor `T=25`，预约 `S=37`；
- parent request 13 在 tick 37 应用，`SCHEDULED_PRESTART→MAIN` 成立；
- action trace 中所有 `scheduled_movement_stream` 都是 `null`；
- F-TICK 中所有 stream generation 都是 `null`；
- 内部 prepared generation 已存在，但没有外层 v3 request，也没有 successor stream application；
- 正式链最终报告 `bounded_failure/committed_fallback_released`；
- health 20→20，damage events 为空，owner 连续；
- driver source、source、Session、worker、prewarm 和 Runtime 均释放。

根因已用 concrete backend 定向检查确认：`D123FabricBehaviorBackend` 继承 D122 backend，其构造器固定 `requested_action_schema=mc2p.client_action.v2`。`PlayerRuntimeV1` 因此建立 `action_timing_v3=false` 的 ledger；`NavigationSession.propose()` 只在 ledger 明确支持 v3 时产生 scheduled stream，所以它按合同回到逐 tick action。D134 的真实 Session 组件检查使用 `CalculatorBackend(action_timing_v3=true)`，正式 launcher 的既有检查又没有执行 concrete backend 的能力门禁，因此发布前没有发现这条差异。

该运行已经应用非中性 parent input，不能按 D129 改写为无效夹具运行。有效结果为完成 0／3、产品失败 1。后续 smoke 和 matrix 没有运行。继续前需要：

1. 正式 D134 Fabric 入口请求并确认 action v3；
2. 在首 movement trial 前，执行 concrete backend 与 Runtime ledger 的 v3 能力检查；
3. 让 preflight 真实走到同一个正式 trial runner，并断言首个 committed action 带一个 26 条 stream；
4. 只跑受影响检查，再根据新的授权运行 smoke。若修改生产代码，才重跑完整发布门禁。

证据：`evidence/motion_navigation/d134-bounded-scheduled-movement-stream-v1/fabric-smoke-v1/`。

### 15.1 正式入口限定修复

根因明确后，只修改正式 D134 Fabric 入口和夹具门禁：

- D122／D123 backend 默认值保持 action v2；
- D130／D134 formal factory 显式请求 action v3；
- Runtime reset 之后、首 movement trial 之前，检查 `backend.negotiated_action_schema == mc2p.client_action.v3`；
- 同一位置检查 `runtime.input_ledger.action_timing_v3 is True`；
- 任一条件不成立，以 `INVALID_HARNESS_RUN` 在动作前停止；
- concrete offline capability preflight 实际构造正式 backend，并执行同一能力门禁。

TDD 记录：新增三项 RED，分别证明 formal factory 缺少 v3、backend 协商缺口和 Runtime ledger 缺口；修复后入口定向 47／47。D122、D123、D128、D130、D134 Session、正式 probe 和 standalone 受影响集合最终 150／150。

本次没有修改运动算法、proof、窗口、Java、wire 或生产 Runtime，也没有重新运行完整发布门禁。Fabric 没有重跑，D134-5 仍为完成 0／3、产品失败 1；需要新的 smoke 授权。

### 15.2 独立复核后第一次重试

独立复核通过后，按授权直接重试 smoke。reset 已实际协商 action v3，Runtime ledger 的 v3 门禁通过。runner 取得 `T=26`、`S=38`，但首个 stream request 尚未生成时，Session 进入 `navigation_internal_contract_failure`；runner 最终记录 `fixture/parent_not_applied`。

定向归因确认这是正式夹具的 owner deadline 太短：`FabricScheduledTrial._driver_tick()` 仍固定传 `now + 1_000_000_000`，driver 初始化也固定为 1 秒。当前固定包实际包含 26 tick 主流和 9 tick 安全默认，所需 owner budget 为 1.75 秒；Session 因而在生成 stream 时按合同拒绝。生产 Runtime 没有固定这一数值；它只接收调用方传入的 deadline。D134 Session 组件早已使用 3 秒窗口并完成 26／26 与安全默认，因此修复只把 Fabric trial 的两个夹具数值统一到同一 3 秒常量。

新增 RED 明确观察到实际 1 秒、期望 3 秒；修复后共享 runner 与 D134 Session 定向 21／21。该运行发生在首个 D134 stream request 前，按 `INVALID_PRETRIAL_RUN/fixture-owner-deadline-window` 保存，不消耗有效 attempt。没有运行完整门禁。

### 15.3 第一个有效 v3 smoke

修复夹具 deadline 后，正式链首次实际派发 D134 v3 stream：

- outer request：12；
- 首效窗口：`[36,36]`；
- generation：`committed-22c798ffab3d4cdb856187a09965c96b`；
- 主命令：26 条，tick 36—61；
- safe default：tick 62 起，9 拍／450 ms；
- 编码后的完整 step：4026 B，低于既有大小上限。

客户端没有返回 receipt。正式外层 `DeploymentStepV3.read()` 在 `DeploymentStepV3.java:76` 拒绝了该请求，并报告 `IllegalArgumentException`。它只允许 JSON 深度不超过 5；真实 step 中 `action.scheduled_movement_stream.commands[0].movement.forward` 位于深度 6。最后一个已完成的 physics tick 是 32，身体仍在起点着地且没有应用 request 12；断开后的终态健康没有新观察，因此记为未知，不能用旧观察声称完整安全结束。

发布门禁没有发现这一点，因为 D134 Java 检查直接调用 `ClientActionRequest.decode()`；`DeploymentStepV3Test` 的 v3 用例只覆盖 `scheduled_movement_stream:null`。这是正式生产协议解析缺陷，不是环境或夹具失败。有效结果为完成 0／3、产品失败 1；后两次 smoke 和 matrix 立即停止。

继续需要新决定：让正式外层 decoder 接受 D134 冻结结构，同时继续保留总字节数、字段集合、重复键和有界深度保护；RED 必须从完整 `mc2p.client_step.v3` 进入 `DeploymentStepV3.decode()`，不能再只测内层 action decoder。

### 15.4 D135 外层解析器限定修复

[D135](../decisions/0135-admit-d134-stream-through-deployment-step.md) 已按 RED→GREEN 实施：

- RED 在 `DeploymentStepV3Test` 构造完整的 26 条 D134 stream，从正式 `mc2p.client_step.v3` 调用 `DeploymentStepV3.decode()`；修复前稳定失败于 `DeploymentStepV3.java:76` 的 `deployment step nesting`；
- 生产 parser 只把最大深度从 5 提高到 6；
- depth 7 mutation 必须继续得到同一个 `deployment step nesting`，不能由后续 action schema 校验碰巧拒绝；
- 16 KiB、1—40 条命令、schema、字段集合、重复键、严格 UTF-8、非有限数和数值范围均未修改；
- Java 外层、D134 Java／Python stream、组件矩阵和正式 wrapper 定向 19／19。

完整 Windows 发布门禁已经完成：源码树正序、逆序各 228 个模块／2937 项；fresh standalone 正序、逆序各 227 个模块／2913 项；Java 源码树和 standalone 相邻协议各 14／14；两棵树的 Gradle 8.8 offline overlay 均通过；最终导出与 verify 为 3959 个文件。失败、错误、超时、跳过和清理失败最终均为 0。

fresh standalone 正序保留了两个环境／工具 ERROR。第一处是快照没有仓库 JDK／Gradle 运行环境；第二处是 `tests/test_java_observation_request_v3_protocol.py` 未列入正式导出清单。两处都不涉及生产逻辑。补齐临时环境、修正导出清单后，只重跑受影响项并通过；没有重复四轮门禁。

D134 两次历史产品失败保持原样。D135 当前为 **RELEASE GATES PASS／等待独立复核**。本阶段没有运行 Fabric 或 matrix；独立复核通过前不得重试 smoke。

### 15.5 独立复核后的 post-trial 夹具误判

D135 独立复核通过后重试 smoke。正式链实际完成了一个 D134 v3 stream：

- outer request 13，generation 为 `committed-e3bfde003a3f463f9d066125640b5dfc`；
- 26 条主命令按 index 0—25 在 tick 38—63 连续应用；
- `stream_started`、`stream_completed` 分别位于 tick 38、63；
- 安全默认潜行在 tick 64—72 执行 9 拍，并产生 `default_active`、`default_exhausted`；
- v5 receipt 返回 26 条完整 `stream_applications`；
- 身体在平台上安全停住，health 20→20，damage events 为空。

runner 随后仍以 `fixture/parent_not_applied` 结束。原因是 `dispatch_and_run()` 还只认旧单动作的 `window_applied`；v3 stream 按冻结协议使用 `stream_started`。异常在汇总前中断，导致 payload 为空、driver source 的释放证据不完整。这属于 `INVALID_HARNESS_RUN/post-trial-aggregation`，不消耗有效 smoke，也不产生产品失败结论。

修复严格区分两条协议：旧 v1／v2 继续要求 `window_applied`；只有正式 v3 stream 才接受同一 request／episode 的 `stream_started`，并同时逐项核对 generation、26 条 index／tick／input 以及完整 default 事件。错 generation、缺 index 和 tick 不连续均被 RED 拒绝。受影响四个模块 48／48；没有运行完整门禁。

原始运行和归因保存在 `evidence/motion_navigation/d134-bounded-scheduled-movement-stream-v1/fabric-smoke-v1/invalid-harness-run-3/`。修复后可直接重试第一个有效 smoke。

### 15.6 v3 完成回执误入旧后继分支

修正结果识别后重试，26 条主命令和 9 拍安全默认再次真实完成。runner 随后抛出 `fixed successor selection differs from the current candidate context`，顶层没有写出 session。

这是第二处 post-trial 夹具问题。旧 v2 请求在第一条 `window_applied` 后立即返回，夹具可以在父动作仍执行时调用 `_submit_fixed_successor(after_first_application=True)`。v3 的一次请求只在完整 main 和 default 执行结束后返回；此时父动作已经安全落地并停住，旧的“刚应用第一条命令”前提不成立。夹具继续复用父 candidate，自然被正式 `post_application_basis` 拒绝。产品 stream 没有失败。

限定修复让 v3 完成回执直接进入现有 Python release witness／终态路径，不再调用旧的手工 fixed-successor 分支。v1／v2 保持原行为。两项 RED 分别锁定“v3 不调用”和“v2 仍调用”；受影响四个模块 50／50。没有运行完整门禁。

该运行归类为 `INVALID_HARNESS_RUN/post-stream-v2-successor`，不消耗有效 smoke。原始证据保存在 `evidence/motion_navigation/d134-bounded-scheduled-movement-stream-v1/fabric-smoke-v1/invalid-harness-run-4/`。

### 15.7 v3 回执后的完整 runner 审计

再次重试时，26 条 main、9 拍 default 和 release witness 入口均已执行。runner 随后在只读汇总中访问只会由旧 v2 fixed-successor 分支创建的 `_prepared_successor_identity`，抛出 AttributeError。该运行归类为 `INVALID_HARNESS_RUN/post-stream-v2-summary`，不消耗有效 smoke，也没有产品结论。

本次没有继续补字段或重跑。只读审计确认，完整 v3 receipt 之后仍有一组旧 v2 假设：按 control sequence 范围找 parent records、要求独立 successor records、读取 prepared successor identity，并把两段请求合并成一个连续性布尔值。v3 应改用唯一 outer ledger record 和 v5 receipt；旧 successor 字段应明确记为不适用。owner、health、damage、release witness、终态和关闭仍必须检查。

终态口径还需要冻结。正式组件基线在 default 后从 `WITNESS` 进入 `INPUT_LOST／RELEASED`，source 释放、Runtime READY。runner 不能因为 driver 不是 SUCCESS 就误报产品失败，也不能把任意安全失败冒充完成。在这条口径冻结前，不再运行 Fabric smoke 或 matrix。

完整清单和本次 raw 在 `evidence/motion_navigation/d134-bounded-scheduled-movement-stream-v1/fabric-smoke-v1/invalid-harness-run-5/`。

### 15.8 D136 post-stream runner 一次性收口

前三次 post-stream 运行都已经真实完成 26 条 main 和 9 拍 default。失败只发生在旧 v2 汇总代码中。D136 没有继续逐字段修补，而是按完整审计一次替换这段汇总：

- v3 由 typed `V3ScheduledStreamSummary` 汇总。outer action、v5 receipt 和 Runtime ledger 必须对 episode、request、generation、26 条 index／tick／input 完全一致；started、completed、default active 和 default exhausted 四个事件必须各出现一次，default 必须持续 9 拍；
- main／default 结束后，runner 保存下一次正式 release-witness request、application 和 input。只有 controller `RELEASED／INPUT_LOST`、Session `FAILED／INPUT_LOST`、driver `FAILED`、Runtime `READY`、owner 在 witness 前连续、source 已释放、health 未下降且 damage events 为空时，才生成 complete summary；
- Session 的 reason 只进入报告字段，不参与完成决定。cancel 和 goal revision 有各自的 typed disposition，不能生成 complete summary；
- v3 的旧 fixed-successor 字段为 typed `not_applicable`。v1／v2 继续调用原 `_submit_fixed_successor()`，并生成 `LegacyScheduledTrialSummary`；
- smoke 门禁同时要求外层状态为 `completed` 和完整 typed v3 summary，不能由任意事件或部分 receipt 冒充。

RED 首次运行 7 项、8 个 error，均来自上述 typed API 尚不存在。修复后，新模块 9／9；D130 shared runner、D134 Session／Runtime stream、Python protocol 和正式 probe 合计 98／98。测试包含 receipt identity／index／tick／input 变异、partial／late／loss／fallback、release witness request／application／input、owner／source／health／damage、cancel／revision，以及 v2 实际 runner 兼容。

本阶段只修改 `scripts/`、测试、文档和证据。未修改 `mc2p/`、Java、proof、窗口或生产 Runtime；没有运行 Fabric、matrix 或完整发布门禁。D134 历史产品失败和三次 invalid harness raw 保持原样。D136 当前为 **OFFLINE PASS／等待独立复核**；独立复核通过前不重跑 smoke。

证据：`evidence/motion_navigation/d134-bounded-scheduled-movement-stream-v1/d136-harness-closure/`。

### 15.9 D136 独立复核限定修正

独立复核确认 D136 的协议分流方向正确，同时发现初版 summary 可被“字段不完整但关键字符串看似正确”的字典冒充，也只读取了最后一帧 damage events。限定修正没有改生产运动链，只收紧 runner 和 probe：

- summary 增加严格 `from_mapping()`；缺字段、额外字段、全零 tick、错误 movement 或 enum 均拒绝。probe 正例来自真实 typed summary 的 `asdict()`；
- parent、witness 和后续每次 observation 的 damage events 累计保存，`damage_events_dropped` 必须始终为 0；health 与 absorption 从 dispatch 前绑定到终态；
- source id、route owner id 和 goal revision 在 dispatch 前冻结，并在 parent receipt 后和 witness 前后核对；
- release request 必须紧跟 outer request，action／ledger 窗口都严格等于 release tick，receipt 顶层身份必须一致；parent status 必须是 typed `EXECUTED`；
- v3 不再填写三个旧 v2 汇总字段。cancel／goal revision 在真实 dispatch 中得到 typed bounded outcome，不生成 complete summary。

修正 RED 为 9 pass／1 fail／1 error。最终 D136、shared runner、D134 Session 三个定向模块 36／36。没有运行 Fabric、matrix 或完整发布门禁。当前状态为 **独立复核定向修正 PASS／等待复核签署**。

最终两项复核修正保持同一范围：release witness receipt 顶层 status 必须为 typed `EXECUTED`，`confirmed_local` mutation 被拒绝；receipt 后 source／owner 始终严格核对，但 goal revision 差异只由 terminal disposition 分类，不再提前抛 `InvalidHarnessRun`。正式反例在真实 `backend.step()` 执行期间修订目标，最终得到 typed `GOAL_REVISED` bounded outcome，且没有 complete summary。D136 直接反例 11／11，三模块限定集合仍为 36／36。

### 15.10 独立复核后的正式 smoke

D136 最终独立复核通过后，按收敛规则直接运行 Fabric smoke。第一次运行完整执行了 26 条 main 和 9 拍 default，但 runner 把 scheduled stream 的聚合回执误要求为普通单请求的 `EXECUTED`。正式 Java 合同保持 `PENDING_CONFIRMATION／stream_pending`，完成性由 26 条 `stream_applications` 和四个 timing events 表达。该运行保存为 `INVALID_HARNESS_RUN/v3-parent-status`，不消耗 attempt。RED→GREEN 后，parent 必须是 typed `PENDING_CONFIRMATION／stream_pending`；release witness 仍必须是 `EXECUTED`。D136 定向 11／11，没有重跑 full。

修正后重试得到第一个有效产品结果：

- outer request 14；main tick 35—60，26／26 连续；
- 潜行 default tick 61—69，共 9 拍；
- v5 applications、started／completed／default active／default exhausted 全部匹配；
- health 20→20，damage events 和 dropped 均为 0；
- 证明要求 tick 70 发送 exact release witness，但正式链没有生成 owner intent；
- request 15—95 的 81 个控制帧全部保持 `running／navigate_goal`，selected intents 为空；
- close 时 driver source 仍未释放。

逐字段重算确认唯一的 release 前状态差异为 position.z：证明值 `2.2994475301245236`，Fabric 值 `2.2994487161609665`，差 `1.1860364428351033e-6`。速度、yaw、on-ground、pose、水平／竖直碰撞完全相同；两者支撑均为 `FEASIBLE` 且为正。现有 `verified_start_state_matches()` 使用固定 `1e-7`，因此把这项安全实机误差判为 `committed_post_state_changed`。执行器进入 `RECOVERING` 后，ActionRoute 变成 `CANCELLING`，但 Session 仍是 executing；现有恢复期限只覆盖 `STOPPING`，所以任务没有有界出口。

本次归为 **有效产品失败**，完成 0／3。后续 smoke 和 matrix 已停止。两个缺陷必须分开处理：

1. 由 proof 与实机校准推导动作阶段包络，不能直接扩大一个全局 epsilon；
2. committed proof 被拒但身体已安全落地时，必须在有界 tick 内 release 或从当前观察重规划。

原始证据、逐字段比较和生命周期审计位于 `evidence/motion_navigation/d134-bounded-scheduled-movement-stream-v1/fabric-smoke-v2/`。
