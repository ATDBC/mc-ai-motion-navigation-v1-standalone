# D130 实施计划：预约首个父动作与统一 trial runner

日期：2026-10-23。状态：**D130-0—D130-4 COMPLETED；Fabric smoke PARTIAL／STOPPED**。

依据：[D130 决定](../decisions/0130-schedule-first-parent-and-share-trial-runner.md)、[D130 架构](../architecture/scheduled-first-parent-v1.md)和[D130 验收](../acceptance/d130-scheduled-first-parent.md)。

## 范围

本阶段只修正式试验启动、对应证明入口和验证工具。连续动作策略、规划图、Java／wire、Session 状态和新动作不在范围内。

## D130-0：修复验证工具

交付：

- 为 run-10 生成公开分类 manifest；公开 validator 不再依赖被排除的 `.log`；
- 完整本地 manifest 仍逐字节保留并可选验证；
- 计算器与 Java 的 `default_exhausted → window_applied` 同拍顺序一致。

RED：

- 当前 standalone 的 `test_d129_invalid_harness` 因缺 `console.log` 报错；
- 当前计算器同拍只报告 `window_applied`，Java 先报告 `default_exhausted`。

通过：公开快照 D129 检查全绿；删除、替换或篡改公开分类文件时 validator 拒绝；D122 时序相邻检查不退步。

结果：D130-0 已完成。公开分类 manifest 只绑定分类实际读取的四份 raw 文件，并用 SHA-256 绑定原 50 项完整 manifest；公开文件还必须逐项与完整 manifest 中的原记录相同。源码树可额外校验完整 50 项，standalone 缺少私有日志时也不会跳过检查，而是只允许公开分类模式通过。计算器现与 Java 一样，在同拍先记录 `default_exhausted`，再记录 `window_applied`；实际采样仍使用 pending 动作。D130-1 和 D130-2A 已在其后完成。

## D130-1：正式预约证明

交付：

- 扩展 `VerifiedMotionPreparation`，支持本阶段冻结的 K 上限；
- 从 source anchor 逐 tick 生成中性前奏和入口状态；
- fixed-successor parent 可使用未来的单拍窗口；
- S-1 接纳复用输入账本、状态比较和依赖变化检查。

RED：

- K>0 的未来单拍窗口当前被 `execution_window_detached_from_anchor` 或 `state_anchor_advanced` 拒绝；
- 手工只修改 proof tick 的 mutation 必须继续失败。

通过：K=0、1、候选 K、上限 K 四组在四方向通过；非中性输入、漏 tick、look 改变、外力位移、依赖变化和 history incomplete 全部拒绝；K=0 旧证明逐项不变。

结果：D130-1 已完成。新增的 `solve_scheduled_air_transition()` 只接受未来的单拍窗口，并从 source anchor 推导 K。K=0 直接复用原求解，四方向结果逐项相同；K=1、8、20 使用现有 `VerifiedMotionPreparation` 保存中性固定视角输入、逐 tick 状态、依赖和资源事实；K=21 返回有类型的 `scheduled_start_prelude_limit`。普通 `solve_prepared_air_transition()` 的 5 tick 上限没有改变。

S-1 的低层输入与状态检查继续使用现有 `MotionCandidateAdmitter`。正式 `RouteAdmitter` 先用 proof 保存的 dependency versions 调用 live world owner 的 `dependency_changes()`；`CHANGED` 和 `HISTORY_INCOMPLETE` 都在进入低层接纳器前拒绝。完整中性账本可以接纳；漏 tick、非中性输入、look 变化、身体偏移和依赖变化都被门禁拒绝。`bind_fixed_successor()` 可以直接绑定预约父证明，没有新增 retime、摘要改写、Session 状态或协议字段。

## D130-2：共用 runner 与确定性实时计算器

交付：

- 将组件和 Fabric 的共同流程提取为一个 runner；
- 计算器适配器使用可注入单调时钟，在下一次交互前补齐空闲 tick；
- anchor 无关的快照、Session／driver／route 和 worker 预热移到取得 live anchor 前；
- raw 结果明确区分 `scheduled_start_missed`、环境失败、夹具失败和产品协议失败。

通过：

- 旧启动结构在手动推进 380 ms 和 1.4 s 时稳定 `window_missed`；
- 新结构把相同的 anchor 无关工作放在 anchor 前，不消耗预约窗口；
- anchor 后推进到 S 之前可以及时派发；推进超过 S 则稳定 `scheduled_start_missed`；
- 组件和 Fabric wrapper 调用同一个 runner，结构测试不得只检查源码字符串。

### D130-2A 结果：确定性实时计算器

D130 专用 `CalculatorRealtimeAdapter` 已实现。它使用可注入的单调时钟，在下一次正式交互前按完整的 50 ms 区间调用现有 `free_tick()`。空闲 tick 继续执行客户端当前租约或安全默认，不增加 observation sequence，也不启动线程或等待真实墙钟。通用 `CalculatorBackend` 的语义没有改变。

旧的正式 Runtime 启动路径在 source anchor 后推进 380 ms 和 1.4 s 时，分别在 movement tick 9 和 30 得到同一请求的 `window_missed`；零延迟仍在 tick 2 `window_applied`。相同手动时间序列的状态、输入记录和事件逐项相同。D130-2B 的共用 runner 尚未实现。

### D130-2B 当前结果：共用阶段顺序与组件正式链

新增的 `run_scheduled_trial()` 统一执行预热、取 live anchor、建立 exact schedule、推进到 `S-1`、接纳、派发和关闭。它不允许把 `[S,S]` 改宽或重新选择更晚的 S，并把本地错过、远端 `window_missed`、协议拒绝、环境失败和夹具失败分开记录。

组件适配器已走正式 Runtime、`RouteAdmitter` 和两段 `JumpGap` 路线。anchor 前注入 380 ms／1.4 s 不消耗预约窗口；K=8 时 anchor 后 100 ms 仍能在 S 应用父动作并完成后继；K=3 时 anchor 后 150 ms 在派发前得到 `scheduled_start_missed/local_before_dispatch`。no-owner 和依赖版本未变化已进入永久接纳检查。

组件与 Fabric 的 D130 wrapper 现在实际调用同一个 runner，不再用源码字符串判断。但正式 D123 Fabric launcher 仍使用历史 D122 循环，尚未提供 D130 的具体 Fabric phase adapter。本批新增夹具与测试已达到 800 行止损线，因此没有继续复制 Fabric 循环，也没有运行 Fabric。D130-2B 只能记为 PARTIAL；接入具体 Fabric adapter 前不得进入 D130-3。

### D130-2C 限定修正与止损

D130-2B 返回结果曾把最后一个控制帧的请求序号当作父动作身份。现在父动作第一次派发后立即冻结 request sequence 和真实 `window_applied` tick，后续帧不会覆盖。组件关闭报告也会分别记录 source、Session、worker 和 Runtime 的释放结果。

route、snapshot、Session、driver 和 worker 已移到最后 fresh anchor 之前。父 proof 和后继绑定依赖 live anchor，仍按设计留在 T 后、S 前；它们的实际耗时以后必须进入 K 的 Windows 计时，不能提前伪造。

新增的正式 D130 Fabric 函数在收到具体 phase adapter 时会调用共用 runner。D130-2C 当时没有 adapter；直接复制历史 D122 的 fixture、teleport 和 session 循环会超过本批约 500 行限制，并形成第二套启动路径，因此复制实现已撤掉。后续 D130-2D 改为提取窄环境 helper。

### D130-2D 结果：窄环境提取与具体 Fabric adapter

历史 D122 循环现把服务器夹具、传送稳定、已知地图、依赖预检和 worker 预热交给 `prepare_fabric_trial_environment()`。旧循环仍调用同一 helper，后半段执行和结果组装未另建副本。

新增的 `FabricScheduledTrial` 实现共用 runner 的七个阶段。正式 probe 增加独立的 `--d130-scheduled-trial` 入口，不改变 `--d123-transport-probe`。预约前的 snapshot 会用 live owner 的依赖历史复核；真实变化或历史不完整会拒绝，不能用当前版本覆盖旧 snapshot。

定向检查 13／13，源码编译和格式检查通过。正式 dispatcher 的假后端入口已走到 D130 runner；没有启动 Minecraft／Fabric。两次选到历史重型组件矩阵的相邻命令均按 fail-fast 有界终止，不记为行为通过。D130-2D 实现等待独立复核；复核通过后才能进入 D130-3。

### D130-2D 限定复审修正

复核发现 Fabric adapter 派发后继后仍继承计算器的同步 receiver 等待。这会在真实 worker 尚未返回时冻结控制循环。修正把这一步提成适配器钩子：计算器维持同步等待，Fabric 立即返回，并由后续正式 `driver.tick` 接收异步结果。永久检查同时覆盖 Fabric 的提交等待和交付等待，二者都不得调用 `wait_for_receiver`。本次不改变 runner 阶段、Session、Java／wire 或动作语义。

独立复核通过后，D130-2 已记为完成。具体 Fabric adapter、正式 probe dispatcher 和组件 runner 共用同一阶段顺序；本结论只覆盖代码路径和组件行为，没有运行 Minecraft／Fabric。

## D130-3：组件矩阵与 Windows 计时

先在 Windows 测量新热路径，不包含 anchor 前的预热。K 按 P99 和两 tick 余量选择，并记录最大值、候选 K 和实际启动等待。若所需 K 超过阶段上限，停止，不提高上限。

组件矩阵至少覆盖：

- 四方向；
- timely、local not dispatched、remote rejected before sampling；
- K 边界、S-1、S、S+1；
- world dependency changed／history incomplete；
- successor 及时、迟到和不返回；
- source、owner、健康和 terminal 完整性。

结果：Windows 正式计时第二次运行有效。100 个样本的 T 后热路径中位数／P95／P99／最大值为 388.1773／392.7192／412.1056／418.2512 ms；前后校准中位数为 391.2837／389.8383 ms，漂移 0.3694%。按 `ceil(P99 / 50 ms) + 2` 冻结 K=11，对应 550 ms 预约。anchor 前准备另报中位数／P95／P99／最大值 1418.2174／1450.2619／1460.0790／1515.0895 ms，不计入窗口。

第一次 100 样本运行的前后校准漂移为 28.1498%，已保留为无效性能运行，不用于选择 K。它不是产品失败。

K=11 的组件矩阵 19／19 通过。四方向及时启动完成；anchor 前 380 ms／1.4 s 不消耗预约；K=0 有类型地在本地错过，K=1 和 K=20 完成；S 与 S+1 均为本地错过；远端窗口错过、协议拒绝、环境失败和夹具失败保持不同类型；后继迟到两帧或不返回时，任务都以 `motion_unsolvable:motion_solver_request_expired` 在中间平台安全、有界结束，健康不下降，来源和资源全部释放。定向 34／34、相邻 25／25 通过。未运行 Fabric。

## D130-4：发布门禁与 Fabric 授权边界

完成受影响测试、Windows 正逆分片、独立 standalone 正逆分片、Java 相邻检查和导出验证。由独立 reviewer 确认后，只授权 smoke，不自动运行 matrix。

结果：D130-4 已完成。受影响与相邻检查 83／83；源码树完整正逆各 219 个模块／2859 项；fresh standalone 导出 3679 个文件，完整正逆各 218 个模块／2835 项；两棵树的 Java 相邻检查各 10／10，Fabric overlay 均通过。四次完整分片的失败、错误、超时、跳过和 cleanup 失败均为 0。中间发现的生产语义记录、旧源码位置断言和 standalone 测试运行时缺口都按 fail-fast 保留原记录，修正后从头重跑。没有运行 Minecraft／Fabric。当前只进入独立复核，不自动授权或执行 smoke。

smoke 必须真实有效 3／3。环境、工具或夹具失败按 D129 修复后重试；产品时序、协议或安全失败停止。只有 smoke 3／3 后才允许一次 matrix。

独立复核已经通过并授权 smoke。第一次正式启动在首个 movement trial 前发现共享环境 helper 没有取得 movement tick，归为 `INVALID_PRETRIAL_RUN/fixture-assembly`。修复把 D122 历史入口已有的有界中性 setup 移入共享 helper；D123、D126、D130 相邻回归 59／59 通过。

第二次正式启动取得 live anchor `T=24`，预约 `S=36`，但父动作组装以 `fixture/solve/budget_exhausted` 停止。父请求没有派发，身体始终着地，health 保持 20，全部来源和资源释放。这次仍是无效夹具运行，不产生产品结论。

根因是 Fabric adapter 取用了 D120 的固定父证明。该证明由 14 tick 助跑的精确输入重放建立，现有动作模板最多表达 6 tick 助跑；adapter 却把对应请求交给 `solve_scheduled_air_transition()` 搜索，并把候选数限制为 1。这个输入按现有搜索接口必然耗尽预算。组件场景使用普通一格跨隙，因此没有覆盖这条差异。

继续前必须另立决定，在下面两种做法中选择一种：

- 增加正式的预约固定证明重放入口。它必须保留 live anchor、K=11 中性前奏和完整重放，不能由 harness 平移 proof；
- 把 Fabric smoke 改成现有求解器能直接生成的场景，并明确它不再验证 D120 固定父证明。

当前有效 smoke 仍为 0／3，matrix 未运行、未授权。

## 止损

- 需要 proof retime、相对时间证书、Java／wire 变化、第二条 worker 管线或新 Session 状态时停止；
- 预约前奏无法用现有输入账本证明时停止；
- 组件与 Fabric 无法共用 runner 时停止；
- 两轮限定修正后仍有清单外退步时停止；
- 工具或环境错误修复后重试，不消耗产品失败额度。
