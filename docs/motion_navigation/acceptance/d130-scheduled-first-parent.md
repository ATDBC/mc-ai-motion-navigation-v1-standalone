# D130 验收：预约首个父动作与统一 trial runner

日期：2026-10-23。状态：**D130-0—D130-4 COMPLETED；Fabric smoke PARTIAL／STOPPED**。

依据：[D130 决定](../decisions/0130-schedule-first-parent-and-share-trial-runner.md)和[实施计划](../stages/d130-scheduled-first-parent-plan.md)。

## 1. 冻结基线

- D123-3：PARTIAL／STOPPED；有效 smoke 0／3；matrix 未运行；
- run-10／run-11：`INVALID_HARNESS_RUN/fixture-scheduling`，无产品结论；
- Windows 只读设计计时：重放 49.8—52.2 ms，绑定 16.4—17.0 ms；
- D124：四方向 58 个正式依赖，旧成功退步 0；
- D122-3：组件 20／20；
- 当前公开 standalone 的 D129 检查因 manifest 绑定未公开 `.log` 而报错；
- 当前计算器和 Java 对同拍默认耗尽事件的顺序不一致。

## 2. 结果表

| 阶段 | 门槛 | 结果 |
|---|---|---|
| D130-0 公开证据 | standalone 可独立重算 D129；mutation 全拒绝 | 通过：公开 4 项；源码完整 50 项；缺失、替换、篡改均拒绝 |
| D130-0 时序模型 | 计算器与 Java 事件顺序一致 | 通过：同拍 `default_exhausted → window_applied`，采样动作不变 |
| D130-1 预约证明 | 四方向 K 边界通过；前奏与依赖 mutation 全拒绝 | 通过：K=0／1／8／20；K=21 有类型拒绝；fixed successor 与 S-1 接纳通过 |
| D130-2A 实时时钟 | 手动时钟确定性复现旧错过；空闲 tick 保留现有客户端输入 | 通过：380 ms／1.4 s 均 `window_missed`；零延迟不变 |
| D130-2B 共用 runner | 组件／Fabric 同 runner；新预约启动有类型终态 | 组件链通过，共用阶段顺序成立 |
| D130-2C 限定修正 | 父身份、关闭证据和 anchor 前静态装配正确 | 通过 |
| D130-2D Fabric adapter | 旧外层窄提取；正式 probe 进入共用 runner | 通过独立复核；未运行 Fabric |
| D130-3 Windows 计时 | 冻结最小 K；报告启动等待和热路径分位数 | 通过：100 样本，P99 412.1056 ms，K=11 |
| D130-3 组件矩阵 | 全部场景有唯一身份、有界终态、零未授权伤害 | 通过：19／19；定向 34／34；相邻 25／25 |
| D130-4 发布门禁 | 源码、standalone、Java、导出全部通过 | 通过：源码正逆 219 模块／2859 项；standalone 正逆 218 模块／2835 项；Java 与 overlay 通过 |
| Fabric smoke | 独立复核通过后运行 3 次；夹具失败不计有效 attempt | PARTIAL／STOPPED：两次无效夹具运行，有效结果 0／3 |
| Fabric matrix | 仅在有效 smoke 3／3 后运行一次 | 未授权 |

## 3. 失败分类

- JDK、缓存、导出、缺文件、夹具装配和 runner 自身错误：保存原始证据，修复后重试；
- 在校准合格环境中，正式预约错过 S：产品时序失败；
- 输入已应用、身体已进入动作、伤害、身份歧义或独立协议拒绝：不能归为无效夹具运行；
- 组件结果不能替代 Fabric 产品结论。

## 4. 证据目录

计划目录：`evidence/motion_navigation/d130-scheduled-first-parent-v1/`。所有运行 append-only。历史 D123 run1—run11 不改写。

## 5. D130-0 结果

公开分类 manifest 位于 `d128/smoke-run-10/classification-manifest.json`。它没有改写原 `manifest.json` 或任何历史日志。validator 默认严格校验公开四项、完整 manifest 的哈希，以及四项记录与完整 manifest 的逐项一致性；源码树可显式启用完整 50 项校验。

TDD 记录和复查结果位于 `evidence/motion_navigation/d130-scheduled-first-parent-v1/d130-0/`：

- 公开 manifest 与时序顺序的 RED 均已保存；
- 直接检查 31／31 通过；
- D122／D123／D129 扩大相邻集合 94／95，通过项没有退步。唯一失败是 `test_unaccepted_cancel_does_not_retire_default`；同一测试在未修改的 `bed060a3` 上也稳定失败，因此不归因于 D130-0；
- standalone 导出配置检查 39／39 通过；
- fresh standalone 的导出、verify 和 D129 重算结果记录在本阶段证据中。

D130-0 没有运行 Minecraft／Fabric，也没有修改 Java、wire、Session、运动求解或 D122 Fabric runner。

## 6. D130-1 结果

正式入口 `solve_scheduled_air_transition()` 使用 source anchor `T` 和 exact window `[S,S]` 计算 `K=S-T-1`。它没有平移旧 proof。K 大于 0 时，正式 preparation 保存 T、T+1 到 S-1 的全部中性输入、投影输入、状态、依赖和资源事实；父 proof 的入口为 S-1。K=0 与旧求解结果逐项相同。

冻结的阶段上限是 K=20。K=21 返回 `INVALID_INPUT/scheduled_start_prelude_limit`。多拍窗口返回 `INVALID_INPUT/scheduled_start_requires_exact_window`。既有普通 preparation 仍由原 5 tick 上限约束。

接纳验证走正式 `RouteAdmitter.admit_verified_motion()`。它先用 proof 的 dependency versions 检查 live world owner；真实变化和 history incomplete 都拒绝。随后才调用现有 `MotionCandidateAdmitter` 检查 neutral ledger 和入口状态。完整账本在 S-1 接纳；缺一个前奏 tick、应用非中性输入、同区间改变 look、身体位置偏移或依赖格变化均拒绝。只手改 proof anchor tick 会触发现有不可变契约。

验证结果：

- D130-1 定向测试 10／10；
- 定向与核心相邻测试 70／70；
- B10 接纳、设计量尺和交付相邻测试 93／93；
- 独立审查限定修正与相邻检查 153／153；
- standalone 导出配置测试 39／39；
- fresh standalone export 与 verify 见 `d130-1` 紧凑证据。

D130-1 没有修改 `motion_candidate`、Session、Java、wire、D122／D123 runner，也没有运行 Minecraft／Fabric。D130-2A 随后完成，D130-2B 尚未开始。

## 7. D130-2A 结果

新增的适配器只包住组件计算器。它在下一次 Runtime backend 调用前补齐已经过去的空闲 tick。补 tick 直接调用现有 `free_tick()`，因此当前租约和安全默认照常采样，中间不会生成 Python observation。

正式 Runtime 路径的结果：

- anchor 后经过 380 ms：旧 `[T+1,T+1]` 请求在 tick 9 `window_missed`；
- anchor 后经过 1.4 s：同一请求在 tick 30 `window_missed`；
- 未经过额外时间：请求仍在 tick 2 `window_applied`；
- 安全默认处于活动状态时，100 ms 空闲时间产生两次潜行采样，observation sequence 不变；
- 相同手动时间序列重复两次，最终状态、采样输入、回执事件和记录逐项相同。

定向检查 4／4，通过的相邻集合 50／50，standalone 配置 39／39。包含 `test_d122_python_timing_repair` 的扩大集合为 64／65；唯一失败 `test_unaccepted_cancel_does_not_retire_default` 已在 D130-0 对照中确认是当前基线已有问题，本阶段没有改动对应代码。

D130-2A 没有修改通用 `CalculatorBackend`、Session、Java／wire、运动接纳、规划器或历史证据，没有运行 Fabric。D130-2B 仍需提取组件与 Fabric 共用的 trial runner。

## 8. D130-2B 当前结果

共用 runner 对阶段顺序和结果分类负责。计算器与 Fabric wrapper 都直接调用它。runner 会核对 `S=T+K+1` 和 `[S,S]`，并在 S 前发现过期时返回 `scheduled_start_missed/local_before_dispatch`。远端 `window_missed`、其他协议拒绝、环境错误和夹具错误不会合并成同一种结果。

组件正式链使用项目自己的 Runtime、已知地图、预约证明、正式 `RouteAdmitter`、固定后继和两段 `JumpGap` 路线。结果如下：

- anchor 前 380 ms、1.4 s：都在新 anchor 后重新预约，并在 S 启动；
- K=8、anchor 后 100 ms：父动作在 S 应用，后继完成；
- K=3、anchor 后 150 ms：派发前稳定返回 `scheduled_start_missed/local_before_dispatch`；
- 预约窗口被改宽或 start tick 被改晚：归为 `invalid_harness/fixture/schedule_identity`；
- 正式接纳的 versioned `UNCHANGED` 通过，缺少 live owner 拒绝。

D130 定向检查 23／23；D116 相邻检查 6／6；standalone 配置 39／39。完整 D123 测试模块会在 `setUpClass` 重跑原 36 场组件矩阵，单独选择结构测试也会触发整套运行。本批按 fail-fast 规则在两次长跑后终止，没有把中断记录当成通过。

本阶段没有运行 Minecraft／Fabric。当前正式 D123 Fabric launcher 仍使用旧 D122 trial loop；D130 只交付了共用阶段 runner、正式组件适配器和 Fabric wrapper 入口。新增代码与测试已达到本批 800 行止损线，因此 D130-2B 保持 PARTIAL，D130-3 尚未授权。

## 9. D130-2C 限定修正

组件父动作在 tick 10 使用 request sequence 9，但旧结果行会被后续帧覆盖成 sequence 41。修正后，第一次派发即保存 sequence 9 和实际 `window_applied` tick 10。关闭报告也不再为空；source、Session、worker 和 Runtime 四项都分别确认成功。

route、snapshot、Session、driver 和 worker 已在最后 fresh anchor 前存在。父 proof 与后继绑定继续使用 live anchor，并留在预约前奏内完成。这个边界符合 D130 决定：只有与 anchor 无关的工作前移。

正式 D130 Fabric 函数在注入 phase adapter 时实际调用 `run_scheduled_trial()`。当前没有合格的具体 adapter；默认调用会明确拒绝，而不会悄悄回到旧 D122 loop。尝试直接复制旧循环时，预计改动超过本批约 500 行，并会重复 fixture、teleport 和 session 组装，所以已按止损规则撤回。

定向检查 16／16。D130-1 与 D116 相邻检查在测试选择器写错前完成 17／17；错误命令和随后有界终止的重型 D123 运行保留为工具记录，不算通过。证据见 `evidence/motion_navigation/d130-scheduled-first-parent-v1/d130-2c/`。没有运行 Minecraft／Fabric，D130-3 仍未授权。

## 10. D130-2D 结果

`prepare_fabric_trial_environment()` 从历史 D122 循环提取服务器夹具、传送稳定、已知地图、依赖预检和 worker 预热。历史循环继续调用该 helper，后半段控制与结果组装不变。D130 的 `FabricScheduledTrial` 复用同一环境结果，并把七个阶段交给 `run_scheduled_trial()`。

正式 probe 新增独立的 `--d130-scheduled-trial`。测试从正式 dispatcher 进入 D130 runner；默认正式入口会构造具体 Fabric adapter。预约前 snapshot 在绑定父动作前用 live owner 的依赖版本检查，`CHANGED` 已有永久负例。

结果边界：

- D130 定向检查 13／13；
- 四个相关脚本 `py_compile` 和源码 `git diff --check` 通过；
- 代码净增严格停在 400 行范围；
- 两次历史重型相邻运行分别在 90 秒和 30 秒有界终止，只保存为工具记录；
- 没有运行 Minecraft／Fabric，不能据此声明实机通过。

证据位于 `evidence/motion_navigation/d130-scheduled-first-parent-v1/d130-2d/`。独立复核通过前，D130-3 仍未授权。

## 11. D130-2D 限定复审修正

独立复核发现，Fabric adapter 虽然没有同步生成后继结果，但仍继承了计算器的 `wait_for_receiver(timeout=10)`。真实 worker 需要数百毫秒时，这会冻结控制循环，后续 `driver.tick` 也无法继续。

修正只把派发后的等待提成 `_wait_for_successor_delivery()`：

- 计算器仍等待 receiver，保持确定性组件语义；
- Fabric 的提交等待和交付等待都立即返回；
- Fabric 继续逐 tick 调用正式 driver，由 receiver 异步送达后继结果。

缺少 Fabric 覆盖方法时，新增 RED 会因 `AttributeError` 失败。修正后，共用 runner 15／15、D130 合并定向检查 26／26。没有运行 Minecraft／Fabric，也没有修改 Session、Java／wire、运动逻辑或规划器。证据位于 `evidence/motion_navigation/d130-scheduled-first-parent-v1/d130-2e/`。D130-3 继续等待独立复核。

独立复核确认 D130-2 完成，并只授权组件矩阵与 Windows 计时，不授权 Fabric。

## 12. D130-3 结果

Windows 第一轮 100 样本计时的前后校准漂移为 28.1498%，超过量尺运行前冻结的 20% 可比上限。该运行保留在 `windows-timing-100.json`，分类为无效性能运行，不用于选择 K。这个 20% 只判断同一次性能运行能否比较，不改变产品门槛。

第二轮保存了全部逐样本数据。结果如下：

- T 后热路径：100 个样本，中位数 388.1773 ms，P95 392.7192 ms，P99 412.1056 ms，最大值 418.2512 ms；
- anchor 前准备：中位数 1418.2174 ms，P95 1450.2619 ms，P99 1460.0790 ms，最大值 1515.0895 ms；
- 前后校准中位数 391.2837／389.8383 ms，漂移 0.3694%；
- `ceil(412.1056 / 50) + 2 = 11`，因此冻结 K=11，首动作预约等待为 550 ms；
- K 没有超过阶段上限 20。

K=11 的组件矩阵 19／19 通过。四个方向的父动作都在 S 生效并完成后继。后继迟到两帧或永不返回的四个场景均在中间平台安全、有界失败，原因为 `motion_unsolvable:motion_solver_request_expired`；健康没有下降，driver source、前奏 source、Session、worker 和 Runtime 均释放。S、S+1、本地未派发、远端 `window_missed`、协议拒绝、环境错误和夹具错误保持不同类型。

K=21 的 typed 拒绝、世界依赖 `CHANGED`／`HISTORY_INCOMPLETE`／no-owner／`UNCHANGED`、漏 tick、非中性输入、look 改变和状态偏移由同一最终字节的 34 项定向检查覆盖；D116 相邻集合与 runner 合计 25／25。

本阶段没有运行 Minecraft／Fabric。组件通过不能替代实机 smoke，也没有授权 matrix。

## 13. D130-4 发布门禁

最终 Windows 结果如下：

- 受影响与相邻检查 83／83；
- 源码树完整正序、逆序各 219 个模块／2859 项，用时 2211.2313／2147.4540 秒；
- fresh standalone 导出并校验 3679 个文件；
- standalone 完整正序、逆序各 218 个模块／2835 项，用时 1848.4399／1851.3523 秒；
- 源码树和 standalone 的 Java 相邻检查各 10／10；
- 两棵树的 Fabric overlay `compileJava processResources` 均通过；
- 四次完整分片均为零失败、错误、超时、跳过和 cleanup 失败。

发布门禁先后发现三类非产品问题，并按 fail-fast 停止、保留、修正后从头重跑：

1. D130 修改了 `motion_solver.py` 和 `route_admission.py`，但 D122／D123 的生产语义链仍止于 D124。当前链明确保存 D122 历史记录、D124 前序记录和 D130 当前记录，共 33 个生产文件。
2. D123、D126 的测试仍按重构前的源码位置检查预热和已知地图注入。修正没有删除保护条件：正式 runner 必须调用 `prepare_fabric_trial_environment()`；helper 必须创建并调用预热器，也必须把测试已知地图写入同一个 Runtime owner。
3. source-only standalone 按设计不导出 `.venv`、`.gradle` 和构建产物。完整测试需要仓库固定 OpenJDK 21、JNI 头文件和离线 Gradle 缓存。发布检查把同一 OpenJDK 包的 495 个文件和同一缓存暂存到 verify 明确忽略的目录；Java、javac、JNI 和 canonical Java 的身份仍来自同一仓库环境。它们不进入 3679 个导出文件的哈希。

一次 Java overlay 命令还因输出路径写错而成为 `INVALID_TOOL_RUN`，正确命令随后通过。以上停止记录均保留在 `evidence/motion_navigation/d130-scheduled-first-parent-v1/d130-4/`，没有改写成通过。

D130-4 只证明当前代码和独立源快照满足发布门禁。没有运行 Minecraft 或 Fabric。下一步是独立复核；复核通过后只授权 3 次 smoke，不自动运行 matrix。

独立复核随后发现，standalone 原先把 `d130-4/` 整个证据目录也选入快照。每新增一份导出或复核日志，下一次快照就会多一个文件，因此所谓“最终文件数”无法稳定。限定修正保留仓库中的全部原始记录，但把 `d130-4/` 从 source-only 快照排除。快照改为携带三份稳定的公开记录：发布门禁摘要、生产语义哈希和夹具语义哈希。公开摘要绑定仓库原始证据 manifest 的 SHA-256。这样后续复核日志不会反过来改变被复核的快照。

修正后的正式选择器选中 3662 个源文件。加上 `EXPORT-METADATA.json` 后，`verify` 报告 3663 项；再加上不会给自身写哈希的 `SHA256SUMS.txt`，磁盘上的完整快照固定为 3664 个文件。原始 D130-4 失败和通过记录没有删除，也没有改写成通过。

## 14. Fabric smoke 结果

独立复核通过后开始运行 smoke。当前有两次无效运行，有效结果仍为 0／3。

第一次运行在首个 movement trial 前停止。D130 的 concrete adapter 直接调用共享环境 helper，而 helper 当时假定调用方已经取得 movement tick。D122 历史循环在 helper 外完成这一步，所以组件和旧路径都没有暴露缺口。运行结果为 `sessions=[]`，没有派发父动作，cleanup 全部通过。该运行归为 `INVALID_PRETRIAL_RUN/fixture-assembly`。

限定修正把旧循环已有的 setup 规则移入共享 helper：最多推进 6 次中性控制帧，直到正式观察带有 movement tick。永久行为检查先在旧代码上得到 RED，修正后转绿；D123、D126 和 D130 六个相邻模块共 59／59 通过。旧 D122 调用方传入已有 movement tick 的 frame，行为不变。

第二次运行已经取得 live anchor `T=24`，计算出单拍窗口 `S=36`，但在父动作派发前得到 `fixture/solve/budget_exhausted`。身体停在 `(0.5, 64.0, -5.17)`，保持着地，health 从 20 到 20；parent 没有 dispatch，close report 中 source、driver source、Session、worker 和 Runtime 全部释放。因此它仍归为 `INVALID_PRETRIAL_RUN/fixture-assembly`，不产生产品结论。

只读归因确认，问题不在 K=11 或真实客户端时序。Fabric adapter 使用的 D120 固定父证明通过 14 tick 助跑的精确命令重放建立；源码注释也明确说明现有模板不能表达这段输入。当前模板最多允许 6 tick 前置输入，而 adapter 把相应请求交给 `solve_scheduled_air_transition()` 搜索，并设置 `max_candidates=1`。因此它在派发前稳定耗尽候选预算。组件适配器使用普通一格跨隙，没有执行这条组装路径。

本轮没有把固定 proof 的 tick 直接平移，也没有扩大窗口、修改 Java／wire 或继续运行后续 smoke。正确修法需要先决定：增加正式的预约固定证明重放入口，或缩小 Fabric smoke 的产品含义并改用现有求解器能生成的场景。有效 smoke 达到 3／3 前，matrix 继续禁止。

原始和分类证据位于 `evidence/motion_navigation/d130-scheduled-first-parent-v1/fabric-smoke-v1/`。
