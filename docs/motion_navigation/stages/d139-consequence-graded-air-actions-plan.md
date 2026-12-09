# D139 计划：空中动作按后果分级

决定见 [D139](../decisions/0139-grade-air-actions-by-consequence.md)。分支 `claude/route-reset`。

## 1. D139-1：安全类动作放宽起跳窗口

| 步骤 | 内容 | 谁做 |
|---|---|---|
| 1 | 只读确认：哪些代码假定窗口最多 2 tick（求解契约、准备、接纳、执行器的迟到变体选择），列出位置 | Codex（T28 的第一部分） |
| 2 | 只对 JumpUp 放宽：请求窗口 `[B+n+1, B+n+W]`，W 取 2、3、4；每个起跳 tick 都由现有回放证明；证明不出的 tick 截掉，窗口只保留能证明的连续前段 | Codex（T28） |
| 3 | 模拟对比 W=2/3/4：停过台阶、终态 tick、伤害、单次求解耗时、候选数 | Codex（T28） |
| 4 | 选定 W，跑 Fabric 10 条地形 | 主导者 |

停止条件：
- 放宽窗口需要改变严格类动作的行为，或者需要减少证明内容。
- 模拟中任何地形新增失败或伤害。

## 2. D139-2：入口范围证明（待定）

等 D139-1 的数据出来再决定是否做。前提是先写出保守的物理论证：入口范围内任意状态起跳都安全，论证不能依赖抽样。

## 3. 进度记录

### 3.1 D139-1 实现与第一次 Fabric（`6fccf411`、`939d4f69`）

T28：JumpUp 的起跳窗口最多 3 tick（`SAFE_ACTION_START_TICKS`）。每个起跳 tick 都由完整的迟到回放证明；某个 tick 证明失败时，窗口截到已证明的连续前段，不少于原来的 2 tick。JumpGap、ControlledDrop 仍为 2 tick。窗口会经 `first_effect_window` 发给客户端，Java 端没有宽度限制，所以 wire 和 Java 都没改。

modeled 模拟中，W=2／3／4 的 30 次运行全部成功、零伤害。W=3 让 hill-pyramid 从 1/5 降到 0/5，其余地形不变；W=4 让 hill-switchback 多停一次。JumpUp 每次求解的平均模型耗时为 23.5／34.3／44.8 ms。选定 W=3。

附带：D134 冻结哈希的绑定测试改为 skip，原因见 D139 决定文档。

Fabric（`artifacts/fabric-deployment/20261024T081808722419Z-ba5c6e43`、`…082000696592Z-edd4d05e`）：10／10 成功、零伤害。停过的台阶：gap-walk-gap 1/2、gap-gap-2 1/2、gap-gap-1 2/2、gap-then-up 1/2、down-then-gap 1/1、hill-switchback 5/8，其余为 0；hill-pyramid 0/5。

比 D138 6.6／6.7 差，但逐请求时序（`.tmp/d139-timing/`）显示原因不在窗口：
- 每条地形**第一个**求解请求的 submit→start 为 80—130 ms，hill-switchback 为 317 ms。上一轮是 12—48 ms，switchback 为 221 ms。
- 第一跳因此缺少起步余量。switchback 的超窗又把送达估计抬到 5，随后两跳出现中性等待。
- JumpGap 没有改动，也一样变差，说明这是首请求延迟的波动。
- W=3 让 JumpUp 计算从约 30 ms 增加到约 48 ms，符合预期。

首请求延迟已成为 Fabric 上停顿的主要可变来源，原因待查（T29）。D139-1 是否带来实机收益，要等这个干扰去掉后再判断。

### 3.2 首请求延迟的根因与修复（`fe480c64`）

T29 在本地复现后，用对照实验排除了几种解释：feeder 线程首次启动只占约 0.2 ms；首请求只有约 11 KB；本地复现中规划与求解没有重叠。GC 会造成偶发长尾，但不是主因。根因是 `NavigationSession` 到接纳第一条需要后台求解的路线时，才创建 `MotionSolverWorker`；第一个请求提交时，子进程仍在启动和导入。T29 加的 389 行生产诊断没有合并，diff 留在 `.tmp/codex-T29/production-diagnostics.diff`。

T30：在共用的规划入口提前创建 worker（`navigation_session.py` 中创建 `PlanningCoordinator` 之前），接纳时的创建保留为兜底。本地首请求 submit→start：hill-switchback 从 253—256 ms 降到 12—42 ms，gap-walk-gap 从 40—47 ms 降到 4—5 ms。现有测试中，只有 `test_runtime_navigation_verified_handoff` 的夹具需要把 worker 类的替换提前到 `driver.start()` 之前。

Fabric（`artifacts/fabric-deployment/20261024T090224246959Z-2c3c038a`、`…090424295797Z-772648ff`；时序见 `.tmp/d139-timing/`）：10／10 成功、零伤害。所有首请求的 submit→start 约为 2 ms。停过的台阶：gap-gap-1 1/2、down-then-gap 1/1、hill-switchback 2/8，其余为 0；hill-pyramid 0/5。

这与 modeled 模拟（W=3）基本一致，与 D138 第 6.6／6.7 节相当。剩下的停顿：
- hill-switchback 两次：都发生在拐弯台阶上，紧接在预热请求立即返回 `hard_conflict` 之后（与 T23 的 E11／E12 同类，准备前缀碰墙）。模拟中能复现，下一步可以在模拟里低成本处理。
- down-then-gap：ControlledDrop 求解约 230 ms，仍然超窗（见 D138 第 6.7 节）。

D139-1 在 Fabric 上目前看不出额外收益（这几条地形在 JumpUp 上已经很少超窗）。它的作用是让一格上升多容忍 1 tick 的送达抖动，保留。

### 3.3 一格上升的准备前缀允许贴墙（`26828cb0`）

T31 在 modeled 模拟中确认：hill-switchback 的两次停顿都在拐弯台阶上，原因是 `_submit_action` 生成的 2 tick 中性等待前缀中，身体还带着侧向速度，贴着下一级台阶的侧面滑行（例如 (0.066, 0.054) → (0.036, 0) 格／tick），被 `preparation_horizontal_collision` 立即判为 `HARD_CONFLICT`，随后重新求解。协调器的移动预热没有因碰撞被截断，所以没有改动。

修改：`_prepare_air_transition` 对安全类（`_is_safe_action`，与迟到前奏共用同一个判断）允许地面贴墙，前提是着地、脚的高度与 anchor 相同（`abs_tol=1e-7`），其余检查和完整回放都不变。JumpGap、ControlledDrop 仍按原规则。modeled 模拟：hill-switchback 2/8 → 0/8，其余地形不变，全部零伤害。

Fabric（`artifacts/fabric-deployment/20261024T095154336994Z-4f3feef6`、`…095351954986Z-0af07dca`）：10／10 成功、零伤害、交付时延全部 1 tick。停过的台阶：

| 地形 | 停过的台阶 |
|---|---|
| flat、gap-walk-gap、gap-gap-2、gap-gap-1、steps-up、gap-then-up、up-then-gap | 0 |
| hill-switchback | 0/8 |
| hill-pyramid | 0/5 |
| down-then-gap | 1/1（ControlledDrop 求解约 230 ms，仍然超窗） |

除了起步规划等待（5—15 tick）和受控下落这一处，10 条地形在 Fabric 上都能连续通过，不停顿。

### 3.4 受控下落进入安全类（`b1dcf4a7`、`6a23dc8a`）

安全类的定义改为以任务伤害额度为界（见 D139 决定文档的补充）。T32 的内容：
- 受控下落与一格上升共用 3 tick 的起跳窗口。
- 拆成两个判断：`_allows_extended_start_window`（JumpUp、ControlledDrop）和 `_allows_ground_wall_contact`（只有 JumpUp）。
- 受控下落的预热前缀至少 4 tick。

modeled 模拟：首次下落求解从 2438 步（268 ms）降到 1047 步（115 ms），因为入口更靠近边缘，所需的 pre ticks 更少。down-then-gap 终态从 61 提前到 54。落差 4 格（预计伤害 1 点）的下落：额度为 0 时以 `damage_budget_exceeded` 失败，额度为 2 时成功，三个起跳变体的预计伤害都是 1 点。

`test_navigation_design_metrics`（D073 动作接口量尺）有两项失败，原因是 D138／D139 在协调器和执行器里新加了 `MotionSolveKind` 分支：T8 的可稳定种类、T22／T32 的预热前缀下限、T28 的窗口上限。这些规则已移到 `motion_solver.py` 的 `entry_state_can_settle`、`minimum_prewarm_prefix_ticks`、`widest_start_window_ticks`，量尺恢复通过。`test_modeled_course_waits_for_verified_motion` 改用 10 倍耗时的模型，不再依赖当前产品还有停顿。

Fabric（`artifacts/fabric-deployment/20261024T104252444448Z-8e5506a2`、`…104453797184Z-082b06fc`）：10／10 成功、零伤害。除 down-then-gap 1/1 外，所有地形停过的台阶均为 0。

down-then-gap 剩下的这次停顿，原因已不在窗口或求解耗时。modeled 轨迹显示，下落命令本身是：前进 2 tick，然后松键在边缘上滑行到几乎停住（0.118 → 0.002 格／tick，7 tick），再几乎竖直地掉下去，落地后才重新起步。配置（`verified-height-transitions-v1.json` 的 `controlled_drop`）里 54 个模板的 `post_action_axis` 都是 0 或 -1，没有“继续往前走下去”的模板。这是动作设计本身偏保守，下一步处理。

### 3.5 一格下落直接走下边缘（`1861e0d8`）

T33 给 `controlled_drop` 新增 10 个向前模板（`pre=0` 配 `post=1`×1—8，以及 `pre=1、2` 配 `post=1`×8）。原有 54 个模板保留。一格下落按 JumpUp 的排序键优先尝试向前模板；更高的下落保持配置顺序。

一开始让所有下落都优先尝试向前模板，结果 `test_motion_start_delivery` 的 seed=9（5 格下落、晚交付）从成功变成失败，用时 93 → 117 tick。根因（T33b，`.tmp/codex-T33/followup/root-cause.md`）是一个与模板无关的执行器问题：
- 一条输入晚到，进入输入失联恢复。
- 恢复流程要等身体完全停稳才检查落地是否完成（`motion_candidate.py` 约第 1921 行），而路线执行器只在 `INPUT_LOST` 时做这个检查（`action_route_executor.py` 约第 1509 行）。
- 身体在 tick 63、64 已经落地，出口检查也已通过；等到停稳时（tick 65），它已经滑过下一段的入口上界（z=4.114 > 4.1），于是被送回旧入口，又从下面申请一次下落。旧模板落地时几乎没有速度，所以一直没有暴露这个问题。

两种修法都试过：
- A：出口检查一通过就完成，但要在执行器里新增动作类型分支，违反 D073 量尺。
- B：只让一格下落优先尝试向前模板。

选了 B：399 个现有场景零退步，modeled 10／10。**遗留问题：输入失联恢复要等停稳，可能错过合法出口。多格下落和其他落地时仍带速度的动作都可能受影响，需要另行设计。**

Fabric（`artifacts/fabric-deployment/20261024T115231403664Z-961dfd9d`、`…115424540956Z-dbe3b937`）：10／10 成功、零伤害、交付时延全部 1 tick，**10 条地形停过的台阶全部为 0**。down-then-gap 终态 204 → 192。现在唯一的停顿，是起步前 6—17 tick 的规划等待。

### 3.6 输入失联恢复在出口通过时交还（`725d29ed`）

T34：输入失联后的恢复，只要完整出口检查（`_state_satisfies_verified_exit`）通过就交还控制，不再等身体停稳；主动取消仍然等停稳。没有新增动作类型分支。423 次现有运行零退步，其中 6 次缩短 3—5 tick；seed=9 在推广向前模板后从 117 tick 失败变为 90 tick 成功。但 seed=97 在推广后从 91 tick 变成 106 tick，所以“只有一格下落优先向前模板”的限制保留。

`test_action_entry_late_hardening` 的 `test_input_loss_recovery_preserves_the_original_safe_landing_prefix` 在 T34 之前就失败：它比较历史轨迹前缀，T33 的新模板改变了轨迹。

### 3.7 起步等待：常驻 worker；首轮规划余量不变（`b90074bd`）

T36 查明：起步等待主要来自每条地形新建 `PlannerWorker` 进程（约 480—550 ms），计算本身只有 11—49 ms。实际的伙伴是常驻的，所以 T37 让 Fabric runner 在所有地形之间共用一对 worker，测量口径与常驻 bot 一致。

T37 同时评估了首轮规划余量 1 → 2：折返山起步等待 3 → 0 tick，但首轮计算变成 3.6 倍，并且搭桥流程有 20 项测试退步（`REQUIRES_INTERACTION` 变成 `NEEDS_INFORMATION`）。默认值保持 1。

### 3.8 新增 7 条地形的 Fabric 结果

T35 新增 7 条地形（`tests/sim/continuity_courses.py`）。Fabric runner 修了两处夹具问题（`dd8c2bc1`）：目标与伤害额度要用同一个风险策略；上一条地形的方块被清除之前，客户端可能先把身体推出去，传送没到位时重发。

Fabric（`artifacts/fabric-deployment/20261024T123936308157Z-f53ee289`、`…124515905024Z-6fb83099`，后者使用共用 worker）：

| 地形 | 结果 | 停过的台阶 | 起步等待 tick |
|---|---|---|---|
| up-down-alternate | 成功，零伤害 | 0 | 4 |
| long-mixed | 成功，零伤害 | 0 | 16（独立 worker） |
| slab-steps | 成功，零伤害 | 0 | 0 |
| drop-2 | 成功，零伤害；边缘观察停 3—4 次 | 0 | 7（独立 worker） |
| drop-4-budget | 成功，伤害 1／额度 2 | 0 | 0 |
| hill-descent | 失败：`edge_probe_acquisition_timeout` | — | 4 |
| irregular-field | 失败：ControlledDrop `needs_state / entry_velocity_direction` | 1 | 12 |

与 modeled 模拟一致。两处失败和多格下落的边缘观察停顿，分别交给 T38（调查落点观察）和 T39（受控下落的入口速度方向）。

### 3.9 两处新地形失败的修复（`803e40aa`、`59c02f3a`）

- T39：受控下落可以先停稳、对齐，再重新求解（`entry_state_can_settle` 加入 CONTROLLED_DROP）。入口速度方向检查保留，JumpGap 不变。三组实验（只加 settle／只去方向检查／两者都做）停过的台阶总数相同，按改动最少选第一种。
- T41：hill-descent 的超时不是证据问题。T38 查明，第一段下落落地后，第二段的边缘观察在 t26 就取得了证据，t40 已 ready；但 ready 的 probe 每帧都返回保持输入，已落地的第一段下落一直走不到出口检查，而后继入口只接受 Walk。修正后，已落地、需要安全交接的动作先按正常流程完成，再进入下一段（`navigation_session.py` 4 行）。

modeled：17 条全部成功。hill-descent 终态 155 tick，后面 2 格、3 格下落仍然各做一次完整的边缘观察。

### 3.10 17 条地形的 Fabric 结果（共用 worker）

`artifacts/fabric-deployment/20261024T132134309104Z-1bdfa8e3`、`…132349614353Z-f11c62d8`、`…132608122333Z-a0b3b59f`、`…132837746918Z-2f0b2f3c`。运行时 T43 的 Codex 正在同一台机器上跑模拟，CPU 有负载。

- 17 条都至少成功一次，零伤害（drop-4-budget 伤害 1，额度 2），交付时延全部 1 tick。
- 停过的台阶：irregular-field 1，其余全部为 0。
- 起步等待：0—6 tick；hill-switchback 11、irregular-field 12（原来独立 worker 时为 6—17）。
- hill-descent 162 tick、grounded stop 8 次，drop-2／drop-4 各 3 次，都来自多格下落的边缘观察（T43 处理）。
- **hill-switchback 在第 2 批中失败一次**：`planning_timeout_retry_exhausted`。它第一次规划 `no_known_route` 后扩大范围重新规划；扩大后的规划在空闲机器上约 220—270 ms，这次两次都超过 0.5 s 的规划时限（`maximum_planning_seconds`）。超时后的重试会丢掉已做的计算，用同样的时限从头再来，所以机器持续变慢时一定失败。第 4 批中它排在第一个，成功，起步 11 tick。

### 3.11 接近时预看落点（`b5b5d8c6`；默认关闭 `b817dba8`）

T43：当前动作是 Walk、下一段是需要落点证据的下落、落点在 4.5+1 格以内且普通证据还不满足时，每帧请求落点格，并把相机向下转（已验证前缀、预求解、正在求解时不转）。普通证据一旦满足，前置条件直接 READY，不启动边缘观察；边缘观察保留为兜底。modeled：drop-2 104 → 83 tick，不再需要边缘观察；17 条无退步。依赖边缘观察路径的 26 个旧测试方法改为 `landing_preview=False`，断言不变。

Fabric（`artifacts/fabric-deployment/20261024T143915898623Z-6e4bc416`）上没有效果：drop-2 仍然启动边缘观察，102 tick。落点格 `(0,98,4)` 在接近途中一直是 `visible_air`，但 `lower_region_visible=false`。站在台面上时，台面边缘挡住两格深落点格的下部，只有很靠近边缘才看得到；模拟传感器在这一点上比 Fabric 宽松。另外，信息 look 因为一直看不到目标而持续低头，到 68° 才停，边缘观察又把 68° 记成要恢复的俯仰角。

因此预看默认关闭（会话和模拟 `Scenario` 都是 False），代码保留。T45 先让模拟的“下部可见”与 Fabric 原生传感器一致，再重新评估。

### 3.12 第二次 17 条 Fabric（空闲机器，含 T39／T41／T43）

`…143518820641Z-36468940`、`…143717521703Z-80233369`、`…143915898623Z-6e4bc416`、`…144137471733Z-d4f1d598`：16／17 成功、零伤害（drop-4-budget 1／2），交付时延全部 1 tick。停过的台阶只有 irregular-field 1。hill-descent 155 tick（之前失败）。

hill-switchback 又一次以 `planning_timeout_retry_exhausted` 失败，仍是第 2 批第 4 条，这次机器空闲。T37 之前每条地形新建 worker 时，它在这个位置一直成功；排在一批第 1 条时也成功。所以问题跟共用的规划进程有关，不是负载，交给 T44。

### 3.13 规划时限 0.5 s → 1.0 s（`e7851e8a`）

T44 在本地复现了共用规划进程时的超时：扩大范围的规划在约 456 ms 完成，但时限检查发生在接收结果之前，结果被当作过期丢弃，重试又排在同一个 FIFO 后面。只把“先接收”提前不够，因为共用的异步生命周期按接收时间判过期。最后改为把时限放宽到 1.0 s，理由写在 D139 决定文档的门禁调整中。共用顺序本地复现 3／3 成功。共用进程让这次规划多花约 60 ms，原因未查。

Fabric 第 2 批重跑（`artifacts/fabric-deployment/20261024T151042660874Z-9c5b3d1d`）：5／5 成功，hill-switchback 排第 4 条，起步 12 tick。加上 3.12 的第 1、3、4 批，**17 条地形在 Fabric 上全部成功、零伤害（drop-4-budget 1／2），只有 irregular-field 停过 1 个台阶**。

### 3.14 模拟传感器与 Fabric 对齐（T45，未合并）

T45 找到 Fabric 判定落点格“下部可见”的原生规则（`deployment/surface-depth-diagnostic/native/geometry.hpp` 约 79 行）：空气格朝向相机的连续表面扣除遮挡后，可见面积 > 1e-5，且剩余部分有顶点低于 `cell_y + .25`。模拟原来在格子内取固定点，比它宽松。按原生规则改写模拟后，Fabric 上 drop-2 接近阶段的 125 条查询全部一致（原来 61 条不同）。

结论：在 Fabric 规则下，两格深落点格的下部要到边缘观察横移到角落（t517，x≈1.005，pitch≈68°）才第一次可见。预看在 17 条地形上不减少完成时间、停顿或边缘观察，只让 drop-2／drop-4 首次合格证据提前 1 tick。**预看保持默认关闭；多格下落的停顿要靠缩短边缘观察本身（例如取证后不返回入口，直接从角落求解），而不是提前看。**

模拟改动没有合并，保存在分支 `claude/d139-T45`（`8014a85d`），证据在 `.tmp/codex-T45/`。原因：
- `test_sim_visual_air_query_short_circuit` 的 72 项断言比较的是模拟快速路径与旧的取点参考实现，需要换成新参考；
- D063 冷启动不再行走：身体所在格在原生规则下是 `outside_view`，规划一直等当前支撑的信息。Fabric 上这些格子由接触发现（`discoverContacts`）补上，模拟没有模拟这条路径。只对齐一半会让模拟在另一处失真。

### 3.15 里程碑发布（2026-10-25）

T40 调查记录链和先例，T46 写入 `evidence/motion_navigation/d139-consequence-graded-air-actions-v1/production-semantic-hashes.json`（D138／D139 改动的 8 个生产文件，前驱 D134），把 D122 绑定和 F2 读取链延长到 D139，并更新导出清单。D134 绑定测试取消 skip。历史记录未改。

完整门禁（`release-gates/summary.md`）：Java 相邻 14／14；本地导出与 verify 通过；源码树正序 240／251、逆序 238／251。T47 逐个二分 13 个失败模块：没有真实退步；4 个是本阶段有意改变后过时的测试，其余是夹具和资源问题（T30 提前创建 worker 后，测试漏关的进程更多）。修正后 12 个模块正逆序通过；`test_d123_fabric_transport` 用时 330 s，超过分片默认 300 s 上限，900 s 上限下通过，与 D137 时相同。导出快照的正逆序只在推送公开仓库前需要，这次没跑。

**D139 阶段结论**：17 条普通地形在 Fabric 上全部成功、零伤害（drop-4-budget 1／2），只有 irregular-field 停过 1 个台阶；起步等待 0—12 tick。剩下的主要停顿是多格下落的边缘观察（每次约 24 tick，另加约 10 tick 求解）。

### 3.16 当前阶段运动层以已知地图为准（`1356159a`、`cb4bd28e`）

用户指出：测试一直给完整地图，主动感知、记忆和可信度都属于之后的阶段，运动层不应该再为“地图可能过时”去亲眼确认。决定写在 D139 决定文档最后一节。

T48 只读清点了主链中所有“地图已知仍要求观察”的检查。在完整已知地图下，真正造成等待的只有多格下落的落点视觉证据，以及它触发的边缘观察（模拟中 4 次、96 帧等待信息；Fabric 104 帧）。其余检查（已知格定期重查、信息等待、规划信息门槛等）没有造成等待，留到感知阶段再看。

T49：会话参数 `require_landing_sight`（默认 False）控制落点视觉证据、支撑格 1 帧新鲜度和边缘观察。关闭时，落点已知为空气、支撑已知且可站即 READY，并像一格下落一样预求解；未知格仍要求信息。证明、伤害额度、起跳窗口都不变。测边缘观察路径的测试，以及依赖旧下落时序的固定 tick 场景，都显式打开开关，断言不改。D139 哈希记录按 D134 先例在阶段内更新为 11 个文件。

Fabric（`artifacts/fabric-deployment/20261025T011051895675Z-23a9fdbc`、`…011251337248Z-f6793f2d`、`…011455619051Z-a42c1fdd`、`…011708521702Z-113cf18e`）：**17／17 成功、零伤害（drop-4-budget 1／2），交付时延全部 1 tick**。

| 地形 | 之前 | 现在 | grounded stop |
|---|---|---|---|
| drop-2 | 102 | 68 | 3 → 0 |
| drop-4-budget | 107 | 71 | 3 → 0 |
| hill-descent | 155 | 98 | 8 → 6 |

其余地形与之前相同；停过的台阶只有 irregular-field 1。

### 3.17 所有落差先试向前走下（T50，`18f4d84c`）

- `AirTransitionSolveRequest.walk_off_first_all_drop_heights`（默认 True）：受控下落的 64 个模板按“前进 tick 少者先、离边后继续前进 > 松手 > 后退刹车”排序后逐个验算，取第一个通过轨迹、落点、伤害额度、退路和晚起步验算的模板。只改尝试顺序，不改验算；需要减速时会落到刹车模板。与 `require_landing_sight` 无关；False 保留旧顺序，供旧取证路径测试使用。
- 停止条件触发过一次：`test_removed_landing_then_external_push_cannot_strand_probe`（seed=23037）新顺序伤害 8。主导者拆开对照：只移除落点时新旧顺序都伤害 8（已知地图模式看不到动态移除）；旧顺序通过是因为被推后恰好停在边缘内。打开 `require_landing_sight` 后新旧顺序四种组合结果一致、无超额伤害。该测试和 seed=23130 测试都是动态改地图的感知模式测试，改为显式 `require_landing_sight=True`，断言不变（证据 `.tmp/codex-T50/`）。
- 对照中发现两处已有问题（与顺序无关，属 D141 反射层）：下落入口被推后，已验证执行器仍按证明输出，到出口 tick 才以 `verified_exit_not_observed` 失败；失败交还时输入归零但不潜行，身体靠余速滑下边缘。交给 T53b 清点。
- 冻结哈希未更新：按 D140，`test_standalone_export`／`test_d122_fabric_timing` 属发布和冻结档，语义哈希只在发布前补写。
- Fabric 17 条（`20261025T033409483496Z-263960e3`、`…033614391953Z-970bade3`、`…033820360090Z-a62f6f38`、`…034033948073Z-cb0c6b67`）：17／17 成功；16 条零伤害，drop-4-budget 1／2；送达时延全部 1 tick。drop-2 68 → 61 tick，drop-4-budget 71 → 64，hill-descent 98 → 88，其余持平；irregular-field 仍有 1 次停住。

### 3.18 待办

- 步行接近全速时被推，速度超出地面模型就直接让任务失败，而不是恢复（与开关无关，T49 对照确认）。属于鲁棒性问题。
- `controlled_drop.entry_observation` 用 `isinstance` 同时接受 frame 和上下文对象，写法别扭，可以顺手整理。
- 模拟传感器完整对齐（空气查询 + 接触发现），推迟到感知阶段（分支 `claude/d139-T45`）。
- 共用规划进程时规划多花约 60 ms，原因未查。
- `test_d123_fabric_transport` 超过分片默认时限。
