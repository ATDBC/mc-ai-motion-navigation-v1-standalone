# D138 计划：普通地形连续性基线

状态：**已接受（2026-10-24，用户确认）**。依据：[D138](../decisions/0138-pause-momentum-parkour-and-measure-ordinary-continuity.md)。

## 1. 要回答的问题

在普通地形上，正式导航链把多个动作串起来时，每个衔接处停了多少 tick，停在哪个环节？

产品目标是：普通地形上，相邻动作之间除物理上必需的等待外不停顿，总用时接近同距离的连续行走。本阶段只测量，不设通过门槛。修复放在下一步，按数据决定修什么。

## 2. 地形

全部使用 3 格宽的直道，起点 `(0.5, 64, 0.5)`，朝 +z 前进。用 `tests/sim/runner.py` 的 `lane()` 格式描述：`columns[z]` 列出该行的实心方块 y 值，`[]` 表示缺口。

| 名称 | 各行 z 的地面高度 | 终点 | 检查什么 |
|---|---|---|---|
| `flat` | z0—12 地面 63 | (0.5, 64, 11.5) | 参照：纯步行的用时 |
| `gap-walk-gap` | z0—2: 63；z3 缺；z4—6: 63；z7 缺；z8—12: 63 | (0.5, 64, 11.5) | 两跳之间隔 3 格步行 |
| `gap-gap-2` | z0—2: 63；z3 缺；z4—5: 63；z6 缺；z7—11: 63 | (0.5, 64, 10.5) | 两跳之间只有 2 格平台 |
| `gap-gap-1` | z0—2: 63；z3 缺；z4: 63；z5 缺；z6—10: 63 | (0.5, 64, 9.5) | 踏脚石（偏紧，允许失败，用来看边界） |
| `steps-up` | z0—2: 63；z3—4: 64；z5—6: 65；z7—10: 66 | (0.5, 67, 9.5) | 连续一格上升 |
| `gap-then-up` | z0—2: 63；z3 缺；z4—5: 63；z6—9: 64 | (0.5, 65, 8.5) | 跨隙后接上升 |
| `up-then-gap` | z0—2: 63；z3—4: 64；z5 缺；z6—9: 64 | (0.5, 65, 8.5) | 上升后接跨隙 |
| `down-then-gap` | z0—2: 63；z3—4: 62；z5 缺；z6—9: 62 | (0.5, 63, 8.5) | 下降后接跨隙 |

### 2.1 爬山

用户特别关心“爬山”：一级一级连续上升的一格台阶，方向不固定，有时向前，有时向左或向右，整体像一座不规则的金字塔。**产品要求：不要求一刻都不停，但不能每一级都停。**

用高度图描述，表中数值是该格最上面一块实心方块的 y，玩家脚站在 y+1。每一列从 y=60 一直填到该高度。表外都是空气。起点都是 `(0.5, 64, -1.5)`，朝 +z。

`hill-switchback`：强制拐弯的之字形路线。从 63 爬到 71，共 8 级。终点 `(0.5, 72, 5.5)`。

```text
z|x  -2  -1   0   1   2   3   4
 -3  63  63  63  63  63  63  63
 -2  63  63  63  63  63  63  63
 -1  63  63  63  63  63  63  63
  0  63  63  64  65  65  65  63
  1  63  63  65  66  67  66  63
  2  63  68  68  68  68  66  63
  3  63  69  70  69  68  66  63
  4  63  69  71  69  67  66  63
  5  63  69  71  69  63  63  63
  6  63  69  69  69  63  63  63
  7  63  63  63  63  63  63  63
```

`hill-pyramid`：不规则金字塔，路线由规划器自己选。从 63 爬到 68。终点 `(1.5, 69, 5.5)`。z=−3 到 −1 三行补一圈 63，作为起步区。

```text
z|x  -4  -3  -2  -1   0   1   2   3   4
  0  63  63  63  63  63  63  63  63  63
  1  63  63  64  64  63  63  63  63  63
  2  63  64  64  65  65  64  63  63  63
  3  63  64  65  65  66  65  64  63  63
  4  63  63  65  66  66  67  65  64  63
  5  63  63  64  66  67  68  66  64  63
  6  63  63  64  65  67  67  66  63  63
  7  63  63  63  64  65  66  65  63  63
  8  63  63  63  63  64  64  63  63  63
```

### 2.2 地形的表示

所有地形统一用“高度图＋起点＋终点”表示：直道就是宽 3 格的高度图，缺口就是表中没有的格子。模拟和 Fabric 共用同一份地形定义，地图都通过现有的已知地图入口预先载入：模拟用 `seed_memory`，Fabric 用 `TEST_ORACLE`。

## 3. 指标

每条地形记录：

- 结果：driver 终态、是否到达终点、伤害、是否释放 source；
- 总用时：从开始到终态的 movement tick 数；
- 停顿：用 `tests/sim/product_metrics.py` 现有的 `window_stalls`／`net_stall_ticks`，按原有类别（walking、strict_preparation、strict_execution、planning_wait、entry_recovery、stopping、unclassified）分开统计；
- 衔接：每次跳跃的起跳 tick、落地 tick，以及落地后到下一个非中性输入的 tick 数；
- 停顿归因：每段停顿开始时的当前动作类型和执行状态；
- **短停顿**：`window_stalls` 只能抓到 10 tick 内几乎不动的长停滞，抓不到台阶前停 2—3 tick 这类情况。因此另外统计“停住事件”：在导航进行中（未到终点、未进入终态），水平速度连续 ≥2 个 tick 低于 `0.03` 格／tick。记录每次的起止 tick 和当时的动作；
- **每级台阶是否停过**：对每次跳跃（一格上升或跨隙），看从上一个动作结束到这次起跳之间有没有停住事件。爬山地形另外报告“停过的台阶数／总台阶数”。

`flat` 给出每格步行用时，作为其他地形的参照。

## 4. 实施步骤

### D138-1：模拟基线（交给 Codex）

- 新增 `tests/sim/continuity_courses.py`：第 2 节的地形定义，供模拟和 Fabric 共用。
- 新增 `scripts/d138_continuity_baseline.py`：用 `tests/sim/runner.py` 的 `run()` 逐条跑地形，计算第 3 节的指标，写到 `evidence/motion_navigation/d138-continuity-baseline-v1/sim/`。
- 新增 `tests/motion_nav/test_d138_continuity_courses.py`：只检查地形能正确生成，以及 `flat` 和 `gap-walk-gap` 能跑完并产出指标。
- 不修改 `mc2p/` 下的生产代码。

### D138-2：Fabric 对照（Codex 写 runner，主导者运行）

- 在 `scripts/action_continuity_fabric_runtime.py` 中加入第 2 节的地形，复用它现有的夹具、终态和收尾逻辑；指标计算与 D138-1 共用同一个函数。
- 每条地形先跑 1 个方向。和模拟结果相比，总用时或停顿相差超过 2 tick 时，先查清差异的原因，再扩大到 4 个方向。
- 顺带记录逐帧请求的时延分布（同 T1 的口径），作为 D138 第 3 点的补充证据。

### D138-1 结果

模拟基线见 `evidence/motion_navigation/d138-continuity-baseline-v1/sim/summary.json`。8 条直道全部成功；`steps-up` 3 级台阶每级都停；两座山都失败。归因见 `.claude/codex-tasks/T4-result.md`（上台阶）和 `T5-result.md`（爬山）：

| 问题 | 直接原因 | 位置 |
|---|---|---|
| 每级台阶都停 | JumpUp 模板按配置顺序取第一个可行解，选中“空中只前进 2 tick”的短模板，落地时水平速度只有 0.010 格／tick。“整个腾空期都前进”的模板在三级台阶上都可行，落地速度 0.121 格／tick，但没有轮到它 | `motion_solver.py` 模板选择 |
| 起跳后撞竖面 | 入口窗口把起跳点放在离竖面 0.2—0.3 格处，起跳后两个 tick 被竖面截住，水平速度清零 | 入口几何 |
| 第一级前减速 4 tick | 步行打分的靠墙惩罚让松键胜出 | `fixed_route.py` |
| `hill-switchback` 找不到路线 | 规划范围是起终点包围盒向外扩 1 格；垂直方向限制在起终点高度之间。路线要经过范围外的 x=2 | `planning_coordinator.py` 的 `_bounds` |
| `hill-pyramid` 任务失败 | 拐弯处的台阶要求速度方向与起跳方向夹角 ≤5°。带着上一级的速度到达时被拒，没有“先减速再跳”的退路，整个任务失败 | `motion_solver.py` 入口速度方向检查；`motion_coordination.py` 失败汇总 |

### D138-3：修复

第一批修复按文件分成三项，分别交给三个 Codex 并行实施，修改的文件互不重叠：

1. **JumpUp 模板择优**（`motion_solver.py`）：评估全部模板，选“最早交给下一个动作”的那个；时间相同时选交接速度更大的。可行性检查不变。
2. **规划范围放宽**（`planning_coordinator.py`）：水平余量由 1 格改为 8 格，垂直方向在起终点高度之外上下各放宽 4 格。
3. **拐弯台阶的退路**（`motion_coordination.py`、`action_route_executor.py`）：JumpUp 因身体状态不满足入口条件（`needs_state`）而求解失败时，不让任务失败，而是先减速，等水平速度降到方向检查阈值以下后再求解一次。这在拐弯处会停一下，用户可以接受。

第二批再看数据决定。候选有：提前起跳避免撞竖面、步行靠墙惩罚、“晚启动 1 tick 会碰到竖面”被当作不安全，以及跳跃接跳跃时第二跳要等第一跳完成后才开始求解（`_upcoming_gap_index` 只在 `WalkSegment` 时预求解；`prepare_upcoming_action()` 没有生产调用方）。爬山地形的初步目标（拿到基线后再确认）：停过的台阶不超过总数的 1/3，同方向的连续台阶之间不停。

## 5. 停止条件

- 已经在生产中通过验收的地形（`flat`、`gap-walk-gap`）在模拟中失败时，停止扩大，先查原因。
- 模拟和 Fabric 在同一地形上的结果（成功与否、跳跃次数）不一致，并且一轮调查找不到原因时，停止，回头检查模拟后端的假设。

## 6. 进度记录（2026-10-24）

已合并到 `claude/route-reset`：

| 提交 | 内容 | 模拟效果 |
|---|---|---|
| `a11a3702` | JumpUp 优先尝试保持速度的模板 | 落地速度 0.010→0.121 格／tick；`steps-up` 终态 79→70 tick |
| `e2ec64a0` | 拐弯台阶在入口状态暂时不满足时先减速再求解（有界） | `hill-pyramid` 失败→成功 |
| `b3221e59` | Step 查询只在其适用高度内进行 | 修正“不支持”误报，搭桥不受影响 |
| `8aff524a` | 指标区分着地停住和起跳时被竖面挡住 | — |
| `33d07c77` | D138 Fabric runner（`run_action_continuity_fabric.py --d138`） | — |

审查中、未合并（各自 worktree）：

- T9 `claude/d138-T9`：小范围找不到路线时扩大一次范围（只用已知地形）。模拟 10／10 成功。正在调整 `test_r28_planning_failure_handoff`。
- T11 `claude/d138-T11`：准备前缀选最早的可行状态，并保留交付余量（`_delivery_ticks`）。5 条地形的停过台阶数降为 0，`hill-pyramid` 着地停住 19→9 tick。正在调整 D113 测试。

Fabric：第一次 `--d138 --d138-course flat`（`artifacts/fabric-deployment/20261024T040335722021Z-bdd8d3a9`）在第一帧导航后以 `input ownership/window violation` 中止，首个请求时延 6 tick，原因待查。Fabric 必须从主工作区运行，worktree 中没有仓库内的 Gradle 缓存。

剩余候选：步行靠墙惩罚（针对下一级台阶竖面）；拐弯台阶的减速时间；规划器本身偏慢（3×13 直道约 55 ms）。

### 6.1 第二批合并后（`a0695897`）

新增合并：`05a9290c`（小范围无路时用已知地形扩大一次范围）、`335f0d3b`（准备前缀选最早可行状态并保留交付余量）。模拟基线 `.tmp/d138-merged-batch2/`：10／10 成功。8 条直道组合停过台阶数全部为 0；`hill-switchback` 8 级停 6 级，终态 tick 128；`hill-pyramid` 5 级停 4 级，终态 tick 103。山上的停顿主要在拐弯处，尚未达到“停过的台阶 ≤1/3”的初步目标。

### 6.2 第一次 Fabric 全量（`1ab4f9a1`）

运行目录：`artifacts/fabric-deployment/20261024T041537687915Z-f96f3b67`（flat）、`…041824678134Z-3b1d0fd3`（5 条）、`…041958778924Z-3964ccc1`（4 条）。10 条中 9 条成功，全部零伤害、source 全部释放；逐帧请求交付时延在所有地形上都是 1 tick。`hill-switchback` 在 Fabric 上以 `planning_no_known_route` 失败（模拟成功），初步判断是夹具的已知空气在竖直方向上没有覆盖扩大后的规划范围。每条地形在 Fabric 上比模拟多 1—2 个“停过的台阶”，其中包含开始前约 5 tick 的首次规划等待（真实规划进程）；其余原因待查。

### 6.3 爬山拐弯探针（T15）

拐弯处停顿的主要原因是 JumpUp 入口检查“速度方向与起跳方向夹角 ≤5°”：拐弯时夹角通常为 51°，放宽到 45° 无效。去掉方向检查、只保留速度大小上限后，`hill-switchback` 停过的台阶 6/8→1/8（剩下的是起步规划等待），`hill-pyramid` 4/5→0/5；20 组全部成功、零伤害；`pyramid` 多出 25 次 `landing_recovery_margin` 拒绝，均未执行，说明落点和恢复检查仍在兜底。靠墙惩罚无额外收益，不改。下一步：只对 JumpUp 去掉方向检查（T16）；JumpGap 暂时保留。

### 6.4 第三批合并后（`97e7392d`）

新增合并：`0ef55369`（JumpUp 不再要求入口速度方向与起跳方向一致；JumpGap 和 ControlledDrop 保留）、`6c492728`（Fabric 夹具的清场和已知空气在竖直方向覆盖扩大后的规划范围；起步前的停住单列为 `startup_wait_ticks`，不计入第一跳）、`97e7392d`（写入已知地图后核对与夹具一致，不一致则重新观察再写入；帧记录加入动作求解的 async 事件）。

模拟 `.tmp/d138-merged-batch3/`：10／10 成功、零伤害，所有地形停过的台阶都是 0，包括 `hill-switchback` 0/8、`hill-pyramid` 0/5。

Fabric（`artifacts/fabric-deployment/20261024T044201673046Z-5b420e73`、`…044417030975Z-bce438ea`）：10／10 成功、零伤害、source 全部释放，逐帧交付时延全部 1 tick，已知地图一次写入即一致。起步规划等待 5—16 tick。停过的台阶：

| 地形 | 模拟 | Fabric |
|---|---|---|
| flat、gap-walk-gap、gap-gap-2、gap-gap-1、steps-up | 0 | 0 |
| gap-then-up | 0/2 | 2/2（其中一次停 34 tick） |
| up-then-gap | 0/2 | 1/2 |
| down-then-gap | 0/1 | 1/1 |
| hill-switchback | 0/8 | 6/8 |
| hill-pyramid | 0/5 | 3/5 |

差异来自动作求解在 Fabric 上的实际耗时。模拟在 poll 内同步求解，不占 tick。以 gap-then-up 的 34 tick 停顿为例：身体以 2.33 格／秒撞上台阶侧面后等待一格上升。期间一个已作废请求的结果约 740 ms 后才到达，并被丢弃；下一个请求 1 s 内没有结果，过期后重提；之后又有一次因事实变化重算，tick 84 才采用。作废请求仍在串行占用求解进程。原因细分见 T19。

### 6.5 求解耗时进入模拟；两处求解修正（`9dbe5064`—`b0981d25`）

T19 定位了 Fabric 多出的停顿：正式求解是单进程 FIFO，JumpUp 约 35—70 ms，ControlledDrop 约 250 ms；失败的 60 模板搜索约 700 ms，而且作废的请求仍会算完；起步窗口只有 1—2 tick，预热最多提前 4 tick。模拟同步求解，看不到这些。

- `9dbe5064`：`tests/sim/runner.py` 增加可选的 `LatencyMotionWorker`，入口为 `d138_continuity_baseline.py --solve-latency modeled`。它按物理步数 × 0.11 ms 计算耗时，FIFO 排队，作废的请求同样占时间。行进中的停顿能大致复现：停过台阶合计 15 次，Fabric 为 13 次。
- `797f8e74`：JumpUp 的迟到中性前奏允许在地面上贴墙停住；支撑、高度、完整迟到回放和恢复证明仍然检查。原先边走边准备的入口会让 60 个模板全部失败（T21）。
- `b0981d25`：下一跳的预热从提前 4 tick 改为 5 tick（job 前缀上限）；JumpGap 预热至少保留 3 tick 前缀。把 3 tick 下限推广到所有种类时，modeled 的 `hill-pyramid` 以 `cancelled` 结束，原因待查（T23）。作废请求不占 worker 的实验（E1）没有收益，因此不做取消机制。

modeled 模拟（`.tmp/d138-prewarm-gap/`）：`hill-switchback` 2/8，`hill-pyramid` 1/5；gap-walk-gap、gap-gap-1、down-then-gap 各 1 次，其余为 0；全部零伤害。

Fabric（`artifacts/fabric-deployment/20261024T054918571292Z-657c28a2`、`…055119565060Z-2e4c993d`）：10／10 成功、零伤害、交付时延全部 1 tick。

| 地形 | 修改前 Fabric | 修改后 Fabric |
|---|---|---|
| flat | 0 | 0 |
| gap-walk-gap | 0/2 | 1/2 |
| gap-gap-2 | 0/2 | 1/2 |
| gap-gap-1 | 0/2 | 2/2 |
| steps-up | 0/3 | 1/3 |
| gap-then-up | 2/2 | 1/2 |
| up-then-gap | 1/2 | 1/2 |
| down-then-gap | 1/1 | 1/1 |
| hill-switchback | 6/8 | 4/8 |
| hill-pyramid | 3/5 | 0/5 |

山上明显改善，直线组合反而多了停顿，modeled 模拟没有预测到，原因待查（T23）。

### 6.6 收件箱暂满与送达估计；逐请求时序（`2ff693b8`）

新增合并：
- `f1e33e07`：收件箱暂满时不再直接取消任务，改用现有的局部尝试预算，并把原因保留到终态；只有 SOLVED 的完整求解才会重建送达估计，快速失败不会再把它压到 1 tick（T23 归因：hill-switchback E11／E12）。
- `fd8b3f67`：Fabric 帧记录加入 `motion_solve_timing`，覆盖 begin、submit、worker start／complete、receiver、协调器处理，以及具体接纳原因；`write_solve_timing_report()` 可以导出逐请求 CSV。

Fabric（`artifacts/fabric-deployment/20261024T063046325436Z-c321db4c`、`…063222219617Z-b022edb1`）：10／10 成功、零伤害、交付时延全部 1 tick。

| 地形 | 停过的台阶 |
|---|---|
| flat、gap-walk-gap、gap-gap-2、gap-gap-1、steps-up、gap-then-up、up-then-gap | 0 |
| down-then-gap | 1/1 |
| hill-switchback | 2/8 |
| hill-pyramid | 0/5 |

两座山都达到初步目标（≤1/3）。逐请求时序（`.tmp/d138-timing/`）：
- 计算本身：JumpUp 约 30 ms（1 个候选）、JumpGap 约 60 ms（12 个候选）、ControlledDrop 约 230 ms（28 个候选）。
- 固定开销：worker 完成到 receiver 约 5–20 ms，receiver 到协调器处理最多一帧。
- 剩下两处停顿：
  - down-then-gap：ControlledDrop 计算太慢，超出 5 tick 前缀的余量。
  - hill-switchback 第一跳：新 worker 首个请求的 submit→start 为 221 ms，超窗后送达估计升到 5，下一跳又出现一次中性等待。
- 下一步：T26 消除 worker 首请求延迟，T27 改 ControlledDrop 为惰性优先级搜索。

### 6.7 复测稳定性；两条未成立的假设

在同一代码（`88a6902e`）上又跑了两次第二批 5 条地形（`artifacts/fabric-deployment/20261024T065201692209Z-61d2f413`、`…065344958928Z-6fe32dc8`）。两次结果与 6.6 完全一致：gap-then-up 0/2、up-then-gap 0/2、down-then-gap 1/1、hill-switchback 2/8、hill-pyramid 0/5，全部零伤害。三次运行中，两座山的结果稳定，达到初步目标。

T26、T27 都按停止条件停下，两条假设被否定：
- **worker 首请求慢不是因为缺少暖机。** 子进程在进入请求循环之前已经导入了求解模块。空闲 1 s 后，首个请求的 submit→start 与后续请求处在同一量级，主要取决于请求的序列化大小（436 KB 约 40 ms）。hill-switchback 首请求的 221 ms 仍未定位，现有分段时间不足以判断。
- **ControlledDrop 已经是惰性搜索**，按配置顺序返回第一个通过验证的模板。down-then-gap 的入口离边缘较远，需要 `pre_action_forward_ticks=3`，因此先失败了 27 个模板（pre 0—2，每档 9 个变体）。配置里没有“落地后向前”的模板，按 JumpUp 的排序键重排也不会改变顺序，已撤回。后续候选：按入口到边缘的距离估计所需的 pre ticks，或让同一 pre 档的变体共享前段 rollout。目前只影响 down-then-gap 的 1 次停顿，优先级低。
