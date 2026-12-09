# D156 为移动而改地形：放置与挖掘统一方案（已收口）

> **状态：2026-11-27 全阶段收口并合入 `claude/route-reset`（`d1031516`..`a78e91ad`），零运行时 Java / 协议改动。**
> 历史初稿写于 2026-11-06（调研：`.tmp/codex-T217/report.md`，副官意见：`.claude/advisor/71-reply.md`）。D161–D169 已完成统一三维动作集、表面探索、材质唯一真源和跨高度探索，本方案据此更新为四层单向依赖架构，并于 11-26–11-27 依次完成放置（Phase 0–2 + 无界原子链与 P4 下探）与挖掘（Step 1 组合策略 + Step 2 M1/M2/M3 + 3D 回放适配 + 里程碑收口）。

## 1. 目标与触发原则

- **上层授权**：上层提供放置许可（允许方块集合、保留数、单任务额度、代价系数 `N`、单链长度上限）。无许可时行为与纯移动完全一致，零开销。
- **自然触发三类场景**（共用同一套代价模型，不写特例规则）：
  1. **必要搭路**：纯移动无路可走（缺口、深坑、无法绕过的陡壁）。
  2. **抄近路减绕行**：例如自然高山爬坡时，垫少量方块即可省掉大段绕路；由单块惩罚 `N` 与单链上限共同约束，**绝不建大结构**。
  3. **跨高墙看对面**：3D 探索本就会经由未知上方规划通往目标的假想路线；面对高墙（如 `long-wall`）时，攀升宏边让机器人自然垫上墙顶，看到墙后世界再重规划，不写“为了看而搭瞭望塔”的启发式。
- **先放置、后挖掘**：本轮先完成放置全链（Phase 0–2）；挖掘作为下半段（Phase 3）单独立项，沿同一套 `InteractionKind` 和交互接管框架扩展。
- **架构硬约束**：
  - 同一个逻辑不能分散在多处（材质判定、选材与背包校验、规划转换、接管与预算账本均单一真源）；
  - 通用放置能力与移动/探索彻底解耦，后续建筑、插火把、战斗放方块直接复用；
  - 守住既有性能门槛：无许可 0 回归；开启许可后主线程探索相关 P95 ≤ 5 ms、途中等计算 P95 ≤ 100 ms。

## 2. 现有底座与待收口问题

- **已有可复用资产**（当前 `test_b11_*` 39/39 通过）：
  - `mc2p/motion_nav/world_interaction.py`：`RequiredInteraction` 与 `BlockPlacementTransaction` 已实现世界+背包双确认、重试、超时和 `WORLD_DEPENDENCY_CHANGED` / `TERMINAL` 分类，不依赖规划与探索。
  - `mc2p/skills/block_placement_driver.py`：`RuntimeBlockPlacementDriver` 已实现 `block-placement` 有序源、蹲边接近、瞄准、点击和 `ExecutionSupervisor` 静默释放。
  - `mc2p/skills/navigation_session_driver.py`：`RuntimeNavigationDriver` 已有 `suspend_for_interaction()` / `resume_after_interaction()` 的静默体态交接。
  - Java/协议兼容：`ClientOperationCompatibility.java` 与 `arbiter_v1.py` 仅要求点击帧 `MovementV1` 和 `LookV1` 为空，Java 端不限制 `on_ground`；着地与速度限制只在 Python 侧 `world_interaction.py`。因此垂直跳垫首版可零协议/Java 改动闭环。
- **现有 B11 必须收口的分散逻辑**：
  1. `bridge_planner.py` 手写 `_cell_kind` 判断满方块/空气 → 删除，统一走 `block_motion_traits.py`（D165 唯一材质真源）与现有支撑判定。
  2. `world_change_navigation_driver.py` 与 `world_interaction.py` 重复检查主手物品与数量 → 合并为唯一选材/校验模块，并补齐 `SelectHotbarV1` 快捷栏切槽。
  3. 旧搭桥只挂在 `PlanningCoordinator` 的 `no_route` 回退里，对 `ExplorationSearchClient` / `ExplorationDriver` 不可见 → 规划统一到共享转换器，执行统一到共享交互接管协调层。

## 3. 四层单向依赖架构

依赖严格自上而下，禁止反向或循环依赖：

```text
[第 4 层 · 上层任务 / 探索]  ExplorationDriver / 未来建筑、火把、战斗技能
            │  下发放置权限与任务预算（或直接下发放置目标）
            ▼
[第 3 层 · 交互接管协调层]  单一接管器（导航挂起/恢复 + 唯一预算账本）
        │                           │
        ▼                           ▼
[第 2 层 · 共享地形修改转换器] [第 1 层 · 通用方块放置能力]
已知图 & 3D探索 共用一套       world_interaction + block_placement_driver + interaction_aim
规则、代价、首步交互生成       （与导航/探索零耦合，所有放方块业务共用）
```

### 3.1 第 1 层 · 通用方块放置能力（可复用底座）

- **材料策略与唯一选材器**（`world_interaction.py`）：
  - `PlacementMaterialPolicy`（或 `BlockPlacementPolicy`）：包含 `allowed_block_ids`（加载时经 `block_motion_traits.default_block_motion_catalog()` 断言，只允许无重力、稳定可站立的完整实体方块）、`reserve_count`、`task_budget`、`block_cost_equiv_blocks`、`max_chain_blocks`。
  - 单一选材函数（`select_placement_material`）：从快捷栏 0–8 槽按许可集与保留数选出可用槽位与物品（优先当前主手槽，减少无效切槽），供预检查、自动切槽和交易确认共用，消除重复背包检查。
- **放置姿态枚举（`PlacementPosture`）**：
  - `STANDING`：普通平地站立放（填坑、脚前垫 1 格）；
  - `SNEAK_EDGE`：蹲边外伸放（搭桥跨缺口）；
  - `JUMP_PILLAR`：原地垂直跳垫（低头看脚下 → 起跳 → 松开移动键 → 由 `physics_1_21` 推算脚底越过目标格顶面的顶点帧发送中性点击）。
- **驱动与事务**：
  - `BlockPlacementTransaction` 与 `RuntimeBlockPlacementDriver` 按 `PlacementPosture` 参数化；
  - 驱动在瞄准/接近前若当前主手槽不是目标材料槽，自动发出 `SelectHotbarV1(slot)` 并等待观察确认切槽成功；
  - 仍坚持世界+背包双确认，确认后才算完成。

### 3.2 第 2 层 · 共享地形修改转换器（已知图与 3D 探索唯一规划真源）

- 用单一共享转换器取代 `bridge_planner.py` 的孤立回退，`known_map_planner` 和 `exploration_search` 调用同一份代码与同一套代价公式。
- 三类放置转移原语：
  - **P1 站立垫脚/填坑（`STANDING`）**：填 1 格缺口/坑，或紧贴 2 格高坎在脚前垫 1 格变成两段普通台阶；
  - **P2 蹲边搭桥（`SNEAK_EDGE`）**：跨 $1..K_{\max}$ 格缺口/浅崖；
  - **P3 原地跳垫（`JUMP_PILLAR`）**：紧贴 $2..K_{\max}$ 格崖壁/高墙垂直垫高上沿（要求落脚柱上方空间已确认无阻挡）。
- **统一代价模型**：
  $$\text{cost} = \text{move\_ticks} + k \cdot \text{place\_ticks} + k \cdot N_{\text{equiv}}$$
  实机校准后的默认值：
  - $N_{\text{equiv}} = 4$ 格（叠加 `place_ticks = 25` 真实执行耗时，单块总折算约 9.4 格步行绕路；既能在自然高山陡崖少量垫 1 块显著提速，又不会在复杂陡峰上乱搭大结构）；
  - 单次连续放置宏边上限 $K_{\max} = 3$ 格（防盖大结构，控制搜索分支）；
  - `task_budget` 由调用方显式授予（未授权默认关闭；测试场景初版可用 `6` 块）。
- **性能与缓存硬边界**：
  - 无许可或剩余预算为 0 时直接返回，纯移动路径 0 额外开销；
  - 按需探测（沿用 D164 / T302）：只在 `(surface, dir)` 常规 `Walk / Step / JumpUp` 受阻时探测放置转移，平地可走方向不探测；
  - 不把假想方块写入已知地图，不污染不可变的 `PlannerConnectionCache`；每次搜索只产出**第 1 步**可确认的 `RequiredInteraction`，执行确认后严格按 **D025** 从真实世界重规划。

### 3.3 第 3 层 · 唯一交互接管协调层与预算账本

- `RuntimeNavigationDriver.suspend_for_interaction()` / `resume_after_interaction()` 继续作为导航静默交接的唯一边界。
- 重构 `RuntimeWorldChangeNavigationDriver` 的交互接管职责，供已知图导航与 `ExplorationDriver` 共用，统一处理：
  - 导航 ↔ `RuntimeBlockPlacementDriver` 的独占切换；
  - 放置期间目标修订、取消、依赖变化（`WORLD_DEPENDENCY_CHANGED`）回退重规划；
  - 单一任务级预算账本（升级 `NavigationSession._bridge_remaining` 跨目标修订/重规划续传），确认放置成功时仅在此处扣减一次。

### 3.4 第 4 层 · 未来拓展

- **挖掘（Phase 3）**：新增 `InteractionKind.MINE_BLOCK` 的事务、驱动与按需转换器，复用同一套权限/预算账本、交互接管和 D025 确认-重规划闭环。
- **建筑 / 插火把 / 战斗放方块**：直接调用第 1 层 `BlockPlacementTransaction` + `RuntimeBlockPlacementDriver`，与导航/探索零耦合。

## 4. 分阶段实施路线

- **Phase 0 · 基线验证 + 第 1 层通用放置底座收口**
  1. 在当前代码上跑通现有 B11 独立 Fabric 冒烟，确认实机链路基线；
  2. 落地材料策略（接入 `block_motion_traits` 校验）与唯一快捷栏选材器，消除重复背包检查；
  3. 驱动接入 `SelectHotbarV1` 自动切槽，按 `PlacementPosture`（先含 `STANDING` / `SNEAK_EDGE`）参数化 `RequiredInteraction` / `BlockPlacementTransaction` / `RuntimeBlockPlacementDriver`；
  4. 补齐行为单测（自动选格、保留库存、非法方块拒绝、站立/蹲边姿态、取消与失败边界）并保持既有 B11 39/39 全绿。
- **Phase 1 · 共享地形修改转换器 + 第 3 层共享接管（P1 站立垫脚/填坑 + P2 蹲边搭桥）**
  - 用单一转换器替代 `bridge_planner.py`，接入已知图与 3D 探索；
  - 打通 `ExplorationDriver` 复用第 3 层接管与预算账本；
  - 单测 + 模拟（缺口绕路 vs 搭路、2 格台阶、自然高山）+ 独立 Fabric 验收，核对纯移动 0 回归与 P95 性能门槛。
- **Phase 2 · P3 垂直跳垫（`JUMP_PILLAR`）+ 爬山与翻高墙实机配对**
  - 在第 1 层补齐 `JUMP_PILLAR` 姿态（复用 `physics_1_21` 顶点帧，零 Java 改动），在第 2 层补齐崖壁/高墙攀升转移；
  - 在 `mountain_scenes` 和 `long-wall` 上做模拟 + 独立 Fabric 旧-新配对验收，核对用时、方块数、零伤零违约及主线程/等计算 P95。
- **Phase 3 · 挖掘（单独立项）**
  - 待放置全链稳定后，再定义挖掘许可、危险方块（岩浆/水/沙砾）边界与 `MINE_BLOCK` 执行链。

## 5. 验收原则

- 模拟与实机均按“预期失败 / 真正失败 / 未判定”三类报告，“到达”与“合规到达”分开统计；
- 放置场景覆盖：绕路短于折算距离应绕路、绕路长于折算距离应放置、保留库存、预算耗尽、快捷栏自动切槽、放置中改目标与取消；
- 纯移动场景零回归；开启放置后主线程探索相关 P95 ≤ 5 ms、途中等计算 P95 ≤ 100 ms。

## 6. 实施与独立 Fabric 实机验收记录（2026-11-26）

### 6.1 已完成阶段

- **Phase 0（已提交 `d1031516`）**：
  - B11 实机基线（`artifacts/fabric-deployment/20261126T134325972741Z-7520f5c0`）：60/60 正例（90 次确认放置）+ 24/24 R27 全通过；
  - `BlockMotionCatalog.placeable_full_cube_materials` 与 `allows_full_cube_placement()` 落地；
  - `PlacementPosture`、`PlacementMaterialPolicy`、`select_placement_material()` 及 `RuntimeBlockPlacementDriver` 自动 `SelectHotbarV1` 切槽落地；128/128 定向与相邻测试通过。
- **Phase 1（已提交 `c3e15fbe`）**：
  - 统一第 2 层 `mc2p/motion_nav/terrain_change_planner.py`（`TerrainChangePolicy`、`generate_placement_transitions()`、`plan_terrain_change_route()`，含 P1a 站立填坑、P1b 2 格台阶垫脚、P2 蹲边搭桥），`bridge_planner.py` 改为薄委托；
  - 统一第 3 层 `mc2p/skills/placement_handoff.py`（`BlockPlacementHandoff`），供 `RuntimeWorldChangeNavigationDriver` 与 `ExplorationDriver` 共同复用；
  - 真实后台 worker 主线程 `logic_p95_ms`：`0.16–0.19 ms`（纯移动）vs `0.19 ms`（P1+P2）；73/73 定向与相邻测试通过。
- **Phase 2（本轮完成，待提交）**：
  - 第 1 层 `PlacementPosture.JUMP_PILLAR`：垂直居中（容差 `0.18`）→ 垂直向下瞄准（不旋转偏航、视线随高度不变）→ 单帧中立起跳 → 空中顶点窗口（`body_box` 与目标格零重叠且 `vy >= -1.6 b/s`，覆盖约 4–5 tick 余量）中立发出 `InteractBlockV1` → 落地静止后交还控制权；**零 Java / 协议改动**；
  - 修复 `RuntimeBlockPlacementDriver.prepare_proposal()` 在进入 `body_not_settled` 等中立等待帧时未主动 `cancel_source` 导致残留步进意图漂移的问题；
  - 第 2 层 P3 `jump_pillar` 按需垂直攀升转移（针对可见 2–4 格陡崖/高墙，需求门控保证不在空地建柱，受 `max_chain_blocks = 3` 与 `task_budget` 硬上限约束）；
  - 独立 Fabric 探索探针新增默认关闭的可选参数 `--explore-terrain-change-budget` / `--explore-terrain-change-equiv`（生存模式槽 0 铁镐、槽 1 圆石×32，实机同步验证自动切槽与生存扣库存）。

### 6.2 独立 Fabric 实机配对结果（Windows，Minecraft 1.21）

| 场景 | 纯移动基线 | D156 `equiv=8.0`（默认） | D156 `equiv=4.0`（低绕路阈值） | 变化摘要 |
|---|---|---|---|---|
| `u-trap`（3 格高 U 形陷阱） | **282 t** / 68.9 格 / 0 块 / 0 伤 / `sc_p95=1.27 ms` | **152 t** / 19.9 格 / **2 块** / 0 伤 / 0 迟到 / 0 错窗 / `sc_p95=1.99 ms` | **149 t** / 19.2 格 / **2 块** / 0 伤 / 0 迟到 / 0 错窗 / `sc_p95=2.26 ms` | 用时 **-46.1% ~ -47.2%**、路程 **-71.1% ~ -72.1%**，自动切槽跳垫翻墙 |
| `long-wall`（3 格高 60 格长墙） | **741 t** / 202.1 格 / 0 块 / 0 伤 / `sc_p95=1.70 ms` | **584 t** / 106.5 格 / **2 块** / 0 伤 / 0 错窗 / `sc_p95=1.74 ms` | — | 用时 **-21.2%**、路程 **-47.3%**，自然翻越长墙 |
| `mountain-winding-ascent`（乱石盘山坡 +16 格） | **439 t** / 62.7 格 / 0 块 / 0 伤 / `sc_p95=1.40 ms` | **421 t** / 62.5 格 / 0 块 / 0 伤 / `sc_p95=1.56 ms` | **348 t** / 45.6 格 / **1 块** / 0 伤 / `sc_p95=1.41 ms` | `equiv=8.0` 零回归；`equiv=4.0` 仅垫 **1 块** 用时 **-20.7%**、路程 **-27.3%** |
| `mountain-cliff-switchback`（绝壁之字峰 +20 格） | **553 t** / 82.9 格 / 0 块 / 0 伤 / `sc_p95=1.44 ms` | — | **509 t** / 81.1 格 / 0 块 / 0 伤 / `sc_p95=1.49 ms` | 零过量搭路、零大结构、零回归 |

- 实机证据目录：
  - D156 `equiv=8.0`：`artifacts/fabric-deployment/20261126T153229201307Z-1e5099d7`（3/3 合规到达，`passed=True`，`source_hashes_match=True`）；
  - 纯移动基线 A：`artifacts/fabric-deployment/20261126T153514788164Z-0a0fbc3e`（`u-trap` 282t 合规到达；`long-wall` 在第 202 帧因客户端偶发无回执触发 `BODY_RESPONSIBILITY_UNRESOLVED`，属环境/传输未判定样本，已补跑 B 轮）；
  - 纯移动基线 B：`artifacts/fabric-deployment/20261126T153752035761Z-52458ae3`（3/3 合规到达，`passed=True`，`source_hashes_match=True`）；
  - D156 `equiv=4.0`：`artifacts/fabric-deployment/20261126T154113080532Z-75a2bd1b`（3/3 合规到达，`passed=True`，`source_hashes_match=True`）；
  - D156 `equiv=4.0` + 空方块栏零退步验证：`artifacts/fabric-deployment/20261126T161235326608Z-69160145`（2/2 合规到达，`passed=True`，`source_hashes_match=True`：`u-trap` **272 t / 66.7 格 / 0 块 / 0 伤 / 0 迟到 / 0 错窗 / `sc_p95=1.19 ms`** vs 纯移动 `282 t / 68.9 格`；`mountain-winding-ascent` **429 t / 61.6 格 / 0 块 / 0 伤 / `sc_p95=1.33 ms`** vs 纯移动 `439 t / 62.7 格`）。
- 观察结论与收口：
  - 8/8 D156 实机试次（含 2 场空方块栏）全部零伤合规到达，主线程 `search_client_p95` 为 `1.19–2.26 ms`（远低于 `≤ 5 ms` 门槛），验证了零 Java 修改的 `JUMP_PILLAR` 实机稳定性；
  - 已按用户确认将默认 `block_cost_equiv_blocks` 调整为 `4.0`，并补齐第 1 层 `spendable_placement_blocks()` 搜索前库存预门控（`NavigationSession` 与 `ExplorationDriver` 共用）：无方块时从第 0 帧即零额外开销、零先撞墙再折返，与纯移动零退步。

## 7. 挖掘、组合策略与最终收口记录（2026-11-27）

### 7.1 交付范围（`820c2af5`..`a78e91ad`）

- **无界原子放置与 P4 下探（`a42ebbf0`、`820c2af5`）**：支持 `max_chain_blocks=None` 无界原子垫脚/搭桥链及 `sneak_descend` 悬崖蹲边下探，覆盖 10 格高崖、12 格宽峡、悬挑绝壁与 8–10 格陡崖下降。
- **Step 1 组合策略与预设（T337，`0a7c5e39`）**：
  - 顶层 `TerrainChangePolicy(placement: PlacementPolicy | None, mining: MiningPolicy | None, unknown_detour_factor, ...)` 与 4 种预设（`pure_locomotion` / `conservative` / `direct` / `tunnel_and_bridge`）；
  - `normalize_terrain_change_policy()` 保证双关时零开销直通纯移动；引入 `unknown_detour_surcharge` 与双独立预算 Pareto 非支配剪枝。
- **Step 2a 挖掘底座与 M1 水平凿通（T338，`4da6955e`）**：
  - 离线从 1.21 客户端 jar 冻结生成 `config/motion-navigation/block-mining-facts-1_21.json`（1,060 种方块硬度、工具类别、最小挖掘等级）；
  - 第 1 层 `InteractionKind.MINE_BLOCK`、`MiningToolPolicy`、`select_mining_tool()`、`RequiredBlockMining`、`BlockMiningTransaction`、`RuntimeBlockMiningDriver`（连续发 `MineBlockV1`、主手自动选最佳工具并保留耐久）；
  - 第 2 层 M1 水平 1×2 清除（先上后下）与硬安全白名单（排除流体邻格、头顶沙/砂砾、不可破坏方块、容器与 `recently_placed`）；
  - 第 3 层 `TerrainInteractionHandoff` 统一接管放置与挖掘，双预算独立扣减、四态独立（双关 / 仅放 / 仅挖 / 挖+放）。
- **Step 2b M2 顶空清除（T339，`1c047ad5`）**：`allow_headroom_clear=True`，支持 `headroom_jump_up`（挖头顶 1 格后起跳）与 `headroom_pillar`（挖顶格后原位跳垫继续攀升）。
- **3D 回放网页适配（T340，`32b61347`）**：`tools/navigation_replay` 完整支持 18 条 D156 场景、动态挖除方块擦除与高亮框线、挖掘事件轴、组合/旧版策略标签展示（27/27 通过）。
- **收口硬化与 M3 阶梯下挖（T341a `88b6c442`、T341b `fe408f03`、T342 `6cc1c725`、T343 `537136cc`、T344 `a78e91ad`）**：
  - T341a：统一挖/放防钻山竖向假想定价与 3D 目标高度出口判定，根治不限预算下 `d156-overhang-cliff` 钻山问题；
  - T341b：来源感知 AIR 适配与局部穿射确认，兼容非完整方块挖掘且守住 D004 半砖/屏障保护；
  - T342：M3 阶梯下挖 `stair_descend_clear`（`allow_stair_descend_clear=True`，先侧后顶、站位容差 `0.20` + 脚底支撑防护），新增 `d156-stair-descend-mine`、`d156-stair-descend-pit-trap`；
  - T343：修复虚拟节点重入已有真实表面时穿透支配剪枝与 `blocked_edges` 导致的“先挖后填”死锁，以及假设段后真实节点已知落点懒证明；
  - T344：限定 T343 保护仅作用于启用地形改造路径（纯移动零漂移），修复 `ExecutionSupervisor` 在 `pending_route` 仅凭中性制动完成时未退役旧路线的问题，并补齐 `navigation_design_metrics` 与 `CORE_SOURCES` V3 导入闭包。

### 7.2 最终独立 Fabric 实机与里程碑门禁证据

- **多轮独立 Fabric 实机（全部 `passed=True`、`source_hashes_match=True`、0 伤、0 违约）**：
  - T337 预设与纯移动零回归：`260f2933`（`direct` 5/5）、`f4e274a2`（`pure_locomotion` 3/3）；
  - T338 M1 纯挖 / 挖+放 / 隧道：`06e8b8a7`（纯挖 3/3）、`189283ee`（`direct` 挖+放 5/5）、`4b188476`（`tunnel_and_bridge` 2/2：`d156-thick-mountain-detour` 297t/12 挖）；
  - T339 M2 顶空清除：`697a0cfb`（`direct` 挖+放 2/2：`d156-headroom-ledge` 62t/1 挖、`d156-overhang-shaft` 111t/1 挖/5 放）；
  - T342 M3 纯挖：`718a17cb`（2/2：`d156-stair-descend-mine` 245t/6 挖、`d156-stair-descend-pit-trap` 97t/0 挖）；
  - **T343 最终收口批 A**（`artifacts/fabric-deployment/20261127T073812897121Z-08988bc3`，`direct` 挖+放不限预算，**5/5 零伤到达**）：
    - `d156-overhang-cliff`：179 t / **0 挖 / 5 放** / 血量 20.0；
    - `d156-stair-descend-mine`：245 t / **6 挖 / 0 放** / 血量 20.0；
    - `d156-stair-descend-pit-trap`：101 t / **0 挖 / 0 放** / 血量 20.0；
    - `d156-dig-and-bridge`：162 t / **2 挖 / 3 放** / 血量 20.0；
    - `d156-overhang-shaft`：110 t / **1 挖 / 5 放** / 血量 20.0；
  - **T343 最终收口批 B**（`artifacts/fabric-deployment/20261127T074103794240Z-cf438124`，`tunnel_and_bridge` 纯挖，**2/2 零伤到达**）：
    - `d156-stair-descend-pit-trap`：131 t / **1 挖 / 0 放** / 血量 20.0（实机 M3 揭开 9 格深岩浆坑后安全留台绕行）；
    - `d156-stair-descend-mine`：239 t / **6 挖 / 0 放** / 血量 20.0。
- **全量里程碑门禁**：
  - `scripts/run_motion_nav_shards.py`（664 模块）：656 初跑通过 + `test_rolling_ground_route` 串行 15/15 通过 + T344 修复后 4 项回归模块（共 163 用例）全通过 = **661/664 通过**；仅余 3 项敌对生物模拟摘要漂移（`test_mob_pathfinding_compatibility`、`test_mob_path_summary`、`test_hostile_mobs_collision_cache`），已在 D156 前基线 `64a7c6f3` 上复现确认属既有历史问题；
  - `tools/navigation_replay`：**27/27 通过**；
  - 公开 Java 输入门禁 `tests.test_standalone_java_gates`：**3/3 通过**。
