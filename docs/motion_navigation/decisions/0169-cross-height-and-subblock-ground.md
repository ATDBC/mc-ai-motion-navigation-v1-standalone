# D169：跨高度探索与非完整微高差联合方案

日期：2026-11-25
状态：**用户 2026-11-25 批准，步骤 0（T329）、步骤 1（B1 / T330）与步骤 2（B2 / T331）已合入，进入步骤 3（B3 / T332）**（主导者起草，已基于 T328 只读调查与副官 179/180 评审修订；更新并接替 [D155](0155-cross-height-exploration-plan.md) 的探索跨高度主线）。

依据：
- T328 只读调查：`.claude/codex-tasks/T328-result.md`（HEAD `81fbd988`，D165 三段合并后）
- 副官 179 评审：`.claude/advisor/179-cross-height-and-subblock-framing.md` / `179-reply.md`

---

## 0. 一句话结论与共同边界

把**非完整微高差（`0 < |Δy| ≤ 0.6`）回归普通地面 Walk/Sprint**，与**跨高度探索（无层数限制的乐观估计）**合并为一个联合阶段推进。

两条线共用同一条核心边界（副官 179）：
> **探索可以估计任意高度的远路，导航只执行从当前身体状态能证明的下一段。**
- 探索侧绝不让虚拟/抽象表面混进已知前缀；新事实到来后由真实扩展器重建边再推进前缀。
- 导航侧绝不把“两端高度差 `≤ 0.6`”当成“整条腿天然安全”；删掉 200-tick 整段离线轨迹绑定后，仍由 1.21 物理计算器对每个 1–2 tick 控制窗及每个可松键时刻证到安全落稳。

---

## 1. 理想图（先于代码，按熟练玩家标准）

### A. 跨高度未知探索
1. **无层数限制，差几层就估几层**：目标比身体高 3 格、8 格还是 20 格，或者人在高台深处、目标在更低层，都不应因为看不见目标地面或高台边缘就在第 1 帧卡死。
2. **自然顺坡、遇墙就绕**：
   - 看不清远处地形时，先顺着当前已知地面朝目标方向推进，边走边看清眼前的台阶、楼梯、墙或悬崖；
   - 一旦视野里出现真实向上的楼梯/斜坡或向下的缓坡，能真实缩小与目标的高度差，路线会自然被吸引过去；
   - 目标在正上方二楼（同 XZ、更高 Y）时，不会站原地抬头干等，而是沿走廊/未知出口走出去找上楼的路；
   - 遇到已知绝壁或死胡同，照常绕行，不会因为乐观估价重新扎进 U 形死路；
   - 必须先翻过比起终点都高的山脊或高桥时，不被固定竖直范围卡死。
3. **跨层不抖动**：上下台阶、从草方块踩到土径，不因为跨过整数高度边界就清空连接缓存、丢掉搜索范围或无故重搜。

### B. 非完整微高差（`|Δy| ≤ 0.6`）
1. **和裸地一样自然地走和疾跑**：走上或走下土径（±0.0625）、地毯（±0.0625）、1–4 层薄雪（±0.125–0.5）、底半砖（±0.5）、楼梯（±0.5），就是普通的走路和疾跑，不切动作状态、不无故减速、不中途停站重接。
2. **高危边缘同样守住底线**：带横速或疾跑从半砖/薄雪走下且旁边是坑、斜上楼梯头顶有低矮天花板、连续多级微下阶中途松键，都能在发键前由物理窗口安全拦住或选安全方向，零跌落、零意外掉血。

---

## 2. 现状与差距（T328 实证）

| 维度 | 现状（HEAD `81fbd988`） | 实测后果与代码位置 |
|---|---|---|
| 未知高度假想 | 只填唯一单层 `L = floor(min(body_y, goal_y))` 的 `L-1/L/L+1` 三格 | 无地图 27 条仅 21/27 到达；`steps-up`、`slab-steps`、`long-mixed`、`hill-switchback`、`hill-pyramid` 全停起点；三级坡 `b` 首搜 `outgoing=[]`（`exploration_search.py:321,415,1018`） |
| 整数层状态震荡 | `_scope_key` 含 `floor(body_y)`；`_cache_layer = (session, L)` | 草方块 `64.0` → 土径 `63.9375` 都会触发 `body_layer_changed`、丢弃已扩范围、拒收在途请求、清空 `PlannerConnectionCache`（`exploration_search.py:316,675,1745`） |
| 竖直搜索框 | 初始 `min/max(body_y, goal_y) ± 4`，`_grow_scope` 只扩 XZ 不扩 Y | 中途须翻过高于起终点 5 格以上的地形会漏格（`exploration_search.py:298,347`） |
| 启发式 | 仅 XZ 曼哈顿下界，无高度维度 | 视野中出现真实爬坡/下坡时缺少高度差收敛引导（`known_map_planner.py:2518`） |
| 微高差强制升格 | `1e-6 < \|Δy\| ≤ 0.6` 的 Walk 边全部标 `requires_ground_traversal_proof=True`，进入 200-tick 整段离线绑定回放；且受 `first_ground_run` 门控，严格动作后的微高差只能退回停稳进出的 `Step` | `t327-snow-transitions`（35 格）用时 **235 tick、0% 疾跑、11 tick 停站**（途中停站 7 tick + 终点制动 4 tick，对照裸地 139 tick / 83.5% 疾跑）；`t287-half-step`（28 格）**153 tick、6.9% 疾跑、12 tick 停站**（`actions/walk.py:724`、`flat_sprint.py:198`、`ground_navigation.py:619`、`route_admission.py:1305,2540`、`fixed_route.py:1109`） |
| 局部安全证明现状 | 普通 `verified_ground_route_candidate` 锁死 `\|Δy\| ≤ 1e-9` 且全程 `on_ground`；但 T326/T327 新增的 `verify_ground_material_window` 与 `_GroundReleaseBounds` 已原生支持自动踏升及有限 Y 区间内向下短暂离地 | Fabric 实测走下 0.5 格半砖/5 层雪会短暂离地 **3 tick**（`t287-half-step` t914–916、`t327-snow-transitions` t558–560）；底层物理窗口能力已具备，主要是上游多层旧门控未松开（`safety.py:100,175,459`） |
| 单 tick 首效错窗 | 材质包络证明把首次生效窗口锁死为 `[t+1, t+1]` | `t327-snow-transitions` 错窗 31 次（29 次派发前 `<50 ms`，P50 16.1 ms）；`t327-snow-one` 错窗 10 次（全部 `<44 ms`）；而 `t287-half-step` 有停站却 0 错窗，属独立问题（`actions/walk.py:406`） |

---

## 3. 职责审计（按物理风险重划三档）

### 3.1 高度变化三档归属

| 档位 | 物理范围 | 唯一负责人 | 规则与说明 |
|---|---|---|---|
| **第 1 档：连续微高差** | `0 < \|Δy\| ≤ 0.6`（土径、地毯、薄雪、半砖、楼梯） | **普通 Walk / Sprint**（局部物理安全窗） | 规划不再打 `requires_ground_traversal_proof`、不受 `first_ground_run` 封锁；执行按 1–2 tick 控制 + 松键落稳局部物理校验放行，支持移动交接与疾跑 |
| **第 1 档备选：受控踏步** | `\|Δy\| ≤ 0.5` 且普通局部证明未通过（窄台、特殊低顶、缺全列支撑） | **`Step`** | 保留为独立受控备选，凭自己的入口、落点和停稳条件接管，不强加给普通连续地形 |
| **第 2 档：低台沿直走下落** | `-3.0 ≤ Δy < -0.6`（含连续下坡，零伤） | **`ground_traversal`** | 保留 D167 的滚动穿越证明、有序落点校验与支撑变化复证，不再背负 `≤0.6` 微高差 |
| **第 3 档：严格动作** | `Δy > 0.6` 上升、`Δy < -3.0` 高落差、跨坑 | **`JumpUp` / `ControlledDrop` / `JumpGap` / `LongJump`** | 保持严格入口窗口、伤害预算和独立执行器 |

### 3.2 跨高度探索与导航职责

| 决定 | 唯一负责人 | 改动要点 |
|---|---|---|
| 未知区域的跨高度乐观估价与方向选择 | 探索搜索（`exploration_search.py` + `known_map_planner.py`） | 退役单层体素假想，在已知-未知边界建局部假想、远端按无层数限制高度差估价 |
| 已知前缀截断与新事实确认 | 探索搜索客户端（`ExplorationSearchClient`） | 任何依赖假想/未确认事实的首条过渡边之前截断前缀；新事实到来后由真实扩展器重建再推进，绝不把虚拟表面混进已知前缀 |
| 当前身体下一段能否安全走/跑过微高差 | 共享地面安全层（`safety.py`）与 `FixedRouteController` | 统一局部 1.21 物理短窗 + 松键落稳证明，禁止用 `\|Δy\| ≤ 0.6` 跳过物理安全检查 |
| 路线拉直与疾跑标注 | `route_straightening.py` / `flat_sprint.py` | 拉直保留同高（含同一非整数高度如整条半砖/薄雪）精确拉直，**异高折线保留踏面和转折点不直接拉直**；疾跑放开通过普通微高差 Walk |
| 搜索缓存生命周期 | `PlannerConnectionCache` + `StandingRegions` | 真实已知格连接缓存跨身体整数层复用，不再因 `floor(body_y)` 全清；含假想或范围截断的缓存条目显式核对上下文 |

---

## 4. 前提核对

| 现有机制 | 当初为什么存在 | 现在是否仍成立 | 本阶段结论 |
|---|---|---|---|
| `safety.py:100` 普通 Walk 要求 `\|Δy\| ≤ 1e-9` 且全程 `on_ground` | B03 早期没有精确物理计算器，用 `Δy=0` 防意外踩空 | 不成立：现有 1.21 计算器（对齐 Fabric `~1e-8`）及局部包络已能准确推演 `≤0.6` 踏升与短暂微下阶着地 | 升级为按物理走廊、零伤、落稳支撑验收，不再硬卡 `Δy=0` |
| `actions/walk.py:724` 对 `\|Δy\| ≤ 0.6` 强制 `requires_ground_traversal_proof` | 把微高差塞进 D037 的整段绑定回放 | 不成立：整段绑定导致无法疾跑、无法移动交接、被迫中途停站 | 去掉微高差的强制 proof 标记；`ground_traversal` 收口给 1–3 格直走下落 |
| `exploration_search.py:316,415` 单层假想 `L = min(body_y, goal_y)` 与 `floor(body_y)` 作用域键 | D161 第 1 步只做平地同层 | 不成立：卡死所有看不见目标的爬坡和深高台下坡，还导致跨土径/台阶清缓存 | 退役单层假想和 `body_layer_changed` 作用域重置 |
| `known_map_planner.py:2518` 仅用 XZ 启发式 | 平地阶段够用 | 不足：多层地形下缺少高度差引导 | 改为按启用动作、伤害预算和实际搜索边价核验的 `max(h_XZ, h_Y)` |
| `route_straightening.py:125` 拒绝异高拉直 | 防斜切楼梯内角、漏中间落脚 | **仍然成立**（副官 179 核实） | 保留：同高（含同非整数高度）允许拉直，异高折线保留踏面和转折点 |

---

## 5. 方案设计

### 5.1 B 线：非完整微高差（`0 < |Δy| ≤ 0.6`）回归普通 Walk / Sprint

1. **建边与搜索（`actions/walk.py`、`known_map_planner.py`）**：
   - `0 < |Δy| ≤ 0.6` 的相邻可站表面直接生成普通 `SurfaceWalkEdge(requires_ground_traversal_proof=False)`，同时检查起止支撑、步高范围内自动踏升或微下阶所需的中间净空（沿用真实几何校验，而非只看端点）；
   - 不再受 `first_ground_run` 门控限制：严格动作（如 `JumpUp`、`JumpGap`）之后照常可接普通微高差 Walk；
   - `Step` 边保留为当普通微高差几何/局部证明不满足时的受控备选（例如缺乏连续通行条件的窄台或特殊台阶），不删除 `Step` 能力。
2. **建议证明、接纳与交接（`ground_navigation.py`、`route_admission.py`、`actions/walk.py`、`fixed_route.py`）**：
   - 普通建议接纳（`prove_ground_polyline` / `prove_mixed_route_advice`）允许连续合法的 `|Δy| ≤ 0.6` 微高差腿，不再因没有 `traversal_group` 或多 Y 值直接拒收；
   - 取消 `WalkSegment` 因脚高集合大于 1 就禁用移动交接、完成契约、直接续接和朝向注视的限制（保留 `traversal_plan is not None` 仅用于 1–3 格直走下落）；
   - `FixedRouteController` 启动与运行不再要求 `Δy > 0.05` 必须挂 `GroundTraversalPlan`。
3. **局部安全与松键落稳证明（`safety.py`、`fixed_route.py`、`motion_residual.py`）**：
   - 统一普通地面 Walk/Sprint 的局部验证：对 1–2 tick 租约以及每个可松键时刻，用 1.21 物理计算器推演到安全落稳；
   - **关键安全约束（吸收副官 179）**：
     - 不把“3 tick 离地”写死成通用阈值；对微下阶短暂离地，必须由物理推演证实：**全程零落地伤害、不越出走廊与允许高度带、不撞低顶、最终稳定着地且支撑满足门槛**；
     - 放开 `_GroundReleaseBounds` / 局部验证覆盖**窄台、侧向楼梯、连续两级下阶（如 5→4→2→0 层雪）**的真实物理推演，无法证明安全滑停时立即在发键前拒绝，尝试备选安全输入或提前减速（临坑绝不放行）；
     - 隐藏材质（半砖、地毯、5 层雪）与薄雪名义地基（1–4 层雪）继续复用 T326/T327 的材质包络与等价地基保留机制，不回退任何 D165 验收项。
4. **疾跑放开（`flat_sprint.py`、`route_admission.py`、`actions/walk.py`）**：
   - `flat_sprint` 允许共线且包含普通微高差（无 `traversal_plan`）的直道合并评估疾跑；
   - 刹车距离采样（`_sprint_braking_steps`）不再因合法踏升或微下阶（`Δy > 1e-7`）作废，改为按实际路径走廊与物理推演计算安全减速距离；
   - 疾跑经过临坑微下阶时，若无法证到安全停住，局部安全证明直接拒绝疾跑并提前降为 Walk。
5. **单 tick 首效错窗独立子步（B3，与 B1/B2 分开提交）**：
   - 先在 B1+B2 上复测 `t327-snow-one` 和 `t327-snow-transitions` 的错窗与耗时；
   - 若材质/薄雪证明仍因单 tick 首效窗 `[t+1, t+1]` 高频错窗，单独实施：允许材质窗口覆盖 `[t+1, t+2]` 首效，**必须同时证明两条分支**（`t+1` 沿用上一输入或已松键、`t+2` 施加新输入），并使回执和残差按实际首效 tick 对齐，验收同时核查临坑松键安全。

### 5.2 A 线：跨高度探索（更新 D155，无层数限制乐观估计）

采用副官 179 推荐的 **A2 收窄版（边界局部假想 + 远端无层数限制高度差估价）**：

1. **取消单层全局 `L` 与端点早退**：
   - 删掉 `_HypotheticalFacts` 的固定单层 `L = floor(min(body_y, goal_y))`；
   - 目标 `G` 处于未知区域时，不再在 A\* 之前因 `goal_surface_missing` 直接退出（`exploration_search.py:1018`），允许搜索以“当前已知边界 + 远端无层数限制估价”朝目标推进。
2. **已知-未知边界的局部假想与前缀隔离**：
   - 在真实已知区域内部，完全使用现有的三维表面扩展器与六种动作（墙、楼板、悬崖、通道继续严格约束方向，防 U 形死路）；
   - 当已知站面相邻一列在当前高度附近未知时，生成**局部假想过渡**（平推进入未知边界），显式记录眼前待确认的支撑与净空作为 `questions`；
   - **严守前缀边界**：任何进入假想过渡的边都截断在 `prefix_boundary` 之外，绝不进入已证已知前缀；当新观测到来时，由真实扩展器在真实世界上重建该边并确认后，再推进前缀（防止同一列上下两层串错或提前接到楼上）。
3. **远端无层数限制的高度差估价（不给大片未知区逐层铺节点）**：
   - 不在未知区把每个 `(x, z)` 铺出 `Δy` 层实体方块；未知前沿通过轻量的跨层/远端估价连接目标 `G`，**差多少层就估多少层，无层数上限**：
     - **上升估价**：按每上升 1 格的乐观台阶代价估算（且包含向上爬升所需的水平步进约束，确保目标在同 XZ 正上方时自然向外找上楼入口，不原地抬头死等）；
     - **下降估价**：不强加“每降 1 层至少横移 1 格”（采纳副官 179 修正：合法零伤下落可横移 1 格降 3 格，带伤害预算可降更多），按当前任务伤害预算和启用动作的合法下降率估价；
     - **同高优先作平手规则**：不强行压制真实楼梯——一旦视野里出现真实向上的楼梯或向下的坡，能真实减少 `|y - goal_y|`、拉低剩余估价，A\* 会立即优先走真实楼梯/坡道。
4. **三维可采纳启发式**：
   - 快照搜索启发式升级为 `max(h_XZ, h_Y)`；
   - `h_Y` 严格按**本次启用动作集合、伤害预算和实际搜索边价**推导下界（例如：上升受启用动作最小每格上升边价率约束，如普通微高差 Walk 启用时为 `5 / 0.6`；零伤下降受 `14 / 3` 约束，允许大落差时按实际落差边价曲线取下界），保证严格可采纳、不与 `h_XZ` 重复累加。
5. **竖直搜索范围与缓存解耦**：
   - `_scope_key` 移除 `floor(body_y)`，彻底消除跨整数高度触发的 `body_layer_changed`、范围丢失与在途请求拒收；
   - `PlannerConnectionCache` 的真实已知格条目跨身体整数层复用，不再因 `_cache_layer` 全表清空；含假想或范围截断的条目显式核对上下文；
   - `_grow_scope` 同步支持竖直方向按需扩张（或根据已触达边界的 Y 极值动态外扩），不再卡死起终点 `±4` 格。
6. **通用遮挡观察站位暂不预做**：
   - 保持现有视野内全部确认 + `questions` 视线引导；跑完无地图 27 条和多层新场景后，只针对真实暴露的遮挡卡死再补最小观察站位。

---

## 6. 副官 179 意见核对与取舍

- **全部采纳**：
  1. 共同边界（探索估任意高度、导航只证下一段，新事实到来后真实重建再推进前缀）；
  2. 取消“下降每层至少横走 1 格”的错误约束（改为仅上升需水平步进，下降按允许落差率）；
  3. 采用 A2 收窄版（边界局部假想 + 远端高度差估价），不给大片未知区逐层造节点；
  4. 保留 `Step` 作受控踏步备选、`ground_traversal` 保留给 D167 低台沿/连续下坡；异高折线暂不拉直；
  5. 先定共同接口、先交付 B（拆成 B1 Walk / B2 Sprint / B3 错窗独立子步）、再交付 A、最后用 `slab-steps` 等场景联合验收；
  6. 补测 T328 未跑的 5 条上升/混合课当前 HEAD 首败字段，并修正 `drop-4-budget` 无地图夹具伤害预算透传；
  7. 将**带横速沿坑边下半砖、斜上楼梯遇低顶、连续下阶中途松键**列为 B 线必过反例，不把 3-tick 离地写死成阈值。
- **无分歧点**：主导者与副官在框架、拆步与安全边界上完全一致。

---

## 7. 分步实施计划（每步独立提交、配对验证）

| 步骤 | 内容 | 核心验证靶子 |
|---|---|---|
| **0. 基线补齐与接口冻结** | 补测当前 HEAD 下无地图 27 条（确认 5 条上升/混合课精确首搜返回）及三级坡 `b`；修复无地图量尺未透传 `drop-4-budget` 伤害预算的夹具缺口；固定 `t327-snow-transitions` / `t287-half-step` 途中停站与终点制动拆分基线。 | 无地图 27 条 + `b` 基线表 |
| **1. B1：微高差回归普通 Walk** | `0 < \|Δy\| ≤ 0.6` 去掉强制 `requires_ground_traversal_proof` 与 `first_ground_run` 封锁；打通建边 → 建议接纳 → `RouteAdmitter` → `FixedRouteController` 局部物理安全证明与移动交接；保留 `Step` 备选与 `ground_traversal` 1–3 格下落。 | 三条高危反例（带横速临坑下半砖、斜上楼梯低顶、连续下阶松键）；`t287-half-step`、`t327-snow-transitions` 途中停站大幅下降/归零；D165/D167 回归零退步 |
| **2. B2：微高差放开 Sprint** | 放开 `flat_sprint` 与刹车采样穿过普通微高差 Walk；运行时疾跑局部窗口同步验证临坑减速与安全落稳。 | `t327-snow-transitions`（目标疾跑从 0% 显著提升、用时逼近裸地）、`t287-half-step`（疾跑从 6.9% 提升）、疾跑临坑半砖反例零跌落 |
| **3. B3：单 tick 首效错窗（按实测触发）** | 在 B1+B2 后量错窗；若材质/薄雪仍高频错窗，独立提交：支持 `[t+1, t+2]` 双分支首效证明与残差实际首效 tick 对齐。 | `t327-snow-one` / `t327-snow-transitions` 错窗明显下降，临坑松键零退步 |
| **4. A1：无层数限制跨高度探索** | 退役单层体素假想，实现边界局部假想 + 远端无层数限制高度差估价；升级可采纳 `max(h_XZ, h_Y)` 启发式；删 `floor(body_y)` 的 `_scope_key` 与 `_cache_layer` 全清；支持竖直范围按需扩张。 | 无地图 27 条（`steps-up`、`long-mixed`、`hill-switchback`、`hill-pyramid`、`drop-4-budget`）、三级坡 `b`、新增同 XZ 二楼目标与翻越山脊场景；`long-wall` / `u-trap` 不退化；等计算 P95 ≤ 100 ms、探索主线程 P95 ≤ 5 ms |
| **5. 联合验收与 Fabric 实机配对** | 端到端跑 `slab-steps`、多层半砖/薄雪爬坡、第 1 组 33 场、D165 材质/薄雪场、T142、已知图导航 27 条；在主工作区跑 Fabric “旧新新旧”配对（含雪过渡、原半砖、跨高度爬坡与多级下坡、探索常规批、近战回归）+ `tests/motion_nav` 全量门禁。 | 全部产品指标（到达/合规到达、用时、疾跑、途中停站/终点制动、停走、折返、反转、等计算 P95、主线程 P95） |

---

## 8. 验收标准与红线

1. **安全与硬边界**：
   - 未知空间仍不给通行权，虚拟/假想边绝不进入已知前缀；
   - 全部合规到达零新增失败、零新增伤害；B 线三条高危反例（带横速临坑下半砖、斜上楼梯低顶、连续下阶松键）100% 通过；
   - D165 既有五场（裸地、一层雪、雪过渡、地毯与栅栏、原半砖）及石/冰/临坑场景零退步。
2. **产品指标（实机配对与模拟均报全套指标）**：
   - 无地图 27 条课程：从 21/27 提升至 **27/27**（含修复预算透传后的 `drop-4-budget` 与跨层微高差混合课 `slab-steps`），三级坡 `b`、同 XZ 二楼目标、翻越山脊全部到达；
   - `t327-snow-transitions`：不再 0% 疾跑、不再因段界反复途中停站，用时向裸地靠拢；`t287-half-step` 疾跑和流畅度显著改善；
   - 草方块 ↔ 土径、连续上下台阶过程中，无 `body_layer_changed` 触发的范围重置与整表清缓存。
3. **性能红线**：
   - 途中等计算 P95 ≤ **100 ms**（重点核对 `long-wall`、`u-trap`、同 XZ 多层目标与高坡）；
   - 探索相关主线程 P95 ≤ **5 ms**。
4. **失败三分类**：所有量尺报告严格按预期失败 / 真正失败 / 未判定三类呈现，并区分“到达”与“合规到达”。

---

## 9. 待用户确认

1. **方案整体与分步顺序**：按 **步骤 0（补齐基线与契约）→ B1（微高差普通 Walk）→ B2（微高差 Sprint）→ B3（错窗独立子步）→ A1（无层数限制跨高度探索）→ 联合实机配对** 推进，是否同意？
2. **路线拉直范围**：本阶段保持“同高（含同非整数高度）可拉直，异高折线保留踏面和转折点不直接斜拉”，避免切楼梯内角，是否认可？
3. **遮挡观察站位**：保持“先不预做通用观察站位，跑完无地图 27 条与多层新场景后按真实遮挡失败再补”，是否同意？
4. **启动授权**：确认后，我将立即把 **步骤 0** 的基线实测与契约检查交给 Codex CLI 执行，并正式提交本方案文档。

---

## 10. 步骤 0 完成（T329，2026-11-25）

分支 `claude/d169-T329`（`b0ac4562`）已合入 `claude/route-reset`。
- **代码与夹具**：补齐 `ExplorationDriver` / `ExplorationDecisions` / `tests/sim/explore_runner.py` 的 `damage_budget` 透传；新增 `tests/sim/d169_scenes.py`（3 条 B 线高危反例：`d169-pit-side-slab`、`d169-diagonal-stairs-low-ceiling`、`d169-consecutive-down-steps-release`；3 条 A 线跨高度新场景：`d169-second-floor-same-xz`、`d169-ridge-over-start-goal`、`d169-three-level-slope-b`）及 `tests/motion_nav/test_d169_step0_baseline.py`。
- **基线证据**（`.tmp/T329/baseline-report.md`、`exploration-baseline.json`、`b-baseline.json`）：
  1. **无地图 27 条课程**：**21/27 到达（21/27 合规到达）**，6 条均为真正失败，0 伤、0 契约异常：
     - `steps-up`、`slab-steps`、`long-mixed`、`hill-switchback`：首搜在 `exploration_search.py:1023` 因 `goal_surface_missing` 直接返回 `no_known_route`（`expanded_nodes=0`）；
     - `hill-pyramid`：首搜发现山顶后前向触边 `scope_too_small`，反向目标边界检查在 tick 1 超时（`target_boundary_timeout`，`expanded=2502`），tick 3 因山顶在单层假想中孤立被判 `no_route_within_complete_scope / target_component_inside_scope` 并于 t7 早退；
     - `drop-4-budget`：0 点对照为预期失败（t58，`no_known_route`）；2 点任务预算下首搜返回 `complete`（21 节点、5 个已知前缀点），上台走 24.89 格后在 t314 转 `no_known_route`，停在上台侧边 `(1.3082, 68, 0.4522)`（t361）。
  2. **A 线 3 条跨高度新场景**：**0/3 到达**（`d169-second-floor-same-xz` 首搜 `goal_surface_missing`；`d169-ridge-over-start-goal` 首搜 `complete` 爬至 y=66.25 后因单层假想停在 y=64 而在 y=66 转 `no_known_route`；`d169-three-level-slope-b` 首搜进入图搜索后 `no_known_route`）。
  3. **B 线 5 场模拟**：**5/5 零伤合规到达**，全部中性释放、V3 错窗 0 次：
     - `t327-snow-bare`：134/139 tick、85.61% 疾跑、停站 5/0/5（总/途中/终点）；
     - `t327-snow-one`：133/138 tick、86.26% 疾跑、停站 5/0/5；
     - `t327-carpet-fence`：150/155 tick、55.41% 疾跑、停站 5/0/5；
     - `t287-half-step`：147/152 tick、6.90% 疾跑、停站 **13/8/5**（途中 8 tick：t42–45、t121–124），停走 2 段；
     - `t327-snow-transitions`：183/188 tick、0.00% 疾跑、停站 **13/8/5**（途中 8 tick：t81–84、t128–131），停走 2 段。
- **合并门禁**：`tests/motion_nav` 全量分片 378/378 通过（376/378 分片一次通过，`test_rolling_ground_route` 单独复跑 15/15 OK，`test_full_view_air_telemetry` 主工作区补跑通过）。下一步进入步骤 1（B1 / T330）。

---

## 11. 步骤 1 完成（B1 / T330，2026-11-25）

分支 `claude/d169-T330`（`5629c4b3`、`e0b3620d`）已合入 `claude/route-reset`。
- **核心变更**：
  1. `0 < |Δy| ≤ 0.6` 普通 Walk（`SurfaceWalkEdge`，`requires_ground_traversal_proof=False`）退出 `GroundTraversalPlan` / `Step`，改由局部 1–2 tick 1.21 物理窗口 + 全程松键证明执行（`safety.py`、`fixed_route.py`、`actions/walk.py`、`support_surfaces.py`、`route_validation.py`、`ground_navigation.py`、`route_admission.py`、`geometry.py`、`exploration_search.py`、`motion_residual.py`）。
  2. 新增有界微踏面承重带校验（脚尖初搭高阶时仅在有真实允许材质接触的前提下，按 `[max(feet_y - step_height - 0.05, local_corridor_min_y), feet_y + 0.05]` 合并踏面支撑，仍严格拒绝临坑/1 格台沿悬空）；并确立“无实时物理锚点（`entry_physics_state is None` 或参考图搜索）不选微高差 Walk、自动落回 `StepEdge`”的前置不变式（`known_map_planner.py`）。
  3. 主线程优化：接受任意合法 `rectangle_release`、O(1) 标量枚举中性材质组合、候选排序用 1-tick 租约仅对胜出输入扩展 2-tick 租约、兜底 `exact_release` 限 128 步/次且单帧共享 8 次预算。
  4. D167 1–3 格台沿下落继续走 `GroundTraversalPlan`；5 处原用半砖构造 `GroundTraversalPlan` 的旧契约测试改用 1 格下落地形保持原断言不弱化；新增 `tests/motion_nav/test_d169_b1_subblock_walk.py`（12 项行为与安全边界测试）。
- **验证结果**（证据存档 `.tmp/T330/`）：
  1. **B 线 5 场模拟（V1 & V3，全部零伤合规到达、全释放、0 错窗、所有多高度段 `traversal_plan=None`）**：
     - `t327-snow-bare`：134/139 tick、85.61% 疾跑、停站 5/0/5（不变）；
     - `t327-snow-one`：133/138 tick、86.26% 疾跑、停站 5/0/5（不变）；
     - `t327-carpet-fence`：150/155 tick、55.41% 疾跑、停站 5/0/5（不变）；
     - **`t327-snow-transitions`**：**183/188 → 156/161 tick（−27 tick）**、疾跑 **0.00% → 46.10%**、停站 **13/8/5 → 5/0/5（途中停站 0）**、0 折返、0 反向；
     - **`t287-half-step`**：**147/152 → 126/131 tick（−21 tick）**、疾跑 **6.90% → 50.81%**、停站 **13/8/5 → 5/0/5（途中停站 0）**、0 折返、0 反向。
  2. **B 线 3 条高危反例（正式视觉）**：**3/3 零伤合规到达**（`d169-pit-side-slab` 62t 最低 y=63.5 不进东坑；`d169-diagonal-stairs-low-ceiling` 70t 走开顶楼梯、低顶楼梯 0 样本；`d169-consecutive-down-steps-release` 55t 逐租约 tick 真相回放验证松键安全）。
  3. **已知地图 27 课**：**27/27 合规到达**（`slab-steps` 96→97 tick，其余 26 课 tick 完全不变）。
  4. **单进程主线程耗时**：
     - `t287-half-step`：`subblock_walk/running` P50 **7.98 ms** / P95 **10.15 ms** / max **11.91 ms**，整体 `ExplorationDriver.tick` P95 **108.50 → 88.68 ms**、max **177.14 → 128.43 ms**；
     - `t327-snow-transitions`：`subblock_walk/running` P50 **7.34 ms** / P95 **10.64 ms** / max **12.57 ms**，整体 `ExplorationDriver.tick` P95 **263.06 → 108.59 ms**、max **893.43 → 191.09 ms**。
- **合并门禁**：`tests/motion_nav` 全量 379/379 通过（worktree 分片 378/379 全过、0 失败 0 超时，`test_full_view_air_telemetry` 8/8 + `test_d169_b1_subblock_walk` 12/12 主工作区补跑全过）。下一步进入步骤 2（B2 / T331：跨微高差开启普通 Sprint）。

---

## 12. 步骤 2 完成（B2 / T331，2026-11-25）

分支 `claude/d169-T331`（`879955dc`）已合入 `claude/route-reset`。
- **核心变更**：
  1. 规划、拉直/疾跑标注与建议接纳放开跨普通微高差（`0 < |Δy| ≤ 0.6`，`requires_ground_traversal_proof=False`）的 `MovementMode.SPRINT`，保留 `CROUCH` / `CRAWL` 同高限制与 1 格台沿下落 `GroundTraversalPlan` 边界（`actions/walk.py`、`flat_sprint.py`、`ground_navigation.py`、`route_admission.py`）；共线微高差直道按水平段长分段并在高差腿处向顶点对齐回退（绝不插值 Y）。
  2. 执行与安全层：`_handoff_scoring_geometry`、`_prepare_subblock_frame`、`_walk_finish` 与 `decide` 打通微高差疾跑续跑、离地微下阶期间饥饿值退回 Walk 与移动交接；`safety.py` 放行微下阶离地 `state.sprinting`（`fall_distance ≤ 0.65, vy ≤ 0`），并在中性释放帧严格要求 `not outcome.sprinting`，新增 `_split_release_bounds_allow` 用重力/空气保持率 O(1) 界定跨踏面滑停包络。
  3. 新增 `tests/motion_nav/test_d169_b2_subblock_sprint.py`（13 项行为与安全边界测试，覆盖规划、接纳、低姿/1 格台沿边界、离地疾跑与饥饿退回、半砖沿刹车预留、段界支撑、强迫临坑疾跑拦截、正式视觉雪/半砖疾跑与 1/2-tick 松键真相回放）。
- **验证结果**（证据存档 `.tmp/T331/`）：
  1. **B 线 5 场模拟（V1 & V3，全部零伤合规到达、全释放、0 错窗、0 折返/反向、0 契约异常、所有多高度段 `traversal_plan=None`）**：
     - `t327-snow-bare`：134/139 tick、85.61% 疾跑、停站 5/0/5（不变）；
     - `t327-snow-one`：133/138 tick、86.26% 疾跑、停站 5/0/5（不变）；
     - `t327-carpet-fence`：150/155 tick、55.41% 疾跑、停站 5/0/5（不变）；
     - **`t327-snow-transitions`**：**183/188 → 156/161 → 136/141 tick（较 B1 −20 tick，较 T329 −47 tick，距裸地仅 2 tick）**、疾跑 **0.00% → 46.10% → 84.33%**、停站 **13/8/5 → 5/0/5（途中停站 0）**，4 段多高度全疾跑（含踏升与微下阶离地疾跑）；
     - **`t287-half-step`**：**147/152 → 126/131 → 112/117 tick（较 B1 −14 tick，较 T329 −35 tick）**、疾跑 **6.90% → 50.81% → 81.82%**、停站 **13/8/5 → 5/0/5（途中停站 0）**，2 段多高度全疾跑。
  2. **B 线 3 条高危反例（正式视觉）**：**3/3 零伤合规到达**（`d169-pit-side-slab` 62→43t，最低 y=63.5，强迫疾跑态拦截直冲并安全绕离；`d169-diagonal-stairs-low-ceiling` 70t，低顶楼梯 0 样本；`d169-consecutive-down-steps-release` 55→44t，1/2-tick 疾跑松键真相回放全过）。
  3. **已知地图 27 课**：**27/27 合规到达**（`slab-steps` **97 → 83 tick**，其余 26 课完全不变；总用时 2437 → 2423 tick）。
  4. **单进程主线程耗时（`subblock_walk/running`，P50 / P95 / max ms）**：
     - `t327-snow-transitions`：V1 独跑 **7.90 / 12.39 / 14.42 ms**，V3 **8.08 / 12.48 / 14.57 ms**（低于 15 / 40 ms 门槛；V1 首跑 1 次未复现的 t39 74.72 ms 仅 11 物理步，归类为未判定）；
     - `t287-half-step`：V1 独跑 **5.94 / 12.55 / 14.95 ms**，V3 **5.94 / 12.15 / 15.15 ms**。
- **合并门禁**：`tests/motion_nav` 全量 380/380 通过（worktree 分片 379/380 全过、0 失败 0 超时，`test_full_view_air_telemetry` + `test_d169_b2_subblock_sprint` 主工作区补跑全过）。下一步进入步骤 3（B3 / T332：材质/薄雪证明双分支 `[t+1, t+2]` 首效窗口）。

---

## 13. 步骤 3 完成（B3 / T332，2026-11-25）

分支 `claude/d169-T332`（`63374b71` + `2edcdb43`）已合入 `claude/route-reset`（`30e51931`），同时 3D 探索回放升级分支 `codex/exploration-replay-3d`（`6cbede3d`，已修正 `Ctrl` 疾跑 / `Shift` 潜行键位标签）已合入（`44d88b65`）。
- **核心变更**：
  1. **材质/薄雪双分支 `[t+1, t+2]` 首效窗口 + 同格材质一致性**（`63374b71`）：`safety.py` 新增 `DelayedGroundMaterialBranch`、`latest_first_tick` 与 `_MaterialBindings` 精确逐格绑定（消除 5 层雪与底半砖多 tick 展开时的 $5^3$ 假混合组合爆炸），保留 96 步主动 + 24 步释放延迟预算及零 Java 改动；`fixed_route.py` 的 `_widen_ground_material_window` 仅对最终选中的 `movement` 枚举合法前置输入（中立、`PARTIALLY_APPLIED`、普通 `IN_FLIGHT`），在 `AMBIGUOUS` / `safe_default` / 带视角跳跃潜行操作的在途输入时保守维持 `[t+1, t+1]`；`actions/walk.py` 发射 `(first_tick, material_proof.latest_first_tick)`；`motion_residual.py` 按实际 `actual_first` 对齐前置样点、航向与分支包络，兼容 Runtime 收窄后的 `[t+2, t+2]`，对超窗或前置失配继续 fail-closed。
  2. **放宽微下阶落地后的平地疾跑入口速度上限**（`2edcdb43`，按旧防御清理授权）：T332 消除 5 层雪/半砖误刹车后，3 tick 离地微下阶落地时的合法水平速度达 `3.08–3.27 格/秒`（略高于平地稳态惯性上限 `SPRINT_CALIBRATED_INERTIAL_SPEED ≈ 3.0643 格/秒`），原 `route_admission.py` 的旧平地上限会把落地后的整条平地长直道降级成 Walk。现新增 `SPRINT_SUBBLOCK_DESCENT_INERTIAL_SPEED`（`flat_sprint.py`，对应 4 tick 离地 `0.91` 空气保持率，约 `3.7205 格/秒`），在 `route_admission.py` 中用于微下阶落地后的平地疾跑接纳并同步按 `max(1.0, speed / SPRINT_CALIBRATED_INERTIAL_SPEED)` 等比放大刹车余量（与 `ground_navigation.py` 一致）；超此上限的异常高速仍降回 Walk。
  3. 新增 `tests/motion_nav/test_d169_b3_material_window.py`（13 项，含 100 条 `5×5×2×2` 双格材质真相轨迹、临坑雪/半砖自动收紧 `[t+1, t+1]` 与残差 fail-closed 检查），并在 `test_navigation_suggested_segment.py`、`test_navigation_session.py` 与 `test_motion_residual.py` 中补齐对应契约断言。
- **验证结果**（证据存档 `.tmp/T332/`）：
  1. **宽窗口 `[t+1, t+2]` 覆盖率**：`t327-snow-one` **97.7%**（125/128）、`t327-snow-transitions` **98.9%**（90/91）、`t287-half-step` **95.8%**（23/24）。
  2. **V3 1-tick 延迟注入（每第 4 个非中性材质请求延后 1 tick）**：`t327-snow-one` 错窗 **31/31 → 0/24**（163 → 137 tick）、`t327-snow-transitions` 错窗 **22/22 → 0/18**（157 → 136 tick，途中停站 0）、`t287-half-step` 错窗 **6/6 → 1/5**（唯一余项为 t45 平地 Walk 释放未证）。
  3. **常态模拟（V1 / V3，零伤、0 错窗、0 折返/反向、0 契约异常）**：
     - **`t327-snow-transitions`**：**135/140 tick**（较 B2 再 −1 tick、距裸地仅 1 tick）、疾跑 **86.33%**（较 B2 +2.00 pct）；
     - **`t287-half-step`**：**110/115 tick**（较 B2 再 −2 tick）、疾跑 **83.33%**（较 B2 +1.51 pct）；
     - `t327-snow-bare` / `t327-snow-one` / `t327-carpet-fence` 保持不退步。
  4. **单进程主线程耗时（P95）**：`t327-snow-one` **4.80 ms**、`t327-snow-transitions` **14.56 ms**（`flat_material/running` P50 **10.5 → 4.9 ms**）、`t287-half-step` **12.39 ms**，全部低于 15 ms 门槛。
  5. **安全与回归**：100/100 双格材质真相轨迹零失配；B 线 3 条高危正式视觉反例 **3/3 零伤合规到达**；已知地图 27 课 **27/27 合规到达**（2423 tick 不变）。
- **合并门禁**：`tests/motion_nav` 全量 **381/381** 通过（worktree 分片 380/381 全过、0 失败 0 超时，`test_full_view_air_telemetry` + `test_d169_b3_material_window` + `test_navigation_suggested_segment` 主工作区补跑全过）。下一步进入步骤 4（A1 / T333：跨高度探索 Plan X）。

---

## 14. 步骤 4 完成（A1 / T333，2026-11-25）

分支 `claude/d169-T333`（`d979047e`、`daba4f0b`、`13172052`）已于独立 Fabric 实机配对通过后合入 `claude/route-reset`（`cb34b8b3`）。
- **核心变更（副官 #181 评审确认后的统一 3D 续接图 + 懒精证）**：
  1. **废除 D155 单层全框假想世界，改用统一三维真实表面 + 轻量单调 Y 乐观续接图 + 首边界注册动作精证**（`exploration_search.py`、`known_map_planner.py`）：单次搜索同时扩展真实三维站面（复用六种注册动作与 `PlannerConnectionCache`）与按需生成的乐观续接列（检查支撑、净空、中间列和伤害预算，进入未知后沿目标高度单调变化；允许已知台沿一格下落和真实半砖微下阶作为首待证边并回到真实站面）。评分使用三维一致性下界 `max(h_XZ, h_Y)`（无层数上限），同价优先全已知与平地 Walk；仅对胜出路径的首个真实→未知过渡调用注册动作精证，否决排除并重选、改价重排；前缀截断在真实来源面，`all_known=False`、`reaches_destination=False`；并增加支配剪枝、`known_site` 缓存与 `real_targets` 提前跳过（`long-wall` / `u-trap` 峰值展开下降 32%–33%）。
  2. **跨整数高度保留范围与缓存、按轴按需扩框与封闭判定**：身体跨整数高度保留 `scope_bounds` 与 `PlannerConnectionCache`，垂直扩框按触框方向扩 `up`/`down` 并作废负列缓存；正搜穷尽且未触框判封闭，已知目标加反向检查（`sealed-target` 扩框 0 次）。客户端精确跟踪前缀依赖、首动作问题格、续接假设与失败阻塞证据。
  3. **有界下落崖边观察探头**（`exploration_decisions.py`、`navigation_session.py`、`exploration_driver.py`）：当首边界为未知下落且来源面可站立时，由探索在来源面生成边缘探头点（建议末端半宽 0.05 格，角点距中心约 0.071 < 0.08 格停稳半径；窄区接纳检查旧完成区三轴包含），通过普通 Walk 站稳取证，证据提前入图即撤销，零伤害预算不启探头。
  4. 新增 `tests/motion_nav/test_d169_a1_cross_height_exploration.py`（12 项），并将 3 条跨高度场景（`d169-second-floor-same-xz`、`d169-ridge-over-start-goal`、`d169-three-level-slope-b`）接入 `exploration_fabric_cli.py` 与 `exploration_fabric_runtime.py`。
- **模拟验证**（证据存档 `.tmp/T333/round2/`）：
  1. **无地图 27 课**：**27/27 合规到达**（较步骤 0 基线 21/27 全部打通：`steps-up` 73t、`slab-steps` 69t / 疾跑 72.1%、`hill-switchback` 161t、`hill-pyramid` 112t、`long-mixed` 152t、`drop-4-budget` 2 点预算 170t / 1 伤、t23 站立取证 0 tick 无增益等待；0 点对照 `drop-4-budget-zero` 归类为**预期失败**，停在上层零伤未启探头；真正失败 0、未判定 0）。
  2. **跨高度 3 场**：**3/3 合规到达**（步骤 0 为 0/3：`d169-second-floor-same-xz` 136t、`d169-ridge-over-start-goal` 203t、`d169-three-level-slope-b` 88t）。
  3. **已知地图 27 课**：**27/27 合规到达**，与 T332 零差异。
  4. **7 场独立进程异步配对**：**7/7 到达**（`long-wall` 796→764t、0 超时、途中等计算 P95 13.65→11.84 ms；`u-trap` 途中等计算 P95 51.08→14.11 ms、疾跑 61.9%→70.5%；`maze_01` 129→122t、主线程 P95 4.96→2.30 ms；`maze_08` 258==258t、主线程 P95 5.66→4.58 ms；3 条跨高度场景全部到达、主线程 P95 1.08–4.20 ms，严格动作空中段导致的途中等计算窗口为导航不可中断段特性，worker 实测回复 50–70 ms）。
- **合并门禁**：`tests/motion_nav` 全量 **382/382** 通过（worktree 分片 `.tmp/T333/gate-t333.json` 覆盖全部 652 模块并修正 5 处旧契约测试后 381/382 全过；主工作区补跑 `test_full_view_air_telemetry`、`test_d169_a1_cross_height_exploration`、`test_t272c_exploration_look` 与公开 Java 门禁 `test_standalone_java_gates` 28/28 全过）。

---

## 15. 步骤 5 联合独立 Fabric 实机配对与 D169 收口（2026-11-25）

在主工作区合入前按“旧（D169 前基线 `daf1005e`）—新（`13172052`）—新—旧”顺序完成全部联合 Fabric 实机配对（原始摘要存 `.tmp/D169-fabric/`），并核对 3D 回放数据包加载。所有探索场次零伤害、零远端拒绝、全部归还输入。

### 15.1 B 线微高差与薄雪五场实机旧-新-新-旧配对

| 场景 | 旧版 `daf1005e` 用时（r1/r2） | 新版 `13172052` 用时（r1/r2） | 疾跑（旧→新） | 停走 tick（旧→新） | 错窗（旧→新） | 搜索客户端 P95 ms（旧→新） |
|---|---:|---:|---:|---:|---:|---:|
| `t327-snow-bare` | 141 / 139 | 141 / 139 | 81.1% → 79.9% / 81.3% | 0 → 0 / 0 | 0 → 0 / 0 | 1.21 / 1.22 → 1.16 / 1.12 |
| `t327-snow-one` | 145 / 140 | 140 / 142 | 79.4% → 83.2% / 80.2% | 0 → 0 / 0 | 5 → 1 / 2 | 1.84 / 1.78 → 1.11 / 1.11 |
| **`t327-snow-transitions`** | **213 / 197** | **151 / 150** | **0.0% → 70.3% / 71.6%** | **18 → 6 / 0** | **9 → 1**（含 15 次 2-tick 延迟） | **2.65 / 2.69 → 1.15 / 1.21** |
| `t327-carpet-fence` | 154 / 158 | 156 / 161 | 71.2% → 62.7% | 0 → 0 | 1 → 0 | 1.32 / 1.39 → 1.25 / 1.25 |
| **`t287-half-step`** | **155 / 155** | **118 / 118** | **6.9% → 72.9%** | **13 / 10 → 0** | **1 / 1 → 0 / 0** | **3.27 / 3.32 → 1.33 / 1.51** |

- 原始实机目录：旧 `20261125T151600099725Z-9e5f074e` / `20261125T152216142171Z-2ef6c643`，新 `20261125T151810187146Z-f4767f9b` / `20261125T152012722094Z-692bfde5`。

### 15.2 A 线标准探索与三格下落旧-新-新-旧配对

| 场景 | 旧版 `daf1005e` 用时（r1/r2） | 新版 `13172052` 用时（r1/r2） | 距离 m（旧→新） | 折返（旧→新） | 搜索客户端 P95 ms（旧→新） |
|---|---:|---:|---:|---:|---:|
| `maze_03_low` | 171 / 169 | 187 / 189 | 32.9 / 33.2 → 34.7 / 34.7 | 0/0 → 1/0 | 2.79 / 3.45 → 1.24 / 1.38 |
| `maze_08` | 248 / 240 | 250 / 248 | 51.3 / 51.1 → 52.4 / 52.4 | 0/0 → 3/0 | 2.01 / 1.98 → 1.08 / 1.09 |
| `u-trap` | 292 / 290 | 299 / 291 | 69.9 / 69.5 → 72.6 / 70.1 | 3/3 → 3/3 | 2.72 / 2.64 → 1.35 / 1.44 |
| **`long-wall`** | **785 / 786** | **751 / 754** | **212.3 / 212.2 → 201.4 / 201.1** | 1/1 → 1/1 | **2.80 / 2.81 → 1.71 / 1.66** |
| `a3` | 82 / 81 | 80 / 86 | 10.3 / 10.8 → 10.4 / 10.5 | 0/0 → 0/0 | 3.70 / 2.88 → 1.16 / 2.03 |

- 原始实机目录：旧 `20261125T152904838567Z-7f9c81b6` / `20261125T153802503600Z-897e3349`，新 `20261125T153204566322Z-794300fc` / `20261125T153503970727Z-297b510a`。

### 15.3 新增跨高度三场实机两轮验证（新版 `13172052`，6/6 零伤合规到达）

| 场景 | 用时（r1 / r2） | 距离 m（r1 / r2） | 折返 / 反转 | 错窗 | 搜索客户端 P95 ms |
|---|---:|---:|---:|---:|---:|
| `d169-second-floor-same-xz` | **137 / 130** | 18.63 / 18.33 | 1/0、0/0 | 0 / 0 | 2.84 / 2.08 |
| `d169-ridge-over-start-goal` | **259 / 260** | 28.04 / 27.19 | 5/0、2/0 | 3 / 6 | 0.76 / 0.77 |
| `d169-three-level-slope-b` | **86 / 85** | 15.02 / 15.02 | 1/0、1/0 | 0 / 0 | 1.49 / 1.41 |

- 原始实机目录：`20261125T152424913660Z-32e59b98`、`20261125T152609770351Z-763b68c5`。

### 15.4 里程碑近战回归（新版 `13172052`）

- **C1-B 移动近战**（`20261125T154101064975Z-98fe87e1`）：行为 **30/30 通过**（正例 20/20、负例 10/10、无效夹具 0），仅既有 `c1b_control_frame_tail`（P95 13.36 ms，与 D165 §11 的 13.1 ms 一致）。
- **C1-C 受击外力恢复**（`20261125T154434698459Z-c0fb4008`）：正例 **20/20**、负例 **9/10**（唯一负例 `negative-late-old-plan` 为 0-tick 注入窗口夹具限制，与 11-21 / 11-23 三次历史运行完全一致；另有既有 `c1c_control_frame_tail` 与 JVM 端 `client_tick_jitter`，Python 回复 1.39–6.06 ms）。
- **跳跃近战**（`20261125T154812297735Z-f1a69275`）：**18/18 全部通过**，0 失败、0 错窗触发。

### 15.5 结论

D169 联合阶段（步骤 0 → B1 → B2 → B3 → A1 → 步骤 5 联合实机配对）全部完成并合入 `claude/route-reset`（`cb34b8b3`）。D155 单层全框假想正式由统一三维乐观续接 + 首边界精证取代；非完整微高差（`|Δy| ≤ 0.6`）回归普通 Walk/Sprint 并支持材质/薄雪双分支 `[t+1, t+2]` 窗口。后续自然进入 D164 §23 待排项（第 5 项起跳进场、第 7 项路线质量、D167 §13 疾跑恢复）。
