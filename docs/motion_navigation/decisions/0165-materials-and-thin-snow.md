# D165：材质分类、薄雪直接走、隐藏材质

日期：2026-11-21
状态：用户 11-21 批准（含 §8 两项）。D164 合并后实施，第 0 段生成器提前（T290）。

## 1. 用户的决定（11-21）

- **隐藏材质选 D**（副官 157）：
  - 支撑和净空必须已知；
  - 只有材质未知时，按所有可能材质的运动范围放行；
  - 危险处照旧严格；
  - 第一版只管地面行进。
- **第一版不开放已知裸冰。** 冰面先不计入选路代价；只按普通装备验收，不含灵魂疾行。
- **薄雪直接走**：用户原话是"人类玩家在雪地的时候也有可能掉到多层的薄雪下面，因为看不到下面"。
- **补全材质分类**：用户问起为什么没做完。路线图 09-07 第 4 节曾暂缓这件事，此后一直没有重启。

## 2. 理想的样子

熟练玩家怎么走：
- 沙漠、沙砾滩、圆石路、森林地面都照常疾跑；
- 走上半砖、地毯、雪地，不去看下面；
- 踩到冰开始打滑，就按实际滑动调整；
- 坑边和跳点前，不拿"可能是冰"去冒险。

## 3. 现状和差距

| 项 | 现状 | 差距 |
|---|---|---|
| 可走方块 | 1062 个方块里只有手列的 10 种可走：泥土、玻璃、草方块、橡木木板、石头、土径、橡木楼梯、平滑石半砖、雪、白地毯。28 种特殊效果暂缓，其余约 1024 种拒绝（`block_motion_traits.py:141`） | 沙、沙砾、圆石、深板岩、原木、其他木板、其他半砖都走不了 |
| 两份白名单 | 目录一份，`physics_1_21.py:28` 的 `_ORDINARY_MATERIALS` 另一份 | 只改其中一份，会出现规划放行、单步拒绝 |
| 一层雪 | 身份已知、碰撞为空，被分类器判成 `ordinary_shape_geometry_mismatch`；前方雪下的格未知，站面查询断开（T289 续） | 整片雪原走不了（模拟已核实，Fabric 未核实） |
| 半砖下的格 | 摩擦取样读下格，未知就返回 `NEEDS_WORLD`（T287 续 4） | 半砖跑道停在台阶前 |
| 残差恢复 | 遇到未知材质先返回 `NEEDS_WORLD`，保留旧锚点（`motion_residual.py:194`、`:309`） | 真打滑时接不住 |
| 物理参数 | 摩擦固定 0.6，没有速度倍率和起跳倍率 | 包络无从计算 |

## 4. 各决定由谁负责

| 决定 | 负责人 |
|---|---|
| 每个方块状态对运动有什么影响（参数、碰撞随什么变化、接触回调） | 方块目录。物理和能力层都读这一份，删掉 `_ORDINARY_MATERIALS` |
| 能不能站、站多高、哪些下格碰撞需要知道，包括薄雪的名义地基 | 共享站面查询（`support_surfaces.py`）。地图里下格仍记未知 |
| 取样哪一格、按什么材质计算 | `physics_1_21.py`。材质假设由调用方逐次传入 |
| 这次输入能否发出，含隐藏材质包络 | `safety.py` 的共享地面证明，只此一处。`ground_traversal`、`fixed_route` 都调用它 |
| 打滑以后从哪里接着控制 | 残差模块：用观测锚点，偏离超出已证范围就走现有偏离路径 |
| 选路 | A* 不带材质状态，沿用几何代价 |

## 5. 方案

### 5.1 分类来源统一（第 1 段）

- 写一个生成器，从本机 1.21 jar 导出每个方块状态族的事实：
  - 运动参数：摩擦 `s`、速度倍率 `m`、起跳倍率 `j`；
  - 碰撞随什么变化：静态、随状态变化、依赖方块实体；
  - 接触效果：踩踏、落地、碰撞回调；
  - 重力方块；
  - 含水状态。
- 能力层按用途归类。未识别的回调不能落进普通类，生成器要列出待审类。
- **D165 开放的范围**：参数默认、没有接触回调、静态碰撞的方块，并且形状属于已验证的形状族：
  - 整块，例如圆石、深板岩、原木、各种木板、羊毛、陶瓦、混凝土，以及已落定的沙和沙砾；
  - 半砖、楼梯、地毯、雪层。
  - 树叶碰撞是整块，按普通支撑处理，衰败后由现有的世界变化重证处理。
- **新形状族和随状态变化的方块另立 D166**：栅栏、墙、门、活板门、玻璃板、含水方块等。
- **继续暂缓**（副官 159 的归类）：
  - 潜影盒、移动中的活塞；
  - 海龟蛋、大型垂滴叶；
  - 压力板、绊线：主动踩机关应该是任务决定；
  - 脚手架、细雪；
  - 流体。
- **参数类**：冰、浮冰、霜冰、蓝冰、黏液、灵魂沙、蜂蜜，在本阶段只用于覆盖层下的取样计算。黏液和床的反弹、蜂蜜和干草的落伤修正、岩浆的伤害单独保留；已知的岩浆照旧绕开。

### 5.2 隐藏材质包络（第 2 段）

按 T289 设计第 3b 节实施，`safety.py` 是唯一负责人：
- **覆盖范围**：本次输入的实际有效期（1—2 tick）、每一个松键边界和之后的滑行、转弯时带入的横向余速。
- **混合材质要覆盖**，例如在普通格上加速、再滑上蓝冰。做法：
  - 对实际有效期传播保守的速度和位移界；
  - 同一层上的滑停按最大保留率 `0.91×0.989` 求界，不逐条枚举材质序列；
  - 跨台阶或发生碰撞时，复用现有几何证明。
- **严格动作**：从隐藏材质面起跳、在这种面上落地，第一版不放行，照旧要精确证明。
- **控制和恢复**：
  - 控制器照旧按普通材质出候选，包络决定能不能发；
  - 打滑时，残差用最新观测作锚点；
  - 超出已证范围，就走现有偏离路径。
- **不从速度反推材质**。

### 5.3 薄雪直接走（第 3 段）

- **范围**：只限 `minecraft:snow` 的 1—4 层，不含细雪。
  - 1 层没有碰撞，站在名义地基上；
  - 2—4 层保留各自真实的碰撞高度，只对下面的未知格作假设；
  - 5 层的碰撞已经覆盖到半格，按半砖处理，走 5.2；
  - 6—8 层的摩擦取样就在雪层本身。
- **名义地基**：
  - 站面查询给出带来源标记的"普通地基、正常高度"。雪不能悬空，真实地基最多比名义低 1/8 格；
  - 地图里下格仍记未知。看见下格以后，以实见为准。
- **只授权普通地面行进和自动踏升**。以下情况不用这个假设：
  - 已知坑沿进入滑停范围；
  - 必须经过已知的伤害区；
  - 严格起跳、主动下落等需要精确落点的动作。

  开阔连续的雪地上，不因为"下面理论上可能是岩浆"逐格停下。
- **不为雪下的危险方块另设规则**（用户 11-21）。按规则，雪层可以放在岩浆块上，但正常地形里基本不会出现；黏液块和蜂蜜块不会自然生成。万一碰到意外的接触效果，走现有的意外处理，不加专门的场景。
- 一层雪要被分类器接纳为"可占据、可站"。

### 5.4 和 D164、T288 的边界

- 同一个坐标，可能按 D164 §10 或 T288 的规则免查碰撞，但仍然要参与摩擦或踩踏判断。为此加一条跨任务回归：半砖下的格免查碰撞，摩擦照样取样。
- 物理接线建在 T288 落定后的代码上。生成器和目录可以提前做。

### 5.5 计算量

估算如下，实施时实测：
- **已知普通地面**：仍只算一条轨迹；
- **隐藏材质的 1—2 tick 有效期**：每个不确定的取样点最多 5 种水平响应，共用形状查询；
- **开阔地**：几何查询约 1 倍；台阶处约 2—3 倍；
- **门槛**：探索主线程 P95 ≤5 ms；途中等待 P95 ≤100 ms。

## 6. 验收

每个场景都报以下产品指标：到达（合规、不合规分开）、用时、疾跑比例、停走、停站、折返、方向反转。

| 场景 | 通过条件 | 失败事件 |
|---|---|---|
| 原几何半砖（3 格宽、中央出生、z=6—10 整宽底半砖） | 正常前进跨过 z=6，最终到达 | 再次停在 z≈5.46，或者靠夹具预填地图、靠起跳通过 |
| 同外观半砖跑道，下面分别是石头和冰 | 两条都走完；冰侧在一个宽处的 90° 转弯观察到横移并持续修正 | 冰侧发出危险输入；正常滑移被当成外力或缺格而停下 |
| 冰跑道旁边有坑 | 危险入口在发键前就收住，安全入口照常通过 | 先发不安全的键再退出；掉进坑里 |
| 连续一层雪的平地（Fabric 端到端） | 从脚下走进前方的未知列，连续通过，疾跑比例接近裸地 | 逐格停下；为看雪下的格而等待 |
| 薄雪和厚雪交界（2、4、5 层） | 实际脚高正确，5 层按半砖处理 | 用外观厚度去判碰撞 |
| 地毯下有栅栏 | 照旧严格：不穿过栅栏柱 | 忽略伸上来的碰撞 |
| 灵魂沙、蜂蜜在半砖下 | 观察到减速并连续通过，不当作停站或外力 | 漏掉 0.4 倍率 |
| 沙漠、沙砾滩、圆石路（模拟） | 和同几何的石头场景指标一致 | 任何"未分类"拒绝 |
| 遮挡下落、开启的活板门（沿用 T287 的夹具） | 结果不退步 | — |

**Fabric 数值对齐**（T289 续第 3 节、副官 159）：
- 5 条连续轨迹，摩擦起跳轨迹 0 条；
- 另保留一条普通和蓝冰之间来回跨界、带横向余速临坑收键的轨迹；
- 逐 tick 位置和速度误差 ≤1e-6。

**Fabric 产品配对**：
- 合并前按"旧新新旧"跑；
- 场景包括：原半砖、同外观石冰一对、一层雪平地、冰跑道临坑。

## 7. 实施分段

| 段 | 内容 | 和 T288 重叠 |
|---|---|---|
| 0（可提前） | 生成器和目录数据，只读 jar，不接线 | 无 |
| 1 | 目录接线、删掉 `_ORDINARY_MATERIALS`、开放 5.1 的范围、一层雪可占据；沙漠／圆石模拟场景 | `physics_1_21.py`，必须等 T288 合并 |
| 2 | 物理参数、包络、残差重锚、5 条 Fabric 轨迹；半砖、石冰、临坑三个场景 | `physics_1_21.py`、`safety.py`、`ground_traversal.py`、`fixed_route.py` |
| 3 | 薄雪名义地基、地毯和雪的场景、Fabric 产品配对 | `support_surfaces.py` |

之后：
- D166：新形状族、随状态变化的方块；
- 再往后：已知裸冰。

## 8. 待用户确认

1. **D165 开放的方块范围**：已验证形状族里参数默认、没有回调的方块（5.1）。新形状族放到 D166。
2. **压力板和绊线暂缓**：主动踩机关留给任务层决定。

和副官意见不同的地方：副官建议把"补全 1062 个方块的分类"整个另立一项。我把生成器和已验证形状族的开放留在 D165，因为成本低，又是真实地形里最常见的缺口。只有新形状族放到 D166。

## 9. 补充：按需规则要比较代价（用户 11-21 提问引出）

- 严格动作的跳过分两类：
  - **做不到**：由几何事实排除，例如平地没有更低的面，就不能下落；
  - **做得到但不需要**：现有 `demand_actions` 的规则，第一中间面有同高 Walk 时，不生成 JumpGap 或 LongJump。
- 第二类的前提是"走过去至少和跳过去一样好"。材质开放以后，这个前提可能不成立：中间格可以走，但会减速（灵魂沙、蜂蜜块），或者有危险。
- 阶段 1 开放新材质时，这条规则要改成比较代价，不能只看能不能走。
- 平地上为了更快而疾跑跳，属于"怎么走"，归移动策略那一项，不进搜索的边集。

## Additional case: friction under a bottom slab (from D168 §8, 11-24)

- In `t287-half-step`, the body stood still for 589 ticks. It was waiting for cells under a bottom slab, which can't be seen from anywhere.
- Collision is already covered by the slab (B07). Friction, though, is read from the cell below the slab (`physics_1_21.py:451`, `floor(y−0.500001)`), so ice versus stone gives different results.
- This belongs to this item's "hidden material" part. D168 only handles why the wait had no owner.
- **Acceptance (D168 §11)**: `t287-half-step` must check both outcomes:
  - if hidden friction can be handled safely, the bot crosses;
  - if it can't, the bot reports "evidence unavailable" promptly. It must not stand for 589 ticks, and it must not cycle between excluding and restoring.

## 10. Stage 1 scope settled (11-24; T323 inventory, advisor 176, user approval)

- **Opened** (state classification taken from the T290 catalog):
  - 525 IDs / 5,008 states: full blocks, slabs, stairs, carpets, snow layers 2–8. Plus the existing dirt path.
  - **Added: no-effect passable blocks, for body occupancy only.** 163 IDs / 2,617 states, such as short grass, flowers, torches, rails, redstone wire, sugar cane and light blocks.
    - Today, a body cell holding one of these is rejected by `physics_1_21.py:301`, so the bot can't walk through grass or flowers.
    - Vision is unchanged. They stay known BLOCKs with empty collision.
- **Excluded**:
  - all hazards and contraptions (magma, campfires, cactus, sweet berries, wither rose, pressure plates, tripwire, farmland, and so on);
  - blocks with callbacks, climbing or fluids;
  - D166 shapes.
- **Support and occupancy are separate**: support eligibility only checks the blocks that actually support the body. Occupancy eligibility checks the body's clearance cells (`route_validation.py:721` and similar places).
- **§9 deferred**:
  - every material opened in stage 1 has default parameters, so walking costs the same as on stone;
  - just measure whether long-jump pruning (an intermediate surface within 0.6 blocks of both endpoints) suppressed a jump that could be proved;
  - if it did, bring §9 forward.
- **Bedrock**: in the five pit scenes, the old "unsupported contact" rejection goes away. Record each pit entry: which action was used, the first contact, and whether the bot got back up to the goal's height. D161 doesn't count "can get back out" as a cost.
- **Implementation**: continued in T323.

## 11. Stage 1 merged (11-24, `edf639fe`, T323)

- **Implementation**:
  - There is now a single material source, `config/motion-navigation/block-motion-facts-1_21.json`, generated by the generator. Its effect labels come from the old hand-written catalog. `block-motion-traits-v1.json` and physics' `_ORDINARY_MATERIALS` and `_ORDINARY_SLIPPERINESS` are deleted.
  - 526 support IDs and 163 passable IDs are open. A hazard or trigger entering the open set raises an error when the catalog loads.
  - Support and occupancy are split: support eligibility only checks the blocks that actually support the body; occupancy checks the cells the body sweeps through. In the planner bitmap, empty-collision passable blocks count as air.
  - **The exploration hypothesis is checked by motion equivalence.** An unknown cell is assumed to be stone. If what's actually seen has the same geometry, the same parameters, no effects, and satisfies the action's material requirements, the hypothesis counts as fulfilled; after that the exact ID becomes a real dependency.
    - In the sand scene, literal comparison raised the advice-version count from 52 to 152, and the first offer moved from t5 to t8.
    - In single-factor replay, only the comparison was changed: the prefix advanced from 0 to 15, and requests dropped from 3 to 2.
- **Simulation**:
  - Full suite: the failures match the known 7.
  - 95 regression pairs: no arrivals lost, no damage added.
  - Sand, gravel and cobblestone match stone frame for frame.
  - Vegetation matches bare ground (115 ticks, 87.6% sprinting).
  - 18 grass-floor mazes change slightly in both directions, net +0.9% ticks, and are now consistent with stone.
  - The five bedrock scenes never touched the bedrock.
  - LongJump pruning: provable jumps went 123 → 120, and each one has a connected Walk.
- **Fabric pairing** (old-new-new-old):
  - batch A: maze_03_low, 04_low, 06_low, 06_floating, 07;
  - batch B: maze_08, 09, 01_pits, 03_pits, 05_low.
  - Per-scene elapsed ticks are within each other's range. Paired control frames and search client are equal (p50/p95).
  - The material-swap scenes (new version only, 2 rounds) match their stone versions: yard 321/322 vs 322/322, scatter 382/381 vs 382/384, dead-end 305/305 vs 304/304. Vegetation 119/119 vs bare 120/119; sprinting 0.85 in both.
  - Melee: only the existing `c1b_control_frame_tail`. p95 went from 12.2 ms (T320 session) to 13.1 ms, across sessions and not paired. Paired exploration frames show no difference.
  - Physics `step` microbenchmark: 69 → 70 µs.
- **Accepted behaviour changes**:
  - When route advice hits a material that can't be walked, the bot first walks the known part, the same as with a geometric obstacle. Before, the whole route was rejected and the bot stood still (`test_navigation_route_advice`).
  - Docking and same-support direct admission map `UNSUPPORTED` to `ROUTE_CAPABILITIES_CHANGED`, so material rejection keeps its old reason. A cost: when water or an unsupported shape blocks entry, the reason used to be "cannot connect" and could get one replan permit from the body; now it can't. No stall evidence; logged and watched.
  - The planner's surface expansion runs one extra support query per surface. It runs in a background worker, and the known-map gauges are unchanged.
- **New issues found (not caused by T323)**:
  - On Fabric, **maze_08 fails intermittently at around tick 50 with `navigation_internal_contract_failure`**. Both versions have it: old version round 1, new version round 2. The body is near (4102.75, 36, 4100.6).
    - The new version recovered after 2 frames and arrived.
    - The old version stayed in `stopping` for 2,361 frames until it timed out.
    - The formal driver swallows the exception text (`navigation_session_driver.py:526`). Previous pairings didn't include maze_08, so it went unseen.
    - Needs a follow-up investigation.
- Next is stage 2: physics parameters, the hidden-material envelope, and Fabric numeric alignment.

## 12. maze_08 contract failure fixed (11-24, `ffe4c873`, T324); stage 2 begins

- **The failure** (the new issue from §11):
  - On admission, the reference point of the advice route's completion region landed exactly on the second-to-last point. The endpoint was pulled back onto that point, and the last Walk leg became zero length. That violates `walk leg progress must advance` (`route_validation.py:404`).
  - With real spawn workers and non-deterministic timing in simulation it reproduced 40/40 times. The deterministic gauges never hit it.
- **Why it occasionally got permanently stuck**: the exploration driver's resubmission check compared against the first submission's context. After every failure at the same spot it still concluded "the position changed", so it resubmitted every frame (2,358 times in Fabric old r1).
- **Fixes**:
  - if the completion region contains the proved endpoint, keep the endpoint;
  - every resubmission updates the submission context;
  - the formal driver records the exception's type, message and innermost 8 frames (`last_contract_violation`), which now reach both the Fabric frames and the simulation trace.
- **Results**:
  - simulation 40/40 arrivals, zero exceptions;
  - paired gauges identical case by case;
  - full suite has the 7 known failures;
  - Fabric pairing old-new-new-old: old maze_08 failed in both rounds (it recovered, but one round detoured, 296 ticks); new failed 0/2 (240 ticks). All other scenes within range; melee only fails the known check.
- **Logged, not fixed**: if the completion region contains the second-to-last point but not the endpoint, the final stretch may turn back about one block. Before the fix this case threw an exception and stopped.
- **Stage 2**: after advisor 178, split into two by risk:
  - **T325**: exact physics for all six classes and the Fabric numeric harness, with no change to product admission;
  - **T326**: the envelope, mixed materials and residual re-anchoring, built together, plus the three product scenes.

## 13. T325 精确材质物理合入（11-25，`1f7fdd09`）

- 按实际承重格取样，区分移动前的滑度和起跳倍率、移动后的水平倍率。水平输入旋转和疾跑起跳使用原版 Float32 正弦表。隐藏材质的通行准入归 T326。
- Fabric 材质探针复用观察诊断记录器，采集重置和移动帧的观察管线数据。关闭时也采集 `close_release` 对应记录。
- Fabric 实机 `20261125T030333848413Z-cf56b54c` 的 12 项检查全部通过，观察管线记到 358 帧。六条轨迹共 349 tick，逐帧取样格全部匹配。位置和速度最大逐轴误差分别约为 `5.71e-9` 格和 `1.91e-8` 格/tick，均在 `1e-6` 门槛内。
- 合并门禁共 380 个模块、4,170 项，只有同一批 7 项已知失败。T108 在子进程隔离本机 Git 注入配置后独立通过 9 项。验收摘要在 `.tmp/T325/closeout/`。
- 下一项是 T326。隐藏材质包络、混合材质和滑移后按观测重锚一起交付。

## 14. T326 隐藏材质包络合入（11-25，`198cbe14`）

- Walk、Sprint 和自动踏升按本次一至两 tick 的输入、混合材质、横向余速以及每个松键点之后的完整滑行范围查支撑。临坑时可尝试几何合格的备选输入。Fabric 在客户端校验精确生效窗口，错过窗口的材质输入直接丢弃。真实回执、依赖和观测符合包络时可重锚。
- 同一候选两轮各五场到达，零伤害，全部归还输入。表中成对数值依次是两轮实测。停站和停走分别采用 Fabric 的低位移与低速段计数口径，单位均为 tick。

| 场景 | 用时 | 距离（格） | 疾跑 | 停站 | 停走 | 折返 | 反转 |
|---|---:|---:|---:|---:|---:|---:|---:|
| 原半砖 | 155 / 153 | 28.01 / 28.01 | 6.71% / 6.62% | 12 / 11 | 13 / 13 | 0 / 0 | 0 / 0 |
| 石底转弯 | 194 / 273 | 33.00 / 34.60 | 38.46% / 18.26% | 4 / 45 | 0 / 65 | 0 / 1 | 0 / 0 |
| 蓝冰转弯 | 337 / 310 | 34.72 / 33.99 | 2.08% / 2.33% | 60 / 27 | 135 / 105 | 1 / 2 | 0 / 1 |
| 临坑安全侧 | 135 / 137 | 17.90 / 17.90 | 1.56% / 1.54% | 25 / 25 | 36 / 38 | 0 / 0 | 0 / 0 |
| 临坑危险侧 | 239 / 237 | 23.95 / 24.12 | 0.43% / 0.45% | 7 / 3 | 139 / 135 | 1 / 0 | 0 / 0 |

- 原半砖两轮都在 `(0,63,6)` 仍未知时由普通输入踏上并跨过 `z=6`，旧版两次都在 `z≈5.46` 未达。两个转弯从同一已见半砖面起步。蓝冰两次出弯的横向速度为 0.690 和 0.537 格/秒，路线持续推进。
- 两条临坑路线共用入口附近的坑沿和蓝冰地面，终点设在可从临坑处看到的石面。危险侧两轮的最小身体余量约 0.129 格，无越沿、无跌落。同一地形定向反事实中，石底停车保留 0.253 格余量，蓝冰在第 5 tick 越沿约 0.055 格。包络回归拒绝该类正向候选，自动尝试通过同一检查的斜向输入。两轮晚到的实际动作键都在裸石段。
- 原始实机目录为 `artifacts/fabric-deployment/20261125T045029294469Z-83e9e81e` 和 `artifacts/fabric-deployment/20261125T045325923100Z-a6e7c722`。旧版最后一轮保存在 `20261125T045633697414Z-03f865ae`，蓝冰转弯起点未移动且清理超时，该样本工程无效。
- 合并门禁覆核 382 个模块、4,215 项。两个达到并行时限的模块均在同一候选单独通过。只剩原有的 6 条独立导出失败，原半砖回归通过。合并证据在 `.tmp/T326/gate-t326-verified.json`。
- 第 3 段进入薄雪。普通走路和自动踏升使用标记来源的名义地基，实见地基和实际脚高控制后续动作。

## 15. T327 薄雪 Fabric 验收（11-25，`76b06c6d`）

- 实见 1—4 层雪可以为下方未知格提供普通地面证明。站面、路线和输入证据记录雪层与下格。玩家当前脚高来自观测，已见的基底按实际碰撞与材质计算。实见等价普通地基时，原有路线和输入证明可继续使用。
- 一层雪按无碰撞处理。二至四层保留真实碰撞高度。五层雪沿用半砖材质包络，滑停足迹同时跨到四层雪时还会检查相邻薄雪的地基。普通行走、疾跑和自动踏升检查实际输入及松键后的完整滑停范围。严格起跳和主动下落使用原始观测几何。
- 独立 Fabric 五场全部到达并归还输入，零伤害。两次旧版对照均在一层雪场从出生点起步失败，裸地均用 139 tick。以下是 `76b06c6d` 同轮数据。

| 场景 | 用时（tick） | 距离（格） | 疾跑 | 停站（tick） | 停走（tick） | 折返 | 反转 |
|---|---:|---:|---:|---:|---:|---:|---:|
| 裸地 | 139 | 35.07 | 83.46% | 4 | 0 | 0 | 0 |
| 一层雪 | 150 | 34.86 | 76.56% | 4 | 0 | 0 | 0 |
| 2／4／5 层过渡 | 235 | 35.04 | 0% | 11 | 10 | 0 | 0 |
| 地毯与栅栏 | 164 | 35.98 | 52.11% | 4 | 0 | 0 | 0 |
| 原半砖 | 153 | 28.01 | 6.94% | 12 | 13 | 0 | 0 |

- 一层雪轨迹记录到 108 个雪已见而下格仍未知的坐标。一层和过渡场全程零起跳。过渡各稳定区间实测脚高分别为 64.125、64.375、64.500。地毯场经过栅栏旁的绕行空间，身体与栅栏柱零重叠。过渡场有 31 次错过输入窗口、零晚到实际输入。
- 最新实机目录为 `artifacts/fabric-deployment/20261125T061821014862Z-25581455`。同一功能的上一轮 `20261125T060613466377Z-5d1c0ce2` 五场也全部合规到达，一层雪 142 tick、疾跑 81.06%，同轮裸地 139 tick、疾跑 83.21%。旧版对照为 `20261125T053632697644Z-265a71ed` 和 `20261125T060239081315Z-805abb63`。
- 回归门禁覆盖 384 个模块的 4,240 项。动作注册表接线修正后，在 `76b06c6d` 重跑受影响的 8 个模块共 116 项，以及注册表生命周期和导航结构检查。只剩原有的 6 条独立导出失败。门禁汇总为 `.tmp/T327/gate-t327-verified.json`。
