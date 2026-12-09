# D178 弓和弩（D171 第 6 步）

> **状态：D178 完成。6a 弓 12-08 合入；6b 弩 12-09 合入（T428 底层 + T429 集成，§10）。[阶段记录](../stages/d178-bow-and-crossbow.md)** 原状态：主导者代定（12-08 凌晨），副官 218 质疑后修订（第 7 节）。 用户 12-07 夜授权推进 D171 第 5–7 步。现状调研 T412（`.tmp/d173/T412-result.md`）。建在 D173（手、武器档案）、D175（按住使用、举盾减速、骷髅的箭模拟）之上。

## 1. 理想的样子（熟练玩家带着弓 / 弩）

1. **该用弓的时候用弓**：
   - 苦力怕在远处就射，不让它靠近；
   - 够不着的目标（隔沟、隔水、在高台）、逃跑的动物追不上时用弓；
   - 僵尸用近战更快。
   - 武器按"更快打死、更少挨打"选，不来回换。
2. **拉满再放**：弓拉 20 tick 满弓（伤害高、带暴击），弩预先装好（25 tick），靠近时一按就射，射完再装。
3. **算抛物线、预判走位**：
   - 箭从眼睛下约 0.1 格出、满弓初速 3.0（弩 3.15），每 tick 阻力 0.99、重力 0.05；
   - 按目标速度提前量瞄准；
   - 射击线被方块或自己人挡住就不放。
4. **拉弓时走得慢**（0.2 倍、不能新起疾跑，和举盾同一套物理）：拉弓时不追人，站好再拉。
5. **知道射中没有**：用伤害事件（来源是自己、类型是箭）确认；数箭，没箭了就换近战。

## 2. 差距（T412，已核实）

| 方面 | 现状 | 缺什么 |
|---|---|---|
| 武器档案 | 只有剑、斧、盾 | 弓、弩（拉弓曲线、满弓 tick、初速、散布、伤害系数、弩装填 tick） |
| 手 | 按住 / 松开已有；选槽只按近战 DPS | 远程：拉弓、松手（同帧带瞄准）；弩：装填、发射；按箭数判断能不能用 |
| Java | `allowsControls` 只放行 `neutral` 和 `attack_entity`：用物 / 松手不能同帧转头或移动；已装填弩的即时使用报 `item_use_not_started` | 放行用物 / 松手带视线和移动；弩即时使用的回执 |
| 观察 | 自身有使用剩余 tick（可推算拉力）、逐槽数量；弩装填状态未导出 | 自身弩是否已装填 |
| 瞄准 | 没有 | 弹道求解（`projectile_motion.py` 可复用）+ 提前量 + 射击线检查 |
| 命中确认 | 近战有来源确认；远程没有回执 | 复用 `AttackAttemptReport`，按箭飞行时间窗匹配来源为自己的箭伤 |
| 选武器 | 战术里没有"用远程"的分支 | 战术按目标选近战 / 远程 |
| 仿真 | 骷髅的箭已有；玩家不能射箭 | 玩家拉弓 / 装填、生成箭、命中怪物、扣箭 |
| 夹具 | 能给物品；真值能按主人识别机器人的箭 | 弓 / 弩场景、逐箭命中谁 |

## 3. 每个决定的负责模块

| 决定 | 负责 | 本步变化 |
|---|---|---|
| 用不用远程、打谁 | 战术 | 远程交战方式（档案驱动）：站位 → 拉满 → 瞄准 → 放；规则生成候选（近战 / 远程），按"击杀用时 + 预计挨打"选；不承诺打到死：拉弓途中苦力怕逼近、领队走进射击线等不安全时放弃这一箭（取消前确认不会误射，见第 7 节） |
| 站哪射 | `StandPolicy` | 远程站位：射击线通畅、目标够不着我、在射程内；沿用 D174 打分 |
| 瞄哪 | 纯函数弹道求解（一个模块）：远程出手用它向 `GazeArbiter` 请求瞄准，`StandPolicy` 用同一个函数找射击位置（"射击线通畅"只有一个定义） | 复用 `projectile_motion`；提前量用 `TargetTrack` 速度，放手前按样本年龄、飞行时间和自身移动重算 |
| 拉弓 / 松手 / 装填 / 发射、数箭 | 手 | 新操作只在手里；武器名只在档案和手 |
| 看哪 | `GazeArbiter` | 瞄准请求和近战出手同级 |
| 拉弓时怎么走 | 物理（T405 已做） | 不变 |
| 射中没有 | 出手证据（`attack_evidence`） | 远程证据：箭飞行时间窗内来源是自己的箭伤 |

## 4. 分段

- **6a 弓**：档案、手（拉 / 放、数箭）、Java 放行用物 + 视线同帧、弹道瞄准、战术远程交战（苦力怕远射、够不着的目标）、命中确认、仿真玩家射箭、实机场景。
- **6b 弩**：装填 / 发射、自身装填状态观察、弩即时使用回执、预装填策略、实机场景。

## 5. 验收

- 场景（仿真 + 实机）：
  - 苦力怕从 15 格外走来，机器人带弓：在它进 3 格前射死，0 自爆；
  - 僵尸在 2 格宽沟对面：用弓打死；
  - 逃跑的牛；
  - 骷髅对射；
  - 没有箭时回到近战。
- 指标：命中率、每次击杀用箭数、击杀用时、掉血、拉弓次数和放空次数、选武器切换次数。
- 回归：单目标、两只僵尸、苦力怕、骷髅、跟随、C1-B / C1-C / 跳跃近战不变（不带弓时逐字节一致）。

## 6. 主导者代定（待用户复核）

1. 只在战术判断远程更好时用弓（苦力怕、够不着、追不上），僵尸默认近战。
2. 弓总是拉满再放（不做半弓速射）。
3. 弩放在 6b，先做弓。

## 7. 副官意见（218）与采纳

- 采纳：弓的理由（远处的苦力怕、够不着、追不上）只够"考虑射"，不够"打到死"；拉满是 6a 的默认，重要的例外是**放弃不安全的一箭**。
- 采纳：战术选武器；手报告箭数、弩是否已装填并执行；弹道求解是纯函数，远程出手和 `StandPolicy` 共用。
- 采纳：**弓的松手包不带朝向**，服务端按松手那一刻角色的朝向发射，所以瞄准必须在松手前一帧已经生效；T414 修的同帧准入不等于瞄准正确，要在实机核对落点。
- 采纳：**弓的取消或租约到期本身也会射出**（拉满 3 tick 以上松开就发射），所以"放弃这一箭"不能只靠取消；已装填的弩射出后可能回执 `item_use_not_started`，要防止重复重试。实际发射和命中对象用夹具真值核对。
- 采纳：命中确认按新出现的、来源是自己的箭伤，匹配到目标和飞行时间窗；两支箭时间窗重叠时，有箭身份就用，否则不逐箭归属；每条事件只计一次。
- 采纳：先量转弯的牛的横向落空，再决定要不要更好的预测器。
- 验收补：**拉弓时领队走进射击线**（必须放弃）、**弩已装填、身上没有散箭**时能射。

## 8. D177 之后的修订（12-08）

### 8.1 基础已经做完的部分（T414、T417，实机探针 46/46）

- Java：用物 / 松手可以同帧带转头和移动；已装填弩的即时发射回执（只证明发出，卸载、箭和命中看观察）。
- 观察：自身已装填弩的箭数（`charged_projectile_count`）。
- 手的查询：`pull`、`can_fire_bow`、`crossbow_loaded`、`arrow_count`。
- 夹具：真值按主人识别机器人的箭和逐箭命中对象。
- **还没有**：弓 / 弩的武器档案、仿真里玩家射箭、弹道瞄准、远程战术、远程命中证据、实机战术场景。

### 8.2 原版事实（1.21 反编译，开工前再逐条核对）

- 箭伤害 = ⌈箭速 × 2.0⌉（附魔另加）；满弓初速 3.0，飞几 tick 后约 6 点。满弓的箭带暴击，再加随机 0 到（伤害 / 2 + 1），所以满弓约 6–10 点：20 血的僵尸 / 苦力怕约 3 箭。
- 拉力 = min(1, (x² + 2x) / 3)，x = 拉弓 tick / 20；拉 3 tick 以上松手（含取消、到期）就会射出。
- 苦力怕：目标在 3 格内开始点火（30 tick），超过 7 格或看不见就熄。
- **开工前补查**：怪物被箭射中后的反应（僵尸、苦力怕会不会朝射手冲；骷髅对射）；箭的击退。

### 8.3 和 D177 的整体策略怎么接

- 用不用弓是整体策略里的选择，和"继续打 / 撤离 / 借掩体"一样按 Jev 选项格式记录：`engage` 带一个武器参数（近战 / 弓），由规则按"预计击杀用时 + 预计挨打"选，记录两边的估计。
- 武器档案只在档案和手里出现，战术只看档案字段（D173）。

### 8.4 D177 的教训，用在这里

- **先查原版再定战术**（T421：墙角等待被原版"看不见也拉弓"推翻）。
- **仿真只证明逻辑通**，数字以实机为准（D177 §8.9：仿真僵尸比实机凶）。
- **实机夹具要复现锁定条件**：骷髅、僵尸要看见才锁定；开场挑衅不能和生成同一 tick。
- **多种做法用同一构建 + 运行时开关对比**，按 ABCCBA 顺序；输了的分支连同开关一起删。

## 9. Revised 6a plan (advisor 222, pending user confirmation)

**Goal**: turn an encounter melee would have lost into a kill. Don't use the bow where melee already does well.

- **Main scene**: a visible, attack-authorized target standing on an isolated platform or pillar. Terrain changes are off (melee default), and there is a clear shooting line. Melee alone can't reach it.
  - Don't use a 2-block ditch as the main scene. The robot can jump it and the mob can cross it, so melee doesn't necessarily fail.
- **Second scene**: a fleeing cow. It needs a simple horizontal lead.
- **Third scene**: melee can reach the target, but only by a long exposed detour. The same rule decides it.
- **Controls**: creepers, skeletons, and zombies on flat ground. These check that the bow isn't used when it shouldn't be; there is no requirement to kill them with it.

**How it plugs into the overall strategy**
- Keep `kind=engage`; the Jev record uses the two option ids `engage/melee` and `engage/bow`.
- **Integration bug to avoid**: today the selector keeps the active option as long as the kind is the same. If the weapon changes, the log would say bow while melee is still executing. The option identity must include the weapon.
- The rule compares **time to first effective hit + exposure**:
  - melee: needs an authorized route to strike distance;
  - bow: needs arrows, a usable stand, a clear arc, draw time and flight time.
- Unknown map / search still running → melee feasibility is "unresolved". A good shot can win without first proving melee is impossible.
- The whole-fight estimate is only logged (same as D177).

**Simulator**: reuse the arrow integrator. Add:
- the player drawing and releasing (observable);
- arrows used up;
- the first block or entity the arrow hits, and one damage event attributable to the robot.

Static targets and scripted sideways-moving targets cover the execution contract. Go straight to Fabric for: how the mob reacts after being hit (does it charge), knockback, repeat accuracy, and whether the target can close in before the next draw.

**Safe abort is in the first slice**:
- Vanilla: cancelling, or letting the lease expire, after more than 3 ticks of drawing also fires the arrow.
- Candidate mechanism, to be verified: switching hotbar slot mid-draw. Vanilla `tickActiveItemStack` calls `clearActiveItem` when the item in hand changes, which does not go through `onStoppedUsing`.
- Prove on Fabric that a leader crossing the shooting line mid-draw stops the shot without an arrow being fired.

**Task split**
- First agree one "shot attempt record".
- Then three parallel tasks with no file overlap:
  - **A**: bow profile + pure-function aiming / shooting-line solver;
  - **B**: hand draw / abort / release + ranged hit evidence (using the existing hand queries);
  - **C**: player arrows in the sim + Fabric fixtures.
- Finally one integration task: `strategy_options`, `StandPolicy`, encounter driver.

**Acceptance**
- Same scene, melee only vs. bow allowed:
  - isolated platform;
  - same geometry with a short melee route open;
  - the cow.
- Metrics:
  - kills within the deadline;
  - time to first confirmed damage;
  - arrows fired / hits / wasted;
  - HP lost;
  - weapon switches.

  Failed melee runs stay in the denominator.
- Add:
  - leader crossing the shooting line mid-draw → no arrow fired;
  - arrows used up with no melee route → ends without repeatedly switching weapons.
- Removed from the old acceptance list: "kill the creeper before it gets within 3 blocks" and "must beat the skeleton with the bow".
- Kept: not carrying a bow, the old gauges are byte-identical (cheap, and proves melee is unchanged).

## 10. 6b 弩（副官 223，主导者定）

- **保留 `engage/crossbow`**：弩的独立价值是把装填成本放在暴露之前付掉——已装填的弩可以等过挡线、一清线就立刻射；不做无条件预装 / 重装。
- **原版事实**（T428 对照 1.21 jar）：装填 25 tick、满进度后松手才装上；提前松手或中途换槽不耗箭；装填留在物品上，换槽保留；单次用物立即发射，速度 3.15、必暴击、**不继承射手速度**；装填中移动 ×0.2、不能新起疾跑。实机探针 76/76，发射请求到见箭 2 tick。
- **集成（T429）**：和弓同一把尺子比首次有效命中用时 + 暴露（空弩含 25 tick 装填）；近战 vs 远程沿用 6a 规则，弓 vs 弩取首击更早的，选定后按目标保持；已装填时清线且瞄准生效后只发一次 `fire_loaded()`，**发射后不续租**（续租会让空弩开始装填）；挡线时不射、保留装填，超过 10 tick 换清线站位；发射后在动作边界重新比较，重装只在 27 tick 短时损失不破保底时做。
- **验收**：空弩孤立高台（只带弩）近战 0 → 击杀；预装弩 + 弓 vs 只带弓的首击用时；预装弩遇领队挡线不射、保留装填、0 误伤；对照不误用弩。
