# D177 混合敌人 阶段记录

设计：[D177](../decisions/0177-mixed-enemies.md)（主导者代定，12-07 夜，待用户复核；副官 217 质疑后修订）。现状调研 T408（`.tmp/d173/T408-result.md`）。

## 5a：焦点、侧移、挡箭（12-08 合入，主导者代定，待用户复核）

**做了什么**
- T416：
  - 仿真：箭先打中路上第一个实体（怪或机器人），怪中箭掉血；怪物反击用脚本开关（`retaliate` / `none`）。
  - 6 个混合场景（双僵尸 + 骷髅、僵尸 + 苦力怕、三种各一、有 / 无掩体一对、未授权的骷髅在打我）、`tests/sim/mixed_gauge.py`、实机夹具（`StartMixedEncounter`）和 `scripts/mixed_metrics.py`（逐箭主人和命中对象来自服务端真值）。
  - 核实前提：T406 已把箭和爆炸并入每只怪的"最早受伤时刻"，紧迫统一不用再做。
  - 侧移方向：从"挡住名义移动的那个旁敌"生成（原来固定取第二个威胁）；有仇恨在我、但没授权攻击的怪也进站位打分（不进挥击和选焦点）。
  - 挡箭：只用于站位打分。射手眼睛到候选身体的线段按深度看，先经过别的怪（包围盒 +0.3，按预计到达 tick 外推）或已知方块就算挡住。
  - 首选"威胁速率 ÷ 击杀用时"试过后撤回：30 场里 29 场完全一样，没有收益。
- T419 焦点来回换：
  - 三种混战里，骷髅快放箭时焦点切过去、放完下一帧又切回。切焦点挡不住马上要放的箭，那是盾和走位的事。
  - 规则：换焦点到**远程**威胁（档案 `engagement == "ranged"`）时，要求能在它放箭（接触）前打到它；近战和打一下就退（苦力怕）照 D174 原规则，因为它们的焦点决定站位和退路，本身就是防御。
  - 先后试了三版：对所有物种都加，双僵尸量尺 21/60 变化、16 场退步，触发止损；对非近战加，苦力怕场变慢；只对远程加，最好。
- 用物租约续租宽限 1 → 3 tick（D175 遗留）：实机回归里控制帧漏了一帧，1 tick 宽限到期，盾重新举起、服务端用物计数只到 4，没挡住。重新举盾要付 5 tick 预热，多举两 tick 没有代价；显式松开不变。

**仿真**（6 场景 × 5 种子，实机时序模型）：全胜 30/30；掉血 195 → 188，机器人中箭 44 → 42，三种混战掉血 46 → 39；"更紧迫 → 更紧迫"来回换 2 → 0；用时持平。旧量尺 217 场逐字节一致。走位打分帧 P95 增量 2 / 3 / 5 个威胁 +0.12 / +0.21 / +0.41 ms。

**Fabric**（旧 `3540abe7` = 主线行为 + 混合夹具；新 `de101e3a`；旧新新旧，每边每场 2 次）

| 场景 | 旧：用时 / 掉血 / 中箭 | 新：用时 / 掉血 / 中箭 |
|---|---|---|
| 双僵尸 + 骷髅 | 316, 308 / 19, 10 / 4, 3 | 299, 340 / 15, 12 / 4, 3 |
| 僵尸 + 苦力怕 | 330, 421 / 0, 0 | 319, 399 / 0, 0 |
| 三种各一 | 463, 379 / 14, 18 / 4, 4 | **331, 391 / 4, 8 / 1, 2** |
| 有掩体 | 236, 242 / 16, 8 / 4, 2 | 189, 216 / 9, 12 / 2, 2 |
| 无掩体 | 282, 206 / 9, 11 / 2, 3 | 271, 289 / 8, 8 / 2, 2 |
| 未授权骷髅 | 108, 115 / 8, 7 / 2, 2 | 92, 100 / 7, 4 / 2, 1 |

- 12/12 全部击杀；总掉血 120 → 87（−27%），三种混战 32 → 12；"更紧迫"换焦点三种混战 15 → 4。
- 回归：剑对打、两只墙角 0 掉血，两只侧面 3；苦力怕、跟随通过；C1-C 12/12、C1-B 11/11、跳跃近战 9/9。
- 持盾骷髅回归 1 次漏挡（见上，租约宽限）。修后在合并候选上复测：持盾骷髅 4/4 击杀、0 掉血、命中全挡；举盾探针 71/71，弓弩探针 46/46。

**门禁**：`tests/motion_nav` 只多 1 条公开仓库独立导出清单检查（T417 的弓弩探针把 `navigation_motion_evidence.py` 拉进了导出），用户 12-08 指示公开仓库暂不处理；根目录相关模块与 D175 第 2 段相同。合入 `c5701c9f`。

**同时合入 D178 弓弩底层（T417）**：自身库存导出弩装填数；装填的弩一按就射的回执 `item_used_instant` 只表示已发出（客户端不会自己卸载，服务端清掉后同步），装填、发射、命中靠观察确认；手加拉力、能否射、弩是否装填、箭数查询；`--ranged-weapon-probe` 实机 46/46（夹具修了三处：怪物名字不进观察、1.21 不认旧属性 NBT、弩装填后箭数同步晚一帧）。

**之后**：后半按 §8（用户 12-08 确认）：整体策略做成选项（按 Jev 格式记录，规则先选），打不过就撤、`disengaged` 出口、躲避并入共享撤离（T418）；然后改掩体场景（墙挡在机器人和骷髅之间）、加借掩体接近。

## 5b：整体策略做成选项、打不过就撤（12-08 合入）

**做了什么**（T418，按 §8）
- **合同**：`MeleeEncounterV1` 把"允许打的物种"和"要考虑的威胁"分开；攻击集合为空表示纯躲避；授权里加保留血量，默认 6。
- **选项和选择器**（`mc2p/skills/strategy_options.py`，在遭遇战术里调用）：
  - 生成 `engage` / `retreat` 两个选项，`cover_approach` 先占位；
  - 规则选择；检查代次和有效期；同一 tick 的事件合并；重复选中同一选项时沿用正在执行的那个；
  - 每次决策按 Jev 选项格式写一条 JSONL（仿真和实机格式相同），能从记录复算出同样的选择。
- **撤离触发**：只用短时域——到下一次有效应对之前可能受的伤害会吃掉保留血量，原地没有及时防御，而且撤离能改善暴露。一旦提交撤离就保持，路线可以换。
- **开场整场估算只记录、不参与选择**（§8.9，用户 12-08 选 A）。
- **撤离去向**：`StandPolicy` 的逃离站位（和 T404 共用），由 `Reach` 执行。重复决策时，如果路线仍有效，不重新求站位、不重新提交。
- **结局**：`won` / `disengaged` / `trapped` / `died`，映射到现有任务状态。
- **导航交接修复**：导航会话已经因为地面模式确认超时而结束、但还持有输入时，交给外部受击恢复也会登记交接凭据，恢复后能凭原账本重建同一任务。之前这种情况会报 `navigation_task_continuation_unavailable`。
- **躲避合并暂缓**：
  - 共享撤离在 15 个躲避场景里大多更好（起跑 12–23 → 1 tick，方向切换几百次 → 十几次）。
  - 但围栏两场不如旧版，两轮没有收敛。
  - 生产上的躲避仍用 `EvasionDriver`，旧断言全部保留，以后单独排。
  - 房子两场（门洞一格宽，追兵先堵门）两版都会死，记为未判定。

**仿真**（各 5 种子，实机时序模型）：
- 8 血打 1 只僵尸：赢，0 次误撤。
- 8 血面对 4 只僵尸 + 1 骷髅：全部撤离成功，掉 6（对照组全死）。
- 20 血面对 6 只僵尸：先打，打不住再撤，掉 15（对照组全死）。
- 20 血打 2 只僵尸：赢。
- 纯躲避：0 挥击，回到空闲。
- 旧量尺逐字节一致。决策帧在 6 只怪时 P95 9.6 ms；之前 41–58 ms 的峰值主要是 Python 的垃圾回收。

**Fabric**（旧 = 主线行为 + 策略夹具，旧新新旧；补测为新版单边）

| 场景 | 旧 | 新（第一版：开场估算参与选择） | 新（最终：只靠短时） |
|---|---|---|---|
| 8 血打 1 只僵尸 | 2/2 赢，0 掉血 | 2/2 赢，0 掉血 | 赢，0 掉血 |
| 8 血面对 4 只僵尸 + 1 骷髅 | **2/2 死亡** | 2/2 撤离，战斗中掉 4、0 | **3/3 撤离**，战斗中掉 4、0、0 |
| 20 血面对 6 只僵尸 | 2/2 赢，掉 9、0 | 2/2 开场撤离（**误撤**） | **2/2 赢**，掉 6、0 |
| 20 血打 2 只僵尸 | 2/2 赢，0 掉血 | 2/2 赢 | 赢，0 掉血 |
| 纯躲避 | 旧合同不支持 | 2/2 回到空闲，0 挥击 | — |

- 回归：混合两场、两只墙角、剑对打、苦力怕、持盾骷髅（2/2 挡住、0 掉血）、跟随两场全过；C1-C 12/12、C1-B 11/11、跳跃近战 9/9。

**教训**：仿真里的僵尸比实机"凶"。实机里僵尸互相挤、被击退后要重新靠近，剑的横扫也能同时打到好几只。所以"整场能不能打"在仿真上看得过、在实机上会误撤。整场估算要等实机记录积累后再校准，或者交给以后的 Jev 选择。

**门禁**：`tests/motion_nav` 与 5a 相同（只有已暂缓的公开导出检查）。根目录首轮多出 1 条 `test_transfer_ingests_terminal_world_change_and_releases_source`：T418 去掉了终止会话不交接的判断，范围过宽，世界本身变了的终止也登记了交接。已收窄为只在世界没变时登记交接，重跑 34 条与 5a 相同。

**之后**：借掩体接近第一段（§8.8：改掩体场景、带暴露代价的路线、选择器比较）。

## 5c：借掩体接近第一段，撤离改善暴露的修正（12-08 合入）

**做了什么**（T420，按 §8.8 第一段）
- **场景**：
  - 仿真和实机都有两个场景：
    - `skeleton_cover_between`：墙 1 格厚、3 格高、5 格宽，挡在机器人和骷髅正中间；
    - `skeleton_cover_offline`：同一面墙平移 6 格，挡不住射线。
  - 两个场景都不带盾。旧的 `skeleton_cover` 保留给历史量尺。
- **暴露**：`arrow_exposure(world_view, eye, feet, body_height, damage_per_tick, ticks)`。
  - 从射手眼睛到机器人躯干的射线，只有已知的完整方块算遮挡。
  - 伤害速率取物种档案：每箭伤害 ÷（拉弓 + 冷却）。
  - 世界视图由调用方传入，以后"已知地图 + 计划放的方块"可以直接用。
- **路线**：沿用 `ThreatCostRecipe`、成本表和规划 worker，在同一份已知地图上分别算有暴露代价和无暴露代价的两条路线，在后台比较。选中的路线由 `Reach` 按现有导航执行。
- **选择**：
  - `StandPolicy` 给两条路线定同一个攻击站位。
  - 借掩体的预计掉血更低、用时不超过直冲的 1.5 倍，才选借掩体。
  - 能出手或到站即结束；超过预计用时 + 20 tick 就切回直冲。
  - 盾的情况按 0.2 倍移动速度折算进同一次比较。
- **撤离改善暴露的修正**（5b 遗留，主导者定）：
  - 5b 把"找得到逃离站位"当成"撤离能改善暴露"。实机 `mix_zsc` 里，机器人在开阔地从单只骷髅身边撤，箭照样打到，骷髅一直盯着，永远凑不齐"脱离"条件，撤到超时。
  - 修正后：短时损失只来自远程时，逃离站位要么被方块挡住每个相关射手的射线（同一个 `arrow_exposure`），要么超出它的追踪距离（物种档案 `aggro_range_blocks`，骷髅 16 格），才算改善。有近战时判断不变。
  - 决策日志记下改善的理由和损失来源。
- **实机夹具**：
  - 原版骷髅要先看见目标才会锁定，仿真里骷髅一生成就锁定了。所以实机掩体场景开场由机器人打骷髅 1 点，用原版"被打就反击"让它锁定。
  - 这一下不能和生成同一 tick：原版会把年龄 0 时的受击当成无效。
- **新增场景**：`strategy_low_health_skeleton`（9 血、石剑、开阔地、骷髅在 6 格外），仿真和实机都有。

**仿真**（各 5 种子，实机时序模型）
- 墙在中间：中箭 7 → 2，掉血 28 → 8，用时 135 → 119 tick，5/5 选借掩体，0 次超时。
- 墙偏一边：5/5 直冲，结果和关闭掩体时一样。
- 9 血对单只骷髅：修正前 5/5 在第 23 tick 误撤；修正后 5/5 打死，掉 4–5 血。
- 8 血面对 4 只僵尸 + 1 骷髅：仍然 5/5 撤离。
- 旧量尺 272 份逐字节一致。
- 两条路线比较是后台作业，P95 65 ms；决策帧 P95 0.17 → 2.4 ms。

**Fabric**（旧 = 主线行为 + 新场景夹具，旧新新旧）

| 场景 | 旧 | 新 |
|---|---|---|
| 墙在中间（4 / 4） | 中箭 9 次、掉 35，182–246 tick | 中箭 4 次、掉 14，150–185 tick，4/4 选借掩体 |
| 墙偏一边（8 / 8） | 106–140 tick，掉 4–8 | 113–154 tick，掉 4–9，始终直冲 |
| 9 血对单只骷髅（4 / 4） | 4/4 误撤：2 超时、1 死、1 打死 | 4/4 打死，118–124 tick |
| `mix_zsc`（4 / 4） | 2/4 超时（撤离撤不掉） | 4/4 全杀，411–488 tick |

- 回归：8 血对 4 僵尸 + 骷髅 2/2 撤离，8 血对单只僵尸 2/2 赢。
- 第一轮回归还跑了：开阔地骷髅、持盾骷髅（2/2 挡住）、`mix_cover`、对打、两只墙角、跟随、平地、台阶，以及 C1-C 12/12、C1-B 11/11、跳跃近战 9/9，全过。

**门禁**：根目录 34 条与 5b 相同。`tests/motion_nav` 多出 2 条设计度量失败：扫描器把 `StandPolicy.attack_approach` 里的站位判空（`StandoffHeight.AT_STAND` 查询的可选结果，不选动作种类）归成注册值派生检查。已按惯例加入已审查清单，计数 79 → 80，重跑通过。公开导出检查按用户 12-08 暂缓。

**留给第二段**：机器人通过仇恨信息知道骷髅在墙后，却要先"看见"它才开始接近，原地站了约 60 tick（主线原有行为）。第二段做"墙角伏击"时一起定：是等它绕过来，还是主动接近。

## 5d: cover approach part 2 — use aggro info to head for cover early; the corner wait was removed after real-game testing (merged 12-08)

**Starting point.** The part 1 real-game frames: aggro already said the skeleton was behind the wall, but the robot waited until it could see it. It stood still at the start for 60–75 ticks. When the skeleton couldn't get round the wall (the "unable to come round" scene), it never moved at all.

**Vanilla facts.** Disassembled from the 1.21 `BowAttackGoal` / `TrackTargetGoal`, and confirmed on Fabric frames:
- If it has lost sight of the target for no more than about 60 ticks, the skeleton still draws when its cooldown ends.
- Once fully drawn, it fires the moment it sees the target.
- After more than 60 ticks without seeing the target, it lowers the bow, and only starts drawing again (20 ticks) once it sees the target.
- On Fabric, a provoked skeleton kept its aggro the whole time; it never dropped the target.

**What was done (T421)**
- **Start early.** When an attack-authorized ranged target is known only from fresh aggro and can't be seen, and cover exists, the cover approach starts straight from the aggro position. Zombies and creepers are unchanged.
- **Concealed point.** The last spot on the part 1 exposure-cost route before the robot becomes exposed.
  - If the two wall ends are about equally good, it walks the shared covered stretch first.
  - It commits to a side based on the skeleton's sideways movement and on both parties' ETAs to each wall end.
  - There is no second set of mob-path predictions.
- **On reaching the concealed point** it continues straight into the attack route, or swings if it can legally swing. A swing still needs visual confirmation.
- **Decision log.** It records the committed wall end, wrong-end reversals, and ticks from first move to first landed hit.
- **New scenes** (sim + Fabric):
  - `skeleton_cover_stationary`: the skeleton's movement speed is 0 and it can't get round the wall;
  - `skeleton_cover_natural`: the robot starts exposed and the skeleton locks on by itself.

**Corner wait: tried, then removed.** Advisor 220 suggested waiting at the concealed point and only stepping out on a cue (an attributable shot with time to close, shield raised, or a safe swing). Real-game three-arm comparison (same build, ABCCBA, 2 runs per arm):

| Scene | Part 1 | Early start | Early start + corner wait |
|---|---|---|---|
| Wall in the middle: aggro → first move | 63–75 t | 8–9 t | 8 t |
| Wall in the middle: arrows / HP lost / kill | 4 / 16 / 165–201 | 3 / 12 / 121–154 | 2 / 8 / 142–144 |
| Unable to come round | **both failed** | 2 / 8 / 148–150 | 4 / 15 / 179–200 |

- From the frames: the skeleton lowered its bow after 59 ticks without seeing the robot. The robot stepped out after waiting 40 ticks; the skeleton saw it, drew, and fired 20 ticks later, while the robot was still about 3 blocks short.
- Without a shield, waiting has no structural advantage. It only gets slower.
- The advisor (221) and the user (12-08) settled on keeping only the early start and deleting the waiting phase and its switch. Bring it back only if a replay shows the early start missing a concrete opportunity (e.g. the skeleton has just fired, and the robot could land its first hit before the next arrow).

**Sim** (5 seeds; behaviour metrics identical to the early arm in all 20 runs, 0 wrong-end reversals)
- Wall in the middle: aggro to first move 2 ticks, first move to first hit 45 ticks, kill at 90 ticks, 8 HP lost in total.
- Unable to come round: 5/5 killed (part 1: 0/5).
- Old gauges 277/277 byte-identical.
- Waiting-phase decision frames are gone. Decision frames are about the same as part 1.

**Fabric (final version, single-sided, 2 runs each)**
- Wall in the middle: 0 and 1 arrows, both killed in 117 ticks.
- Unable to come round: 2 arrows each, killed in 153 / 167 ticks.
- Wall off to the side (cover not chosen): 137 / 214 ticks, 2 arrows each.
- Regressions (same round as the three-arm comparison, timed build; cover is not chosen in these scenes, so the behaviour is the same as now): open-ground skeleton, shielded skeleton (blocked 1 / hit 1, 0 HP lost), mixed fights, low-HP retreat / single skeleton, sword duel, two in a corner, creeper, follow — all pass; C1-C 12/12, C1-B 11/11, jump melee 9/9.

**Gate**: see below.

**Next**: per D171, step 6 is D178 bow tactics; D179 cross-task waits for user review; D176 stage 2 waits for the user's decision.

## §8.12 Re-evaluate during retreat and re-engage (merged 12-09, T427)

Design and results in [D177 §8.12](../decisions/0177-mixed-enemies.md). Fabric, same build with a temporary switch (deleted before merge): 8 HP vs 4 zombies + 1 skeleton, off 3/3 disengaged with 0 kills → on 3/4 killed all five, 1/4 disengaged, 0 deaths, no reversal without new damage; lowest HP 3.33–4.17 in the lone-skeleton tail. Gate: no new failures.
