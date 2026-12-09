# D142 阶段：普通链偏离处理（落实 D099／D100）

决定见 [D142](../decisions/0142-implement-d099-d100-on-ordinary-chain.md)。分支 `claude/route-reset`。

## 1. 量尺（T54，`6385c1da`）

`scripts/d142_disturbance_matrix.py`：17 条连续地形，`--solve-latency modeled`，每次运行施加一个扰动。扰动时刻从 tick 5 起每 6 tick 一个，到无扰动终态前 5 tick；种类为 light（水平 0.15 格/tick）和 knock（水平 0.4、竖直 +0.36），各前后左右四个方向，以及单次输入晚到。按无扰动运行在该 tick 的状态分 phase（walk／air-entry／airborne／step／other）。确定性：20 次独立重跑逐字段一致；22 个进程约 5—9 分钟。

基线：`evidence/motion_navigation/d142-disturbance-v1/baseline/`（summary、runs.jsonl；失败 trace 在主工作区 `.tmp/codex-T54/`，未提交）。

局限：Step 无样本；other 阶段扰动全部未施加（已到终态）；16 次推出模拟地图边界导致计算器停止。地形多为悬空的 1 格宽步道，横向击退常把身体打出平台，物理上无法挽回，但目前和处理失败混在一起统计。

## 2. 改动

- **T56（`efe0bb5d`）地面**：`FixedRouteController` 非 traversal 路径中 `ordinary_ground_state_lost`、`ground_mode_ground_state_lost`、`fixed_route_level_mismatch`、`ordinary_ground_speed_outside_model` 改为与 traversal 路径一致：在地面 `NEEDS_REPLAN`，在空中先中性等落地再重新规划。`NavigationSession._proposal` 在没有身体 owner、要输出中性时，用 `verified_ground_rollout` 判断中性 8 tick 会不会丢支撑，会丢就用 `verified_ground_recovery_movement` 的潜行刹车。
- **T55（`e74441c7`）空中动作**：`VerifiedMotionExecutor` 普通路径在第一条命令生效后，每 tick 把实际状态与 `start_variant.trajectory` 对应 tick 比较（容差沿用 `motion_residual` 的 0.08 格、0.08 格/tick）。偏离、出口不符、执行中依赖变化统一进入现有恢复：在地面转 `INPUT_LOST`（协调器的潜行恢复链），在空中转 `RECOVERING` 保留落地；落到另一层时取消旧路线并重新规划（`landed_entry_requires_reanchor`）。冻结路线入口和 1e-7 起点匹配未改。

## 3. 结果

量尺（合并后，`.tmp/d142-merged/matrix/`）：

| phase × 扰动 | 改动前 | 改动后 |
|---|---:|---:|
| walk light | 322／408 | 398／408 |
| walk knock | 23／408 | 209／408 |
| air-entry light | 53／160 | 101／160 |
| air-entry knock | 42／160 | 106／160 |
| airborne light | 75／292 | 202／292 |
| airborne knock | 22／292 | 143／292 |
| late（全部） | 206／215 | 206／215 |
| **合计** | **743／1935（38.4%）** | **1365／1935（70.5%）** |

- `verified_exit_not_observed` 650 → 0，`ordinary_ground_speed_outside_model` 436 → 0。
- over_budget 390 → 385。其中 19 次是新增：基线中任务先失败、模拟提前结束，改动后继续运行，身体之后才落到下层受伤；尚未逐个核对。
- 4 次由成功变失败（hill-switchback 3 次、irregular-field 1 次），均为恢复后重新求解无解或缺世界格，零伤害、无 violations。接受，列入待办。
- 剩余 570 次失败中 336 次带超额伤害，多为被打出平台。失败原因前列：`no_route_within_complete_scope` 230、`motion_unsolvable:needs_world` 97、`planning_no_known_route` 80。
- 无扰动 17 条模拟：结果和 tick 与改动前逐条相同。

Fabric 17 条（`20261025T054307354085Z-9044c9d1`、`…054444487144Z-6b4f288b`、`…054628117472Z-3350a85d`、`…054818144249Z-94096929`）：17／17 成功；16 条零伤害，drop-4-budget 1／2；送达时延全部 1 tick。新加的偏离处理分支在实机上一次都没有触发，0.08 容差没有误报。irregular-field 143 tick、停住 2 次（上一轮 139 tick、1 次），其余与 T50 一轮持平。

## 3.1 五类口径（T57，`82f8aba7`）

| | 改动前 | 改动后 |
|---|---:|---:|
| 成功率（排除模拟器问题） | 38.7% | 68.2% |
| 再排除物理上无法挽回 | 40.9% | 72.2% |
| 处理失败 | 1071 | 474 |
| 无法挽回 | 105 | 107 |
| 到达但受伤或违规 | 1 | 33 |

474 次处理失败中 241 次是“可挽回但摔下去、伤害超额”：被打到空中后只松开按键等落地，没有利用空中方向控制。由 T60（空中落点修正）处理。

## 3.2 Fabric 原版击退探针（T58、T59）

`--d142-push 课程:tick:方法:方向`：在身体一侧 1.5 格处生成 `minecraft:marker`，执行 `damage MC2PProbe 1 minecraft:mob_attack by <marker>`。用盔甲架作来源时，和平难度会把来自生物的伤害缩放为 0，命令被拒绝、没有击退，所以改用非生物的 marker。

运行 `20261025T070703329056Z-f4dd32bd`，平地第 20 tick：

| 方法 | 方向 | 伤害 | 结果 |
|---|---|---:|---|
| 加抗性 V | 向后 | 0 | 成功（85 tick，无扰动 59） |
| 加抗性 V | 向左 | 0 | 失败，被打下步道 |
| 不加抗性 | 向后 | 1（击中本身） | 成功 |
| 不加抗性 | 向左 | 8（摔落） | 失败 |

抗性 V 免伤且保留击退；4 次都在发命令后第 2 个 tick 速度突变；竖直速度增量约 0.35 格/tick，与量尺 knock 档（0.36）接近。结果与模拟中同一位置一致。

## 4. 待办

1. **Fabric 上施加扰动**：需要一个实机推人手段（例如 `/damage` 带来源实体的击退，或原版实体碰撞），挑代表性扰动确认模拟结论。
2. **量尺分类**：区分“被打出平台”（身体落到路线下方、物理上无法挽回）和处理失败。
3. **两例无界等待**：`route_release_waiting_for_evidence` / `released_input_tail_unproven`，身体停在边缘、中性尾段无法证明有支撑时，原 owner 一直不交还（gap-walk-gap knock-fwd@47、hill-switchback knock-left@71；基线就有）。
4. 被推后 `motion_unsolvable:needs_world`（97 次）：查清是模拟已知地图范围不足，还是求解或规划范围问题。
5. 4 次恢复后求解无解。
6. D142 第 4 步：1e-7 起点匹配改为范围检查。
7. 整理：`motion_coordination.py` 直接读取 `executor._controller.scheduled_zero_application_rejected`，改为公开访问。
