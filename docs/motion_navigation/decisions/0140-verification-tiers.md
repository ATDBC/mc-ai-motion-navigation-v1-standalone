# D140：验证分档：冻结路线与发布治理移出默认门禁

日期：2026-10-25。状态：**已接受（用户确认）**。

> **补充（2026-10-25，用户确认）：** D143 第 0 步移走动量路线后，frozen 档已清空。门禁提速按以下顺序做：① D143 第 0 步结束后，`run_motion_nav_shards.py` 改为多进程并行跑模块（先确认占用固定端口或共享临时目录的模块能否并行）；② 合适时把等待真实时钟的时序测试改为假时钟；③ 合适时让测试复用后台求解／规划进程，不在每个测试重新 spawn。

## 结论

`tests/motion_nav/` 的模块分为四档，由一份配置文件列出，`scripts/run_motion_nav_shards.py` 默认只跑里程碑档：

| 档 | 内容 | 何时跑 |
|---|---|---|
| 日常 | 定向和相邻模块（不变） | 每个任务 |
| **里程碑（默认）** | 当前链路（A）＋ 未分类（U）＋ 便宜的治理检查 | 阶段里程碑，正逆序 |
| **冻结路线** | 只服务于 D138 冻结的动量路线的模块（F），以及对应的 Java 检查 | 只在改动冻结路线代码，或重新打开这条路线前 |
| **发布** | 公开仓库完整性、standalone 导出、语义哈希链、历史证据契约 | 只在推送公开仓库之前 |

所有测试都保留，不删除，任何一档都可以单独运行。

## 为什么

1. **验证成本压过了迭代速度**（`CLAUDE.md` 全局判断第 5 条）。完整门禁单向约 46 分钟，正逆序约 1.5 小时。
2. **其中 43% 测的是冻结路线。** T51（`.tmp/codex-T51/report.md`、`modules.json`）逐模块分类，用 17 条地形的 modeled 运行统计每个测试覆盖的生产函数是否会被当前链路执行：F 类 52 个模块、约 20 分钟；A 类 176 个、约 16 分钟；H 类 26 个、约 9 分钟；U 类 39 个，不到 1 分钟。按编号一刀切会出错：D095—D137 中有 16 个模块测的是当前仍在用的机制。
3. **语义哈希链让每次生产修改都要补记录。** 在 D138／D139 中，`test_standalone_export` 的两项和 `test_d122_fabric_timing` 的绑定检查，在每次生产修改后都失败，直到补写哈希记录。这些检查只在发布和动量路线的 Fabric preflight 时有意义。

## 分档规则

- F：T51 判为 F 的模块（含 `test_d122_fabric_timing`、`test_d123_fabric_transport` 等 D122／D123 探针与 preflight）。
- 发布：H 中的 `test_public_repository_completeness`、`test_standalone_export`、`test_d102_windows_matrix`、`test_d102_evidence_contract`、`test_trajectory_proto_contracts`、`test_d105_t2_evidence`。
- 里程碑：其余全部（A、U、其余 H）。H 中的设计量尺 `test_navigation_design_metrics`、包边界等便宜检查留在里程碑档。
- 新增模块默认进入里程碑档；只有明确属于冻结路线或发布治理时才放入其他档。

## 影响

- 里程碑门禁单向约 18 分钟。实测（T52，worktree）：里程碑 198 个模块 1120 秒，冻结 48 个模块 1053 秒，发布 6 个模块 480 秒。配置在 `config/motion-navigation/test-tiers-v1.json`，`run_motion_nav_shards.py --suite {milestone,frozen,publish,all}`，默认 milestone。
- 语义哈希记录只在发布前写。历史记录不改，链本身不变。
- 冻结路线重新打开时，先跑一次冻结路线档，确认基线。
