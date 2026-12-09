# AGENTS.md

本仓库是主项目生成并校验的公开源码快照。当前能力、运行命令和公开历史入口见 [README](README.md)。按任务读取相关架构、阶段与验收。

项目方通过默认分支 `main` 发布固定清单生成的快照。主项目的开发分支和提交历史留在主项目。审查分支保存审查报告和复现材料。

历史里程碑中，M0 通过，M1 结构止损，M2—M5 当时未授权。F2 按冻结范围验收通过，产品矩阵 1998/2000，Fabric 冻结清单 93/93 符合各自判定。[M0／M1 阶段](docs/motion_navigation/stages/motion-navigation-middle-layer-M0-M1-plan.md) · [F2 阶段](docs/motion_navigation/stages/F2-non-center-ground-route-execution.md)

## 工程边界

- 正式开发、自动验收和 Fabric 实机环境是 Windows。除非后续决定明确要求支持 Linux，否则 Linux 结果不阻塞阶段关闭。
- 正式机器人只使用结构化观察。未知空间不能当作空气。
- 只有 Runtime 仲裁后的唯一输入出口可以写玩家控制。
- 动作发出不等于成功，必须读取客户端实际应用回执和后续观察。
- 每类长期状态只有一个拥有者。不要复制地图、目标、路线、动作许可或输入账本。
- 不为尚未进入当前阶段的能力建立空框架。
- 新增防御逻辑必须对应现行能力、真实失败、可信复现或冻结验收。假想极端风险先记录边界，不继续堆叠状态、等待、重试和恢复分支。
- 高危任务可以由上层拒绝、换路、先消除威胁或改变地形；底层应报告风险和能力不足，不为强行通过自动放宽安全条件。
- 正式运行使用独立 Fabric 和表面深度视觉。视野内可见方块与空气每帧都进入已知地图。旧射线数据用于核对历史证据。
- 采用 fail fast（尽早发现失败）：先用低成本检查验证正式调用链和最容易暴露问题的代表性边界场景；专项检查稳定后，再扩大到完整矩阵和实机验收。
- 出现未预期失败时，先停止扩大验收，保留失败证据，定位根因并检查共同规则；修复后先复跑直接相关场景，不带着已知问题继续批量运行。
- 小范围接口或诊断修改按实际影响复查，并完成阶段要求的检查；没有新变化、失败或未决疑点时，复用仍有效的证据，不自动重跑全部。额外问题先登记并判断是否阻塞当前交付，避免无关扩展当前批次。
- 快速发现失败不得降低验收门槛、删除失败样本或把有界失败计为成功；机器人已经承担的安全收尾责任必须继续履行。
- 本项目大部分工作具有探索性：大胆假设，小心求证，争取收敛。明确区分假设、探针和正式交付；探针不能直接变成生产实现，证据支持后才做最小接入。
- 每轮先写问题、竞争解释、要观察的事实、通过条件和停止条件，再做成本最低且区分度最高的实验。每轮必须减少候选解释或关闭一条路线，否则停止。
- 同一问题连续两轮相邻修正仍未接近产品目标时，回查假设、量尺和夹具，禁止第三轮打地鼠式修补。
- 探索不降低安全、权限、失败分类或验收门槛。Minecraft 优先利用确定物理、可读事件、离散 tick、稳定世界和可重放输入等捷径，不照搬现实机器人全部复杂度，也不让只针对假想风险的过度防御阻止正常能力收敛。

## 文档

- `docs/motion_navigation/architecture/` 记录模块职责、接口和状态归属。
- `docs/motion_navigation/stages/` 记录阶段范围、完成事项和下一阶段条件。
- `docs/motion_navigation/acceptance/` 记录场景、指标、结果和证据边界。
- `docs/motion_navigation/decisions/` 记录设计和验收口径改变的原因。

文档与代码或测试冲突时，先查清事实，再修正文档。不能为了符合说明而删除失败证据。

## 检查

```text
python scripts/export_motion_navigation_standalone.py verify --root .
python -m unittest tests.motion_nav.test_public_repository_completeness tests.motion_nav.test_standalone_export -v
python -m unittest tests.motion_nav.test_b09r_physics_step tests.test_client_observation_payload_v3 -v
python scripts/export_motion_navigation_standalone.py check-java
python -m unittest tests.test_standalone_java_gates -v
python scripts/public_runtime_evidence.py verify --root evidence/motion_navigation/representative-v1
```

正式实机结论以 `docs/motion_navigation/acceptance/` 中的运行 ID、样本范围和限制为准。组件测试不能替代 Fabric 实机验收。
公开真实运行样本只用于核对冻结的历史批次。修复后的重放结果不能覆盖样本原有的失败分类。
