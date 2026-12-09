# Minecraft 机器人运动、导航与战斗执行底座

这个仓库是按固定清单生成的源码快照。`EXPORT-METADATA.json` 记录来源提交，`SHA256SUMS.txt` 记录快照文件的校验值。

## 当前状态

- **普通移动（D139–D153）**。机器人在已知地图上连续走路、疾跑和通过台阶，按动作风险处理跳跃、下落和偏离恢复。控制端用输入账本记录实际应用的帧，路线换接以应用回执为准；给定坐标可以探索未知区域。[D139](docs/motion_navigation/decisions/0139-grade-air-actions-by-consequence.md) · [D151](docs/motion_navigation/decisions/0151-handoff-redesign.md) · [D153](docs/motion_navigation/decisions/0153-exploration-integration.md)
- **检查点、跨高度与地面（D154–D169）**。探索和导航共用通行规则与动作集（走路、上台阶、跳高、跨隙、长跳和受控下落）。探索交出目的地和建议路线，导航负责检查点并逐段在已知地图上验证。机器人可跨楼层和山坡探索，在半砖、薄雪等小高差上走路和疾跑，并在地面材质尚不可见时考虑可能的物理差异。[D163](docs/motion_navigation/decisions/0163-exploration-hands-routes.md) · [D164](docs/motion_navigation/decisions/0164-one-action-set.md) · [D165](docs/motion_navigation/decisions/0165-materials-and-thin-snow.md) · [D169](docs/motion_navigation/decisions/0169-cross-height-and-subblock-ground.md)
- **为通行改地形（D156、D172）**。按任务授权和余量放块或挖掘，可填坑、垫脚、搭桥和清理通道。实体任务沿用同一套授权和余量。跟随默认可放块，近战默认关闭地形改造。[D156](docs/motion_navigation/decisions/0156-terrain-change-for-movement-plan.md) · [D172](docs/motion_navigation/stages/d172-entity-terrain-change.md)
- **实体任务（D170–D178）**。跟随和近战共用目标跟踪、选站位、赶路和视线控制。近战会按距离和威胁出手，能处理两只同类或混合敌人。机器人会听点火与爆炸声，对苦力怕及时后退，用盾挡骷髅的箭，借掩体接近目标，并在危险时撤离，重新评估后再打。近战够不着时可选弓或弩。[D170](docs/motion_navigation/stages/d170-entity-target-layer.md) · [D174](docs/motion_navigation/stages/d174-two-same-type-enemies.md) · [D175](docs/motion_navigation/stages/d175-shield-creeper-skeleton.md) · [D176](docs/motion_navigation/stages/d176-sound-perception.md) · [D177](docs/motion_navigation/stages/d177-mixed-enemies.md) · [D178](docs/motion_navigation/stages/d178-bow-and-crossbow.md)
- **动量跑酷**。连续两跳实验已从主线归档到 `archive/momentum-parkour`，随实验一起归档的还有客户端预排移动流。[D143 阶段记录](docs/motion_navigation/stages/d143-motion-layer-reorg.md)

上一版公开 `main` 的 [`7f1a95a`](https://github.com/ATDBC/mc-ai-motion-navigation-v1-standalone/tree/7f1a95a) 保存 D076–D124 时期的日志和证据。[`2bad9bf`](https://github.com/ATDBC/mc-ai-motion-navigation-v1-standalone/tree/2bad9bf) 保存 D076–D088 的公开记录。

历史里程碑中，M0 通过，M1 结构止损，M2—M5 当时未授权。F2 按冻结范围验收通过，产品矩阵 1998/2000，Fabric 冻结清单 93/93 符合各自判定。[M0／M1 阶段](docs/motion_navigation/stages/motion-navigation-middle-layer-M0-M1-plan.md) · [F2 阶段](docs/motion_navigation/stages/F2-non-center-ground-route-execution.md)

## 仓库内容

- `mc2p/` 包含运动、导航、交互、观察和输入控制实现，以及 Fabric 客户端的正式 Java 源码。
- `config/`、`scripts/`、`tests/` 包含规则数据、探针、验证脚本和测试。`deployment/` 包含独立 Fabric 探针及表面深度原生库源码。
- `docs/motion_navigation/` 包含架构、阶段、验收和决策。`evidence/motion_navigation/` 保留代表性结构化批次和紧凑历史证据。查看实机结论时，以各阶段的运行范围和验收记录为准。

正式开发和 Fabric 实机验收在 Windows 上进行。实机复现需要另备 Minecraft、Fabric 运行环境和构建缓存。公开源码和证据可以独立做下面的检查。

## 环境和检查

在 Git 工作树根目录使用 Python 3.11，并安装固定依赖（含 NumPy 2.4.6）。

```text
python -m pip install -r requirements.txt
python scripts/export_motion_navigation_standalone.py verify --root .
```

发布检查有 55 项，覆盖清单、导入、历史证据和导出的完整性。物理和观察协议可以单独复查。

```text
python -m unittest tests.motion_nav.test_public_repository_completeness tests.motion_nav.test_standalone_export -v
python -m unittest tests.motion_nav.test_b09r_physics_step tests.test_client_observation_payload_v3 -v
python scripts/public_runtime_evidence.py verify --root evidence/motion_navigation/representative-v1
```

## Java 门禁

将 `JAVA_HOME` 指向 OpenJDK 21，或将该版本的 `java` 和 `javac` 加入 `PATH`。四项门禁使用纯 Java 和最小 Minecraft 桩代码，可独立编译运行。正式探针对应 Minecraft 1.21、Fabric Loader 0.15.11 和 Fabric API 0.100.6+1.21。

```text
python scripts/export_motion_navigation_standalone.py check-java
python -m unittest tests.test_standalone_java_gates -v
```

## 许可证

本仓库按 [MIT 许可证](LICENSE) 发布。
