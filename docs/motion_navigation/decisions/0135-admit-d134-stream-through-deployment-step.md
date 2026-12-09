# D135：让正式外层解析器接纳 D134 运动流

日期：2026-10-24。状态：**IMPLEMENTED／RELEASE GATES PASS；等待独立复核**。

依据：[D134 验收](../acceptance/d134-bounded-scheduled-movement-stream.md)。

## 要解决的问题

D134 的第一个有效 v3 smoke 已发送完整的 `mc2p.client_step.v3`。其中包含 26 条运动命令和一个安全默认。内层 `ClientActionRequest` 能解析该结构，正式外层 `DeploymentStepV3` 却把 JSON 深度限制为 5。真实命令的 `commands[0].movement.forward` 位于深度 6，因此请求在产生 receipt 前被拒绝。

## 决定

- `DeploymentStepV3` 接受的最大 JSON 路径深度从 5 精确提高到 6。
- 合法的 `client_step.v3 + client_action.v3 + D134 scheduled_movement_stream` 必须通过正式外层 decoder。
- 深度 7 继续拒绝。测试必须构造真正越过深度 6 的输入，不能依赖其他 schema 错误代替这个边界。
- 16 KiB 总大小、1—40 条命令、schema、字段集合、重复键、严格 UTF-8、非有限数和各字段数值范围全部保持不变。
- Java RED 从完整 `DeploymentStepV3.decode()` 进入。不能只调用内层 action decoder，也不能用 `scheduled_movement_stream:null` 代替真实流。
- D134 历史 smoke 失败保持原样，不改写为通过。

## 范围

只修改正式外层 parser 的深度常量、对应 Java 外层测试，以及必要的阶段文档。不得修改运动、proof、窗口、Runtime、Session、receipt 或客户端执行顺序。

## 通过条件

- 真实 26 条 D134 stream 的完整 step 通过；
- 深度 7 mutation 被外层 parser 拒绝；
- 原有 Java 外层负例继续通过；
- 受影响的 Java、Python wrapper 和 overlay 定向检查通过；
- 本阶段不运行完整发布门禁、Fabric 或 matrix。生产变更完成后，由独立阶段统一运行一次发布门禁。

## 发布门禁结果

Windows 本机发布门禁已经完成：

- 源码树正序、逆序各 228 个模块／2937 项，全部通过；
- fresh standalone 正序、逆序各 227 个模块／2913 项，全部通过；
- Java 源码树与 fresh standalone 相邻协议各 14／14；
- Gradle 8.8 offline overlay 在源码树和 fresh standalone 均编译通过；
- 最终 standalone 导出与 verify 为 3959 个文件。

fresh standalone 正序先暴露两个环境／工具缺口：快照没有仓库 JDK／Gradle 运行环境，且外层 Java 协议测试未列入导出清单。原始 ERROR 已保留；补齐临时运行环境并修正导出清单后，只重跑受影响项，均通过。没有修改生产代码，也没有运行 Fabric 或 matrix。D135 现在等待独立只读复核；复核通过前不授权 smoke。
