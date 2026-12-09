# D134 Fabric smoke v1

状态：**PARTIAL／STOPPED**。

正式 offline preflight 通过：组件 smoke 3／3、矩阵 36／36、Java／overlay PASS。首次启动在 Fabric 前遇到已知的 Loom asset 元数据漂移；锁定 index 和对象仍完整。该运行按 `INVALID_PRETRIAL_RUN/environment-cache-metadata` 保存，不消耗 attempt。恢复 D129 已验证的元数据字节并重新校验后，进入第一个有效 smoke。

第一个有效 smoke 没有运行 D134 v3 stream。正式入口仍构造 `D123FabricBehaviorBackend`，其 D122 基类固定请求 action v2。Runtime 因此建立 `action_timing_v3=false` 的 ledger，Session 按合同不派发 stream。原始 action 全部是 `scheduled_movement_stream=null` 的逐 tick v1 snapshot；客户端 F-TICK 的 stream generation 也全部为空。

该运行已经进入被测动作：parent request 13 在 tick 37 应用，`SCHEDULED_PRESTART→MAIN` 成立。正式链随后走旧 committed 路径并安全进入 `committed_fallback_released`。health 20→20，damage events 为空，owner 连续；driver source、Session、worker、prewarm 和 Runtime 均释放。

按冻结规则，这次运行消耗一个有效 attempt，D134-5 结果为完成 0／3、产品失败 1。后续 smoke 和 matrix 均已停止。继续前必须让正式 D134 Fabric 入口协商 v3，并在首 movement trial 前验证 concrete backend 与 Runtime ledger 的 v3 能力。不得把本次结果改写成夹具失败。

随后完成了限定入口修复，但没有重跑 Fabric。D122／D123 仍默认使用 v2；只有 D130／D134 formal factory 请求 v3。Runtime reset 完成后、首 movement trial 前，probe 现在同时检查 backend 的协商结果和 Runtime ledger 的 v3 能力。新的 concrete offline capability preflight 通过；受影响检查 150／150。D134-5 历史状态仍是 0／3、产品失败 1。下一步需要新的 smoke 授权。

独立复核通过后的第一次重试已保存为 `invalid-pretrial-run-2/`。本次 reset 已协商 v3，能力门禁通过，但 `FabricScheduledTrial` 仍沿用 D130 的 1 秒 owner deadline。当前固定包实际包含 26 tick 主流和 9 tick 安全默认，需要 1.75 秒；Session 在首次生成 stream 时正确触发内部合同保护，runner 随后记录 `fixture/parent_not_applied`。这发生在首个 stream request 之前，不计有效 attempt。夹具改用 D134 组件已验证的 3 秒 deadline；RED 稳定得到实际 1 秒、期望 3 秒，修复后共享 runner 与 D134 Session 定向 21／21。生产 Runtime、运动、证明和窗口均未修改。

修复后第一个有效 v3 smoke 保存为 `product-failure-run-2/`。request 12 已携带 26 条 stream 和 9 拍 default，但正式外层 `DeploymentStepV3` 的 JSON 深度上限 5 拒绝了深度 6 的 command movement 字段。Java 没有返回 receipt，客户端断开。该结果计产品失败；其余 smoke 与 matrix 停止。
