# D130-2C 限定修正与止损

本批先修复 D130-2B 独立审查发现的两个确定问题：组件结果现在冻结父请求身份和实际 `window_applied` tick；关闭报告明确记录 source、Session、worker 和 Runtime。route、snapshot、Session、driver 和 worker 已在最后 fresh anchor 前准备，父 proof 与后继绑定仍按设计留在 `T` 后、`S` 前。

正式 Fabric 入口已增加 fail-closed 的 `run_d130_fabric_runtime()`，注入 phase factory 时会走共用 `run_scheduled_trial()`。继续实现具体 Fabric phase adapter 时，直接复制历史 D122 夹具会使本批新增超过约 500 行，并形成第二套 fixture/teleport/session 组装。按止损规则撤掉该复制实现，默认入口明确拒绝 `D130 Fabric phase adapter is not installed`。因此 D130-2 仍为 PARTIAL，D130-3 未授权，未运行 Minecraft/Fabric。

`adjacent-tool-record.txt` 保留一次测试选择器写错和随后重型 D123 fixture 启动后被有界终止的记录；它不算行为通过或失败。
