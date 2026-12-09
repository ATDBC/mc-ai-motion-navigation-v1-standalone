# D131 Fabric smoke

本目录保存 D131-4 的正式 Windows 运行证据。

- `offline-preflight.json`：Fabric 启动前的正式门禁，组件 smoke 3／3、矩阵 36／36。
- `invalid-pretrial-run-1`：直接 probe 缺少 D128 JDK 环境绑定。
- `invalid-pretrial-run-2`：临时启动器没有把仓库根加入 `sys.path`。
- `invalid-pretrial-run-3`：临时启动器误用了 D123 的局部别名。
- `product-failure-run-1`：正式 proof 已生成，S-1 接纳以 `committed_main_suffix_execution_not_enabled` 拒绝。

三次 pretrial 运行都发生在 Minecraft 启动前，不计 attempt。产品失败发生在正式 proof 生成后，触发停止。后续 smoke 和 matrix 均未运行。
