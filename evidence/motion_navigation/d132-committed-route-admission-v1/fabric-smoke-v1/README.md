# D132 Fabric smoke

本目录保存 D132-4 的正式 Windows 运行证据。

- `offline-preflight.json`：Fabric 启动前的正式门禁，组件 smoke 3／3、矩阵 36／36。
- `smoke-run-1-launch.txt`：通过 D128 仓库 JDK 绑定启动的原始命令输出。
- `product-failure-run-1/`：首个有效运行的 raw request／receipt、F-TICK、physics、health、owner 和 cleanup 证据。
- `summary.json`：阶段结论。

本次取得 `T=25`、`S=37`。D131 固定证明重验证、D132 committed 路线接纳和 parent request 16 派发均成功；客户端在 tick 37 仍采样旧中性 request 15，tick 38 才收到 request 16，并记录 `window_missed`。request 16 没有生效。身体保持着地，health 20→20，damage events 为空；driver source 未释放。

该运行计为有效产品失败。按冻结规则，另外两次 smoke 和 matrix 均未运行。
