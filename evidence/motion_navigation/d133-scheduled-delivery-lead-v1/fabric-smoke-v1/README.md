# D133 Fabric smoke v1

状态：**PARTIAL／STOPPED**。

正式 offline preflight 为组件 3／3、36／36，Java／overlay 通过。两项首 movement trial 前的工具／夹具失败按 D129 保留，不消耗 attempt。

首个有效 smoke 中，parent request 14 在 `D=34` 提前派发并于 `S=38` 精确应用，executor 从 `SCHEDULED_PRESTART` 进入 MAIN。下一条 committed request 15 的窗口为 `[39,39]`，tick 39 只记录 pending，tick 40 `window_missed`。正式链进入 `committed_input_rejected`，80 帧内未到终态，driver source 未释放。身体着地，health 20→20，damage events 为空。

有效完成 0／3、产品失败 1。按门槛停止后续 smoke；matrix 未获授权且没有运行。原始 request／receipt、F-TICK、physics、health、owner 决策和 cleanup 均保存在 `product-failure-run-1/raw/`，逐文件哈希见对应 manifest。
