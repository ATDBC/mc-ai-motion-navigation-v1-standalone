# D136：收口 D134 post-stream runner

日期：2026-10-24。状态：**独立复核定向修正 PASS／等待复核签署**。

## 要解决的问题

D134 的 v3 请求一次执行 26 条 main 和 9 拍安全默认，v5 receipt 在整包结束后返回。共享 runner 仍按旧 v2 时序汇总：它把回执当成“第一条命令刚应用”，继续准备 fixed successor，并读取只会由这条旧路径创建的字段。三次真实运行已经证明产品包完整执行，但结果被夹具误判。

## 本阶段怎么做

只修改 `scripts/`、测试、文档和证据，不修改 `mc2p/`、Java、proof 或窗口。

1. 增加 typed `V3ScheduledStreamSummary`。它从 outer action、v5 receipt 和 Runtime ledger 三方核对 episode、request、generation、26 条 index／tick／input，以及 started／completed／default 事件。
2. 单独保存下一拍 Python release witness 的 request、application 和 input。继续运行正式 driver，直到 controller 为 `RELEASED`、精确 release witness 已被正式路径接受、body owner 在 witness 前没有空档、source 和资源在终态释放。
3. v3 不再读取 prepared successor 字段。这些字段在 summary 中明确记为不适用。v1／v2 继续调用旧 `_submit_fixed_successor()` 并产生 typed legacy summary。
4. probe 的 smoke 门禁同时要求 trial 为 `completed`，并且 payload 中存在通过验证的 v3 summary。

## RED 与停止条件

RED 必须覆盖：正常链、receipt 的 request／generation／index／tick／input 变异、default 事件变异、witness／owner／source／health 变异、cancel／goal revision、late／partial／loss／fallback，以及 v1／v2 兼容。

受影响检查通过后停止，交独立复核。不得运行 Fabric、matrix 或完整发布门禁。若必须修改 `mc2p/`、Java、运动算法或安全语义，本阶段立即停止。

## 实施结果

- v3 runner 现在只从 outer action、v5 receipt、Runtime ledger 和正式 release witness 生成 `V3ScheduledStreamSummary`。main 的 26 条命令、9 拍 default、request、episode、generation、index、tick 和 input 必须逐项一致。
- 完成摘要还要求 controller 为 `RELEASED／INPUT_LOST`、Session 为 `FAILED／INPUT_LOST`、driver 为 `FAILED`、Runtime 为 `READY`，并且精确 release witness 已观察、owner 在 witness 前连续、source 已释放、health 未下降且 damage events 为空。`reason` 只保存供诊断，不参与决定。
- cancel 和 goal revision 分别得到类型化 terminal disposition，并明确不能生成 complete v3 summary。
- v3 不再调用旧 `_submit_fixed_successor()`。旧 successor 字段记为 typed `not_applicable`。v1／v2 仍走原分支并产生 `LegacyScheduledTrialSummary`。
- probe 只有在 trial 为 `completed`，且序列化后的 typed v3 summary 同时满足上述关键字段时才通过 smoke 门禁。
- 最终受影响与相邻检查 98／98。没有修改 `mc2p/`、Java、proof、窗口或生产协议；没有运行 Fabric、matrix 或完整发布门禁。

证据：`evidence/motion_navigation/d134-bounded-scheduled-movement-stream-v1/d136-harness-closure/`。

## 独立复核后的限定修正

独立复核没有要求改变 runner 方向，只指出完成摘要还缺几条可伪造或会漏失的证据。限定修正一次补齐：

- `V3ScheduledStreamSummary.from_mapping()` 只接受精确字段集合，重建 `MovementV1` 和全部 enum，并重新执行与生产对象相同的不变量。probe 不再按几个字符串判定，而是只接受成功解析的完整对象；
- 从 parent observation 开始累计每次 observation 的 damage events，后续 observation 清空事件也不会抹掉历史；任一帧 `damage_events_dropped > 0` 都拒绝完成。start／final health 和 absorption 一起绑定；
- dispatch 前冻结 source、owner 和 goal revision。parent receipt 后、release witness 前后继续核对同一身份；
- release witness 必须是 `outer request + 1`，action first-effect window 和 ledger 的三个窗口值都必须严格等于 release tick，顶层 receipt episode／request 也必须一致；
- parent v5 receipt status 必须解析为 typed `EXECUTED`；
- v3 的旧 `prestart_to_main_observed`、`request_receipt_continuous` 和 `successor_identity` 明确为 `None`；
- cancel 和 goal revision 通过真实 `dispatch_and_run()` 注入，得到 typed bounded outcome，且不生成 complete summary。

修正 RED：D136 11 项中 9 通过、1 失败、1 error；分别来自旧 successor 断言和 source 替换测试使用了无效身份。测试夹具改为注册真实替代 source 后转绿。最终限定集合为 D136、shared runner 和 D134 Session，36／36 通过。仍未运行 Fabric、matrix 或完整发布门禁。

最终复核又指出两处判定顺序。release witness 顶层 receipt 现在也必须解析为 typed `EXECUTED`；`confirmed_local` 直接反例被拒绝。source 和 owner 在 receipt 后始终严格相同，goal revision 则不再被身份检查提前改写成 invalid harness，而是交给 typed terminal disposition 产生 `GOAL_REVISED` bounded outcome。目标修订测试在真实 `backend.step()` 执行期间注入；receipt 后注入仍保留为辅助入口。两条直接反例 11／11，现有三模块集合 36／36。
