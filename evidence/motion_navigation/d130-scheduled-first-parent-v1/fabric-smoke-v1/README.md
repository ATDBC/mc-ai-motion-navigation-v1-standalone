# D130 Fabric smoke v1

状态：**PARTIAL／STOPPED**。有效 smoke 为 0／3，matrix 未运行。

本目录保留 2026-10-23 的正式 offline preflight、两次无效 Fabric 启动、限定夹具修正和只读根因归因。

- `invalid-pretrial-run-1/`：共享环境 helper 没有取得 movement tick，`sessions=[]`。已把旧 D122 入口的有界中性 setup 移入 helper。
- `invalid-pretrial-run-2/`：取得 `T=24`、`S=36` 后，父动作在派发前以 `fixture/solve/budget_exhausted` 停止。
- `root-cause.json`：在没有 Fabric 的同一冻结父输入上复现第二次停止。D120 父证明的 jump 位于第 14 个命令边界；对应搜索策略的模板最多只有 1 tick 前置输入，请求候选上限为 1，预约搜索稳定返回 `candidate_budget`。

两次运行都没有形成产品结论。第二次身体着地、health 20→20，父请求没有派发，关闭报告中的来源和资源全部释放。

继续需要新决定。可以增加正式的预约固定证明重放入口，也可以改用普通可搜索场景，但必须相应缩小 smoke 的声明范围。不得由夹具直接平移 proof、扩大窗口或把无效运行计入 3／3。
