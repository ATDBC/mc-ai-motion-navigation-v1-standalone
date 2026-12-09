# committed 动作的正式路线接纳 v1

状态：D132-0—D132-2 已完成组件实现；D132-3 发布门禁尚未开始。

## 1. 解决什么问题

带 committed main suffix 的动作会跨过普通“随时松键即可退出”的边界。系统必须提前指定一个执行器，让它持续负责 main、不可中断后缀、fallback 和最终释放。

底层执行器已经具备这些能力。这个版本补齐正式路线接纳边界，并明确 executor 的所有者。

## 2. 所有权

| 对象 | 所有者 | 责任 |
|---|---|---|
| `VerifiedMotionResult` | motion worker／证明结果 | 描述已验证的 main、后缀、fallback 和依赖 |
| `VerifiedMotionExecutor` | 当前 `ActionRouteExecutor` | 从接纳前创建，到安全释放后结束身体责任 |
| `MotionCandidateAdmission` | `RouteAdmitter` 的一次结果 | 说明本次 route、world、ledger 和入口检查是否通过 |
| `AdmittedMotionCandidate` | `ActionRouteExecutor` | 保存 proof、route context 和同一个 committed executor |
| movement source | 正式 driver／监督者 | 只在身体责任有界结束后释放 |

`RouteAdmitter` 只检查并转交 executor。它不创建 executor，也不持有身体控制权。

## 3. 接纳流程

```text
ActionRouteExecutor
    │ 提供新的 idle executor
    ▼
RouteAdmitter.admit_committed_verified_motion
    │ 复用普通路线检查
    │ 最后调用 MotionCandidateAdmitter.admit_committed
    ▼
AdmittedMotionCandidate(proof, context, same executor)
    │
    ▼
ActionRouteExecutor.install_verified_motion
    │ 启动同一个 executor
    ▼
main → committed suffix → fallback／witness → release
```

普通入口不做自动分流。调用方必须明确选择 committed 入口。

## 4. executor 提供接口

`ActionRouteExecutor` 提供一个窄接口。它只在下面条件全部满足时返回新的 executor：

- route 正在运行；
- action index 是当前尚未激活的 verified motion action；
- 当前没有该 action 的已安装候选；
- 当前 controller 为空；
- 没有 prepared delivery controller 或未决 prepared handle；
- executor 创建后仍处于 `IDLE`，prepared handle 为 `None`。

返回 executor 只建立一次尚未启动的本地预留，不等于取得身体控制权。正式协调入口若拒绝接纳，会立即丢弃这次预留。只有 committed admission 成功，并由 `install_verified_motion()` 安装后，`ActionRouteExecutor` 才正式采用它。

再次请求同一个预留时，执行器必须重新检查当前 controller、取消状态、已安装 candidate、prepared 状态、route 和 action 所有权。普通 candidate 若先安装到同一个 action，会显式丢弃尚未启动的 committed 预留。已经启动的 executor 不能由这条清理路径强制停止。

## 5. RouteAdmitter 的共享检查

普通入口和 committed 入口必须经过同一段路线检查：

1. 验证 `ActiveRoute`、candidate 和 typed 参数；
2. 用 live world owner 复核 dependency history；
3. 组装当前 planning／goal／route／revision／risk identity；
4. 检查 exact window 和 input ledger；
5. 检查 live anchor 与 proof 入口状态；
6. 进入底层 motion admission。

第 6 步才分流：

- 普通入口：`MotionCandidateAdmitter.admit()`；
- committed 入口：`MotionCandidateAdmitter.admit_committed(..., executor=executor)`。

世界历史缺失、事实变化或其他检查失败时，两条入口返回相同类型的拒绝。

## 6. 失败与释放

接纳失败发生在父动作派发前。此时 executor 还没有启动，也没有进入 `ActionRouteExecutor` 的活动字段。

正式 driver 随后发出停止请求。监督者继续运行现有 `body_handoff`：

- 当前帧保持安全中性输入；
- 等待控制者和 source 达到可释放状态；
- 显式释放 driver source；
- 报告原始接纳原因。

如果在期限内不能释放，任务以现有有界停止失败结束。不能直接注销 source，也不能覆盖原始失败原因。

## 7. 结构边界

这个接口只用于已经明确声明 committed suffix 的证明。它不改变普通动作、prepared successor 或异步 worker 生命周期。

若实现需要新增 Session 状态、第二本 executor 账本、另一条 worker 管线或自动 proof 分流，应停止 D132 并重新设计。
