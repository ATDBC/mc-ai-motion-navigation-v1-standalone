# D131 实施计划：预约固定证明重验证

日期：2026-10-23。状态：**PARTIAL／STOPPED；D131-0—D131-3 COMPLETED，D131-4 产品门槛失败**。

依据：[D131 决定](../decisions/0131-revalidate-scheduled-fixed-proof.md)、[D131 架构](../architecture/scheduled-fixed-proof-revalidation-v1.md)和[D131 验收](../acceptance/d131-scheduled-fixed-proof-revalidation.md)。

## 范围

本阶段只增加一条正式重验证入口，让 D120 固定父证明能在 live anchor、K=11 中性前奏和未来单拍窗口下重新成立。

不改搜索、规划、Session、Java、wire、证明对象或 worker 管线。

## D131-0：冻结 RED 和接口合同

先把 D130 Fabric run-2 的根因变成组件 RED：

- 同一份 D120 固定父证明交给模板搜索时稳定 `budget_exhausted`；
- 新入口尚不存在或尚不能处理 K=11；
- RED 必须走正式 `PhysicsWorldView` 和 D120 冻结 case，不得构造一个更简单的替代动作。

同时冻结公共签名、typed failure、K 上限和“零候选搜索”检查。

通过条件：RED 能区分“搜索固定动作失败”和“固定命令重验证尚未实现”，且不读取私有字段。

结果：RED 已固定 D130 run-2 的真实差异。D120 父动作包含 26 条固定命令，其中前 14 tick 为疾跑助跑；现有模板搜索不能重建它。新检查在公共入口不存在时失败，实施后转绿。测试没有构造更简单的替代动作。

## D131-1：实现预约固定证明重验证

新增 `revalidate_scheduled_air_transition()`：

- 验证 proof、anchor、world 和精确窗口；
- 推导 K，并拒绝 K<0 或 K>20；
- 生成中性固定视角前奏；
- 复用现有 preparation 和固定命令重放；
- 返回新的完整证明，固定命令不变，候选数为 0。

测试按下面顺序推进：

1. K=0 与普通重验证逐项一致；
2. K=1、11、20 通过；
3. D120 四方向固定父证明通过；
4. K=21、非单拍窗口和过去窗口拒绝；
5. session、ruleset、schema、输入投影不一致拒绝；
6. 前奏非中性、离地、碰撞、世界缺失和入口偏差拒绝；
7. 固定命令或落地区域 mutation 拒绝。

止损：若需要修改 `VerifiedMotionResult`／`VerifiedMotionPreparation` 结构、Java／wire、Session 或 worker 协议，停止并报告。

结果：新增并导出 `revalidate_scheduled_air_transition()`。它只从精确窗口推导 K，证明固定视角的中性前奏，然后通过现有 `_prepare_air_transition(..., revalidate_proof=proof)` 完整重放旧命令。K=0 与原重验证逐项相同；K=1／11／20 和 D120 四方向通过；K=21、过去窗口和非单拍窗口有类型地拒绝。结果的 `candidates_evaluated` 为 0。普通 `revalidate_gap_motion()` 的五 tick 上限没有改变。

接口和测试没有修改证明对象、Session、worker、Java 或 wire，也没有加入第二套重放器。

## D131-2：接入共享 runner 和组件矩阵

将 `FabricScheduledTrial.build_scheduled_parent()` 和计算器 adapter 都改为调用同一个新入口。移除 Fabric adapter 对 D120 固定父动作的模板搜索。

组件矩阵覆盖：

- 四方向、K=11、固定命令逐项相同；
- fixed successor 绑定与 S-1 正式接纳；
- 依赖 `UNCHANGED`、`CHANGED`、`HISTORY_INCOMPLETE` 和 no-owner；
- 输入账本漏 tick、错误 movement、look 变化和当前状态偏移；
- 本地错过、远端 `window_missed` 和协议拒绝；
- 后继及时、迟到和不返回；
- health、owner、source、Session、worker 和 Runtime 的有界收尾。

通过条件：D130 run-2 对应组件链能派发父动作；组件和 Fabric wrapper 使用同一个公共入口；普通搜索与 5 tick 重验证检查逐项不变。

结果：计算器和 Fabric adapter 都调用同一个新入口。Fabric adapter 直接使用预热阶段保留的 D120 固定父证明，不再把它交给 `solve_scheduled_air_transition()` 搜索。组件仍先建立自己的固定证明，再走相同的预约重验证入口。

新 API 和 adapter 检查 9／9，通过 D120 四方向、K 边界、无搜索、固定后继绑定、跨 session 重放、身份／世界／落点／命令 mutation 和普通五 tick 上限。旧 proof 可以来自 session A；只要 live anchor 和当前 world 同属 session B，新 proof 的 preparation、入口、轨迹、fallback 和出口都重新绑定 B。anchor 与 world session 不一致时仍拒绝。D121／D130 相邻检查 119／119；K=11 组件矩阵 19／19，及时、迟到、不返回、窗口错过、协议拒绝和资源释放均保持原有有界结果。没有运行 Fabric。

## D131-3：发布门禁和独立审查

执行：

- 受影响与相邻测试；
- Windows 源码树正序、逆序完整分片；
- fresh standalone 导出、校验和正序、逆序完整分片；
- Java 相邻检查和 Gradle overlay；
- 生产与夹具语义哈希、证据 manifest、行尾和公开完整性检查。

中间的环境、工具和旧合同失败必须保留并分类。不得删测试、放宽断言或改写历史 D130 失败。

独立 reviewer 通过后，只授权 Fabric smoke 3／3。

结果：D131-3 发布门禁已完成。受影响与公开完整性定向检查 125／125；Windows 源码树正序、逆序各 220 个模块／2871 项；fresh standalone 正序、逆序各 219 个模块／2847 项。四次完整分片均为零失败、错误、超时、跳过和 cleanup 失败。源码树与 standalone 的 Java 相邻检查各 10／10，Gradle overlay 均为 `BUILD SUCCESSFUL`。

source-only standalone 继续使用非递归发布规则：仓库保留完整 `d131-3/` 原始日志，但快照排除该目录，只携带上一级稳定的发布摘要、生产语义哈希和夹具语义哈希。第一次单模块预检错误使用 `unittest discover`；第二次把 Gradle 缓存放在错误目录；两次都发生在产品代码前，已保留为工具／环境记录。固定 OpenJDK 21 的 495 个文件与离线 Gradle 缓存放入快照校验明确忽略的运行时目录后，正式分片器从头运行并全绿。

本阶段没有运行 Minecraft 或 Fabric。当前只能进入独立复核；复核通过后才授权 smoke 3／3，不能自动运行 matrix。

## D131-4：Fabric smoke

继续使用 D120 固定父动作，不换成简单可搜索场景。每次有效 smoke 必须证明：

- parent request 已派发；
- `[S,S]` 唯一，父动作只在 S 采样；
- K=11 前奏逐 tick 有账本证据；
- 固定父命令与 D120 case 相同；
- 后继 identity、receipt、F-TICK 和 physics 连续；
- health 不下降；
- source、driver、Session、worker 和 Runtime 全部释放。

环境、工具或夹具失败按 D129 保存并修复后重试，不消耗有效次数。任一有效 smoke 出现产品时序、协议、身份或安全失败时立即停止。

只有有效 smoke 3／3 后，才能另行授权一次 matrix。本计划不自动运行 matrix。

结果：独立复核通过后启动正式 smoke。offline preflight 为组件 smoke 3／3、组件矩阵 36／36。三次 Fabric 启动前的命令环境错误分别归为 environment／tool，不计有效 attempt；Minecraft 尚未启动。

修正启动命令后，第一个正式 Fabric 运行取得 live anchor `T=26`，预约窗口 `S=38`。`revalidate_scheduled_air_transition()` 已返回固定证明，说明 D131 修复了 D130 的组装阻塞。随后 S-1 的正式接纳以 `committed_main_suffix_execution_not_enabled` 拒绝。按照本计划的失败分类，这发生在正式证明生成之后，属于产品协议结果，触发立即停止。后续两次 smoke 和 matrix 均未运行。

运行结束时身体位于起点，保持着地，health 为 20→20；父请求没有派发。source、Session、worker、prewarm 和 Runtime 已释放，driver source 没有释放。有效完成仍为 0／3，产品失败 1。继续需要新决定，明确带 `allow_committed_main_suffix` 的父证明由哪个正式 executor 持有并通过哪条接纳入口；不得在夹具里绕过接纳或清掉该标志。

## 整体止损

- 需要 proof retime、相对时间证书或扩大窗口时停止；
- 需要搜索新动作或增加模板预算时停止；
- 需要第二套重放器或 Fabric 专用求解路径时停止；
- 两轮限定修正后仍有清单外产品退步时停止；
- 测试场景不再使用 D120 固定父动作时停止并重新决定验收含义。
