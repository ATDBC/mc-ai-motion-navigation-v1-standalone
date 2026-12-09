# 运动导航缺陷台账

日期：2026-10-01

本表记录会影响公共架构、正式调用路径或阶段门槛的 P0 至 P2 缺陷。修复不能只增加一个单点用例；必须同时补上场景族、监视器或不变量，以及对其他控制者和账本的同类搜索。

| 编号 | 严重度 | 子类 | 问题 | 首次发现者 | 引入／基线 | 修复 | 新场景族或不变量 | 同类搜索 |
|---|---|---|---|---|---|---|---|---|
| NC-020-01 | P1 | A2 | 下落中断后再晚一帧，执行器无限等待应用记录；80/192 个组合没有终态 | 外部评审，正式模拟器复现 | `ec054d7` / 公开 `eb4653c` | `61180c6` 为动作收尾设置运动 tick 期限；后续 `e8e12d6` 补齐求解请求期限 | 中断帧 30–45 × 改目标／取消 × 无晚到／晚 1／2 tick | 所有 `awaiting_application` 和 `recovery_unresolved` 路径 |
| NC-020-02 | P1 | A1 | 生命周期事件表的 6 个返回值全部被丢弃，旧事件仍可进入业务分支 | G1 静态门禁 | `ec054d7` / 公开 `eb4653c` | `195663e` 让事件准入结果阻止不适用事件进入业务逻辑 | 终态旧规划、旧接纳、旧控制器和旧信息结果 | 所有 `NavigationLifecycle.record` 调用 |
| NC-020-03 | P2 | A2 | 每条命令固定晚一帧时，一格下降在恢复与落地确认之间形成 6 帧循环 | 外部评审 | `ec054d7` / 公开 `eb4653c` | `347c861` 用动作阶段、确认输入和阶段修订共同判断进展 | 阶段无进展但身体仍往返移动 | 路线执行器和探边的全部等待阶段 |
| NC-020-04 | P1 | A4 | `STOPPING` 返回执行或规划时不要求新鲜交接证据 | G2 结构复审 | `ec054d7` / 公开 `eb4653c` | `50e58b9` 要求当前世界、当前帧、当前控制者的交接证据；`028b444` 补齐探边交接 | 可转移、已静止、继续保留和过期证据 | 两个 `*_AFTER_HANDOFF` 转移调用 |
| NC-020-05 | P1 | A3 | 正式运行遇到非法转移时异常直接交给父层，空中身体可能失去收尾责任 | G2 结构复审 | `ec054d7` / 公开 `eb4653c` | `195663e` 在事件入口拒绝非法转移，`50e58b9` 保留现有身体负责人 | 正式 Runtime 故意注入非法转移 | Runtime 与导航驱动的契约异常路径 |
| NC-020-06 | P2 | C1 | 模拟器首次规划后才写入第一批正式观察，半砖和楼梯首路线可能无条件失效 | 外部评审 | `ec054d7` / 公开 `eb4653c` | `e5a5d8c` 在首次规划前建立正式观察和历史测试记忆的共同基线 | 首次观察前后依赖版本一致性 | 所有预装测试世界和 `TEST_ORACLE` 初始化 |
| NC-020-07 | P1 | E1 | 离地前最后约 4 帧移除落点支撑，模拟中仍开始下落；真实可停止边界未知 | 外部评审 | `ec054d7` / 公开 `eb4653c` | `c2d1226` 每帧复查当前下降依赖，变化后潜行停止并废弃旧证明剩余输入；`a40de4d` 冻结实机矩阵 | 离地前 1–4 帧移除支撑；4 帧必须零伤害停住，3 帧记录采样边界，2／1 帧验证有界失败 | 当前受控下降已检查；跨隙和上跳若以后允许依赖在执行中变化，沿用同一停止原因和矩阵 |
| NC-020-08 | P1 | A4 | 路线依赖失效时只停止路线，仍持有身体的探边控制器进入 `READY` 后无法退场 | 全量运动导航回归 | `a40de4d` 后的 723 项全量检查 | `2512b47` 在依赖拒绝入口同时停止路线和探边，并保留同一个失败原因 | 探边期间移除落点支撑；任务必须零伤害、以 `landing_support_missing` 结束 | 所有“路线终止且辅助动作仍持有身体”的入口都必须同时处理两个所有者 |
| NC-021-01 | P1 | A1/A4 | `STOPPING` 期间改目标会先修改请求，再因 `BEGIN_EXECUTION` 非法而抛异常，留下半更新状态 | 外部评审，正式模拟器复现 | `b9a4b11` | 本轮改为有类型的原子待提交修订；旧控制者退场后统一提交 | 停止各阶段 × 未知目标／列边界／可解析目标 | 所有目标修订和开始执行调用点 |
| NC-021-02 | P1 | A2/A4 | 改目标后可能停在没有规划作业的 `PLANNING`、带执行器的 `FAILED` 或没有控制者的 `STOPPING` | 外部评审，正式模拟器复现 | `b9a4b11` | 本轮统一待提交目标的继续取证、明确失败和安全交接；终态等待路线退场后再发布 | 目标每 3／5／8／13 帧变化；未知、边界与可解析目标 | 所有挂起目标、替换失败和控制者退场路径 |
| NC-021-03 | P1 | A2/A4 | 探边被外力推到下层并安全落地后仍尝试返回上层旧停止点，永久停在 `recovery_unresolved` | 外部评审，正式模拟器复现 | `b9a4b11` | 停止期间一旦离地就废弃原支撑高度上的停止点；落地后重新选择当前层安全站位，再验证释放尾段并从当前位置重规划 | 2／5 格落差 × 探边各阶段 × 前后外力 × 上下层安全支撑 | 所有带固定停止点的身体控制者 |
| NC-021-04 | P2 | E1 | 模拟器移除方块后不报告新的空气事实；正式下落又只在变化事件出现时复查依赖 | 外部评审 | `b9a4b11` | 复核确认模拟器会产生正式变化；本轮补齐离地前依赖请求、逐帧复查和旧潜行命令替换 | 可制动窗口内移除支撑；4 帧稳定停止，3 帧采样边界，2／1 帧越过停止点 | 所有动作开始前仍可安全停止的关键依赖 |
| NC-021-05 | P1 | A4 | 同一来源的旧高优先级潜行在有效期内压住新移动，随后以过期租约被客户端采样 | 本轮扩大回归 | `b9a4b11` | 仲裁器只在移动组内用同来源新命令替换旧命令；只更新视角时保留移动 | 高优先级潜行→普通移动；移动租约中插入视角更新 | 所有持久控制组的同来源新旧命令 |
| NC-021-06 | P1 | A2/A4 | 改目标后的下落求解失败时，通用路线重启先运行，探边停在 `READY` 且任务永久 `STOPPING` | 本轮 192 组合首次复跑 | 本轮实现 | 先结束仍持有身体的探边，再发布动作求解失败 | 2／5 格下降，第 34／35 帧改目标，叠加无晚到／晚 1／2 tick | 所有“辅助动作仍持有身体、主动作已失败”的分支优先级 |
| NC-021-07 | P2 | A2 | 关闭会话的同一控制帧仍可能回灌旧提案，驱动向已关闭会话再次写入观察 | 本轮扩大回归 | 本轮实现 | 终态会话不再接纳旧提案结果；测试事件也不在终态后派发 | 探边暴露边缘时关闭；终态后一帧事件 | 所有异步结果与终态资源释放的同帧竞态 |
| NC-021-08 | P1 | A2/E1 | 探边取得落点下部空气证据后，回到动作入口的普通空气观察不再看见下部；较新的普通观察覆盖旧记录，动作许可被错误撤销，实机反复探边直至超时 | 第二十一轮后的 Fabric 代表回归 | 本轮实现 | 取证许可保存取得下部证据时的序列；同一路线动作中，之后仍确认该格为空气的普通观察不撤销许可，也不延长 80 tick 期限；方块事实或路线身份变化仍使许可失效 | 先取得下部可见证据，再从动作入口收到下部不可见的空气刷新 | 所有“历史取证结果＋较新但信息较少的同语义观察”契约 |
| CH-M3-01 | P1 | C2 | 连续两层雪路线在第二个凸起边缘往返跨越，脚底高度反复切换，正常输入最终 `step_timeout` | M3 完整 Fabric 矩阵 | 已修复；末端是浅下坡时，在仍能用计算器证明落地的前提下提前制动，不再等脚底切到低面后才制动 | 两层雪四方向均完成；东、南、西、北原失败样本均为一个 `WalkSegment`、28 tick、零伤害 | 所有低于半砖的重复凸起，以及浅下坡后的末端收敛 |
| CH-M3-02 | P1 | C2/A4 | 向西一格下降在 Walk 与 ControlledDrop 交接时出现 `precomputed_connection_mismatch`；失败覆盖中、高入口速度，低速样本正常 | M3 完整 Fabric 矩阵 | 已修复；落地区域按 `1e-7` 几何容差比较，消除负坐标下由碰撞箱宽度浮点舍入产生的假不匹配；真实宽度变化仍被拒绝 | 向西中速和高速原失败样本均完成 Walk → ControlledDrop → Walk，零伤害；组件测试覆盖相邻浮点值与真实宽度变化 | 所有预计算空中动作的几何区域匹配 |
| CH-M3-03 | P1 | A2 | 100 场分片沿用 240 秒默认总预算，运行约 218 秒后耗尽扣除清理余量的父层期限；导航驱动又把过期租约当成 `ContractViolation`，使分片提前结束 | CH-M3-01／02 实机复验 | 已修复；驱动通过既有安全取消流程处理过期租约；完整矩阵默认 1200 秒，并按分片规模拒绝明显不足的预算；失败批次 `20260929T104056930347Z-9ea60838` 保留，修正后批次 `20260929T110956311508Z-e67e9b1e` 为 100/100 | 父层期限已过、取消时仍需落地、矩阵分片预算不足；单个试次必须有界结束，实验入口不得用明显不足的总预算启动 | 正式驱动的过期租约入口；长批实验的总预算与单帧动作窗口必须分开 |
| NC-022-01 | P1 | A2/A4 | 丢失输入回执后再改目标，历史输入责任永久不明，新路线无法接管身体 | 第二十二轮外部评审 | `85a3072` / 公开 `daa5cc4` | 已修复；输入责任保留历史歧义，但能依据越过生效窗口的当前锚点和安全尾段有界交接 | 丢回执 × 改目标／取消 × 两格下落／五格下落／台地／L 形走道 | 所有输入责任消费者统一使用有类型评估，不再等待一条不存在的后续确认命令 |
| NC-022-02 | P1 | A1/A4 | `STOPPING` 期间普通规划分支仍可请求 `BEGIN_PLANNING`，触发非法状态转换 | 第二十二轮外部评审 | `85a3072` / 公开 `daa5cc4` | 已修复；待提交目标、停止请求和停止后的去向由 `NavigationHandoffCoordinator` 统一管理 | 所有停止阶段 × 可解析／未知／越界目标 | 普通规划不能离开 `STOPPING`；状态表和交接证据继续作为最后准入 |
| NC-022-03 | P1 | B1 | 探边被目标修订打断后不结束取证等待，频繁改目标会填满 8 条等待记录 | 第二十二轮外部评审 | `85a3072` / 公开 `daa5cc4` | 已修复；等待绑定稳定 `owner_id`，动作退场时按所有者统一结束 | 探边完成／替换／取消／失败／关闭 × 重复目标修订 | 风险、等待、重试和提交序列均检查创建者、结束条件与满载行为 |
| NC-022-04 | P1 | A4 | 当前身体仍在运动时，仅凭预测尾段已静止就释放旧控制者 | 第二十二轮 1000 序列门禁 | 本轮实现 | 已修复；静止释放同时要求当前水平速度不超过门槛，且预测尾段安全 | 目标修订后仍有惯性 × 新路线尚未接管 | 路线控制者和无控制者的监督者释放入口都使用同一当前身体门槛 |
| NC-022-05 | P1 | A2/A4 | 替换规划失败后，旧路线的安全前段一直继续执行，任务永久停在重规划状态 | 第二十二轮 1000 序列门禁 | 本轮实现 | 已修复；替换失败先请求旧控制者有界停止，安全退场后再发布失败 | 两级台地 × 目标修订 × 替换规划失败 | 所有“后台替换失败但旧控制者仍活动”的入口必须先形成停止义务 |
| NC-023-01 | P1 | B1 | 会话进入终态后仍保留信息或恢复等待；后继会话复用任务账本时发生内部契约失败 | 第二十三轮独立复审 | 本轮实现 | 已修复；终态与关闭按会话／动作所有者结束等待，任务级历史保留 | 失败会话退场后创建 successor；终态活动等待不变量 | 所有创建等待的长期所有者都必须在退场路径结束自己的等待 |
| NC-023-02 | P2 | A2 | 规划 worker 仍存活但不返回结果时，会话永久停在规划状态 | 第二十三轮独立复审 | 本轮实现 | 已修复；调用方记录请求期限，超时按现有安全交接路径发布 `planning_timeout` | 永不返回结果的存活 worker；期限后迟到结果 | 所有后台请求同时需要计算预算和调用方结果期限 |
| NC-023-03 | P2 | E1 | 快照完成帧一次检查并排序全部未知格，未知范围扩大后可能阻塞控制线程 | 第二十三轮独立复审 | 本轮实现 | 已修复；稳定顺序扫描，未知影响判断继续受 `maximum_cells` 预算约束 | 扫描完成后仍需多帧整理的大量未知格 | 所有标为分片的构建过程必须覆盖收尾工作，不只覆盖主体扫描 |
| NC-023-04 | P1 | D1 | 随机门禁接受任意有界失败，并把生成事件数量当作真实覆盖 | 第二十三轮独立复审 | 本轮实现 | 已修复；按场景冻结终态与原因，记录生成／派发／应用／跳过，内部契约失败无条件失败 | 1000 固定序列；人为内部契约失败；任务提前终止后的事件 | 所有随机门禁必须冻结可接受结果并报告实际生效覆盖 |
| NC-024-01 | P1 | A2 | 路线依赖变化导致接纳拒绝后，会话处于 `PLANNING`，但没有快照构建器或后台请求 | 第二十四轮独立复审 | 第二十三轮实现 | 已修复；从当前身体状态立即创建下一代请求，并增加 I15 工作所有权不变量 | 依赖变化发生在结果返回与接纳之间 | 所有等待后台结果的状态都要公开工作所有权和期限 |
| NC-024-02 | P2 | A2 | 后台候选在调用方期限之后返回时，绕过只处理空轮询的超时检查 | 第二十四轮独立复审 | 第二十三轮实现 | 已修复；候选接纳前统一检查期限，过期候选返回 `planning_timeout` | 期限后第一次轮询即得到完整候选 | 所有异步结果必须在消费前检查身份、期限和依赖 |
| NC-024-03 | P2 | D1 | 重复移除空方块、没有导航移动的仲裁仍被记为“实际应用” | 第二十四轮独立复审 | 第二十三轮实现 | 已修复；模拟后端和仲裁分别记录派发与实际效果 | 同一格重复移除；规划等待帧注入丢仲裁 | 所有故障注入必须区分生成、派发和效果 |
| NC-024-04 | P3 | E1 | 找到相关未知格后仍遍历全部未知位置，并在完成时复制整片缺失格元组 | 第二十四轮独立复审 | 第二十三轮实现 | 已修复；返回第一个相关未知格，其他位置保持未知并由后续快照逐轮处理 | 大片直接相关未知；大片被完整支撑遮住的未知 | 所有分片收尾必须检查提前结束条件和最终容器复制成本 |
| NC-025-01 | P1 | B1/E1 | 构建器按坐标返回的路径外不可观察未知格，遮蔽规划真正需要的路径阻塞事实 | 第二十四轮后独立复审 | 第二十四轮实现 | 已修复；构建器退出信息选择，端点解析和搜索前沿返回有身份的有界阻塞事实 | 路径外未知＋路径阻塞；前 64 个不可获取、第 65 个可获取；端点缺失；不支持旁支＋未知前沿 | I17 和静态门禁要求信息需要来自当前请求的端点或已到达前沿，并保留世界、快照和查询身份；profile 4 代表批次已关闭真实观察链 |
| NC-025-02 | P1 | A2/B1 | 候选因依赖变化被拒绝后直接重发规划，绕过任务级重试账本，可无限增加请求代次 | 第二十四轮后独立复审 | 第二十四轮实现 | 已修复；每次规划尝试消费与当前任务、目标修订匹配的一次性许可，内部失败进入共享账本 | 反复材质变化；重复候选；正常新增知识；范围外变化；目标频繁修订；交互确认与安全重锚 | I15、I16 和静态门禁统一限制请求创建入口、快照重启、worker 重试和进展许可；R25 门槛已关闭 |
| NC-025-03 | P1 | A2/A4 | 替换规划失败后旧路线已停止，但仍持有身体的探边没有同步退场，任务永久停在 `STOPPING` | R25 的 1000 固定随机序列首次扩大运行 | R25 迁移期间 | 已修复；替换失败、待重试和旧路线终结统一向探边发送有类型停止请求，由监督者完成退场 | 移除落点后叠加外力和替换失败；固定随机序列 1000 组 | 所有“规划结果已结束、辅助动作仍持有身体”的出口都通过同一监督收尾路径；R25 门槛已关闭 |
| NC-026-01 | P1 | A2 | 快照范围外变化持续重建内部对象，并反复刷新规划期限，200 秒后仍在规划 | R26 独立审计 | R25 | 已修复；规划 identity 与窗口在快照需求产生时建立，重建不能续期 | 固定窗口内反复触发快照重建，最终必须有类型结束 | 所有异步工作从产生需求时计时，阶段切换不能刷新外层期限 |
| NC-026-02 | P1 | A2/B1 | 信息需求返回前事实已确定，旧 blocker 仍被安装并等待至超时 | R26 独立审计 | R25 | 已修复；信息需求接纳前按类型化要求重查当前事实，全部确定时产生一次进展许可 | 旧信息结果＋当前明确可通行／阻塞事实 | 坐标变化不能直接形成 `ACQUIRED`；取得事实不等于路线可行 |
| NC-026-03 | P1 | A2/B1 | 旧快照上的无路线结论在道路补齐后仍终结当前任务 | R26 独立审计 | R25 | 已修复；否定结果绑定有限快照依据，接纳时复核相关变化 | 旧无路线结果迟到＋范围内道路补齐；范围外变化对照 | 成功、信息和否定结果都经过身份、期限与当前事实接纳 |
| NC-026-04 | P1 | A2 | motion revision 2 已活动时，revision 1 的迟到失败终结新工作 | R26 独立审计 | R25 | 已修复；完整 identity 包含 owner、subject 与 revision，旧结果只记迟到诊断 | 新旧 revision 交错；旧 Session 与 successor 并存 | 所有 motion 结果由单一邮箱按完整 identity 分发 |
| NC-026-05 | P1 | A2 | motion worker 持续拒绝提交时，期限从成功提交后才开始，1000 tick 仍无限等待 | R26 独立审计 | R25 | 已修复；首次缺少证明时建立固定窗口，背压、提交、计算和接纳共用期限 | worker 持续背压；期限后才允许提交 | 所有后台工作期限覆盖排队与背压，不只覆盖计算 |
| NC-026-06 | P1 | A2/B1 | 放置目标格已确认、库存证据缺失时，部分进展会绕过确认期限 | R26 独立审计 | B11 | 已修复；实际交互提交时建立事务 identity 和固定窗口，先检查期限再组合证据 | 世界／库存任意顺序、部分证据、期限后补齐、重复观察 | 多证据事务不能因部分确认续期或在期限后复活 |
| NC-026-07 | P1 | A2 | 取消和关闭只取消后台提交，没有结束 builder、候选和信息选择 | R26 独立审计 | R25 | 已修复；owner 通过 identity 幂等完整退场，旧 identity 不能清理当前工作 | 准备、排队、部分结果和待接纳阶段分别取消／关闭 | 每项异步工作最多一次终结；任务级历史与在途输入账本不随工作退场清空 |
| NC-026-08 | P1 | A4 | B11 边缘准备期间发生着地位移后，旧短路线失效并直接使事务失败 | R26 正式 Runtime 组件链 | B11 | 已修复；确认仍着地时从当前位置重建短路线，保持潜行且不刷新准备期限 | 边缘准备期间着地位移；忽略一次交互后有界重试 | 空中外力不由 B11 私自处理，继续作为任务组合的明确证据边界 |

## 当前复现基线

清单：`tests/sim/manifests/navigation-coordination-interrupt-late.json`

运行入口：`python -m tests.sim.run_navigation_interrupt_matrix`

当前源码 `ec054d7` 上的结果为：192 次运行，112 次到达终态，80 次没有终态，80 次触发不变量违规。原始结果保存在本地 `.tmp/review20-baseline/`，不会提交或覆盖后续复验。

## 第二十轮关闭证据

- 192 个中断与晚到组合全部到达终态；
- 固定 14 场为 13 个任务成功、1 个有界安全失败、0 个意外结果；
- 冻结 200 种子为 198 个任务成功、2 个有界安全失败、0 个意外结果；
- Fabric 中断批次 `20260929T022643553090Z-705d59f8` 为 24/24；
- Fabric 连续高度批次 `20260929T031538442603Z-29ff17ad` 为 12 个代表场景和 7 个强化场景全部符合冻结口径。
- 第二十一轮后的首次 Fabric 冒烟批次 `20260929T081542330244Z-101b2131` 在 `direct-drop-2` 复现 NC-021-08；失败记录完整保留。修正后批次 `20260929T082510844999Z-84e519db` 的 12 个代表场景和 7 个强化场景全部符合冻结口径。

NC-020-01 至 NC-020-08、NC-022-01 至 NC-022-05、NC-023-01 至 NC-023-04、NC-024-01 至 NC-024-04、NC-025-01 至 NC-025-03、NC-026-01 至 NC-026-08 的专项门槛均已关闭。CH-M3-01 至 CH-M3-03 已完成根因修正和完整实机复验。

R26 将快照构建、旧信息与旧无路线结果、动作求解身份与背压、放置部分确认和规划退场统一为稳定 identity、固定期限、当前事实接纳和 owner 完整退场。关闭证据见 [R26](../stages/navigation-async-work-lifecycle-r26-plan.md)、[D046](../decisions/0046-reopen-s5-for-asynchronous-work-lifecycle.md)和[协调验收第 16 节](navigation-coordination-refactor.md#16-r26-异步工作生命周期关闭结果)。

## R27：接纳入口与正式测试补缺

基线 `57b5628`。2026-10-01，NC-027-01 至 NC-027-11 按 [R27](../stages/navigation-async-work-r27-root-fix-plan.md) 的冻结门槛关闭。组件、正式模拟、旧错误恢复、针对性 Fabric 和独立公开版均通过，数字与证据边界见[验收第 17 节](navigation-coordination-refactor.md#17-r27-共同接纳入口与测试有效性)。R26 的历史关闭记录不覆盖这些新反例。

| 编号 | 问题 | 共同规则及当前证据 |
|---|---|---|
| NC-027-01 | 同目标、同路线 successor 重用 motion identity，旧失败会终结新工作 | Session 分配执行实例，完整 identity 作邮箱键；正式 Runtime successor 正例及 12 个交付顺序种子 |
| NC-027-02 | 一批多个 blocker 到期后继续报告旧选择并抛异常 | 批次由协调器一次消费；自然 3／64 个 blocker 同帧到期一次终结 |
| NC-027-03 | B11 取消时只看着地，不检查速度和在途输入 | 复用监督者释放判据；计算器闭环覆盖着地／空中与输入迟到，安全前保留来源 |
| NC-027-04 | 放置的世界和库存确认无法撤销，失效证据被组合为成功 | 明确反证撤销，缺字段保留；两种先后顺序及各自反转有回归 |
| NC-027-05 | 放置按观察接收时间处理期限，重复旧观察绕过超时 | Runtime 记录实际派发，事务使用当前处理时钟；新旧观察都有超时反例 |
| NC-027-06 | Session 取消、关闭和路线替换没有完整结束 motion pending 与邮箱 | 停止入口同时退休计算；监督者保存退场诊断，正式模拟检查孤立邮箱与残留资源 |
| NC-027-07 | 信息取得失败的返回值被忽略，Session 无许可重开 | 完整消费类型化结果；期限后事实不能改变请求代次或生成进展许可 |
| NC-027-08 | 旧入口不可解直接终结当前已可解入口；速度衰减又触发反复重算 | 复核入口及小快照；当前必要条件已不满足时由同一纯检查给出新结论，否则有界重算；外力反例加入正式序列回归 |
| NC-027-09 | 只在验证前检查期限，耗时验证跨期限后仍安装证明 | 三类 owner 生效前共用 `try_apply`；交付和验证两个阶段跨期限均被拦截 |
| NC-027-10 | 有效路线因搜索边缘的无关变化被拒绝 | 成功结果只核对路线依赖；范围内无关格变化正例可以接纳 |
| NC-027-11 | 否定结果依赖不完整变化列表；淘汰没上报，快照版本错误刷新 | 世界 owner 保存有界完整变化日志，适配器含淘汰；日志不足时分批核对实际依据；丢列表及历史截断均有回归 |

专项入口：`python -m unittest tests.motion_nav.test_r27_async_admission -q`。四类旧错误的独立副本检查：`python -m tests.sim.run_async_admission_mutations --output <新目录>`。测试通过、任务成功率和实机覆盖分开报告，不把有限种子结果写成普遍保证。

### R27 独立复审整改

2026-10-01，GPT-6.1 Sol / max 独立审查，主代理独立复现。NC-027-01 至 11 的原证据保留，新增缺口曾使 S5 重新打开。以下四项已按 A0—A5 修复并验收；原反例及证据等级见[验收第 18 节](navigation-coordination-refactor.md#18-r27-独立复审停止入口与门禁遗漏)，当前结果见[第 20 节](navigation-coordination-refactor.md#20-r27-复审整改结果)。

| 编号 | 等级 | 问题及共同原因 | 当前状态与回归范围 |
|---|---|---|---|
| NC-027-12 | P1 | 业务终态与身体收尾分开后，driver 停止入口仍无条件再次取消事务，合法请求抛异常 | 已关闭；18 个计算器组合、64 个终态停止序列和 15 个完整父层 Fabric 重复停止通过；业务保持原结果，身体安全后释放 |
| NC-027-13 | P2 | 取消后丢弃旧信息批次，返回值仍依赖已清理的活动尝试，触发断言 | 已关闭；通知自带完整身份；12 个退出组合、64 个信息退出序列；正常事实可生效，旧通知不影响新工作 |
| NC-027-14 | P2 | 异步诊断为空 tuple 仍判通过，关闭入口没有执行所需记录及生效样本门槛 | 已关闭；共同验证要求真实活动与诊断匹配；四个顶层命令拒绝同一缺诊断正常场景，删除 begin／apply／finish 均不通过 |
| NC-027-15 | P2 | 监视器用集合去重，未检查每个邮箱只有一个活动接收者，也未核对 owner 身份 | 已关闭；先计数再去重；双接收者、foreign owner、孤立邮箱反例报错，合法历史与重复采样通过 |

复审后的根因与实施顺序见[R27 第 9 节](../stages/navigation-async-work-r27-root-fix-plan.md#9-复审整改方案停止迟到结果与验证门禁)。NC-027-12 对应 A1，NC-027-13 对应 A2，NC-027-14／15 对应 A3；A0 固定失败与正常对照，A4／A5 再验证组合及正式入口。8 个错误副本均能被行为断言抓住，S5 按本轮冻结范围重新关闭。

实施中还补了成功放置的姿态交接：业务 COMPLETE 时身体可能仍在潜行，普通站立导航不能立即接管。driver 在监督者证明安全后解除潜行，再等观察确认站立。完整正常父层计算器对照和 5 个 Fabric 对照通过，未放宽碰撞或释放门槛。异世界信息通知也新增拒绝检查，不会产生当前尝试的许可。

边界记录：一个单格宽石墙通道的计算器正常对照，在放置后的大角度视角下曾返回有界的 `fixed_route_has_no_forward_control`。它不属于本轮异步身份或停止缺陷；局部跟踪没有修改，当前关闭不能解释为已经覆盖窄通道任意视角。后续优化局部跟踪时应保留这一对照。

### R28-0 产品基线差距

以下是冻结产品清单暴露的有界结果，不是本批引入的安全缺陷，也不自动推翻 R27／M3 的原范围。任务失败全部保留在分母。原始数据见 `evidence/motion_navigation/r28-baseline-v1/baseline.tar.gz`，各层结果见[R28 验收第 8 节](navigation-coordination-convergence.md#8-r28-0-首批交付组件基线和共同量尺)。

| 编号 | 观察结果 | 证据与后续范围 |
|---|---|---|
| R28-P-01 | v1 指定点正常组 8/200、晚到组 7/200 返回 `fixed_route_stalled` | 批次 4 在连续 3 帧无进展后允许紧邻下一段参与投影；旧清单指定点两组均 200/200，四向两种偏移 8/8。原失败保留，结论只覆盖冻结集合 |
| R28-P-02 | v1 反复目标修订两组各 66/200 返回 `goal_surface_unavailable` | 批次 3 统一查询目标区域内的可站立点，末段连接该点，并登记新增依赖。目标解析缺陷已在冻结集合修复，不能继续称作支持边界；原失败与目标不改写 |
| R28-P-03 | 20% 晚到的严格下降未完成：v1 为 15/200，v2 为 11/200 | 两种参数清单分别报告；严格层的逐项轨迹与各自修复前一致。失败及安全收尾保留，不记为成功，不将本组件比例当成 Fabric 比例 |
| R28-P-04 | 普通步行不自动转身，疾跑方向受初始视角限制 | D092 已关闭“Walk 进入声明 required yaw 的严格下一段”这一子问题；前段按同帧最终视角计算并由真实观察守住入口公差。普通路线自身的持续转向、疾跑跟随和路线平滑仍未交付，继续作为地面跟踪产品问题保留 |
| R28-P-05 | 贴墙、走廊尽头和悬出边缘 0.2 格的精确位置目标仍失败；部分目标先到格心再折返 | 三方 `718d014` 与本地正式链复现一致。批次 5 优化末段并准确筛选／报告当前接近能力；真正低速贴墙移动留 R28-2，提前拒绝不算完成 |
| R28-P-06 | 终端候选落在目标框角点，停车容差约为 0.0001 格 | 批次 5 已生成内部候选，沿用现有停止误差计算余量，并报告精度不足。没有扩大原目标；不等于全部贴墙位置可到达 |
| R28-P-07 | v2 的 195 个步行停顿 tick 中，187 个为严格入口恢复；64 个任务的 528 个移动 tick 漏报控制者 | 批次 5 已由实际 RouteControl 报告归属，并关联实际获胜／应用输入。187 tick 归到入口恢复；旧数据不回填字段 |
| R28-C-01 | 旧脚本称脚下九格降低半格后无界等待 | D051 查明旧脚本直接写 `backend.scene.solids`，只改变观察而未更新碰撞世界；身体没有真的落下，因此原 I4 不能作为真实地形变化的证据。原记录保留。正式 `Perturbations.world_edits` 的 6／10／14 时刻与正常、晚到、修订、取消共 12 个变体均有界退出且实际落下；正常任务仍可能以 `current_body_cannot_connect` 失败，不能称为恢复完成。测试 backend 增加传感器／碰撞世界一致性检查，不对生产释放条件加特例 |
| R28-C-02 | 每 tick 交替修改路线中同一支撑格的普通材质，规划期限耗尽时仍保留过期工作诊断 | 本轮额外检查和未修改的 3d1fe80 均触发 I15。列入 R28-1 的工作退场检查；不能用固定矩阵通过宣布所有世界变化已处理 |
| R28-C-03 | 撤回终点筛选后，三项悬出 0.1 格的站位由成功转为无可用前进控制 | v4 与 v3 的同输入比较：正常种子 94、166，晚到种子 166。原八层与 800 个严格任务不变，但产品非退步比较仍失败。保留原始记录，列入终点接近专项，不恢复墙钟筛选或按文案改名以掩盖差距；该专项须覆盖这些种子及危险接触、边缘、停止尾迹 |
| R28-DEMO-01 | 原跨隙演示失败保留；期限、后台复核与连续入口已修正 | 原 `demo-9-gap` 在 `(224.5,100,2.439)` 停止，复核把恢复期限从 20 tick 缩为命令长度 13 tick。D052 已显式保留原期限、移除同步恢复复算和错误提前制动；新独立 Fabric 四方向跨隙 4/4。原演示批次不改写，试点不等于任意组合。证据见[R28 第 12.6 节](navigation-coordination-convergence.md#126-本轮实施与限定试点结果) |
| R28-C-04 | 输入失联后停在约 0.64% 支撑的上层边缘，动作结束但监督者不能释放，永久等待 | D054 在原执行器的终态路径复用计算器逐帧证明退回支撑，不放宽 1% 释放门槛。种子 56 消除无界等待并安全释放，但下降任务仍未完成；五类终态及缺锚点／空中负对照通过。本轮没有新的 Fabric 证据 |
| R28-C-05 | 后台复核期间视角变化，入口要求重新对齐却直接结束任务 | D054 按实际朝向及复核操作允许原有界对齐重试，不按原因文案判断，不给所有必要条件拒绝增加重试。种子 15、69、119、163 恢复为成功；外力导致当前入口不成立的原反例保持有界拒绝 |
| R28-P-08 | D052／D053 后的晚到下降组由 189/200 降至 185/200 | D055 已修正共同准备与启动交付，六场回归全部完成，v5 的 185 个成功全部保留，最终晚到下降 198/200。产品 v6 为 1,712/2,000，没有新增成功转失败，其余 1,600 项逐项不变；40 场限定 Fabric 通过。原诊断、失败及 v5 保留，具体边界见[验收第 14 节](navigation-coordination-convergence.md#14-d055-启动交付修正的验收计划)，不代表 R28 整体关闭 |
| R28-T-01 | 独立异步夹具只投递最初的交错结果，不服务后续后台复核 | 已修复夹具服务，保留不服务的负对照。比较工具还原已登记的两项模拟器差异并核对旧哈希，旧 metadata 和失败不改写；该项属于验证工具，不是放宽 actor 接纳 |
| R28-C-06 | 平视后落点离开视野，快速复核错误缩短完整求解的准备长度，下降启动期限耗尽 | D055 两批原失败保留。A 修正后 Fabric 批次 `20261003T052654922472Z-54f75b98` 的平视二格下降正常与首条晚一 tick 为 2/2，初始俯仰角 0°，零伤害且无窗口外／未归属输入。这个交付估计子缺陷关闭；任意视角和任意信息缺口仍不据此扩大声明，也不放宽落点最新证据 |
| R28-C-07 | 任务已接受结束请求后又收到目标修订，公开接口抛契约异常，随机序列 77 项中断 | R28-1 改为返回未接受；Session、driver 和事件拥有者都不更新修订。补充修正将同一规则扩到已经进入终态的任务。全新协调集合 1,448/1,448；多个结束原因竞争时保留先接受的结果 |
| R28-C-08 | 替代规划失败的同一帧，探边已经进入 `STOPPING` 但仍为 `RETAIN`；路线中性取消提案覆盖探边保护，造成一帧错误松潜行 | 监督者优先选择仍持有身体的停止中 probe；Session 消费 `PROBE_STOP`，不再让 route 状态决定是否保护。两条冻结反例恢复逐帧一致；最终协调集合 1,448 对零差异，review-20 Fabric 空中修订／取消 24/24 |

### F1 后结构整理前的基线缺陷

| 编号 | 严重度 | 问题 | 当前结论与处理要求 |
|---|---|---|---|
| S0R-C-01 | P1 | `seed 163` 中，身体仍在空中时地面动作准备返回 `needs_state`，会话把它当成明确无解并提前失败；身体随后安全落地，但任务没有从新状态继续 | 属于正式恢复缺陷。S0-R 必须在保留落地责任后，从落地观察重新锚定；不得用 `expectedFailure` 绕过。R28-C-05 的朝向复核另改为条件触发迟到，避免靠种子碰时序 |
| S0R-C-02 | P1 | 后端 I/O 失败后，驱动器先进入 `failed/control_unavailable`，随后被调用方覆盖成 `stopping`；下一拍复用旧观察并抛出 `fixed route frame did not advance` | 驱动器终态改为单一写入者；会话同步得到类型化终态；失败后停止输入和 tick。点任务、跟随任务的行走、制动和空中故障都进入补充故障集合 |
| S0R-T-01 | P2 | 一个测试直接修改共享 `Perturbations.late_ticks`，使完整套件中的后续落点安全测试使用了污染后的场景 | 属于测试基础设施缺陷。每次运行复制扰动设置，并检查完整套件前后共享场景深度哈希一致 |
| S0R-T-02 | P2 | R28-C-02 与 `active_route_dependency_retry` 用石头和草方块交替作为变化；两者对普通行走等价，测试已经不再进入要保护的恢复路径 | 改用石头与下半砖，并断言路线复核停止、新规划提交和任务恢复入口确实发生；旧材料版本必须触发前提断言 |
| S0R-T-03 | P2 | D058、D061 和持续预算的部分单元测试以本机实际耗时决定通过，结果会随机器负载和运行顺序变化 | 单元测试改用模拟或注入时钟，只检查格式、类型和确定性期限行为；真实耗时留在正式性能证据中 |

### S0-R Windows 修复与证据冻结结果（2026-10-06）

上表的问题来源与旧失败保留，下面补当前结果，不回写历史失败。

| 编号 | 当前结果 | 证据边界 |
|---|---|---|
| S0R-C-01 | `24837bc` 修复；空中保留落地责任，落地后重锚；seed163成功，C-05条件触发迟到 | Windows组件／正式模拟通过；没有新Fabric结果 |
| S0R-C-02 | `69135f9` 修复；驱动器与会话终态一致，失联后不tick／输入，同帧不重复propose；12项IO故障族通过 | BackendIOFailure只接受BACKEND_IO，retryable原样传递；不是结构整理成果 |
| S0R-T-01 | 每次复制Perturbations，前后任务与正逆序隔离通过；四次完整检查hash保持05cfbd… | 原污染hash与失败日志保留 |
| S0R-T-02 | 石头／下半砖进入stop、新规划、任务恢复；旧石头／草方块反例失败；世界集合19项通过 | 入口用正式diagnostics和独立函数探针记录 |
| S0R-T-03 | 墙钟毫秒门槛移出单元测试；Inline规划注入有限单调测试时钟；两份并行完整检查全绿 | 生产规划期限与正式性能门槛不变 |
| S0R-T-04 | 签名读取不存在的complete字段导致恒null；`f3551c3`以verification v2完整签入status/coverage/gaps；三类变更反例均检测到 | 预修索引保留；coordination/faults重新采集两轮，来源分组记录；旧S0不改 |
| S0R-T-05 | 模拟backend对任意world_edits仍沿用remove_landing_support诊断标签 | 本轮不扩展标签修复；世界摘要另记录实际材料、tick与typed复核结果，不能按标签猜变化 |

Windows 五组两轮逐项一致，原始流在 `.tmp`，紧凑证据进入 `post-f1-structure-s0r`。按 D071 明确的正式平台范围，S0-R 已完成。Linux 尚未运行，只缺补充的可移植性证据；S1 尚未开始，S1／S2 变异未执行。

最终工具版本 `3dd6bc1` 的完整正序、逆序均为 1499/1499（330.300／330.943 秒），零 failure/error/expectedFailure/skipped，共享场景 hash 不变。先前四次 1491 项运行保留为 A6 证据；行为集合来源仍为逐组记录的 `c546119`／`f3551c3`，最终校验提交单独记录。Linux 可由三方继续复核，但不影响当前阶段结论。

### M0 驱动器边界检查（2026-10-06）

| 编号 | 结果 | 证据与边界 |
|---|---|---|
| M0-C-01 | 已复现并修复 | 正式后端返回 `rejected` 回执时 Runtime 仍为 READY；原驱动器单独写为 failed，Session 在地面和空中都仍为 EXECUTING。现在交给 Session 已有失败收尾入口，再读取其类型化报告。两种身体状态均安全落地、来源释放；终态后不能准备或写入新输入。没有改驱动器状态表示方式。 |
| M0-C-02 | 当前有界，状态表示留 M5 | Session 已有业务失败后，Runtime 关闭和 `_finish_control_unavailable` 保留原结论与尚存来源，且不新增输入。驱动器报告控制不可用，Session 仍报告原业务结果；两个报告表达不同事实，不能把控制失联当作安全释放证据。 |
| M0-T-01 | 不增加旧种子 | 对 15、69、119 记录运动协调方法入口及逐函数行跳转弧；三者均没有 seed 163 与条件触发朝向场景之外的新入口或新弧。原始紧凑报告位于 `redesign-m0/historical-seeds.json`。这只说明当前运动协调恢复路径没有新增覆盖，不能推广为所有代码路径相同。 |

### F2-REC R2 修订层性能债（2026-10-09）

| 编号 | 当前事实 | 范围与处理 |
|---|---|---|
| F2REC-R2-PERF-01 | 同机各222修订帧，R2 P95／P99 9.5990／9.6863 ms，低于 R0 11.0441／11.1407 ms，但没有达到8 ms目标 | 按 D092 通过相对门槛，8 ms保留为性能债；不授权第三轮选面或控制优化 |
| F2REC-R2-PERF-02 | 新增高密度杂乱跟随夹具中，R2完整路径2／1380帧超过50 ms，最大57.7419 ms；模拟后端最大48.6431 ms，production最大9.7707 ms | 无安全／输入窗口违规、来源全释放；不能声称压力族绝对门槛通过。原冻结D058／D061另行验收，新压力族只用于修订层配对；未连接真实游戏，不能推出实机期限结论 |

### F2-REC R3 worker资源债（2026-10-09）

| 编号 | 当前事实 | 范围与处理 |
|---|---|---|
| F2REC-R3-LIFE-01 | Runtime.close发送中性释放并清空输入来源，但Session自有worker仍存活 | R0及R3四项正式probe复现。身体安全、旧结果与背压门槛通过；资源债未修复。Runtime缺Session资源登记契约，Session.close等待身体收尾，不能绕过 `_finalize_close`。后续公共契约须有界登记、幂等关闭自有worker，并保护successor转移与空中责任。R3不引入生命周期框架。 |

R3清理签署：三个生产模块净删除278行，15项退休能力专用测试撤出、4项当前检查新增。完整Windows正逆各1657／1657全绿；104现行组件逐项不变，8退休组件安全拒绝。上述资源债不因检查通过而关闭。签署证据见 `F2REC-recovery-v1/r3/signature-summary.json`。

### F2-REC R4验收边界（2026-10-09）

| 编号 | 当前事实 | 范围与处理 |
|---|---|---|
| F2REC-R4-T-01 | 首8项动作通过，但异步实机期间写导出清单使来源指纹变化 | 原批次不接受；元数据全部冻结后重跑通过。没有机器人生产改动。 |
| F2REC-R4-T-02 | 桥头预观察复用宽地板外侧视点，玩家在actor启动前摔死 | 只改夹具站位，四方向预检拒绝旧视点、接受原桥面上的新视点；原地形、目标与条件不变，桥头8项重跑通过。原失败保留。 |
| F2REC-R4-PERF-01 | 当前冻结D061的19修订帧P95 9.6303 ms仍超过8 ms | D092既有债继续保留；整体production与完整路径通过。不能把原工具false改写成true。 |

本轮没有关闭柱顶Walk→JumpUp能力RED，也没有关闭Runtime与Session的worker资源债。源树与独立公开快照正逆各1661／1661、全部门槛通过后，R4已按恢复范围签署。柱顶、性能和worker资源债仍保留。

### D093 入口随机迟到边界（2026-10-09）

| 编号 | 当前事实 | 处理与证据边界 |
|---|---|---|
| HANDOFF-H-01 | 入口位置已经合格，速度未合格时继续满幅左右平移，导致停滞 | 本批使用既有刹车，使身体满足原入口；正常／首条晚一 tick 的历史证据保持原范围，随机迟到独立验收。 |
| HANDOFF-H-02 | 最后一次严格动作失联后安全落地，仍离目标半格，任务没有补走 | 本批只修失败分类，保留 typed INPUT_LOST。完成行为仍未交付；连续轨迹原型必须加入末次动作失联后短落点场景，原型止损后回主线做有界接续。 |
| HANDOFF-VIEW-01 | 当前入口转头可以在一个 tick 内转 90°／180° | 合法且已通过入口验收，但观感不够自然；后续转向限速单独处理，本批不扩大。 |
| HANDOFF-FABRIC-01 | 新增入口附近普通 Walk 晚一 tick 的实机抽查，南／西任务完成但预设输入超出现行精确授权窗口；东／北没有触发夹具注入条件 | 四批原始失败保留。不得称四方向晚到门槛关闭；不改生产窗口或通用夹具来获得通过。后续单独明确可恢复 Walk 时序授权和真实注入覆盖。D092 首条严格输入晚一 tick 的历史结论不变。 |

### TP-0 对照原因与停止策略修正（2026-10-10）

以下记录补充当前结果，不回写 D093／D094 的原运行。

| 编号 | 复现 | 当前处理与证据边界 |
|---|---|---|
| TP0-C-01 | INPUT_LOST 恢复尚未解决时，内部 FAIL 和显式风险 FAIL 仍报告旧 input_lost | 显式 FAIL 由现有交接拥有者保存本次 typed cause；恢复自身的规划／额度失败继续保留发起原因。正式内部故障及风险拥有者 RED 均已修绿 |
| TP0-C-02 | 普通目标修订后以 goal_surface_unavailable 失败，报告仍为 goal_revised | 目标交接完成后关闭修订原因；目标解析失败保留实际原因，修订标签不再充当失败根因。RuntimeNavigationDriver.replace_goal 正式链 RED 已修绿 |
| TP0-C-03 | 首版增加了未被正式路径使用的原因补写，后续帧新 permit 与旧恢复 identity 能改写已有额度终结 | 跨帧 RED 已复现；删除补写机制。已接受终结不可改写。依赖请求自身用尽计数额度仍保留本次 cause。正式 Session 同帧依赖 STOP／无进展到期按期限终结，不提交恢复；stop 为 MOTION_UNSOLVABLE，report cause 为 None，不再宣称依赖原因覆盖终结 |
| TP0-B-01 | 已撤销证明后，后续 cancel 是否会恢复旧命令；首版测试未真正激活入口 | 先提交并确认首条起跳输入实际应用，再注入依赖变化。typed 状态 RUNNING→CANCELLING，后续 dependency_stop／cancel 无 verified_command_index。移除 changed_cells 的变异稳定失败；首版假覆盖证据保留且注明无效。未发现旧证明复用，执行器未修改 |

HANDOFF-H-02 已由 D094 的同面着地补走关闭，两个落点族继续以各 99／100 为对照；正常落地目标不满足没有泛化。HANDOFF-FABRIC-01 的新口径门槛已由 TP-0 四方向真实实机关闭：四次普通 Walk 均晚一 tick，任务完成、零伤害、无额外显式期限违规，延迟独立计数。D093 的原四批失败保持原字节，不能把新通过回写到旧批次。正式对照为 da56bfa297cec6e9c0861bb976e608b462237cd2；原型后续已进入P0，其5A停止结果另列如下。

### TP-P0 Task 5A 独立审查与止损（2026-10-10）

审查来源 `f2fbd4752a2b95a53c0e9c0112e806c7c07127a7`，对象 `343d10de97f22854e4eb44fa6a55d585cdb7a82d`。后者只保留为候选实现。独立Windows检查17／17、71／71、62／62、12／12全部通过，但没有覆盖下列P1／P2，不能签署5A。完整反例见[审查](../../../.superpowers/sdd/2026-10-10-continuous-short-trajectory-prototype/task-5a-review.md)和[验收第7.3节](TP-continuous-short-trajectory-prototype.md#73-独立审查失败与5a止损)。

| 编号 | 严重度 | 已复现事实 | 当前处理与证据边界 |
|---|---|---|---|
| TP5A-C-01 | P1 | 完整方块提供1／12支撑；两支有UNSAFE停车边界3／4，支撑一直低于0.15，风险未关闭却返回空risk_intervals，搜索仍FOUND | 未修复，阻止5A签署；证明遗漏已经发生的承诺，不是已发生伤害的证据。按D089和预设门槛停止，不追加修补 |
| TP5A-R-01 | P2 | JumpUp入口saturation=0、目标food_points至少20仍FOUND；所有step资源结果均CONDITIONAL，缺完整饥饿时钟，旧food值不能证明退出下限 | 未修复，阻止5A签署；默认三代表资源目标为空，其原结果保留。本轮不扩展资源模型 |
| TP5A-S-01 | 覆盖边界 | seen只按nominal完整状态合并；相同nominal状态的前缀可得到不同late状态和结果 | 不列为第三项交付阻塞；可能丢失晚支轨迹或历史资格，不把它说成双支安全支配证明，也未证明默认三族因去重丢解 |

Task5A已停止、未签署，P0未通过；不进入5B。完整18族搜索、runner、正式Windows性能量尺及TP-P1—TP-P4均未开始。候选源码、原报告、独立审查和Task4历史证据保留。后续重新实施须由用户明确授权并冻结范围，原两周时间盒不重置。

### D108 新登记缺陷（2026-10-15）

| 编号 | 严重度 | 当前事实 | 当前处理 |
|---|---|---|---|
| D108-C-01 | P1，已关闭 | D108 四次 B10 命令均遗漏 `--timeout-seconds 600`，使用 240 秒默认值后只剩 215 秒任务预算。D109 在代码修改前绑定 `680d7a76`，显式使用 600 秒：40／40 validation、40／40 turn validation、10／10 默认协调链和 60／60 R4 全部完成，24 个 typed negative 完整运行；最后 movement tick 5640，零伤害、零身体责任未解决 | 关闭为旧验收命令预算不足，不修改运动逻辑。外层仍因一个 46.6656 ms 求解最大值和 time attribution 不完整而失败，cleanup 另报异步 trace 失败；三者不能回写成 R4 动作失败。证据见 `d109-b10-lifecycle-v1/` |
| D108-C-02 | P1，已关闭 | 旧探针在 Runtime 已非 READY 时继续注销来源，`formal Runtime must be ready` 会覆盖主失败。D109 D2 已把主执行异常与 cleanup 分开；D2-R 又把 close 兜底核对移入正式 client owner，避免 Runtime 引用清空后误报 `not_released` | 已关闭。新 summary 原生区分 `primary_failure`、`cleanup_failures` 和 `explicitly_released／cleared_on_runtime_close／not_released`；F-TICK 只接受前两类。258 项直接及相邻检查通过。D1 前历史证据不回写，D8 再跑正式 Fabric |
| D108-C-03 | P2，已关闭 | `BoundedAsyncTraceWriter.close()` 会阻塞提交停止标记并无期限 `join()`；即使 sink 正常，漏调 `close()` 时非守护 writer 也会阻止解释器退出；D8 首次最终 B10 又暴露异步投影后的 `dict` 被 close diagnostics 按 typed object 读取 | D109 D4／D4-R 改为有界幂等 close、daemon worker 和单次投影契约。最终 Fabric B10 接纳并写入 22409／22409 条，确定丢弃和不确定记录均为 0，`worker_failed=false`，外层与 lifecycle cleanup failure 均为空。首次 B10 失败保留，修正后唯一一次重跑关闭本项 |
| D109-N1 | P2，已关闭 | Linux 上已被强杀的孙进程处于 zombie，旧检查算作存活，cleanup 也不会在最终列表变空后重算 `passed` | D109 D3 排除 zombie 并按最终 surviving/errors 重算；身份与 AccessDenied 边界保留。三方对 D110 公开字节复核：185 个模块 cleanup 全过，E40 六类对抗场景无存活；结合既有 Linux 动态 30／30 关闭。Windows 本轮不替代 Linux 动态结果 |
| D109-N2 | P3，已关闭 | POSIX 双 fork／新会话可能逃过后代轮询和原进程组，cleanup 却报告通过 | subreaper、身份登记、稳定扫描及精确回收已实现。三方 D110 Linux D5 矩阵 20／20、fork 链 10／10、返回后零存活，185 模块 cleanup 全过；单 CPU 测试前置条件竞态另列 D111-TEST-01，不改写成生产清理失败 |
| D109-N3 | P3，已关闭 | 快照测试用 3 个样本判断绝对毫秒门槛；Linux 全量负载下偶发失败，测到的是机器负载而非“无关脏 section 不增加工作” | D109 D6／D6-R 已改为确定性工作量门禁。无关脏 section 为 4／16／32 时，一格范围请求均只提交和物化 1 个 section；漏范围过滤 mutation 会失败。正式 Windows 8／15／30 ms 门槛保持不变并通过；20 项原始样本、命令、HEAD、时间和哈希已进入 D109 evidence，可独立重算 |
| D109-N4 | P3，已关闭 | feeder 错误回调强引用 worker 形成环，关闭自动 GC 后反复创建关闭会占用文件描述符 | D109 D7 改为弱引用并按 feeder 退出恢复 handler；Windows 50 次无 GC 矩阵通过。三方 D110 Linux D7 连续 10／10，通过完整生命周期及 fd 门禁，补齐 POSIX 最终字节复核 |
| D110-CLOSE-01 | P1，已关闭 | close 诊断由异步 writer 在后端关闭后读取；Fabric 后端会把诊断清成 `None`，导致时间归因缺行、类型错误或 `NoneType` 错误 | D110 在调用线程、后端关闭前抓取诊断，并让它与同一条 `close_release` trace 记录同生同灭。正式 B10 的 `complete_time_event_attribution` 通过，最后一条诊断有效；trace 接纳与写入 21209／21209，零丢弃、零不确定记录 |
| D110-SOLVE-01 | P3，旧门槛已退役 | B10 原始求解墙钟超过 30 ms；D110 最大 39.2484 ms，唯一超限样本与唯一 gen2 重叠 | D110／D111 的 FAILED／STOPPED 历史保持。D112 已把同步探针 `<30 ms` 改为非阻断警戒，并封住控制线程同步求解入口；正式门槛改为控制准备、后台交付和输入实际生效。D114 单次同步探针最大 27.9042 ms 只作参考，不证明性能稳定。D115 按 D112 的门槛归属退役本项，不写成求解器已经修好 |
| D110-LINUX-01 | P3，已关闭 | settle 重复发送 `SIGTERM`，异常处理器可继续 fork 并留下后代 | settle 改为直接 `SIGKILL` 身份匹配的已登记后代。三方 D110 Linux D5 矩阵 20／20、fork 链 10／10，返回后零存活且只登记 3 个进程；settle 两个单元检查各 10／10。单 CPU PID 文件调度竞态另由 D111-TEST-01 修正 |
| D110-EOL-01 | P3，测试卫生债 | 冻结字节哈希依赖混合行尾：同一工作区需要同时保留 LF 与 CRLF，统一转换会让与本次行为无关的导出测试失败 | D110 恢复冻结字节后完成源树和公开快照正逆矩阵；没有把行尾改动提交。后续应把语义哈希与平台 checkout 字节分开，不能在诊断批次顺手改写历史证据 |

### D111 测量与测试收尾（2026-10-15）

| 编号 | 严重度 | 当前事实 | 当前处理 |
|---|---|---|---|
| D111-BUFFER-01 | P3，已关闭 | B10 缓冲及本地诊断长时间保留两份字典树，增加 GC 跟踪对象；三方 Linux 实验说明这部分会增加 GC 停顿，但不证明 D110 的 Windows 超限因果 | `01afa121` 改存规范 JSON 字符串；六类 JSONL 字节、容量、隔离、溢出及 flush 失败检查通过。唯一正式 B10 功能和证据完整性通过，原性能债仍保留 |
| D111-GC-01 | P3，已关闭 | 旧 collection delta 无法给出精确停顿区间，逐样本立即结算会漏掉其他线程晚到的 stop | 全程同钟记录、试次后统一求交；656 事件完整配成 328 区间，无丢弃、未配对、测量错误。晚 stop、跨样本、异常和原 callback 保留均有检查；corrected 仅作诊断 |
| D111-TEST-01 | P3，已关闭 | 单 CPU 快速清理可能在新子进程写 PID 前杀死它，Linux fork 测试误报前置条件失败 | 采纳三方 proposal，由信号处理父进程写 fork 返回的 PID；收养、登记和零存活断言保持。三方对应测试改法单 CPU 20／20；D111 Windows 完整正逆通过，不声称本轮重跑 Linux 动态场景 |
| D111-TEST-02 | P3，已关闭 | handoff 测试只等一个 receiver 周期，快照封存后可能尚未提交 `PreparedMotionJob`；D109 起单核偶发 | 最多等五轮，出现正式作业立即退出；命令、身份、空中与动作索引断言保持。三方改法单核 30／30；D111 模块及 Windows 完整正逆通过 |
| D111-HASH-01 | P3，已关闭 | D110 未公开实际运行提交的生产语义哈希，公开读者无法核对运行与公开脚本是否相同 | 补齐 source `67f4f1d8`、public `f663586` 与 CRLF→LF；16 文件 × 两份 Git 对象，32／32 重算一致，纳入导出与完整性门禁 |

### D112 后台交付与跨设备降级（2026-10-16）

| 编号 | 严重度 | 当前事实 | 计划处理 |
|---|---|---|---|
| D112-MEASURE-01 | P2，正式门槛未关闭 | 142 次同步求解属于 B10 探针，正式生产使用 worker；旧 30 ms 门槛把测量装置速度当成产品阻塞条件 | 同步墙钟已改为报告与警戒；候选和命令长度仍阻断。最终 Fabric 控制准备 P95／P99／最大为 4.8791／22.4488／29.9488 ms，P99 超过 15 ms；校准可比，D112 未通过 |
| D112-INLINE-01 | P2，已关闭 | 两个公开准备函数在缺少 `precomputed` 时仍可在控制线程同步求解，虽然当前正式调用方不会触发 | 现返回 typed `PRECOMPUTED_REQUIRED`，模块不再导入内联求解函数；正逆完整矩阵与 mutation 检查通过 |
| D112-DELIVERY-01 | P2，已关闭固定矩阵 | 正式 coordinator 最初只有 10 次，证据未完整关联 worker submit 到客户端实际应用 | D114 通过正式驱动完成 baseline 20、2／5／10 tick 各 8、never-return 4 的全部可执行场景。可交付 identity 的 submit、receiver、control-visible、consume 和输入应用链完整；never-return 保留未交付端点。10-tick 与 never-return 均零伤害、有界终结并显式释放来源。该结论只关闭固定矩阵，不宣称统计错过率上界 |
| D112-DEVICE-01 | P2，部分关闭 | D111 运行时有其他程序；空闲速度不能成为设备准入条件，也不能用受干扰运行签署性能回归 | 校准只判断同一次正式运行前后的性能证据是否可比；最终 Fabric P50／P95 漂移 +0.09%／−0.14%，结果可比较。组件矩阵通过，但 Fabric 5-tick 失败 |
| D112-HARNESS-01 | P1，已关闭 | 第一次 Fabric 读取不存在的 `delivery` 字段，coordinator 记录为 0 | 修正为 `deliveries` 并补检查；原始尝试保留为 `INVALID_HARNESS_RUN` |
| D112-HARNESS-02 | P2，部分关闭 | 第二次尝试完成 28 个可执行场景后，在约第 2000 个 Runtime step 出现脱敏 `IllegalStateException`，Python 等待观察超时。调查另发现外层 600 秒未传入客户端，但修正后最终运行仍复现后续客户端异常，因此期限不是已证实根因 | 期限现显式传入客户端，120—3600 秒两侧校验，111 项检查通过。剩余客户端异常另行调查；它发生在 D112 5-tick 阻断结果之后，不改变本阶段失败 |

Linux 复核来源：`bee34bd:reviews/2026-10-15-d110-review.md` 的 E40、E53—E56 与完整矩阵。以上关闭只针对已复核的生命周期机制或测试问题，不改变 D109／D110／D111 的历史性能失败。D111 的实现和唯一 B10 结果见[验收](d111-b10-gc-attribution-and-buffer.md)与 `evidence/motion_navigation/d111-b10-gc-attribution-v1/`。

### D113—D116 正式驱动、夹具与连续两跳（2026-10-17）

| 编号 | 严重度 | 当前事实 | 当前处理 |
|---|---|---|---|
| D113-HARNESS-LEASE-01 | P1，已关闭 | B10 夹具等待 worker 时绕过正式驱动，反复复用即将过期的旧移动意图，10-tick 场景最终得到 Runtime `deadline_exceeded` | D114 让组件和 Fabric 每帧共用正式 `RuntimeNavigationDriver` prepare／control／adopt。1211 个 Fabric 控制帧中，获胜意图全部是本帧新提议；旧 manual／Session 意图获胜为 0。删掉正式撤销的变异会让组件 10-tick／never-return 失败，因此同类缺陷能在 Fabric 前发现 |
| D114-TELEPORT-01 | P1，组件已修，实机待复核 | 连续两场起点和朝向相同时，旧 `teleport()` 会把命令前的稳定观察当成传送完成；真实到达的 `on_ground=false` 帧随后落进场景 | D115 要求先观察传送因果迹象，再等待最少 3 tick 和连续 2 帧稳定；同位姿只接受 Fabric 已稳定出现的 `on_ground=false` 到达帧，毫米级自然漂移不能冒充生效。`driver.start()` 前再核对起点。71 项 D114／probe 检查通过；本轮没有 Fabric，下一次正式能力批次必须复核 |
| D115-DELIVERY-01 | P2，组件已关闭 | 路线内交付估计只增不减，一次慢动作会让后续每个严格动作多等待 | 新的动作主体（subject）用完整 SOLVE 重建估计；同一主体的 SOLVE retry 和 REVALIDATE 只上调；无效、过期和重复结果不改变。D113 模块 15／15，含 180 个 D／D+1 抖动场景；未新增字段、状态或重试 |
| D115-HANDOFF-01 | P1，语义依赖误拒已关闭；连续链仍打开 | D115 代表链的第二跳在 tick20 被拒，tick21 滑出入口，tick22 过期。D116-0 的同 tick 归因表明，执行器先发布边界，Session 后申请批准；D115 写的顺序根因不成立。第一次拒绝实际为 `DEPENDENCY_CHANGED`：相同方块的观察时间戳刷新，完整 `CellFact` 不再相等，但依赖内容和正式版本均未改变 | D116-1 已统一到 `WorldModel.dependency_changes()`：tick20 为 `READY_MATCH` 并获批，tick21 第二跳输入实际应用，单一 movement winner、owner 无空档、零伤害。随后由 D116-TRACKER-01 阻塞；D116-ASYNC-01 在重建 RED 中也存在，不是本修复引入。D116-0 最初的未提交时间线曾被覆盖；当前 RED 是显式旧门槛重放，不能冒充原字节。证据索引见 `d116-handoff-timeline-v1/index.json` |
| D116-TRACKER-01 | P1，打开 | prepared 激活已经把执行器从 action 1 推进到 action 2，但 `ActiveRouteTracker` 仍绑定上一动作；tick21 复核返回 `STOP / route_identity_changed`，并以 `dependency_changed` 取消刚激活的控制器 | 下一阶段先定义动作索引与路线追踪身份的同一交接边界。不得用放宽 route identity、跳过复核或扩大入口来绕过。D116 本轮已止损，未改生产顺序，未运行 Fabric |
| D116-ASYNC-01 | P1，既有缺口，打开 | prepared 结果已有 `finish` 且 admission 为 `APPLIED`，但异步生命周期没有对应 `apply` 事件；监视器唯一报告 I19：`result applied without current identity, facts or time`。显式旧门槛 RED 和现行结果都会出现，因此不是 D116-1 引入 | 让 prepared admission 与通用异步生命周期使用同一个 apply 入口，并保留 identity、facts、time 门槛。绝对 movement tick 受进程内 worker 调度影响，回归应检查事件关系和唯一性，不写死 tick |
| D115-FIXTURE-01 | P2，组件已关闭 | `tests.sim.runner.InlineMotionWorker` 原先按普通作业读取 `job.work_identity`，不认识 `PreparedMotionJob.request.async_identity` | 测试 worker 现在按作业种类读取正式身份；prepared job 经同一 worker 路径登记。`test_inline_worker_records_prepared_job_formal_identity` 通过；没有修改生产身份来迎合夹具 |
| D115-VALIDATION-01 | P2，组件已关闭 | prepared proof 带后继 Walk 时，冻结值校验器原先不支持入口中的 `frozenset[str]`，返回 worker failure | 公共冻结值校验器已原生支持 `frozenset[str]`，并保留元素类型、可变对象和隐藏存储负例。`test_frozen_string_set_matches_declared_entry_contract_type` 通过；代表路线仍保留后继 Walk |

### D118 带动量跨隙校准（2026-10-18）

| 编号 | 严重度 | 当前事实 | 当前处理 |
|---|---|---|---|
| D118-PHYSICS-01 | P1，D119 已关闭 | 根因是 `physics_1_21` 用 `height > epsilon` 排除了原版允许的 0 高度 step 候选。D119 已按 Java `float` 语义恢复 `height >= 0`、排除 `height == baseY` 并限制最大台阶高度；0 高度候选不发布 `step_up` | D118 raw 只读重放覆盖 7 个 trial、273 个 tick，离散差异 0；源码树和独立公开快照正逆完整门禁全绿。D118-0 保持历史 FAILED／STOPPED，历史证据不回写；入口包络仍未验证，D118 full matrix、连续两跳、生产接入和 D118-1—D118-5 仍未授权 |

### D122 客户端时序与失联边界（2026-10-20）

| 编号 | 严重度 | 当前事实 | 当前处理 |
|---|---|---|---|
| D122-OBS-01 | P1，已知地图运动主线关闭；视觉诊断保留 | D122-4 v8 的 67 个 proof 依赖中只有 55 个由 actor 确认，10 个被遮挡、2 个位于视野外。该门槛把“验证已知地图运动”误写成“当前相机重新发现全部地图”。D126 已从同一组 fixture rows 生成测试已知地图，并通过 `TEST_ORACLE` 写入 Runtime 自己的 owner；D124 当前四方向均为 58／58 known、0 mismatch | D122-4 的 0／3、D123-1 和 D125 的 PARTIAL／STOPPED 与原始证据均不改写，继续作为纯视觉冷启动诊断。运动主线不再等待视觉取证，随后已进入并完成 D123-2；未知位置仍是 UNKNOWN，缺 joint 格仍为 `NEEDS_WORLD`，错材质仍为 `FACT_MISMATCH`。后续真实语义变化使已绑定依赖返回 `DependencyStatus.CHANGED`。主动感知另立产品阶段。 |
| D122-TRANSPORT-01 | P1，D123-2 已关闭 | D123-2 已把 `local_not_dispatched`、`remote_rejected_before_sampling`、`delivery_unknown` 和 `channel_lost` 分开。原 V4 不足，最小 wire 新增 windowed full-request `not_applied`；缺证明或交付未知时 ledger 保持 `IN_FLIGHT`，driver 进入不可逆 `UNRESOLVED`，source 不释放 | owner 快照先于 backend seal；resource-only close 与身体责任分开。仓内正式 preflight 3／3，D127 定向 19／19，最终受影响组合 21／21；源码树正逆各 212／2788，standalone 正逆各 211／2764，全部零失败、错误、超时、跳过和清理失败；Java／wire 38／38，export／verify 3222 个文件，独立代码复审 PASS。D123-2 没有运行 Fabric；后续 D123-3 环境停止另见 D123-ENV-01。证据见 `evidence/motion_navigation/d123-proof-and-transport-v1/d123-2/run-1/` |
| D123-EXPORT-01 | P2，已关闭 | D123-2 旧 standalone 正序在 211 个模块中有 210 个通过；D125 因 source-only 导出不包含生成的 `artifacts/surface-cache/native-build/Release/surface_cache.dll` 出现 1 error。该失败说明发布测试错误依赖主工作区产物，不是 D125 观察合同失败 | 不把 DLL 纳入 Git。Windows 测试夹具只在 DLL 缺失时调用正式 `build_native()`，导出清单显式包含 CMake、核心 C++、JNI 和 vendor engine；非 Windows 不伪装通过。全新 source-only 快照已实际构建 DLL 并通过 JNI smoke，D125 10／10。旧失败保留在本地，不回写 D122 或 D123-0／1 历史证据；最终 standalone 正逆各 211 模块／2764 项全绿 |
| D123-ENV-01 | P1，已由 D128-ENV-01 关闭 | 第一次正式 south smoke 在同进程 offline preflight 的 `discover_java_tools()` 停止。正式终端 `JAVA_HOME` 为空，`PATH` 没有 Java、JDK 或仓库 `.venv`；仓库 JDK 虽存在，但未暴露给失败进程。退出码 1，Minecraft／Fabric 和 movement trial 均未开始 | D123-3 的 PARTIAL／STOPPED 和原始 `smoke-run-1` 不改写。D128 唯一正式 smoke 的 offline 已通过，证明仓库 JDK 入口修复成立。后续 build cache 停止独立登记为 D128-ENV-02，不回写这次历史失败。 |
| D128-ENV-01 | P1，已关闭 | D128 正式入口固定绑定仓库 OpenJDK 21，并把同一 identity 传给 Java gate、Gradle、probe、worker、server 和 client | 多次正式 offline preflight PASS；组件 3／3、36／36，Java／overlay PASS。该结果只关闭 JDK 发现与传递，不代表 Fabric 产品通过。 |
| D128-ENV-02 | P1，已关闭环境缓存 | `smoke-run-1` 的 offline build 在 `:remapJar` 缺少 24 个 LWJGL 3.3.3 Windows native；run-3 的 offline client runtime classpath 缺少 JLine reader／terminal jars。run-2 是独立的 standalone export manifest 工具边界，不是环境缓存失败 | D129 统一使用上位类型 `INVALID_PRETRIAL_RUN`：run-1 为 `environment/build_cache_native`，run-2 为 `tool/standalone_export_manifest`，run-3 为 `environment/runtime_classpath_jline`。只按当前 `build.gradle` 和固定 JDK／Gradle home 补齐精确依赖，未升级版本；正式 offline build 与 launch export 已通过。原始失败保留，attempt 不消耗。 |
| D129-FIXTURE-01 | P1，系统修复 OFFLINE PASS；正式复核暂停 | `smoke-run-4`—`smoke-run-7` 在首个 movement trial 前依次暴露冻结坐标／窗口、anchor identity 和 candidate revision 的分散组装问题。四次均 `sessions=[]`、0 个完成 trial，统一归为 `INVALID_PRETRIAL_RUN/fixture/assembly` | 服务器夹具改为部署到冻结 proof 原坐标；单一 `assemble_frozen_fixture_pretrial()` 绑定 live identity、replay 轨迹／依赖和 candidate revision。组件在四方向走同一路径到 `prepare_fixed_successor`，检查 start tick、candidate revision、依赖、Runtime owner 和 worker job；代表方向六类 mutation 被拒绝。相邻 37／37、正式 offline 3／3 与 36／36、Java／overlay PASS。未改 `mc2p`／Session／transport／Java。新的正式 smoke 暂停，matrix 未运行。 |
| D129-FIXTURE-02 | P1，adapter 修复 OFFLINE PASS；正式复核暂停 | `smoke-run-8` 启动 Fabric 后，正式 payload 对 `SelfStateV2` 读取不存在的 `velocity_blocks_per_second`；正式字段是 `velocity: Vec3V0`。source result 为 `sessions=[]`，首个 movement trial 未开始，归为 `INVALID_PRETRIAL_RUN/fixture-adapter` | payload helper 只接受正式 `Vec3V0`，从 `x/y/z` 转换 position 和 velocity，不增加旧属性双轨或默认值。真实 Runtime observation 回归先复现同一 `AttributeError`，修复后通过；旧属性 mutation 继续失败。相邻 38／38、正式 offline 3／3 与 36／36、Java／overlay PASS。run-8 原始证据由 49 项 manifest 绑定；formal smoke 继续暂停，matrix 未运行。 |
| D129-FIXTURE-03 | P1，terminal identity 修复 OFFLINE PASS；正式复核暂停 | `smoke-run-9` 在 payload 收口后仍引用已删除的 `current`，抛出 `NameError`。source result 为 `sessions=[]`、0 movement trials，归为 `INVALID_PRETRIAL_RUN/fixture-adapter` | 单一不可变 `RuntimeTerminalPayload` 从同一个正式 `SelfStateV2` 生成 body、health、observation sequence 和 movement tick，runner 一次整体合并四字段。真实 Runtime observation 回归走同一 row 路径；结构门禁拒绝独立 identity 拼接，mutation 拒绝漏字段、错名字段和旧 velocity 属性。受影响与相邻 38／38、正式 offline 3／3 与 36／36、Java／overlay PASS。run-9 原始证据由 49 项 manifest 绑定；formal smoke 继续暂停，matrix 未运行。 |
| D129-HARNESS-01 | P1，历史 `INVALID_HARNESS_RUN/fixture-scheduling`；D123-3 已停止 | `smoke-run-10` 在 anchor tick 7 上固定 parent exact window `[8,8]`，随后同步执行 proof／prepared worker 工作；request 7 到客户端时已是 tick 34／35。被测 input 与 default application 都是 0，tick 8—125 的位置、health 和着地状态不变，raw identity 唯一。row 另把该 parent 请求误认成 successor | 七项 post-submit 合取门槛把它归类为无效 harness 运行。只读 validator 直接从 raw 文件重算；最终 offline 和 standalone 门禁通过，但不构成 Fabric 产品结论。原始封存提交 `60f58c2c` 保持不变；有效 smoke 0／3，matrix 未运行。 |
| D129-HARNESS-02 | P1，历史 `INVALID_HARNESS_RUN/fixture-scheduling`；D123-3 已停止 | `smoke-run-11` 的 anchor tick 20／window `[21,21]` 在 host 同步耗时 380.016 ms 后才提交，客户端到 tick 27／28 才 pending／missed。request 8 application 为 0，身体和 health 到 tick 34 不变。Successor job 只在 parent receipt 后提交，没有进入可测 handoff | Assembler 对缺失 successor identity 正确 fail closed，但没有写 trial JSON；close report／source release 未落盘。48 项原始封存提交 `3f5c3804` 保持不变；独立归因不声称 run10 validator 已覆盖 run11。有效 smoke 0／3，matrix 未运行。 |
| D123-FABRIC-01 | P1，**PARTIAL／STOPPED** | 只读设计复核测得 `_replay_verified_commands` 约 49.8—52.2 ms、`bind_fixed_successor` 约 16.4—17.0 ms。当前 action-boundary revalidation 会完整重放，现有串行路径保守下限超过一个 50 ms movement tick；正式 API 没有已授权的轻量 retime | 禁止 `smoke-run-12` 和 matrix。不得由 harness 手工平移 proof。继续需新决定授权正式 proof retime／relative-time certificate，或改变 trial 启动结构；D123-3 保持有效 smoke 0／3，无产品结论。 |

### D130 预约首动作 Fabric smoke（2026-10-23）

| 编号 | 严重度 | 当前事实 | 当前处理 |
|---|---|---|---|
| D130-HARNESS-01 | P1，夹具已修 | D130 第一次正式启动在首个 movement trial 前发现共享环境 helper 假定调用方已经取得 movement tick；D122 旧循环在 helper 外做过这一步，D130 concrete adapter 没有做。结果为 `sessions=[]`，没有父动作输入，cleanup 通过 | 将旧入口已有的最多 6 次中性 setup 移入共享 helper。RED 先复现立即失败，修正后转绿；D123、D126、D130 六个相邻模块 59／59。原运行归为 `INVALID_PRETRIAL_RUN/fixture-assembly`，不计有效 attempt |
| D130-HARNESS-02 | P1，**PARTIAL／STOPPED** | 修正后的正式运行取得 `T=24`、`S=36`，但父动作派发前得到 `fixture/solve/budget_exhausted`。Fabric adapter 使用 D120 固定父证明对应的请求；该证明由 14 tick 助跑的精确命令重放建立，现有模板最多表达 6 tick 前置输入，且请求只允许 1 个候选。组件场景使用普通一格跨隙，因此没有覆盖 | 身体着地、health 20→20，parent 未 dispatch，来源、Session、worker 和 Runtime 全部释放；运行仍归为无效夹具结果。不得手工平移 proof 或扩大窗口。继续需决定新增正式预约固定证明重放入口，或明确缩小 smoke 的产品含义并换用可搜索场景。有效 smoke 0／3，matrix 禁止 |

### D131 预约固定证明重验证（2026-10-23）

| 编号 | 级别与状态 | 现象与根因 | 处理与验证 |
|---|---|---|---|
| D131-FIXED-01 | P1，固定证明重验证已由实机走通 | D130 Fabric adapter 把 D120 的 26 条固定命令交给模板搜索，14 tick 助跑超出模板表达能力，因此在 parent dispatch 前稳定耗尽预算 | 新增正式 `revalidate_scheduled_air_transition()`。正式 Fabric 已在 `T=26`、`S=38` 生成预约固定证明，说明该阻塞关闭；随后命中新的 committed admission 问题 |
| D131-SMOKE-01 | P1，D132 已关闭接纳阻塞；原 driver source 尾巴并入 D132-SMOKE-01 | D131 第一个正式 smoke 已生成带 `allow_committed_main_suffix` 的父证明，但 S-1 的普通正式入口拒绝，且 driver source 未释放 | D132 增加显式 committed 路线入口，由当前 `ActionRouteExecutor` 提供同一个 executor。首个 D132 smoke 已越过该接纳点并正式派发 parent，证明接纳阻塞关闭；D131 原始产品失败不回写 |
| D132-REL-01 | 已关闭 | D132 迁移了 D121 与 D130／D131 正式链，但 D122 Fabric 预检仍直调底层 committed admission，并安装不属于当前 route 的 executor | 首次 D132-3 源码正序在第 104 个模块四方向复现并止损；原失败保持不变。限定迁移后，D122 预检改从当前 `ActionRouteExecutor` 取得同一个 executor，并经过正式 `RouteAdmitter` 入口；发布门禁与独立复核均通过 |
| D132-SMOKE-01 | P1，D133 已关闭首命令阻塞 | 首个有效 Fabric smoke 在 `T=25`、`S=37` 成功建立 fixed proof、完成 committed admission 并派发 request 16；客户端 tick 37 仍采样旧 request 15，tick 38 才收到 request 16 并记录 `window_missed`。request 16 application 为 0；身体着地、health 20→20、零伤害，但 driver source 未释放 | D133 在 `D=S-4` 提前接纳和派发。新的有效 Fabric smoke 中，parent request 14 在 `S=38` 精确首应用并进入 MAIN，证明 D132 的首命令交付阻塞已关闭。D132 原始失败不回写。后续 committed 命令仍会错过下一拍窗口，另列 D133-SMOKE-01；matrix 未运行 |

### D133 预约交付 Fabric smoke（2026-10-23）

| 编号 | 级别与状态 | 现象与根因 | 处理与验证 |
|---|---|---|---|
| D133-HARNESS-01 | P1，已修 | 发布门禁后的正式 Fabric wrapper 没有传冻结的 `L=4`，会回到共享 runner 的默认 `L=1`；第一次启动前的证据 launcher 又误引用不存在的 JDK identity helper；随后 Fabric adapter 在首 trial 前读取计算器专用的 `realtime` 字段 | 三项均发生在首个 movement trial 前，原始记录按 `INVALID_PRETRIAL_RUN` 保存，不消耗 attempt。正式 wrapper 显式传 `L=4`；launcher 改用 binding 自带 identity；Fabric 在正式 driver tick 前记录 dispatch 时刻。相邻检查 50／50，最终 offline preflight 3／3、36／36，Java／overlay 通过 |
| D133-SMOKE-01 | P1，**PARTIAL／STOPPED** | 首个有效运行中，parent request 14 在 `D=34` 提前派发并于 `S=38` 精确首应用，`SCHEDULED_PRESTART→MAIN` 成立；下一条 committed request 15 仍由 S 的观察驱动，在 tick 39 只进入 pending，tick 40 才记为 `window_missed`。客户端 tick 39 实际执行的是 request 14 的 `lease_exhausted` 中性输入 | D133 只给首命令提供了交付余量，没有覆盖 committed suffix。有效完成 0／3、产品失败 1，后续 smoke 和 matrix 按门槛停止。继续需新决定让后续 committed 命令在各自生效 tick 前到达；不得扩大单拍窗口、提高 L 或取消精确窗口 |
| D133-SMOKE-02 | P1，打开 | request 15 明确 `window_missed` 后，正式链进入 `committed_input_rejected`，但 80 个后续控制帧仍未到终态；driver source 到 Runtime close 前仍未释放。身体着地、health 20→20、damage events 为空 | 这是产品生命周期失败，不是伤害事件，也不能由夹具 close 冒充已解决。后续决定必须让 committed suffix 的明确零应用拒绝进入有界停止，并证明 driver source、Session、worker、prewarm 和 Runtime 的释放顺序 |

### D134 有界预排运动流 Fabric smoke（2026-10-24）

| 编号 | 级别与状态 | 现象与根因 | 处理与验证 |
|---|---|---|---|
| D134-ENV-01 | 环境，已修，不计 attempt | Fabric 启动前，Loom 将 `minecraft-info.json` 刷新到另一份上游 1.21 asset 指针；仓库锁定的 `1.21-17` index 和 3911 个对象仍完整 | 按 D129 已验证记录恢复锁定 metadata 字节，重新校验 index SHA-1 和全部对象后通过。原失败保存为 `INVALID_PRETRIAL_RUN/environment-cache-metadata` |
| D134-SMOKE-01 | P1，入口修复 OFFLINE PASS；D134-5 仍 **PARTIAL／STOPPED** | 第一个有效 smoke 中，parent request 13 在 `S=37` 应用并进入 MAIN，但正式 `--d130-scheduled-trial` 仍构造固定 action v2 的 backend。Runtime ledger 因而没有 v3 能力，Session 没有派发 stream。原始 action 的 `scheduled_movement_stream` 和 F-TICK stream generation 全为空 | 历史运行安全进入 `committed_fallback_released`，health 20→20、零伤害、owner 和释放完整；仍计产品失败。限定修复保持 D122／D123 默认 v2，只让 D130／D134 formal factory 请求 v3，并在 reset 后、首 movement 前检查 backend 与 ledger 的 v3 能力。concrete preflight PASS、受影响 150／150；尚未重跑 Fabric |
| D134-SMOKE-02 | P1，修复已实现；发布门禁通过，等待独立复核 | 第一个有效 v3 smoke 已派发 request 12，含 26 条连续命令和 9 拍 default；正式外层 `DeploymentStepV3` 的 JSON reader 只允许深度 ≤5，真实 `commands[0].movement.forward` 位于深度 6，因此在 receipt 前抛 `IllegalArgumentException` 并断开 | D135 用完整外层 step 建立 RED，只把生产 parser 上限提高到 6；depth 7 仍以明确的 nesting 原因拒绝，其余边界不变。定向 19／19；Windows 源码树正逆 2937／2937，fresh standalone 正逆 2913／2913，Java 与 overlay 两树通过。D134 历史失败不改写，Fabric 和 matrix 未运行；独立复核通过前不授权 smoke |
| D134-HARNESS-03 | 夹具，D136 复核修正 PASS／等待签署，不计 attempt | D135 后的三次重试都真实完成 26 条 main 和 9 拍 default；runner 依次误认 `stream_started`、误入旧 `_submit_fixed_successor()`、读取旧 `_prepared_successor_identity`。三次分别保存为 `post-trial-aggregation`、`post-stream-v2-successor` 和 `post-stream-v2-summary`，不产生产品结论 | D136 一次性替换 v3 post-stream 汇总；独立复核后又补上严格 `from_mapping`、跨 observation damage 累计、dropped=0、health+absorption、source／owner／goal 冻结和 release identity／window。cancel／revision 走真实 dispatch；v3 旧字段为 N/A，v2 保持原路径。初版 98／98；复核限定集合 36／36。没有重跑 Fabric、matrix 或完整发布门禁；历史 raw 不改写 |
| D136-HARNESS-01 | 夹具，已关闭，不计 attempt | 独立复核把普通单请求的 `EXECUTED` status 套到 scheduled stream 聚合 receipt。正式 Java 按合同返回 `PENDING_CONFIRMATION／stream_pending`，完成由 26 条 applications 和四个 timing events 表达 | 无效运行原样封存。runner 与 Calculator 统一正式 Java 语义；parent `EXECUTED` 和 witness `PENDING_CONFIRMATION` 两个相互混淆负例均拒绝。D136 定向 11／11；未重跑 full |
| D136-SMOKE-01 | P1，打开 | 第一个有效 smoke 完整执行 main/default 后，Fabric release 前 position.z 与 proof 相差 `1.186e-6` 格。速度、yaw、姿态、碰撞相同，支撑均安全；固定 `1e-7` 仍把它判为 `committed_post_state_changed`，tick 70 release witness 未发出 | 下一阶段必须用 proof／Fabric 校准推导动作阶段包络，并保留超包络、安全、依赖和离散状态反例。禁止仅扩大全局 epsilon。有效 smoke 0／3；后续 smoke 和 matrix 停止 |
| D136-LIFE-01 | P1，打开 | 上述误判使执行器进入 `RECOVERING`、ActionRoute 进入 `CANCELLING`，Session 却保持 executing。request 15—95 共 81 帧无 owner intent、无终态，driver source 到 close 仍未释放 | 安全着地后的 committed proof 失效必须在有界 tick 内 release 或从当前观察重规划。该修复与包络修复分别验证，不能用放宽比较掩盖生命周期缺口 |
