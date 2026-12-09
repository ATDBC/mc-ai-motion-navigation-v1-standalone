# D130-2B 共用 runner 证据

本目录记录共用阶段 runner、正式计算器两跳链和 Fabric wrapper 入口的 RED 与验证结果。

- `red.txt`：共用 runner 与两个 wrapper 尚不存在时的 5 项 RED；
- `green-targeted.txt`：D130-0—D130-2B 定向检查 23／23；
- `green-d116.txt`：语义依赖相邻检查 6／6；
- `standalone-config.txt`：公开快照配置 39／39；
- `standalone-export.txt`、`standalone-verify.txt`、`standalone-d130-tests.txt`：fresh standalone 3607 个文件，verify 通过，快照内 D130 23／23；
- `tool-error-invalid-module.txt`：相邻检查命令写错模块名的工具失败，不产生产品结论；
- `interrupted-d123-full.txt`、`interrupted-adjacent-heavy.txt`：历史重型模块超出本批代表检查时间，主动中止，不计为通过。

正式组件链已覆盖 anchor 前 380 ms／1.4 s、anchor 后及时与本地错过。没有运行 Minecraft／Fabric。正式 D123 Fabric launcher 尚未切换到 D130 phase adapter，因此本阶段为 PARTIAL。
