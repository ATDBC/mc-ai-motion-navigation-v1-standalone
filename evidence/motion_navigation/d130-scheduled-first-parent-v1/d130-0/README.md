# D130-0 验证工具修复

本目录保存 D130-0 的 RED、GREEN 和公开快照复核记录。

- `red-public-manifest.txt`、`red-public-full-binding.txt`：公开分类 manifest 缺失及不能绑定完整 manifest 时的失败。
- `red-timing-order.txt`：计算器未先报告 `default_exhausted` 的失败。
- `red-standalone-required.txt`：公开分类 manifest 未进入 standalone 必需清单的失败。
- `green-direct.txt`：D129 与计算器直接检查。
- `green-adjacent.txt`：D122／D123／D129 扩大相邻集合。唯一失败已由 `baseline-adjacent-known-failure.txt` 证明在未修改的 `bed060a3` 上存在。
- `green-standalone-config.txt`、`green-standalone-required.txt`：导出配置检查。
- `standalone-pre-verify.txt`、`standalone-pre-d129.txt`：fresh standalone 的 verify 与公开 D129 重算。

原 D123 run-10 的 `manifest.json` 和日志没有改写。新增的公开分类 manifest 位于原 run-10 目录，只绑定分类实际读取的四份 raw 文件。
