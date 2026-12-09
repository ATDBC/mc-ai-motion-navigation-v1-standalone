# D130-2A 确定性实时计算器证据

本目录记录 D130 专用计算器适配器的 RED、实现后检查和相邻检查。

- `red.txt`：实现前导入失败，证明新入口尚不存在。
- `green.txt`：定向 4／4。
- `green-adjacent.txt`：不含已知基线失败的相邻集合 50／50。
- `adjacent.txt`：扩大集合 64／65；唯一失败是 D130-0 已确认的基线问题 `test_unaccepted_cancel_does_not_retire_default`。
- `standalone-config.txt`：standalone 配置 39／39。

没有运行 Minecraft／Fabric。D130-2B 共用 runner 尚未实现。
