# D130-2D 紧凑证据

本批只提取 Fabric 试验环境并接入具体 D130 phase adapter。没有运行 Minecraft／Fabric。

- RED：旧测试要求正式入口在缺少 adapter 时 fail closed；接入后该断言失败，见 `red-old-failclosed.txt`。
- GREEN：D130 共用 runner 与正式 dispatcher 定向检查 13／13，见 `green-final.txt`；D130 合并定向检查 24／24，见 `d130-targeted-24.txt`。
- 相邻检查：两次误选历史重型组件矩阵，分别有界终止并记录在 `adjacent-interrupted.txt` 和 `adjacent-fast-interrupted.txt`，不算行为通过。
- 代码检查：四个脚本 `py_compile` 和受影响源码 `git diff --check` 通过。
- 范围：代码净增 400 行；未改 Session、Java／wire、运动逻辑、规划器或历史证据。


