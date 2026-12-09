# D130-2D 限定复审修正证据

本批只修正 Fabric adapter 继承同步 receiver 等待的问题。没有运行 Minecraft／Fabric。

- RED：缺少交付等待钩子时，Fabric 定向检查因 `AttributeError` 失败，见 `red-delivery-wait.txt`。
- mutation：强制 Fabric 复用计算器等待时，非阻塞断言稳定失败，见 `mutation-calculator-wait.txt`。
- GREEN：Fabric 的提交等待与交付等待都不调用 `wait_for_receiver`；共用 runner 15／15，见 `green-shared-runner.txt`。
- 合并定向：D130 预约启动与共用 runner 26／26，见 `green-targeted.txt`。
- 代码检查：`py_compile` 与受影响源码 `git diff --check` 通过。
- 边界：计算器继续同步等待 receiver；Fabric 由后续正式 `driver.tick` 自然接收结果。未改 Session、Java／wire、运动逻辑、规划器或历史证据。
