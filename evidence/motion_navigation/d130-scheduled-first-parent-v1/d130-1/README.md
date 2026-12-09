# D130-1 紧凑证据

本目录记录正式预约父证明的 RED、GREEN、相邻回归和 standalone 结果。

- `red-api.txt`：正式 API 尚不存在时的 1 项 RED；
- `red-proof.txt`：四方向与 K 边界在占位实现上的行为 RED；
- `targeted-and-adjacent.txt`：D130-1、旧 preparation 上限、D116 依赖门禁和 D121 successor，共 70／70；
- `expanded-adjacent.txt`：B10 接纳、设计量尺和交付相邻检查，共 93／93；
- `standalone-config-tests.txt`：新生产语义尚未登记时的预期指纹 RED；
- `standalone-config-tests-green.txt`：登记 D130 当前语义后 39／39；
- `byte-base-verify.txt`：使用前先验证 D130-0 字节基线；
- `standalone-export.txt`、`standalone-verify.txt` 和 `standalone-d130-tests.txt`：首轮 fresh 导出 3579 个文件并 verify 通过；补齐紧凑证据后的最终导出为 3585 个文件，导出树内 D130-1 为 8／8。
- `review-red-history.txt`：正式 RouteAdmitter 在 history incomplete 时错误接纳的审查 RED；
- `review-green-and-adjacent.txt`：限定修正与相邻检查 153／153。修正后的 standalone 配置与 fresh export 自检为 39／39。

没有运行 Minecraft／Fabric。没有修改 motion_candidate、Session、Java、wire 或 D122／D123 runner。
