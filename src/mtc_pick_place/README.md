# mtc_pick_place

ROS 2 Humble 的 MTC 几何规划实验包，采用 `ament_cmake`。依赖见 [package.xml](package.xml)，环境及验收入口见 [M0 离线验收](../../docs/development/00_M0离线验收.md)。

`m0_plan` 从标准输入读单个 JSON 对象，字段为 `urdf`、`srdf` 两个 XML 字符串和 `unreachable` 布尔值。固定样例使用 MTC `FixedState`、`MoveTo` 和 `MoveRelative`。扫描标准输出中的 `M0_RESULT ` 前缀获取 JSON。退出码 0 表示三段解通过几何检查，2 表示未找到完整解，1 表示输入或校验异常。仅在离线检查环境使用。
