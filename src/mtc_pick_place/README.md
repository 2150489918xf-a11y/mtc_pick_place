# mtc_pick_place

ROS 2 Humble 的 MTC 几何规划实验包，采用 `ament_cmake`。依赖见 [package.xml](package.xml)，环境及验收入口见 [M0 离线验收](../../docs/development/00_M0离线验收.md)。

`m0_plan` 从标准输入读单个 JSON 对象，字段为 `urdf`、`srdf` 两个 XML 字符串和 `unreachable` 布尔值。固定样例使用 MTC `FixedState`、`MoveTo` 和 `MoveRelative`。扫描标准输出中的 `M0_RESULT ` 前缀获取 JSON。退出码 0 表示三段解通过几何检查，2 表示未找到完整解，1 表示输入或校验异常。仅在离线检查环境使用。

[m1_plan](src/m1_plan.cpp) 读取相同的模型 XML，加上 `shape`（`cylinder` 或 `box`）和布尔值 `blocked`。读取标准输出以 `M1_RESULT ` 开头的行。退出码 0 表示完整九段解通过几何校验，2 表示 MTC 无解，1 表示输入或校验异常。见 [M1 离线验收](../../docs/development/01_M1九段离线验收.md)。
