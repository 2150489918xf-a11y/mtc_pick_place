# mtc_pick_place

独立项目的 ROS 2 Humble 验证包，采用 `ament_cmake`。M1/M2 的通用规划已移到平台可选包 `cobot_magic_mtc`；本包保留 M0 的三段模型验证、RViz 预览和课题侧适配工具。

`m0_plan` 从标准输入读单个 JSON 对象，字段为 `urdf`、`srdf` 和 `unreachable` 布尔值。固定样例使用 MTC `FixedState`、`MoveTo` 和 `MoveRelative`；扫描标准输出中的 `M0_RESULT ` 前缀获取 JSON。退出码 0 表示三段解通过几何检查，2 表示未找到完整解，1 表示输入或校验异常。仅在离线检查环境使用。见 [M0 离线验收](../../docs/development/00_M0离线验收.md)。

M1/M2 的规范请求由 `tools/direct_pose.py`、`tools/legacy_snapshot.py` 和 `tools/m1_fixture.py` 构造，经 `tools/platform_planner.py` 调用平台 `cobot_magic_mtc_plan`。`m2_preview`、RViz 面板和启动文件只读取规划结果并显示，不连接控制器；M4 后它们还能按平台时间数组播放、显示逐段时长并按单调时钟选择样本，历史无时间结果标记为固定周期演示。检查入口与平台环境要求见 [M1](../../docs/development/01_M1九段离线验收.md)、[M2](../../docs/development/02_M2平台适配与预览验收.md)、[M3](../../docs/development/03_M3平台包接入.md) 和 [M4](../../docs/development/04_M4分段时间与模拟执行.md)。

M3 的 [pick_show](src/pick_show.cpp) 仅定义课题阶段，使用平台 `cobot_magic_mtc/stages.hpp` 和已安装的共享库。`tools/check_m3.bash` 打开 `MTC_BUILD_CUSTOM_TASK` 构建此目标。单独的 M0、M1、M2 和预览命令关闭该选项，避免复用上次 CMake 缓存时强制加载平台库。
