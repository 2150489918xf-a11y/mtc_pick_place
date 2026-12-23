# MTC 通用抓取与放置

让 Cobot Magic 平台上的不同课题都能用 MoveIt Task Constructor（MTC）规划抓取、搬运和放置。第一位使用者是现有的 YOLO 静态抓放项目，第二个验收用例由外部程序直接提供物体位姿和抓姿，不加载任何视觉包。

**M0、M1、M2 和 M3 平台可选包接入已验证。** 公共实现位于平台可选包 `cobot_magic_mtc`，对应平台提交 `acb7bd3`。M1/M2 的规划现在调用平台的 `cobot_magic_mtc_plan`，项目内不再保留第二份通用规划库。现有 P5.3.2 独立保留并仍锁定平台 `62932d0`，尚未升级到新平台包。此处没有真机入口。

在 Ubuntu 开发机准备并 source 平台可选包后，在项目根目录执行：

```bash
bash tools/check_m0.bash
COBOT_MAGIC_MTC_SETUP=/path/to/platform/install/local_setup.bash bash tools/check_m1.bash
COBOT_MAGIC_MTC_SETUP=/path/to/platform/install/local_setup.bash bash tools/check_m2.bash
```

M2 同时检查直接位姿、四份历史快照、旧几何契约、迟到结果票据和无窗口预览，见[平台适配与预览验收](docs/development/02_M2平台适配与预览验收.md)。M3 的平台包迁移、调用端适配和验收边界见[平台包接入](docs/development/03_M3平台包接入.md)；平台接口说明在 [cobot_magic 仓库](https://github.com/2150489918xf-a11y/cobot_magic/blob/acb7bd3/docs/interfaces/03_MTC任务规划.md)。

预览一条已规划结果时，在 Ubuntu 桌面会话执行 `bash tools/preview_m2.bash <结果目录>/preview_direct.json`。脚本使用独立域 96、回环网络和只读叠加，只显示规划与动画，不连接控制器。

- [项目规划与开发顺序](docs/design/00_项目规划与迁移路线.md) 给出迁移清单、九段动作、对照用例与各阶段验收条件。
- [平台可选能力接口草案](docs/design/01_平台规划接口与执行边界.md) 约定通用输入输出、轨迹时间与现场反馈的分工。
- [依赖和参考版本](dependencies/platform.lock.yaml) 区分候选版本与实际验证版本。实验由本项目维护者负责，公共接口由平台维护者评审，真机验收由现场操作者负责。

完整接口计划接收同一快照的机器人状态、碰撞场景、物体形状和位姿、候选抓姿、放置目标及运动约束，返回分段轨迹、物体附着变化、候选方案和失败原因。规划结果不带执行许可。

[M0](docs/development/00_M0离线验收.md) 保留三段和不可达反例。M1 验证固定圆柱、长方体、持物搬运和障碍阻断。M2 接通直接位姿和历史快照，并用自有 RViz 面板显示三组九段、失败阶段和可播放轨迹。M3 把通用规划实现迁入平台可选包，两个调用方改调平台 CLI，并验证平台无 MTC 时的跳过构建路径。旧项目的 B 点交互仍留在 P5.3.2；旧项目的 MTC 后端和现场升级尚未启用。
