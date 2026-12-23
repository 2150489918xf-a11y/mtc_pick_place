# MTC 通用抓取与放置

让 Cobot Magic 平台上的不同课题都能用 MoveIt Task Constructor（MTC）规划抓取、搬运和放置。第一位使用者是现有的 YOLO 静态抓放项目，第二个验收用例由外部程序直接提供物体位姿和抓姿，不加载任何视觉包。

**M0、M1、M2、M3 和 M4/M4.6 平台可选包接入已验证。** 公共实现位于平台可选包 `cobot_magic_mtc`，当前锁定平台提交 `6c97b74`。M1/M2 的规划现在调用平台的 `cobot_magic_mtc_plan`，项目内不再保留第二份通用规划库。现有 P5.3.2 独立保留并仍锁定平台 `62932d0`，尚未升级到新平台包。M5 已部署独立的 MTC 单瓶现场入口。工控机本地图形终端在本项目目录运行 `python3 tools/start_m5.py --live`，只规划。右侧锁定单瓶后点击“生成 MTC 规划”。现场确认执行尚待实物验收。

工控机可在 `~/work/projects/mtc_pick_place` 运行 `bash tools/check_m5.bash --industrial-pc`。只审阅一份保存的 P5.3.2 九段快照时，追加 `--snapshot 文件路径`。详见 [M5 对照与隔离部署](docs/development/05_M5对照与隔离部署.md)。

新增的 [pick_show](src/mtc_pick_place/src/pick_show.cpp) 在课题仓库定义观察和展示点，复用平台安装的规划库。八段完成后物体仍附着。自定义阶段与默认九段都可在同一个预览面板查看。

在 Ubuntu 开发机准备好对应版本的平台可选包后，在项目根目录运行 M0 或包含 M1–M4 的验收：

```bash
bash tools/check_m0.bash
COBOT_MAGIC_MTC_SETUP="$HOME/work/worktrees/cobot-magic-mtc-m4/install/local_setup.bash" bash tools/check_m4.bash
```

M4 检查生成默认九段、八段持物和十段中间点的计时结果，验证无窗口时长预览、九段模拟正常和故障路径、同一几何无规划重计时、每段发送前的票据、实际目标和版本复核，运动中反馈与迟到接受回执的取消、持续停止和旧 Marker 清理，并回归 M1–M3；它需要只读 P5.3.2 参考快照（默认 `~/work/reference/p532_f9617bee`）。M2 的[平台适配与预览验收](docs/development/02_M2平台适配与预览验收.md) 保留读取直接位姿、四份历史快照、旧几何契约、迟到结果票据和无窗口预览；M3 的[平台包接入](docs/development/03_M3平台包接入.md) 与 M4 的[分段时长与模拟执行验收](docs/development/04_M4分段时间与模拟执行.md) 分别记录阶段边界。平台接口说明在 [cobot_magic 仓库](https://github.com/2150489918xf-a11y/cobot_magic/blob/6c97b74/docs/interfaces/03_MTC任务规划.md)。

预览一条已规划结果时，在 Ubuntu 桌面会话执行 `bash tools/preview_m2.bash <结果目录>/preview_direct.json`。脚本使用独立域 96、回环网络和只读叠加，只显示规划与动画，不连接控制器。带平台计时的结果按轨迹时间播放并显示分段时长；`playback_speed` 只改预览倍速，不改计划时间。无时间字段的 M3 结果明确按固定周期演示。

- [项目规划与开发顺序](docs/design/00_项目规划与迁移路线.md) 给出迁移清单、九段动作、对照用例与各阶段验收条件。
- [平台可选能力接口草案](docs/design/01_平台规划接口与执行边界.md) 约定通用输入输出、轨迹时间与现场反馈的分工。
- [依赖和参考版本](dependencies/platform.lock.yaml) 区分候选版本与实际验证版本。实验由本项目维护者负责，公共接口由平台维护者评审，真机验收由现场操作者负责。

完整接口计划接收同一快照的机器人状态、碰撞场景、物体形状和位姿、候选抓姿、放置目标及运动约束，返回分段轨迹、物体附着变化、候选方案和失败原因。规划结果不带执行许可。

[M0](docs/development/00_M0离线验收.md) 保留三段和不可达反例。M1 验证固定圆柱、长方体、持物搬运和障碍阻断。M2 接通直接位姿和历史快照，并用自有 RViz 面板显示三组九段、失败阶段和可播放轨迹。M3 把通用规划实现迁入平台可选包，两个调用方改调平台 CLI，并验证平台无 MTC 时的跳过构建路径。M4 在平台增加同一几何的分段时间、限值来源和几何/时间版本，平台只提供时间；课题用单调时钟预览时长，并以锁定 P5.3.2 的纯逻辑、假时钟、内存反馈和模拟客户端验证九段正常、故障、取消和版本拒绝。旧项目的 B 点交互仍留在 P5.3.2；M5 已完成独立适配与隔离对照。旧项目未切换 MTC 后端，机械臂运动验收未开展。
