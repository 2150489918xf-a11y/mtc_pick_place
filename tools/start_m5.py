"""Local MTC bottle session or isolated MTC review. Never relay control messages."""
import argparse
from hashlib import sha256
import os
from pathlib import Path
import socket
import subprocess
import sys

import yaml


ROOT = Path(__file__).resolve().parents[1]
FIELD = Path.home() / 'work/projects/yolo_arm_grasp_mtc'
SERVICE = 'cobot-left-state.service'


def desktop():
    if (socket.gethostname() != 'agilex' or os.getenv('SSH_CONNECTION') or os.getenv('SSH_TTY')
            or not (os.getenv('DISPLAY') or os.getenv('WAYLAND_DISPLAY'))
            or not sys.stdin.isatty() or not sys.stdout.isatty()):
        raise RuntimeError('现场模式仅接受工控机本地图形桌面终端，不接受 SSH 或管道。')
    if os.getenv('ROS_DOMAIN_ID', '81') != '81' or os.getenv('ROS_LOCALHOST_ONLY', '1') != '1':
        raise RuntimeError('现场需要本机域 81，请从新的桌面终端启动。')


def checked_scene():
    lock = yaml.safe_load((ROOT / 'dependencies/platform.lock.yaml').read_text())
    actual = subprocess.check_output(['git', '-C', str(FIELD), 'rev-parse', 'HEAD'],
                                     text=True, timeout=5).strip()
    if actual != lock['field_bottle']['adapter_commit']:
        raise RuntimeError('现场项目版本已变化，需复核 P5.3.2 接口。')
    platform = Path.home() / 'work/worktrees/cobot-magic-mtc-m5'
    for repo in (ROOT, platform):
        if subprocess.check_output(['git', '-C', str(repo), 'status', '--porcelain'], timeout=6):
            raise RuntimeError(f'工作树有变动，须核对后重新部署 {repo}')
    if subprocess.check_output(['git', '-C', str(platform), 'rev-parse', 'HEAD'],
                               text=True, timeout=5).strip() != lock['platform']['commit']:
        raise RuntimeError('MTC 平台版本已变化')
    for root, name in ((ROOT/'build/m5_install', 'mtc_pick_place/pick_bottle'),
                       (platform/'install', 'cobot_magic_mtc/cobot_magic_mtc_plan'),
                       (platform/'install', 'cobot_magic_mtc/cobot_magic_mtc_retime')):
        path = root / name.split('/')[0] / 'lib' / name
        if not os.access(path, os.X_OK):
            raise RuntimeError(f'缺少 MTC 规划模块 {path}')
    source = FIELD / 'src/yolo_arm_grasp/config'
    install = FIELD / 'install/yolo_arm_grasp/share/yolo_arm_grasp/config'
    for name, expected in lock['field_bottle']['files_sha256'].items():
        for base in (source, install):
            if sha256((base / name).read_bytes()).hexdigest() != expected:
                raise RuntimeError('现场配置已变化，需要重新实测核对：' + name)
    scene = source / 'planning_scene.yaml'
    targets = yaml.safe_load((source / 'target_cloud.yaml').read_text())['/left/target_cloud']['ros__parameters']
    if targets['object_width_m'] != .055 or targets['grasp_point_model'] != 'upright_cylinder':
        raise RuntimeError('本次验收只适用 55 mm 直立单瓶。')
    return scene


def dispatch(args):
    if args.review:
        # Deliberately separate from both field modes, with no path back into P5.
        path = args.review.resolve(strict=True)
        if not path.is_file():
            raise RuntimeError('需要一份 P5 九段 JSON 记录。')
        runner = ['bash', str(ROOT / 'tools/check_m5.bash'), '--industrial-pc']
        job = subprocess.run([*runner, '--snapshot', str(path)], text=True,
                             stdout=subprocess.PIPE, timeout=250)
        print(job.stdout, flush=True)
        if job.returncode:
            raise RuntimeError('离线对照失败，请核对上方日志。')
        prefix = 'M5 SNAPSHOT REVIEW '
        plan, = [line[len(prefix):] for line in job.stdout.splitlines() if line.startswith(prefix)]
        return [*runner, '--preview', plan]

    if not args.check:
        desktop()
    scene = checked_scene()
    launcher = str(FIELD / 'tools/start_p51')
    subprocess.run([launcher, '--check', '--scene', str(scene)], check=True, timeout=45)
    state = subprocess.check_output(['systemctl', '--user', 'show', SERVICE, '-p', 'ActiveState',
                                     '--value'], text=True, timeout=5).strip()
    print(f'左臂只读服务 {state}。现场使用 MTC、MoveIt 2 和右侧 Grasp Review。')
    if args.check:
        return None
    if state != 'active':
        raise RuntimeError('左臂只读服务未运行。先在现场核对控制权与原会话退出状态，不自动恢复。')
    print('只允许本次核实的 55 mm 直立单瓶。现场布置或标定改变请退出，重新核对。')
    if args.live:
        print('只规划模式。右侧锁定单瓶，生成 MTC 规划并审阅预抓，回到终端按回车退出。')
        return [launcher, '--preview', '--scene', str(scene)]
    if not args.manual:
        raise RuntimeError('未选择模式')
    print('申请现场手动接管。首次只审阅预抓，接管和每次动作均须现场确认。')
    return [launcher, '--manual', '--scene', str(scene)]


def main(argv=None):
    parser = argparse.ArgumentParser(allow_abbrev=False, description='M5 单瓶测试与隔离预览')
    modes = parser.add_mutually_exclusive_group(required=True)
    modes.add_argument('--check', action='store_true', help='文件核验与服务状态，不连接设备')
    modes.add_argument('--live', action='store_true', help='现场相机、MoveIt 和锁定单瓶，仅规划')
    modes.add_argument('--manual', action='store_true', help='现场 MTC 手动接管，默认预抓')
    modes.add_argument('--review', type=Path, help='从已保存的 P5 九段 JSON 重新规划并打开隔离 MTC 预览')
    try:
        cmd = dispatch(parser.parse_args(argv))
        if cmd:
            sys.stdout.flush()
            os.execvp(cmd[0], cmd)
    except (OSError, RuntimeError, ValueError, subprocess.SubprocessError) as exc:
        parser.exit(1, f'M5 停止：{exc}\n')


if __name__ == '__main__':
    main()
