"""Invoke the platform's optional MTC planner CLI. No local planning core."""
import json
from pathlib import Path
import subprocess

from ament_index_python.packages import get_package_prefix

from plan_gate import PlanGate


def binary():
    prefix = Path(get_package_prefix('cobot_magic_mtc'))
    path = prefix / 'lib/cobot_magic_mtc/cobot_magic_mtc_plan'
    if not path.is_file():
        raise RuntimeError(
            'cobot_magic_mtc_plan 未安装。先构建平台可选包并设置 '
            'COBOT_MAGIC_MTC_SETUP 指向平台 install/local_setup.bash。')
    return path


def run(files, request, stderr, timeout=30, *, executable=None):
    gate = PlanGate()
    gate.issue(request['ticket'])
    job = subprocess.run(
        [str(executable or binary())], input=json.dumps(dict(files, request=request)), text=True,
        stdout=subprocess.PIPE, stderr=stderr, timeout=timeout)
    try:
        result = json.loads(job.stdout)
    except json.JSONDecodeError as error:
        raise RuntimeError(
            f'平台规划器没有输出单个 JSON（exit {job.returncode}）：{error}') from None
    if job.returncode in (0, 2):
        gate.accept(request['ticket'], result)
    return job, result


def retime(previous_result, timing, ticket, stderr, timeout=30):
    path = Path(get_package_prefix('cobot_magic_mtc')) / 'lib/cobot_magic_mtc/cobot_magic_mtc_retime'
    if not path.is_file():
        raise RuntimeError('cobot_magic_mtc_retime 未安装；请先构建平台可选包。')
    job = subprocess.run(
        [str(path)], input=json.dumps({'result': previous_result, 'timing': timing, 'ticket': ticket}),
        text=True, stdout=subprocess.PIPE, stderr=stderr, timeout=timeout)
    try:
        result = json.loads(job.stdout)
    except json.JSONDecodeError as error:
        raise RuntimeError(f'平台重计时器没有输出单个 JSON（exit {job.returncode}）：{error}') from None
    return job, result
