"""Check the actual MTC solution and its unreachable counterpart. No action clients."""
from hashlib import sha256
import json
import math
import os
from pathlib import Path
import socket
import subprocess
import tempfile

from ament_index_python.packages import get_package_prefix, get_package_share_directory
import xacro


ROOT = Path(__file__).resolve().parents[1]


def check(condition, message):
    if not condition:
        raise RuntimeError(message)


def model():
    config = Path(get_package_share_directory('agx_arm_moveit')) / 'config'
    files = {}
    for kind in ('urdf', 'srdf'):
        doc = xacro.process_file(str(config / f'agx_arm.{kind}.xacro'),
                                 mappings=dict(arm_type='piper', effector_type='agx_gripper'))
        files[kind] = doc.documentElement.toxml()
    return files


def verify_path(result):
    check(result['joint_names'] == [f'joint{i}' for i in range(1, 7)] + ['gripper'], 'joint order')
    segments = result['segments']
    check([s['name'] for s in segments] == ['preopen', 'pregrasp', 'approach'], 'stage order')
    prev = [0.] * 6 + [.040]
    for index, s in enumerate(segments):
        path = s['path']
        check(len(path) >= 2 and path[0] == prev and path[0] != path[-1], 'start or continuity')
        for q in path:
            check(len(q) == 7 and all(map(math.isfinite, q)), 'invalid joint values')
            check(max(abs(a-b) for a, b in zip(q[:6], prev[:6])) <= .008001 and
                  abs(q[6]-prev[6]) <= .001001, 'joint jump')
            if index == 0:
                check(q[6] >= prev[6] and q[:6] == prev[:6], 'unexpected preopen motion')
            else:
                check(abs(q[6] - .08) < 1e-9, 'unexpected gripper motion')
            prev = q
        if index:
            check(0 <= s['error_m'] <= .0005 and 0 <= s['error_rad'] <= .002, 'pose residual')
        print(s['name'], 'samples', len(path), 'end error mm',
              round(s['error_m'] * 1000, 5) if index else '-')
    check(0 <= segments[-1]['line_error_m'] <= .0005, 'approach line deviation')


def main():
    check([name for _, name in socket.if_nameindex()] == ['lo'] and
          os.getenv('ROS_LOCALHOST_ONLY') == '1' and os.getenv('ROS_DOMAIN_ID') == '96',
          'use bash tools/check_m0.bash for isolation')
    prefix = Path(get_package_prefix('mtc_pick_place'))
    check(prefix.resolve() == ROOT / 'install/mtc_pick_place', 'unexpected project prefix')
    binary = prefix / 'lib/mtc_pick_place/m0_plan'
    files = model()
    folder = Path.home() / 'work/results/mtc_pick_place'
    folder.mkdir(parents=True, exist_ok=True)
    case = Path(tempfile.mkdtemp(prefix='m0_', dir=folder))
    print('results', case, flush=True)
    hashes = {k: sha256(v.encode()).hexdigest() for k, v in files.items()}
    hashes['binary'] = sha256(binary.read_bytes()).hexdigest()
    (case / 'sha256.json').write_text(json.dumps(hashes, indent=2))
    for far, label in [(False, 'reachable'), (True, 'unreachable')]:
        with (case / f'{label}.log').open('w') as log:
            job = subprocess.run([str(binary)], input=json.dumps(dict(files, unreachable=far)),
                                 text=True, stdout=subprocess.PIPE, stderr=log, timeout=15)
        lines = [line.removeprefix('M0_RESULT ') for line in job.stdout.splitlines()
                 if line.startswith('M0_RESULT ')]
        check(len(lines) == 1, f'{label} exit {job.returncode}, see log')
        result = json.loads(lines[0])
        (case / f'{label}.json').write_text(json.dumps(result, indent=2))
        check(result['executable'] is False, 'execution flag')
        if far:
            check(job.returncode == 2 and result['status'] == 'no_solution' and
                  result.get('failed_stage') == 'pregrasp' and not result.get('segments'), result)
            print('unreachable rejected at pregrasp')
        else:
            check(job.returncode == 0 and result['status'] == 'planned', result.get('reason', 'failed'))
            verify_path(result)
    print('M0 PASS (geometry only)')


if __name__ == '__main__':
    main()
