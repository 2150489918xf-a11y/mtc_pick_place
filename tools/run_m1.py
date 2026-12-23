"""Isolated MTC regression: two complete plans and one blocked transfer."""
from hashlib import sha256
import json
import math
import os
from pathlib import Path
import socket
import subprocess
import tempfile

from ament_index_python.packages import get_package_prefix
from check_m0 import ROOT, check, model


STAGES = ['preopen', 'pregrasp', 'approach', 'close', 'lift', 'transfer', 'lower', 'release', 'retreat']
A = (.400, -.120, .105)
B = (.400, -.220, .105)


def verify(result):
    segments = result['segments']
    check([s['name'] for s in segments] == STAGES, 'motion order')
    check(result['joint_names'] == [f'joint{n}' for n in range(1, 7)] + ['gripper'], 'joint order')
    events = result['scene_events']
    check([(e['name'], e['attached']) for e in events] == [('attach', True), ('detach', False)], 'events')
    for event, index, target in zip(events, (3, 6), (A, B)):
        check(event['q'] == segments[index]['path'][-1] and
              math.dist(event['object'][:3], target) <= .0005, 'transition at wrong pose')
    last = [0.] * 6 + [.040]
    checked = 0
    for s in segments:
        name, path, objects = s['name'], s['path'], s['objects']
        check(len(path) == len(objects) >= 2 and path[0] == last and path[-1] != last, name)
        check(s['attached'] == (name in ('lift', 'transfer', 'lower')), 'attachment ' + name)
        jaw = name in ('preopen', 'close', 'release')
        for q, pose in zip(path, objects):
            check(len(q) == len(pose) == 7 and all(map(math.isfinite, q + pose)), 'invalid sample')
            check(max(abs(a-b) for a, b in zip(q[:6], last[:6])) <= .008001 and
                  abs(q[6]-last[6]) <= .001001, 'joint jump ' + name)
            if jaw:
                direction = -1 if name == 'close' else 1
                check(q[:6] == last[:6] and direction * (q[6]-last[6]) >= 0., 'jaw ' + name)
            else:
                check(abs(q[6]-last[6]) < 1e-9, 'gripper drift ' + name)
            if name == 'transfer':
                check(abs(pose[2] - .165) <= .0005, 'transfer height')
            if not s['attached']:
                target = B if name in ('release', 'retreat') else A
                check(math.dist(pose[:3], target) <= .0005, 'world object moved ' + name)
            last = q
        checked += len(path) - 1
    check(result['checked_states'] >= checked and math.dist(result['placed'][:3], B) <= .0005
          and 0 <= result['landing_error_m'] <= .0005, 'landing')
    print(result['shape'], '9 stages, attach/detach, checked', result['checked_states'],
          'landing error mm', round(result['landing_error_m'] * 1000, 6))


def main():
    check([name for _, name in socket.if_nameindex()] == ['lo'] and
          os.getenv('ROS_LOCALHOST_ONLY') == '1' and os.getenv('ROS_DOMAIN_ID') == '96',
          'use bash tools/check_m1.bash')
    prefix = Path(get_package_prefix('mtc_pick_place'))
    check(prefix.resolve() == ROOT / 'install/mtc_pick_place', 'unexpected project prefix')
    binary = prefix / 'lib/mtc_pick_place/m1_plan'
    files = model()
    folder = Path.home() / 'work/results/mtc_pick_place'
    folder.mkdir(parents=True, exist_ok=True)
    case = Path(tempfile.mkdtemp(prefix='m1_', dir=folder))
    print('results', case, flush=True)
    hashes = {k: sha256(v.encode()).hexdigest() for k, v in files.items()}
    hashes['binary'] = sha256(binary.read_bytes()).hexdigest()
    (case / 'sha256.json').write_text(json.dumps(hashes, indent=2))
    for shape, blocked in [('cylinder', False), ('box', False), ('cylinder', True)]:
        label = 'blocked' if blocked else shape
        with (case / f'{label}.log').open('w') as log:
            job = subprocess.run([str(binary)], input=json.dumps(dict(files, shape=shape, blocked=blocked)),
                                 text=True, stdout=subprocess.PIPE, stderr=log, timeout=15)
        lines = [line.removeprefix('M1_RESULT ') for line in job.stdout.splitlines()
                 if line.startswith('M1_RESULT ')]
        check(len(lines) == 1, f'{label} exit {job.returncode}, see log')
        row = json.loads(lines[0])
        (case / f'{label}.json').write_text(json.dumps(row, indent=2))
        check(row['executable'] is False and row.get('shape') == shape and row.get('blocked') is blocked,
              row.get('reason', 'invalid case'))
        if blocked:
            check(job.returncode == 2 and row['status'] == 'no_solution' and not row.get('segments')
                  and row.get('failed_stage') == 'transfer', 'expected blocked transfer')
            print('obstacle rejected at transfer')
        else:
            check(job.returncode == 0 and row['status'] == 'planned', row.get('reason', 'failed'))
            verify(row)
    print('M1 PASS (geometry only)')


if __name__ == '__main__':
    main()
