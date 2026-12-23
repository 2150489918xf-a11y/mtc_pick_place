"""One independent solver pair per fixture. All outputs are review-only."""
from hashlib import sha256
import json
import os
from pathlib import Path
import subprocess
import sys
import time

import numpy as np
from ament_index_python.packages import get_package_prefix

from check_m0 import check
from direct_pose import to_generic as direct
from legacy_snapshot import snapshot_request, to_generic as legacy
from m4_common import model, TIMING
from m4_sim import verify_reference, placement_cycle
from m5_adapter import Review, isolated
from mtc_common import digest, with_ticket
from platform_planner import run, binary
from run_m2 import FIXTURES, old_request_from_generic, urdf_bounds, verify_result


def save(path, data):
    path.write_text(json.dumps(data, indent=2, allow_nan=False) + '\n', encoding='utf-8')


def metrics(plan):
    q = np.asarray(plan['path'])
    return dict(points=len(q), max_joint_step_rad=float(np.max(np.abs(np.diff(q[:, :6], axis=0)))),
                landing_error_m=plan['landing_error_m'], minimum_clearance_m=None,
                checked_states=plan['checked_states'])


def compare(case, name, request, files, solver, initial_hand):
    old_request = old_request_from_generic(request)
    if initial_hand is not None:
        old_request['hand'] = initial_hand  # independent start FK check required by check_scene
    bounds = urdf_bounds(files['urdf'])
    row = dict(request_sha256=request['ticket']['scene_sha256'], geometry_input_sha256=digest(old_request))
    save(case / (name + '.input.json'), old_request)
    start = time.monotonic()
    with (case / (name + '.p532.log')).open('w') as log:
        job = subprocess.run([solver], input=json.dumps(dict(old_request, urdf=files['urdf'], srdf=files['srdf'])),
                             text=True, stdout=subprocess.PIPE, stderr=log, timeout=30, check=True)
    old_wall = time.monotonic() - start
    lines = [line for line in job.stdout.splitlines() if line.startswith('GRASP_RESULT ')]
    check(len(lines) == 1, 'missing or repeated P5.3.2 result')
    old = json.loads(lines[0].split(' ', 1)[1])
    save(case / (name + '.p532.json'), old)
    check(old['executable'] is False, 'unexpected legacy permission')
    row['p532'] = dict(ok=old['ok'], phase=old['phase'], reason=old.get('reason'), wall_s=old_wall,
                       solver_s=old['seconds'])
    if old['ok']:
        placement_cycle.placement_segments(old_request, old, bounds)
        row['p532'].update(metrics(old))
    start = time.monotonic()
    with (case / (name + '.mtc.log')).open('w') as log:
        job, result = run(files, request, log, timeout=30)
    row['mtc'] = dict(ok=result.get('status') == 'planned', phase=result.get('failed_stage_business'),
                      reason=result.get('solver_error') or result.get('reason'), wall_s=time.monotonic()-start,
                      solver_s=result.get('planning_seconds'))
    row['review_sha256'] = digest(dict(request=request, result=result))
    save(case / (name + '.mtc.json'), dict(request=request, result=result))
    print(name, 'P532', old['phase'], old.get('reason', ''), 'MTC', result['status'], row['mtc']['reason'])
    check(result['executable'] is False, 'unexpected MTC permission')
    if row['mtc']['ok']:
        check(job.returncode == 0, 'incorrect success exit code')
        verify_result(request, result, bounds)
        review = Review(request, result, files)
        row['mtc'].update(metrics(result['legacy']))
        row['same_geometry_timing'] = review.comparison
    else:
        check(name == '0b38abb4' and job.returncode == 2 and result['status'] == 'no_solution'
              and not result.get('segments') and row['mtc']['phase'] == 'transfer'
              and row['mtc']['reason'] == 'cartesian_joint_jump', 'unexpected planning failure')
    return row


def main(case):
    isolated()
    lock = verify_reference()
    if 'FIELD_REV' in os.environ:
        check(os.environ['FIELD_REV'] == lock['reference_project']['commit'], 'field_revision_mismatch')
    solver = Path(os.environ['SOLVER'])
    source = Path(os.environ['SOLVER_SOURCE'])
    check(sha256(source.read_bytes()).hexdigest() == lock['comparison']['source_sha256'],
          'legacy_solver_source_changed')
    files = model()
    hashes = {k: sha256(files[k].encode()).hexdigest() for k in ('urdf', 'srdf')}
    check(hashes == lock['platform']['model_sha256'], 'model_lock_mismatch')
    prefix = Path(get_package_prefix('cobot_magic_mtc'))
    check(prefix == Path(os.environ['PLATFORM']) / 'install/cobot_magic_mtc', 'unexpected planner prefix')
    artifacts = [solver, binary(), binary().with_name('cobot_magic_mtc_retime'),
                 prefix / 'lib/libcobot_magic_mtc.so']
    report = dict(project=os.environ['PROJECT_REV'], platform=os.environ['PLATFORM_REV'],
                  reference=lock['reference_project']['commit'], model=hashes, executable=False,
                  binaries={str(p): sha256(p.read_bytes()).hexdigest() for p in artifacts},
                  timeout_s=30, seed=None, cases={})
    snapshot = os.environ.get('MODE') == '--snapshot'
    names = ('snapshot',) if snapshot else ('direct', '9ef495e0', '816e9209', '941680d2', '0b38abb4')
    for name in names:
        initial_hand = None
        if name == 'direct':
            generic = direct(json.loads((FIXTURES / 'direct_pose.json').read_text()))
        else:
            if snapshot:
                fixture = Path(os.environ['INPUT'])
            else:
                fixture, = (FIXTURES / 'legacy').glob(name + '*.json')
            raw = fixture.read_bytes()
            report.setdefault('input_files', {})[name] = sha256(raw).hexdigest()
            document = json.loads(raw)
            generic, _ = legacy(document)
            initial_hand = snapshot_request(document)['hand']
        ticket = generic.pop('ticket')
        generic['timing'] = TIMING
        generic['motion']['pregrasp_timeout_s'] = 2.0
        request = with_ticket(generic, ticket['plan_id'], ticket['revision'],
                              ticket['source_stamp_ns'], ticket['lock_stamp_ns'])
        report['cases'][name] = compare(case, name, request, files, solver, initial_hand)
        save(case / 'comparison.json', report)
    if snapshot:
        return
    check(all(report['cases'][name]['p532']['ok'] for name in ('9ef495e0', '816e9209', '941680d2')),
          'legacy baseline did not reproduce')
    jump = report['cases']['0b38abb4']['p532']
    check(jump['ok'] or (jump['phase'] == 'transfer' and jump['reason'] == 'cartesian_joint_jump'),
          'unexpected legacy failure')
    direct_result = report['cases']['direct']['p532']
    check(not direct_result['ok'] and direct_result['reason'] == 'scene_readback_failed',
          'unexpected result without wrist accessories')
    print('M5 COMPARISON PASS')


if __name__ == '__main__':
    main(Path(sys.argv[1]))
