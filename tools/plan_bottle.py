"""One locked observation in, one review-only plan out. No ROS clients."""
from hashlib import sha256
import json
import os
from pathlib import Path
import sys
import time

from ament_index_python.packages import get_package_prefix
import numpy as np
import yaml

from check_m0 import check, ROOT
from legacy_snapshot import to_generic
from m4_common import model, TIMING
from m5_isolation import isolated
from mtc_common import digest, verify_timed, with_ticket
from platform_planner import run
from run_m2 import urdf_bounds, verify_result, STAGES, NAMES, rotation_angle, quat_matrix


def held_view(request, result):
    segments = result['segments']
    event, = result['scene_events']
    check([s['name'] for s in segments] == list(STAGES[:5]) and result['joint_names'] == NAMES
          and result['final_attached'] is True and event['name'] == 'attach'
          and event['attached'] is True and event['q'] == segments[3]['path'][-1],
          'invalid_bottle_transitions')
    path, hands, offsets = [], [], {'start': 0}
    for seg in segments:
        name = seg['name']
        check(len(seg['path']) == len(seg['hands']) >= 2 and seg['attached'] is (name == 'lift'),
              'invalid_segment_' + name)
        if not path:
            path.append(seg['path'][0])
            hands.append(seg['hands'][0])
        check(path[-1] == seg['path'][0], 'discontinuous_' + name)
        if name == 'lift':
            offsets['attach'] = len(path)
            path.append(path[-1])
            hands.append(hands[-1])
        offsets[name] = len(path)
        path.extend(seg['path'][1:])
        hands.extend(seg['hands'][1:])
    # Apply each checked link6 quaternion (xyzw) to the calibrated TCP offset.
    pose = np.asarray(hands, dtype=float)
    quat = pose[:, 3:]
    check(np.allclose(np.linalg.norm(quat, axis=1), 1., atol=1e-9, rtol=0.), 'invalid_rotation')
    v = np.asarray(request['tcp'])[:3, 3]
    xyz = quat[:, :3]
    tcp = pose[:, :3] + v + 2 * np.cross(xyz, np.cross(xyz, v) + quat[:, 3:] * v)
    return dict(ok=True, phase='complete', executable=False, path=path, offsets=offsets,
                tcp_path=tcp.tolist(), checked_states=result['checked_states'],
                scene_readback=dict(lift_target_attached=event['attached']))


def check_capture(job, first):
    # Preserve the field solver's 5 mm and 25 mrad start FK vs exposure TF check.
    hand = np.asarray(job['hand'], dtype=float)
    check(hand.shape == (4, 4) and np.isfinite(hand).all()
          and np.linalg.norm(hand[:3, 3] - first[:3]) < .005
          and rotation_angle(hand[:3, :3], quat_matrix(first[3:])) < .025,
          'start_fk_differs_from_capture_tf')


def field_timing(scope, rates):
    count = {'pregrasp': 2, 'approach': 3, 'grasp': 4, 'lift': 5, 'pick_place': 9}[scope]
    check(isinstance(rates, dict) and set(rates) <= set(STAGES[:count]), 'wrong_speed_scope')
    overrides = dict(TIMING['overrides']) if scope == 'pick_place' else {}
    for name, percent in rates.items():
        check(type(percent) is int and 10 <= percent <= 100, 'invalid_stage_percent')
        if percent < 100:
            base = dict(TIMING['defaults'], **overrides.get(name, {}))
            ratio = percent / 100.
            overrides[name] = dict(velocity_scale=base['velocity_scale']*ratio,
                                   acceleration_scale=base['acceleration_scale']*ratio**2)
    return dict(defaults=TIMING['defaults'], overrides=overrides)


def plan(envelope):
    isolated()
    lock = yaml.safe_load((ROOT / 'dependencies/platform.lock.yaml').read_text())
    check(os.environ['PLATFORM_REV'] == lock['platform']['commit'], 'wrong_mtc_platform')
    job, uid = envelope['request'], envelope['plan_id']
    scope = job['execution_scope']
    check(scope in ('pregrasp', 'approach', 'grasp', 'lift', 'pick_place')
          and job['target'].get('kind', 'cylinder') == 'cylinder' and job['target']['width'] == .055
          and job['config_sha256'] == lock['field_bottle']['files_sha256']['planning_scene.yaml']
          and job['source_stamp_ns'] > 0 and job['lock_stamp_ns'] > 0 and uid, 'invalid_bottle_lock')
    pick = scope != 'pick_place'
    req, _ = to_generic(envelope, pick_only=pick)
    req['timing'] = field_timing(scope, job.get('stage_percent', {}))
    req = with_ticket(req, uid, digest(job), job['source_stamp_ns'], job['lock_stamp_ns'])
    files = model()
    for key, expected in lock['platform']['model_sha256'].items():
        check(sha256(files[key].encode()).hexdigest() == expected, 'wrong_model_' + key)
    binary = None
    if pick:
        binary = Path(get_package_prefix('mtc_pick_place')) / 'lib/mtc_pick_place/pick_bottle'
    start = time.monotonic()
    proc, result = run(files, req, sys.stderr, executable=binary)
    check(proc.returncode == 0 and result['status'] == 'planned' and result['executable'] is False,
          result.get('reason', 'mtc_plan_failed'))
    verify_timed(req, result)
    check_capture(job, result['segments'][0]['hands'][0])
    if pick:
        view = held_view(req, result)
    else:
        verify_result(req, result, urdf_bounds(files['urdf']))
        view = result['legacy']
    view.update(transfer='MTC', seconds=time.monotonic()-start, mtc_ticket=req['ticket'],
                mtc_template=req['template'], mtc_timing=req['timing'], geometry_version=result['geometry_version'],
                timing_version=result['timing_version'], project_rev=os.environ['PROJECT_REV'])
    return view


if __name__ == '__main__':
    try:
        print(json.dumps(plan(json.load(sys.stdin)), allow_nan=False))
    except Exception as exc:
        print(json.dumps(dict(ok=False, phase='MTC', reason=str(exc)[:250], executable=False)))
