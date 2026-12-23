"""M2 check: direct-pose and legacy adapters plan one nine-stage template,
successful plans pass the old geometry contract, failures carry a stage, and
late tickets are rejected. Geometry only; no execution permission.
"""
from copy import deepcopy
from hashlib import sha256
import json
import math
import os
from pathlib import Path
import socket
import sys
import tempfile
import xml.etree.ElementTree as ET

import numpy as np
from ament_index_python.packages import get_package_prefix

from check_m0 import ROOT, check, model
from direct_pose import to_generic as direct_to_generic
from legacy_snapshot import to_generic as legacy_to_generic
from mtc_common import rigid, rigid_compose, rigid_inverse, with_ticket
from plan_gate import PlanGate, StalePlan
from platform_planner import binary as platform_binary, run as run_plan

STAGES = ('preopen', 'pregrasp', 'approach', 'close', 'lift', 'transfer', 'lower', 'release', 'retreat')
ORDER = ('start', 'preopen', 'pregrasp', 'approach', 'close', 'attach', 'lift', 'transfer', 'lower',
         'detach', 'release', 'retreat')
NAMES = [f'joint{i}' for i in range(1, 7)] + ['gripper']
POSITION = 0.0005
ANGLE = 0.002
IDENTITY = [[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]]
FIXTURES = ROOT / 'src/mtc_pick_place/tests/fixtures'


def quat_matrix(values):
    x, y, z, w = values
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def rotation_angle(first, second):
    delta = np.asarray(first).T @ np.asarray(second)
    value = max(-1.0, min(1.0, (np.trace(delta) - 1.0) / 2.0))
    return math.acos(value)


def urdf_bounds(urdf):
    root = ET.fromstring(urdf)
    limits = {}
    for joint in root.findall('joint'):
        limit = joint.find('limit')
        if limit is not None:
            limits[joint.get('name')] = (float(limit.get('lower')), float(limit.get('upper')))
    check(all(name in limits for name in NAMES), 'joint limits missing from URDF')
    return np.array([limits[name] for name in NAMES])


def old_request_from_generic(generic):
    target = generic['target']
    width = float(generic['grasp_width'])
    height = float(target['height'])
    old_target = {'width': width, 'height': height, 'pose': target['pose']}
    if target.get('shape') == 'box':
        old_target.update(kind='box', size=target['size'])
    else:
        old_target['kind'] = 'cylinder'
    boxes = [dict(generic['scene']['support'])]
    boxes += deepcopy(generic['scene'].get('obstacles', []))
    boxes += deepcopy(generic['scene'].get('wrist', []))
    hand_object = rigid_compose(rigid_inverse(generic['goals']['grasp']), target['pose'])
    hand = rigid_compose(generic['placement']['object'], rigid_inverse(hand_object))
    ticket = generic.get('ticket', {})
    return {
        'task': 'pick_place',
        'revision': ticket.get('revision') or generic.get('request_id') or 'direct',
        'start': generic['start'],
        'goals': [generic['goals'][key] for key in ('pregrasp', 'grasp', 'lift')],
        'target': old_target,
        'preopen': generic['preopen'],
        'boxes': boxes,
        'placement': {'object': generic['placement']['object'], 'hand': hand},
        'tcp': generic.get('tcp', IDENTITY),
        'source_stamp_ns': ticket.get('source_stamp_ns', 0),
        'lock_stamp_ns': ticket.get('lock_stamp_ns', 0),
    }


def split_segments(request, result, bounds, order):
    check(result.get('ok') is True and result.get('phase') == 'complete'
          and result.get('executable') is False, 'complete_rehearsal_required')
    readback = result['scene_readback']
    check(readback.get('returned_to_world') is True and readback.get('lift_target_attached') is True,
          'missing_payload_transition')
    q = np.asarray(result['path'], dtype=float)
    check(q.ndim == 2 and q.shape[1] == 7 and len(q) >= len(order) and np.isfinite(q).all(), 'bad_path')
    check(np.all((q >= bounds[:, 0]) & (q <= bounds[:, 1])), 'path_out_of_bounds')
    check(np.allclose(q[0], request['start'], atol=1e-9, rtol=0.), 'start_mismatch')
    idx = result['offsets']
    check(set(idx) == set(order) and all(type(v) is int for v in idx.values()) and idx['start'] == 0
          and idx['preopen'] == 1 and idx['retreat'] < len(q)
          and all(idx[a] < idx[b] for a, b in zip(order, order[1:])), 'invalid_offsets')
    check(np.all(abs(np.diff(q, axis=0)) <= np.array([.008001] * 6 + [.001001])), 'path_jump')
    width, opened = request['target']['width'], request['preopen']
    check(0 < width < opened, 'invalid_width')
    steps = []
    for i, name in enumerate(order[1:], 1):
        stop = idx[order[i + 1]] if i + 1 < len(order) else len(q)
        segment = q[idx[name] - 1:stop]
        if name in ('attach', 'detach'):
            check(len(segment) == 2 and np.array_equal(*segment), 'payload_transition_moved')
            continue
        expected = width if name in ('close', 'lift', 'transfer', 'lower') else opened
        check(abs(segment[-1, 6] - expected) < 1e-9, 'opening_mismatch')
        steps.append((name, segment))
    return steps


def placement_segments(request, result, bounds):
    check(request.get('task') == 'pick_place' and 'rehearsal_return' not in request
          and isinstance(request.get('revision'), str) and request['revision'], 'placement_required')
    segments = split_segments(request, result, bounds, ORDER)
    a = np.asarray(request['target']['pose'], dtype=float)
    b = np.asarray(request['placement']['object'], dtype=float)
    shift = b[:3, 3] - a[:3, 3]
    hand = np.asarray(request['goals'][1], dtype=float).copy()
    hand[:3, 3] += shift
    check(np.linalg.norm(shift) > 1e-6 and abs(a[:3, 2] @ shift) < 1e-7
          and np.allclose(a[:3, :3], b[:3, :3], atol=1e-7, rtol=0.)
          and np.allclose(hand, np.asarray(request['placement']['hand'], dtype=float), atol=1e-7, rtol=0.),
          'invalid_destination')
    frames, idx = result['frames'], result['offsets']
    n = len(result['path'])
    check(len(frames) == n and result['checked_states'] >= n
          and all(f['attached'] is (idx['attach'] <= i < idx['detach']) for i, f in enumerate(frames)),
          'invalid_attachment')
    poses = np.asarray([f['object'] for f in frames], dtype=float)
    placed = np.asarray(result['scene_readback']['placed_object'], dtype=float)
    check(poses.shape == (n, 7) and placed.shape == (7,), 'object_path')
    rotations = np.vstack((poses[:, 3:], placed[3:]))
    check(np.allclose(np.linalg.norm(rotations, axis=1), 1., atol=1e-6, rtol=0.)
          and max(rotation_angle(a[:3, :3], quat_matrix(q)) for q in rotations) <= ANGLE, 'object_rotation')
    lift = poses[idx['transfer'] - 1, :3] - a[:3, 3]
    check(a[:3, 2] @ lift > POSITION
          and np.linalg.norm(poses[idx['lower'] - 1, :3] - b[:3, 3] - lift) <= POSITION
          and np.max(np.linalg.norm(poses[:idx['lift'], :3] - a[:3, 3], axis=1)) <= POSITION
          and np.max(np.linalg.norm(poses[idx['detach'] - 1:, :3] - b[:3, 3], axis=1)) <= POSITION
          and np.linalg.norm(placed[:3] - b[:3, 3]) <= POSITION
          and 0 <= result['landing_error_m'] <= POSITION, 'destination_mismatch')
    return segments, poses


def verify_result(generic, result, bounds):
    check(result.get('status') == 'planned' and result.get('executable') is False,
          result.get('reason', 'not planned'))
    check(result.get('ticket') == generic.get('ticket'), 'ticket not echoed')
    segments = result['segments']
    check([s['name'] for s in segments] == list(STAGES), 'modern motion order')
    check(result.get('joint_names') == NAMES, 'modern joint names')
    events = result.get('scene_events', [])
    check([(e['name'], e['attached']) for e in events] == [('attach', True), ('detach', False)],
          'modern scene events')
    for segment in segments:
        check(len(segment['path']) == len(segment['objects']) == len(segment['hands']) >= 2
              and all(len(q) == 7 for q in segment['path'])
              and all(len(p) == 7 for p in segment['objects'] + segment['hands']), 'modern preview data')
    request = old_request_from_generic(generic)
    legacy = result['legacy']
    points = len(legacy['path'])
    idx = legacy['offsets']
    frames = legacy['frames']
    readback = legacy['scene_readback']
    check(legacy.get('executable') is False and legacy.get('ok') is True and legacy.get('phase') == 'complete'
          and set(idx) == set(ORDER) and idx['start'] == 0
          and all(idx[a] < idx[b] for a, b in zip(ORDER, ORDER[1:])) and idx['retreat'] < points
          and len(frames) == points and len(legacy['tcp_path']) == points
          and readback.get('returned_to_world') is True and readback.get('lift_target_attached') is True
          and all(f['attached'] is (idx['attach'] <= i < idx['detach']) for i, f in enumerate(frames)),
          'legacy_plan_view')
    steps, poses = placement_segments(request, legacy, bounds)
    check(len(steps) == 9 and len(poses) == points, 'legacy geometry stage count')
    return points


def run_case(name, generic, binary, files, folder, bounds, expect_planned=True, allow_failure=None):
    (folder / f'{name}.request.json').write_text(json.dumps(generic, indent=2) + '\n', encoding='utf-8')
    with (folder / f'{name}.log').open('w') as log:
        job, result = run_plan(files, generic, log, timeout=30)
    check(result.get('ticket') == generic.get('ticket'), f'{name}: ticket not echoed')
    (folder / f'{name}.result.json').write_text(json.dumps(result, indent=2) + '\n', encoding='utf-8')
    failed = result.get('status') == 'no_solution' and not result.get('segments')
    if expect_planned and result.get('status') == 'planned' and job.returncode == 0:
        points = verify_result(generic, result, bounds)
        print(name, 'planned', len(result['segments']), 'stages, legacy points', points, flush=True)
    elif expect_planned and allow_failure is not None and failed and job.returncode == 2:
        check(result.get('failed_stage_business') == allow_failure['stage'],
              f'{name}: expected failure at {allow_failure["stage"]}')
        if 'solver_error' in allow_failure:
            check(result.get('solver_error') == allow_failure['solver_error'],
                  f'{name}: unexpected solver error {result.get("solver_error")}')
        print(name, 'failed at', result.get('failed_stage_business'), 'reason',
              result.get('solver_error') or result.get('reason', '')[:50], flush=True)
    elif not expect_planned:
        check(job.returncode == 2 and failed, f'{name}: expected no_solution')
        if allow_failure and 'stage' in allow_failure:
            check(result.get('failed_stage_business') == allow_failure['stage'],
                  f'{name}: expected failure at {allow_failure["stage"]}')
        if allow_failure and 'solver_error' in allow_failure:
            check(result.get('solver_error') == allow_failure['solver_error'],
                  f'{name}: unexpected solver error {result.get("solver_error")}')
        print(name, 'failed at', result.get('failed_stage_business') or result.get('failed_stage'),
              'reason', result.get('solver_error') or result.get('reason', '')[:50], flush=True)
    else:
        check(False, f'{name}: {result.get("reason", "failed")}')
    combined = {'request': generic, 'result': result}
    (folder / f'preview_{name}.json').write_text(json.dumps(combined) + '\n', encoding='utf-8')
    return result


def stale_gate_check(generic):
    gate = PlanGate()
    ticket = generic['ticket']
    gate.issue(ticket)
    edited = deepcopy(generic)
    edited['placement']['object'][1][3] += 0.01
    edited = with_ticket(edited, ticket['plan_id'], revision=ticket['revision'],
                         source_stamp_ns=ticket['source_stamp_ns'], lock_stamp_ns=ticket['lock_stamp_ns'])
    new_ticket = edited['ticket']
    check(new_ticket['scene_sha256'] != ticket['scene_sha256'], 'B edit did not change the scene digest')
    gate.replace(new_ticket)
    def rejected(received, result):
        try:
            gate.accept(received, result)
        except StalePlan:
            return
        raise RuntimeError('stale or untagged result accepted')

    rejected(ticket, {'ticket': ticket})
    rejected(new_ticket, {'ticket': ticket})
    gate.revoke('unlock')
    rejected(new_ticket, {'ticket': new_ticket})
    try:
        gate.issue(new_ticket)
        raise RuntimeError('revoked ticket was reissued')
    except ValueError as exc:
        check(str(exc) == 'ticket_reused', 'unexpected ticket error')

    def issue_same_scene():
        current = with_ticket(edited, ticket['plan_id'], revision=ticket['revision'],
                              source_stamp_ns=ticket['source_stamp_ns'], lock_stamp_ns=ticket['lock_stamp_ns'])
        gate.issue(current['ticket'])
        return current['ticket']

    cancelled = issue_same_scene()
    gate.revoke('cancelled')
    rejected(cancelled, {'ticket': cancelled})
    retry = issue_same_scene()
    check(retry['scene_sha256'] == cancelled['scene_sha256'] and
          retry['attempt_id'] != cancelled['attempt_id'], 'same scene retry reused ticket')
    rejected(cancelled, {'ticket': cancelled})
    rejected(retry, {'ticket': cancelled})
    for result in ({}, {'ticket': None}, None):
        rejected(retry, result)
    check(gate.accept(retry, {'ticket': retry})['ticket'] == retry, 'current result rejected')
    print('stale results dropped for B edit, unlock, cancel/retry and missing or mismatched ticket', flush=True)


def main():
    check([name for _, name in socket.if_nameindex()] == ['lo']
          and os.getenv('ROS_LOCALHOST_ONLY') == '1' and os.getenv('ROS_DOMAIN_ID') == '96',
          'use bash tools/check_m2.bash')
    prefix = Path(get_package_prefix('mtc_pick_place'))
    check(prefix.resolve() == ROOT / 'install/mtc_pick_place', 'unexpected project prefix')
    binary = platform_binary()
    folder = Path.home() / 'work/results/mtc_pick_place'
    folder.mkdir(parents=True, exist_ok=True)
    case = Path(sys.argv[1]) if len(sys.argv) > 1 else Path(tempfile.mkdtemp(prefix='m2_', dir=folder))
    case.mkdir(parents=True, exist_ok=True)
    print('results', case, flush=True)
    files = model()
    bounds = urdf_bounds(files['urdf'])
    hashes = {key: sha256(value.encode()).hexdigest() for key, value in files.items()}
    hashes['binary'] = sha256(binary.read_bytes()).hexdigest()
    (case / 'sha256.json').write_text(json.dumps(hashes, indent=2))

    direct_spec = json.loads((FIXTURES / 'direct_pose.json').read_text(encoding='utf-8'))
    direct = direct_to_generic(direct_spec)
    result = run_case('direct', direct, binary, files, case, bounds)
    stale_gate_check(direct)

    blocked_spec = deepcopy(direct_spec)
    blocked_spec['request_id'] = 'direct_cylinder_blocked'
    start = np.asarray(direct_spec['object']['pose'], dtype=float)[:3, 3]
    end = np.asarray(direct_spec['placement']['object'], dtype=float)[:3, 3]
    barrier = start + 0.65 * (end - start)
    barrier[2] = 0.036
    blocked_spec['scene']['obstacles'] = [{
        'id': 'barrier', 'size': [0.012, 0.006, 0.072],
        'pose': [[1.0, 0.0, 0.0, float(barrier[0])], [0.0, 1.0, 0.0, float(barrier[1])],
                 [0.0, 0.0, 1.0, float(barrier[2])], [0.0, 0.0, 0.0, 1.0]],
    }]
    blocked = direct_to_generic(blocked_spec)
    failure = run_case('blocked', blocked, binary, files, case, bounds, expect_planned=False,
                       allow_failure={'stage': 'transfer', 'solver_error': 'collision'})
    check(failure.get('failed_stage_business') == 'transfer', 'blocked transfer was not localized')

    for ident in ('9ef495e0', '816e9209', '941680d2', '0b38abb4'):
        fixture = next((FIXTURES / 'legacy').glob(ident + '*.json'))
        document = json.loads(fixture.read_text(encoding='utf-8'))
        generic, meta = legacy_to_generic(document)
        options = {}
        if ident == '0b38abb4':
            options['allow_failure'] = {'stage': 'transfer', 'solver_error': 'cartesian_joint_jump'}
        result = run_case('legacy_' + ident, generic, binary, files, case, bounds, **options)
    print('M2 PASS (geometry, adapters and stale tickets)', flush=True)


if __name__ == '__main__':
    main()
