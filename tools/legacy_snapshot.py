"""Convert one P5.3.2 snapshot into the canonical M2 pick-place request.

Only geometry, start, goals, placement and calibration transforms are read.
The old trajectory, execution record, motion decision and old result are not
forwarded to the planner.
"""
from copy import deepcopy

from mtc_common import rigid, with_ticket

MOTION = {
    'support_clearance_m': 0.003,
    'cartesian_step_m': 0.003,
    'max_joint_jump_rad': 0.15,
    'pregrasp_timeout_s': 3.0,
    'max_solutions': 1,
}


def snapshot_request(document):
    if isinstance(document, dict) and isinstance(document.get('request'), dict):
        return document['request']
    if isinstance(document, dict):
        return document
    raise ValueError('invalid_legacy_snapshot')


def snapshot_meta(document):
    status = document.get('status', {}) if isinstance(document, dict) else {}
    if not isinstance(status, dict):
        status = {}
    request = snapshot_request(document)
    return {
        'plan_id': document.get('plan_id') or status.get('plan_id') or request.get('revision', ''),
        'state': status.get('state', ''),
        'decision': status.get('decision', ''),
        'reason': status.get('reason', ''),
    }


def _box(item, name):
    if not isinstance(item, dict) or 'id' not in item or 'size' not in item or 'pose' not in item:
        raise ValueError('invalid_legacy_' + name)
    size = [float(v) for v in item['size']]
    if len(size) != 3 or min(size) <= 0.0:
        raise ValueError('invalid_legacy_' + name)
    return {'id': str(item['id']), 'size': size, 'pose': rigid(item['pose'], name + '_pose')}


def to_generic(document, *, pick_only=False):
    """Return (canonical_request, metadata). The ticket carries staleness keys."""
    request = deepcopy(snapshot_request(document))
    meta = snapshot_meta(document)
    if pick_only and ('placement' in request or 'task' in request):
        raise ValueError('unexpected_placement')
    if not pick_only and request.get('task', 'pick_place') != 'pick_place':
        raise ValueError('not_a_pick_place_snapshot')
    for key in ('start', 'goals', 'boxes', 'target', 'preopen', 'tcp'):
        if key not in request:
            raise ValueError('missing_legacy_' + key)
    start = [float(v) for v in request['start']]
    if len(start) != 7:
        raise ValueError('invalid_legacy_start')
    target = request['target']
    width = float(target['width'])
    height = float(target['height'])
    shape = target.get('kind', 'cylinder')
    if shape == 'cylinder':
        generic_target = {
            'id': 'target', 'shape': 'cylinder', 'diameter': width, 'height': height,
            'pose': rigid(target['pose'], 'target_pose'),
        }
    elif shape == 'box':
        size = [float(v) for v in target['size']]
        if len(size) != 3 or abs(size[1] - width) > 1e-9 or abs(size[2] - height) > 1e-9:
            raise ValueError('invalid_legacy_box_target')
        generic_target = {
            'id': 'target', 'shape': 'box', 'size': size,
            'pose': rigid(target['pose'], 'target_pose'),
        }
    else:
        raise ValueError('unsupported_legacy_target_shape')

    goals = request['goals']
    if not isinstance(goals, list) or len(goals) != 3:
        raise ValueError('invalid_legacy_goals')
    generic_goals = {
        'pregrasp': rigid(goals[0], 'pregrasp_pose'),
        'grasp': rigid(goals[1], 'grasp_pose'),
        'lift': rigid(goals[2], 'lift_pose'),
    }
    if not pick_only:
        if 'placement' not in request:
            raise ValueError('missing_legacy_placement')
        placement = request['placement']
        generic_placement = {'object': rigid(placement['object'], 'placement_object')}
        if 'hand' in placement:
            generic_placement['hand'] = rigid(placement['hand'], 'placement_hand')

    boxes = request['boxes']
    tables = [item for item in boxes if item.get('id') == 'table']
    if len(tables) != 1:
        raise ValueError('expected_legacy_table')
    support = _box(tables[0], 'support')
    obstacles = []
    wrist = []
    for item in boxes:
        if item.get('id') == 'table':
            continue
        converted = _box(item, 'scene_box')
        if converted['id'] in ('camera', 'bracket'):
            wrist.append(converted)
        else:
            obstacles.append(converted)

    generic = {
        'schema': 'cobot_magic_mtc/1',
        'template': 'pick_bottle' if pick_only else 'pick_place',
        'request_id': meta['plan_id'],
        'start': start,
        'preopen': float(request['preopen']),
        'grasp_width': width,
        'target': generic_target,
        'goals': generic_goals,
        'scene': {'support': support, 'obstacles': obstacles, 'wrist': wrist},
        'tcp': rigid(request['tcp'], 'tcp'),
        'motion': dict(MOTION),
    }
    if not pick_only:
        generic['placement'] = generic_placement
    generic = with_ticket(
        generic, meta['plan_id'], revision=str(request.get('revision', '')),
        source_stamp_ns=int(request.get('source_stamp_ns', 0)),
        lock_stamp_ns=int(request.get('lock_stamp_ns', 0)))
    return generic, meta
