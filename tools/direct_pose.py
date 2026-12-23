"""Build one canonical MTC request from explicit object and grasp poses.

No detector, snapshot or old project is required. The caller supplies the
grasp pose; computing a grasp strategy remains a task-level decision.
"""
from mtc_common import rigid, rigid_compose, rigid_inverse, translate, translate_along, with_ticket

MOTION = {
    'support_clearance_m': 0.003,
    'cartesian_step_m': 0.003,
    'max_joint_jump_rad': 0.15,
    'pregrasp_timeout_s': 3.0,
    'max_solutions': 1,
}
IDENTITY = [[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]]


def to_generic(spec):
    if spec.get('maintain_orientation', True) is not True:
        raise ValueError('this_template_requires_maintain_orientation')
    request_id = str(spec.get('request_id', 'direct'))
    source = spec['object']
    shape = source['shape']
    target = {'id': source.get('id', 'target'), 'shape': shape,
              'pose': rigid(source['pose'], 'object_pose')}
    if shape == 'cylinder':
        target['diameter'] = float(source['diameter'])
        target['height'] = float(source['height'])
        width = float(spec.get('grasp_width', target['diameter']))
    elif shape == 'box':
        target['size'] = [float(v) for v in source['size']]
        if len(target['size']) != 3:
            raise ValueError('invalid_object_size')
        target['height'] = target['size'][2]
        width = float(spec.get('grasp_width', target['size'][1]))
    else:
        raise ValueError('unsupported_shape')
    preopen = float(spec.get('preopen', max(0.080, width)))
    tcp = rigid(spec['tcp'], 'tcp') if 'tcp' in spec else IDENTITY
    grasp_spec = spec['grasp']
    if 'link6_pose' in grasp_spec:
        grasp = rigid(grasp_spec['link6_pose'], 'grasp_pose')
    elif 'tcp_pose' in grasp_spec:
        if 'tcp' not in spec:
            raise ValueError('tcp_transform_required_for_tcp_pose')
        grasp = rigid_compose(rigid(grasp_spec['tcp_pose'], 'grasp_pose'), rigid_inverse(tcp))
    else:
        raise ValueError('grasp_pose_required')
    approach = float(spec['approach_distance'])
    lift = float(spec['lift_distance'])
    if approach <= 0.0 or lift <= 0.0:
        raise ValueError('invalid_motion_distance')
    pregrasp = translate_along(grasp, 2, -approach)
    lift_pose = translate(grasp, [0.0, 0.0, lift])
    placement = {'object': rigid(spec['placement']['object'], 'placement_object')}
    if 'hand' in spec['placement']:
        placement['hand'] = rigid(spec['placement']['hand'], 'placement_hand')
    scene = spec['scene']
    support = {
        'id': 'table',
        'size': [float(v) for v in scene['support']['size']],
        'pose': rigid(scene['support']['pose'], 'support_pose'),
    }
    obstacles = [
        {'id': str(box['id']), 'size': [float(v) for v in box['size']], 'pose': rigid(box['pose'], 'obstacle_pose')}
        for box in scene.get('obstacles', [])
    ]
    wrist = [
        {'id': str(box['id']), 'size': [float(v) for v in box['size']], 'pose': rigid(box['pose'], 'wrist_pose')}
        for box in scene.get('wrist', [])
    ]
    motion = dict(MOTION)
    motion.update(spec.get('motion', {}))
    generic = {
        'schema': 'cobot_magic_mtc/1',
        'template': 'pick_place',
        'request_id': request_id,
        'start': [float(v) for v in spec['start']],
        'preopen': preopen,
        'grasp_width': width,
        'target': target,
        'goals': {
            'pregrasp': pregrasp,
            'grasp': grasp,
            'lift': lift_pose,
        },
        'placement': placement,
        'scene': {'support': support, 'obstacles': obstacles, 'wrist': wrist},
        'motion': motion,
    }
    if 'tcp' in spec:
        generic['tcp'] = tcp
    generic = with_ticket(
        generic, request_id, revision=str(spec.get('revision', '')),
        source_stamp_ns=int(spec.get('source_stamp_ns', 0)),
        lock_stamp_ns=int(spec.get('lock_stamp_ns', 0)))
    return generic
