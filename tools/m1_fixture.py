"""Build the M1 canonical request with the direct-pose adapter."""
import math

from direct_pose import to_generic


def _rotation_z(angle):
    c, s = math.cos(angle), math.sin(angle)
    return [[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]]


def _matrix(translation, rotation):
    return [rotation[0] + [float(translation[0])],
            rotation[1] + [float(translation[1])],
            rotation[2] + [float(translation[2])],
            [0.0, 0.0, 0.0, 1.0]]


def _grasp_orientation():
    w, x, y, z = 0.49892946161930185, 0.056640771400300466, 0.8641711769176167, -0.03270156461507154
    norm = math.sqrt(w * w + x * x + y * y + z * z)
    w, x, y, z = w / norm, x / norm, y / norm, z / norm
    return [
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ]


def request(shape, blocked):
    if shape not in ('cylinder', 'box'):
        raise ValueError('unsupported_shape')
    a, b = (0.400, -0.120, 0.105), (0.400, -0.220, 0.105)
    identity = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
    object_rotation = _rotation_z(-math.pi / 24) if shape == 'box' else identity
    object_spec = {'id': 'target', 'shape': shape, 'pose': _matrix(a, object_rotation)}
    if shape == 'cylinder':
        object_spec.update(diameter=0.055, height=0.210)
    else:
        object_spec['size'] = [0.065, 0.055, 0.210]
    scene = {
        'support': {'size': [0.54, 0.80, 0.04], 'pose': _matrix((0.45, 0.0, -0.02), identity)},
        'obstacles': [], 'wrist': [],
    }
    if blocked:
        center = [a[i] + 0.65 * (b[i] - a[i]) for i in range(3)]
        center[2] = 0.036
        scene['obstacles'] = [{
            'id': 'barrier', 'size': [0.012, 0.006, 0.072],
            'pose': _matrix(center, identity),
        }]
    spec = {
        'request_id': 'm1_' + shape + ('_blocked' if blocked else ''),
        'revision': 'm1',
        'object': object_spec,
        'grasp': {'tcp_pose': _matrix(a, _grasp_orientation())},
        'tcp': _matrix((0.0, 0.0, 0.1425), identity),
        'approach_distance': 0.080,
        'lift_distance': 0.060,
        'preopen': 0.080,
        'grasp_width': 0.055,
        'start': [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.040],
        'placement': {'object': _matrix(b, object_rotation)},
        'scene': scene,
        'maintain_orientation': True,
    }
    return to_generic(spec)
