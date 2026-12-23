"""Small pure-Python helpers shared by the M2 request adapters."""
from copy import deepcopy
from hashlib import sha256
import json
from uuid import uuid4
from pathlib import Path


def load_json(path):
    return json.loads(Path(path).read_text(encoding='utf-8'))


def rigid(value, name='transform'):
    if (not isinstance(value, list) or len(value) != 4 or
            any(not isinstance(row, list) or len(row) != 4 for row in value)):
        raise ValueError('invalid_' + name)
    data = [[float(v) for v in row] for row in value]
    if data[3] != [0.0, 0.0, 0.0, 1.0]:
        raise ValueError('invalid_' + name)
    for row in data:
        if not all(v == v and abs(v) != float('inf') for v in row):
            raise ValueError('invalid_' + name)
    return data


def rigid_inverse(value):
    r = [[value[r][c] for c in range(3)] for r in range(3)]
    t = [value[0][3], value[1][3], value[2][3]]
    rotation = [[r[c][row] for c in range(3)] for row in range(3)]
    translation = [-sum(rotation[row][c] * t[c] for c in range(3)) for row in range(3)]
    return [rotation[0] + [translation[0]], rotation[1] + [translation[1]],
            rotation[2] + [translation[2]], [0.0, 0.0, 0.0, 1.0]]


def rigid_compose(left, right):
    rotation = [[sum(left[r][k] * right[k][c] for k in range(3)) for c in range(3)]
                for r in range(3)]
    translation = [sum(left[r][k] * right[k][3] for k in range(3)) + left[r][3]
                   for r in range(3)]
    return [rotation[0] + [translation[0]], rotation[1] + [translation[1]],
            rotation[2] + [translation[2]], [0.0, 0.0, 0.0, 1.0]]


def translate_along(value, axis, distance):
    column = [value[0][axis], value[1][axis], value[2][axis]]
    translation = [value[r][3] + column[r] * distance for r in range(3)]
    result = deepcopy(value)
    for row in range(3):
        result[row][3] = translation[row]
    return result


def translate(value, offset):
    result = deepcopy(value)
    for row in range(3):
        result[row][3] += float(offset[row])
    return result


def canonical(value):
    return json.dumps(value, sort_keys=True, allow_nan=False, separators=(',', ':'))


def digest(value):
    return sha256(canonical(value).encode('utf-8')).hexdigest()


def with_ticket(generic, plan_id, revision='', source_stamp_ns=0, lock_stamp_ns=0):
    """Attach a ticket whose scene digest covers the geometry, not execution."""
    ticket = {
        'plan_id': plan_id,
        'attempt_id': uuid4().hex,
        'revision': revision,
        'source_stamp_ns': source_stamp_ns,
        'lock_stamp_ns': lock_stamp_ns,
    }
    generic = deepcopy(generic)
    ticket['scene_sha256'] = digest({k: v for k, v in generic.items() if k != 'ticket'})
    generic['ticket'] = ticket
    return generic


def verify_timed(request, result):
    """Check the issued scene and independently recompute the platform timing."""
    import subprocess
    from ament_index_python.packages import get_package_prefix, PackageNotFoundError

    ticket = request.get('ticket')
    if not isinstance(ticket, dict) or not isinstance(ticket.get('attempt_id'), str) or not ticket['attempt_id']:
        raise ValueError('missing_ticket')
    if canonical(ticket) != canonical(result.get('ticket')):
        raise ValueError('ticket_mismatch')
    if digest({k: v for k, v in request.items() if k != 'ticket'}) != ticket.get('scene_sha256'):
        raise ValueError('scene_digest_mismatch')
    if request.get('template') != result.get('template') or not isinstance(request.get('timing'), dict):
        raise ValueError('timing_request_mismatch')
    try:
        executable = Path(get_package_prefix('cobot_magic_mtc')) / 'lib/cobot_magic_mtc/cobot_magic_mtc_retime'
        job = subprocess.run([str(executable), '--verify'], timeout=10, capture_output=True, text=True,
                             input=canonical({'result': result, 'timing': request['timing']}))
        receipt = json.loads(job.stdout)
    except (OSError, subprocess.TimeoutExpired, PackageNotFoundError, json.JSONDecodeError) as error:
        raise ValueError('timing_verifier_unavailable') from error
    if (not isinstance(receipt, dict) or job.returncode or receipt.get('status') != 'verified'
            or receipt.get('executable') is not False):
        raise ValueError((receipt.get('reason') if isinstance(receipt, dict) else None)
                         or 'timing_verification_failed')
