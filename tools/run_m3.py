"""Exercise a project-defined held task against the installed platform."""
from copy import deepcopy
from hashlib import sha256
import json
import math
import os
from pathlib import Path
import socket
import sys

from ament_index_python.packages import get_package_prefix

from check_m0 import check, model
from m1_fixture import request as fixture
from mtc_common import with_ticket
from platform_planner import run


def main():
    check([name for _, name in socket.if_nameindex()] == ['lo'] and os.getenv('ROS_DOMAIN_ID') == '96'
          and os.getenv('ROS_LOCALHOST_ONLY') == '1', 'use bash tools/check_m3.bash')
    case = Path(sys.argv[1])
    binary = Path(get_package_prefix('mtc_pick_place')) / 'lib/mtc_pick_place/pick_show'
    files = model()
    prefix = Path(get_package_prefix('cobot_magic_mtc'))
    artifacts = [binary, prefix / 'lib/libcobot_magic_mtc.so']
    (case / 'm3_sha256.json').write_text(json.dumps(
        {path.name: sha256(path.read_bytes()).hexdigest() for path in artifacts}, indent=2))

    def solve(label, spec, code):
        req = with_ticket(spec, label, 'm3')
        with (case / f'{label}.log').open('w') as log:
            job, result = run(files, req, log, executable=binary)
        (case / f'preview_{label}.json').write_text(json.dumps(dict(request=req, result=result)))
        check(job.returncode == code and result.get('executable') is False, str(result.get('reason', label)))
        return result

    base = fixture('cylinder', False)
    base.pop('placement')
    base.pop('ticket')
    base.update(template='pick_show', request_id='show',
                stations=[dict(name='inspect', offset_y_m=-0.03), dict(name='show', offset_y_m=-0.1)])
    result = solve('show', base, 0)
    segments = result['segments']
    check(result['status'] == 'planned' and result['final_attached'] is True and
          not {'placed', 'destination', 'legacy', 'landing_error_m'}.intersection(result), 'false placement')
    check([s['name'] for s in segments] ==
          ['preopen', 'observe', 'pregrasp', 'approach', 'close', 'lift', 'inspect', 'show'], 'stage order')
    check([e['name'] for e in result['scene_events']] == ['attach'] and
          [s['attached'] for s in segments] == [False] * 5 + [True] * 3, 'attachment')
    check(all(a['path'][-1] == b['path'][0] for a, b in zip(segments, segments[1:])), 'gap')
    check(math.dist(result['final_object'][:3], [.4, -.22, .165]) < .0005 and
          result['checked_states'] >= sum(len(s['path']) - 1 for s in segments), 'held endpoint')
    for label, name in [('duplicate', 'inspect'), ('reserved', 'detach')]:
        invalid = deepcopy(base)
        invalid['stations'][-1]['name'] = name
        error = solve(label, invalid, 1)
        check(error['status'] == 'error' and error['reason'] == 'invalid_stage_name:' + name
              and 'segments' not in error, 'bad stage key accepted')
    blocked = deepcopy(base)
    blocked['scene']['obstacles'] = fixture('cylinder', True)['scene']['obstacles']
    failure = solve('show_blocked', blocked, 2)
    check(failure['status'] == 'no_solution' and failure['failed_stage_business'] == 'show'
          and failure['solver_error'] == 'collision' and 'segments' not in failure, 'blocked show')
    print('M3 PASS', len(segments), 'motions, held, checked', result['checked_states'],
          'duplicate/reserved rejected, collision at show', flush=True)


if __name__ == '__main__':
    main()
