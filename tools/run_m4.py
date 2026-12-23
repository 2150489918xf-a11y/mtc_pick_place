"""M4.2/4.3: produce timed platform results and timing summaries.

The experiment uses only the installed platform CLI for planning. The timing
reference below is an independent Python comparison for the old timed_goal
contract; it does not generate goal messages or call a controller.
"""
from copy import deepcopy
from hashlib import sha256
import json
import os
from pathlib import Path
import socket
import sys

from ament_index_python.packages import get_package_prefix

from check_m0 import ROOT, check
from direct_pose import to_generic as direct_to_generic
from m1_fixture import request as m1_request
from m4_common import TIMING, check_timing, model, timed
from platform_planner import run

FIXTURES = ROOT / 'src/mtc_pick_place/tests/fixtures'
SHOW_TIMING = {'defaults': {'velocity_scale': .4, 'acceleration_scale': .3},
               'overrides': {'show': {'velocity_scale': .2}}}
VIA_TIMING = {'defaults': {'velocity_scale': .4, 'acceleration_scale': .3},
              'overrides': {'midpoint': {'acceleration_scale': .15}}}
ALT_TIMING = {'defaults': {'velocity_scale': .7, 'acceleration_scale': .6}}


def main():
    check([name for _, name in socket.if_nameindex()] == ['lo'] and os.getenv('ROS_DOMAIN_ID') == '96'
          and os.getenv('ROS_LOCALHOST_ONLY') == '1', 'use bash tools/check_m4.bash')
    case = Path(sys.argv[1])
    project = Path(get_package_prefix('mtc_pick_place')) / 'lib/mtc_pick_place'
    platform = Path(get_package_prefix('cobot_magic_mtc'))
    files = model()
    (case / 'm4_sha256.json').write_text(json.dumps({
        'project_binary': sha256((project / 'pick_show').read_bytes()).hexdigest(),
        'platform_binary': sha256((platform / 'lib/cobot_magic_mtc/cobot_magic_mtc_plan').read_bytes()).hexdigest(),
        'platform_library': sha256((platform / 'lib/libcobot_magic_mtc.so').read_bytes()).hexdigest(),
        'model': {key: sha256(value.encode()).hexdigest() for key, value in files.items() if isinstance(value, str)},
    }, indent=2))

    direct_spec = json.loads((FIXTURES / 'direct_pose.json').read_text(encoding='utf-8'))
    direct_generic = direct_to_generic(direct_spec)

    def plan(label, request, executable=None):
        with (case / f'{label}.log').open('w') as log:
            job, result = run(files, request, log, executable=executable, timeout=120)
        (case / f'result_{label}.json').write_text(json.dumps(result, indent=1) + '\n', encoding='utf-8')
        (case / f'preview_{label}.json').write_text(json.dumps(dict(request=request, result=result)),
                                                    encoding='utf-8')
        check(job.returncode == 0 and result.get('status') == 'planned',
              f'{label} planning failed: {result.get("reason", job.returncode)}')
        return result

    direct_request = timed(direct_generic, TIMING, 'm4_direct', 'm4')
    direct_result = plan('direct_timed', direct_request)
    rows = check_timing(direct_result)
    print('model limits:', direct_result['timing_limits_source'], direct_result['timing_limits'], flush=True)
    print('direct timed: total', direct_result['total_duration_ns'],
          'stages', [(row['name'], row['duration_ns']) for row in rows], flush=True)

    alt_request = timed(direct_generic, ALT_TIMING, 'm4_direct_alt', 'm4')
    alt_result = plan('direct_timed_alt', alt_request)
    check_timing(alt_result)
    check(alt_result['timing_version'] != direct_result['timing_version'], 'timing versions not distinct')

    untimed_request = direct_generic
    untimed_result = plan('direct_untimed', untimed_request)
    check('timing_version' not in untimed_result and 'total_duration_ns' not in untimed_result,
          'untimed result unexpectedly contains timing')

    show_base = m1_request('cylinder', False)
    show_base.pop('placement', None)
    show_base.pop('ticket', None)
    show_base.update(template='pick_show', request_id='show',
                     stations=[dict(name='inspect', offset_y_m=-0.03), dict(name='show', offset_y_m=-0.1)])
    show_request = timed(show_base, SHOW_TIMING, 'm4_show', 'm4')
    show_result = plan('show_timed', show_request, project / 'pick_show')
    check(show_result.get('final_attached') is True and 'legacy' not in show_result and
          [segment['name'] for segment in show_result['segments']] ==
          ['preopen', 'observe', 'pregrasp', 'approach', 'close', 'lift', 'inspect', 'show'],
          'eight-stage held result changed')
    show_rows = check_timing(show_result)
    print('pick_show timed: total', show_result['total_duration_ns'],
          'show', next(row for row in show_rows if row['name'] == 'show'), flush=True)

    via_request = deepcopy(direct_generic)
    via_request.pop('ticket', None)
    via_request.update(template='via_point', request_id='via_demo')
    via_request = timed(via_request, VIA_TIMING, 'm4_via', 'm4')
    via_result = plan('via_timed', via_request, platform / 'lib/cobot_magic_mtc/cobot_magic_mtc_via')
    check('legacy' not in via_result and len(via_result['segments']) == 10 and
          via_result['segments'][5]['name'] == 'midpoint', 'ten-stage intermediate point changed')
    via_rows = check_timing(via_result)
    print('via_point timed: total', via_result['total_duration_ns'],
          'midpoint', next(row for row in via_rows if row['name'] == 'midpoint'), flush=True)

    (case / 'timing_summary.json').write_text(json.dumps({
        'direct': {'total_duration_ns': direct_result['total_duration_ns'],
                   'geometry_version': direct_result['geometry_version'],
                   'timing_version': direct_result['timing_version'], 'rows': rows},
        'direct_alt': {'total_duration_ns': alt_result['total_duration_ns'],
                       'geometry_version': alt_result['geometry_version'],
                       'timing_version': alt_result['timing_version']},
        'show': {'total_duration_ns': show_result['total_duration_ns'], 'rows': show_rows},
        'via': {'total_duration_ns': via_result['total_duration_ns'], 'rows': via_rows},
        'limits': direct_result['timing_limits'],
    }, indent=1) + '\n', encoding='utf-8')
    print('M4 PLANS PASS', flush=True)


if __name__ == '__main__':
    main()
