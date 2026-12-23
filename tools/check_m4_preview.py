"""M4.3 headless preview: timed playback, duration display, plan switching and
late commands. It runs the real preview node in the isolated ROS domain.
"""
import json
import os
from pathlib import Path
import subprocess
import sys
import time

from ament_index_python.packages import get_package_prefix
import rclpy

from check_m2_preview import Collector, check_idle, stop_preview, wait


def start(executable, plan, case, label, speed):
    log_path = case / f'{label}.preview.log'
    log = log_path.open('w')
    process = subprocess.Popen(
        [str(executable), '--ros-args', '-p', f'plan_file:={plan}', '-p', 'display_period_ms:=5',
         '-p', f'playback_speed:={speed}'], stdout=log, stderr=subprocess.STDOUT)
    return process, log, log_path


def check_tree(node, result):
    tree = node.tree
    if not tree['timed'] or tree['timing_mode'] != 'trajectory':
        raise RuntimeError('preview did not mark the plan as timed')
    if tree['total_duration_ns'] != result['total_duration_ns']:
        raise RuntimeError('preview total duration mismatch')
    if tree['timing_version'] != result['timing_version']:
        raise RuntimeError('preview timing version mismatch')
    by_name = {segment['name']: segment for segment in result['segments']}
    for group in tree['stages']:
        for child in group['children']:
            if child['kind'] == 'motion':
                if child['duration_ns'] != by_name[child['name']]['duration_ns']:
                    raise RuntimeError(f"preview duration mismatch for {child['name']}")
    return tree


def send(node, command):
    message = node.command_pub
    from std_msgs.msg import String
    item = String()
    item.data = json.dumps(command)
    message.publish(item)


def timed_full(executable, plan_path, case):
    document = json.loads(plan_path.read_text())
    result = document['result']
    speed = result['total_duration_ns'] / 2.0e9
    process, log, log_path = start(executable, plan_path, case, 'direct_timed', speed)
    node = Collector()
    try:
        if not wait(node, lambda: node.tree is not None, 25, process, log_path):
            raise RuntimeError('timeout waiting for timed preview tree')
        tree = check_tree(node, result)
        plan_id = tree['plan_id']
        if abs(tree['playback_speed'] - speed) > 1e-6:
            raise RuntimeError('launch playback speed lost')
        required = {('scene', 1), ('target', 30), ('destination', 20), ('destination', 21)}
        for i in range(len(result['segments'])):
            required.update({('path', 100 + i), ('stage_label', 200 + i), ('leader', 400 + i)})
        required.update(('wrist', 40+i) for i in range(len(document['request']['scene'].get('wrist', []))))
        if not wait(node, lambda: required <= node.frame and node.positions, 4, process, log_path):
            raise RuntimeError('ready preview lacks complete scene or joint state')
        if node.positions[-1] != tuple(result['segments'][0]['path'][0]) or node.joint_names != result['joint_names']:
            raise RuntimeError('wrong initial pose')
        baseline = node.joint_messages
        send(node, {'action': 'play_all', 'plan_id': plan_id})
        if not wait(node, lambda: node.status.get('state') == 'playing'
                    and node.status.get('mode') == 'all', 5, process, log_path):
            raise RuntimeError('timed full playback did not start')
        if not wait(node, lambda: node.status.get('state') == 'done'
                    and node.status.get('mode') == 'all', 8, process, log_path):
            raise RuntimeError('timed full playback did not finish')
        if node.joint_messages <= baseline:
            raise RuntimeError('timed playback published no joint states')
        send(node, {'action': 'play_stage', 'stage': 'transfer', 'plan_id': plan_id})
        if not wait(node, lambda: node.status.get('state') == 'done'
                    and node.status.get('mode') == 'stage'
                    and node.status.get('stage') == 'transfer', 8, process, log_path):
            raise RuntimeError('timed single-stage playback did not finish')
        original = node.tree
        send(node, {'action': 'set_speed', 'speed': 1.0, 'plan_id': plan_id})
        if not wait(node, lambda: node.status.get('state') == 'ready', 3, process, log_path):
            raise RuntimeError('preview speed command was not acknowledged')
        if not wait(node, lambda: node.tree.get('playback_speed') == 1., 3, process, log_path):
            raise RuntimeError('display speed did not update')
        if (node.tree['total_duration_ns'] != original['total_duration_ns']
                or [(c['name'], c['duration_ns']) for g in node.tree['stages'] for c in g['children']]
                != [(c['name'], c['duration_ns']) for g in original['stages'] for c in g['children']]):
            raise RuntimeError('preview speed changed the planned timing')
        send(node, {'action': 'play_all', 'plan_id': plan_id})
        if not wait(node, lambda: node.status.get('state') == 'playing'
                    and node.status.get('mode') == 'all', 5, process, log_path):
            raise RuntimeError('slow full playback did not start')
        send(node, {'action': 'stop', 'plan_id': plan_id})
        if not wait(node, lambda: node.status.get('state') == 'stopped', 5, process, log_path):
            raise RuntimeError('timed stop was not acknowledged')
        check_idle(node, process, log_path)
        print('timed full/single/stop ok', result['total_duration_ns'], flush=True)
    finally:
        stop_preview(process, log)
        node.destroy_node()


def timed_custom(executable, plan_path, case, expected_task, expected_stage):
    document = json.loads(plan_path.read_text())
    result = document['result']
    speed = result['total_duration_ns'] / 1.5e9
    process, log, log_path = start(executable, plan_path, case, expected_task, speed)
    node = Collector()
    try:
        if not wait(node, lambda: node.tree is not None, 25, process, log_path):
            raise RuntimeError(f'timeout waiting for {expected_task} preview tree')
        tree = check_tree(node, result)
        if tree['task'] != expected_task:
            raise RuntimeError(f"unexpected preview task {tree['task']}")
        if expected_task == 'pick_show' and not tree['timed']:
            raise RuntimeError('held preview is not timed')
        if ('destination', 20) in node.markers and expected_task == 'pick_show':
            raise RuntimeError('held preview drew a placement destination')
        send(node, {'action': 'play_stage', 'stage': expected_stage, 'plan_id': tree['plan_id']})
        if not wait(node, lambda: node.status.get('state') == 'done'
                    and node.status.get('mode') == 'stage'
                    and node.status.get('stage') == expected_stage, 8, process, log_path):
            raise RuntimeError(f'{expected_task} stage {expected_stage} did not finish')
        print(f'{expected_task} timed preview ok: {expected_stage}', flush=True)
    finally:
        stop_preview(process, log)
        node.destroy_node()


def switch_and_late(executable, first_plan, second_plan, case):
    first = json.loads(first_plan.read_text())['result']
    second = json.loads(second_plan.read_text())['result']
    speed = first['total_duration_ns'] / 2.0e9
    process, log, log_path = start(executable, first_plan, case, 'switch', speed)
    node = Collector()
    try:
        if not wait(node, lambda: node.tree is not None, 25, process, log_path):
            raise RuntimeError('timeout waiting for first preview plan')
        old_id = node.tree['plan_id']
        send(node, {'action': 'load_plan', 'plan_file': str(second_plan), 'plan_id': old_id})
        if not wait(node, lambda: node.tree is not None and node.tree['plan_id'] != old_id
                    and node.tree['task'] == 'pick_show', 10, process, log_path):
            raise RuntimeError('preview did not switch to the second plan')
        check_tree(node, second)
        if not wait(node, lambda: ('path', 107) in node.markers and ('path', 108) not in node.markers,
                    10, process, log_path):
            raise RuntimeError('old plan markers were not cleared on plan switch')
        send(node, {'action': 'play_all'})
        send(node, {'action': 'play_all', 'plan_id': old_id})
        check_idle(node, process, log_path, second['segments'][0]['path'][0])
        if node.status.get('state') != 'ready':
            raise RuntimeError('late command for the old plan was accepted')
        send(node, {'action': 'play_stage', 'stage': 'show', 'plan_id': node.tree['plan_id']})
        if not wait(node, lambda: node.status.get('state') == 'done'
                    and node.status.get('mode') == 'stage'
                    and node.status.get('stage') == 'show', 8, process, log_path):
            raise RuntimeError('new plan did not play after the old command was dropped')
        print('preview plan switch and late command rejection ok', flush=True)
    finally:
        stop_preview(process, log)
        node.destroy_node()


def untimed_historical(executable, plan_path, case):
    process, log, log_path = start(executable, plan_path, case, 'untimed', 1.0)
    node = Collector()
    try:
        if not wait(node, lambda: node.tree is not None, 25, process, log_path):
            raise RuntimeError('timeout waiting for historical preview tree')
        tree = node.tree
        if tree['timed'] or tree['timing_mode'] != 'fixed_period':
            raise RuntimeError('historical untimed result was not marked fixed-period')
        if any(child.get('duration_ns') for group in tree['stages'] for child in group['children']):
            raise RuntimeError('historical untimed result exposes fake durations')
        send(node, {'action': 'play_stage', 'stage': 'preopen', 'plan_id': tree['plan_id']})
        if not wait(node, lambda: node.status.get('state') == 'done'
                    and node.status.get('mode') == 'stage', 6, process, log_path):
            raise RuntimeError('historical fixed-period playback did not finish')
        print('historical untimed preview marked fixed-period', flush=True)
    finally:
        stop_preview(process, log)
        node.destroy_node()


def reject_bad_timing(executable, source, case):
    for label, mutate, reason in [
        ('partial_legacy', lambda result: result['segments'][0].update(duration_ns=5000),
         'partial_timing_metadata'),
        ('partial_timed', lambda result: result['segments'][0].pop('velocity_scale_source'),
         'partial_timing_segments'),
        ('scene', lambda request: request.update(request_id='changed'), 'scene_digest_mismatch'),
        ('version', lambda result: result.update(timing_version='old'), 'timing_version_mismatch'),
        ('limit', lambda result: result['timing_limits']['joint2'].update(velocity=50),
         'timing_limit_mismatch:joint2'),
        ('sequence', lambda result: result['segments'][0]['time_from_start_ns'].__setitem__(1, 0),
         'invalid_timing_sequence'),
        ('derivative', lambda result: result['segments'][0].__setitem__('velocity_scale', .001),
         'timing_velocity_bound'),
    ]:
        document = json.loads(source.read_text())
        if label == 'partial_legacy':
            document = json.loads((case / 'preview_direct_untimed.json').read_text())
        mutate(document['request'] if label == 'scene' else document['result'])
        path = case / f'preview_bad_{label}.json'
        path.write_text(json.dumps(document))
        log_path = case / f'bad_{label}.preview.log'
        with log_path.open('w') as log:
            process = subprocess.Popen(
                [str(executable), '--ros-args', '-p', f'plan_file:={path}',
                 '-p', 'display_period_ms:=5'], stdout=log, stderr=subprocess.STDOUT)
            try:
                code = process.wait(timeout=15)
            except subprocess.TimeoutExpired:
                process.terminate()
                process.wait(timeout=5)
                raise RuntimeError('malformed timing was not rejected at preview startup')
        text = log_path.read_text(encoding='utf-8', errors='replace')
        if code == 0 or reason not in text:
            raise RuntimeError(f'malformed timing {label} was not rejected with {reason}')
    print('partial timing, scene, version, limits, sequence and derivative rejected', flush=True)


def main():
    if os.getenv('ROS_LOCALHOST_ONLY') != '1' or os.getenv('ROS_DOMAIN_ID') != '96':
        raise RuntimeError('use bash tools/check_m4.bash')
    case = Path(sys.argv[1])
    executable = Path(get_package_prefix('mtc_pick_place')) / 'lib/mtc_pick_place/m2_preview'
    rclpy.init()
    try:
        timed_full(executable, case / 'preview_direct_timed.json', case)
        timed_custom(executable, case / 'preview_via_timed.json', case, 'via_point', 'midpoint')
        switch_and_late(executable, case / 'preview_direct_timed.json', case / 'preview_show_timed.json', case)
        untimed_historical(executable, case / 'preview_direct_untimed.json', case)
        reject_bad_timing(executable, case / 'preview_direct_timed.json', case)
    finally:
        rclpy.shutdown()
    print('M4 PREVIEW PASS', flush=True)


if __name__ == '__main__':
    main()
