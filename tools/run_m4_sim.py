"""M4.4: drive the locked P5.3.2 state machine with fake time and memory feedback."""
from copy import deepcopy
from dataclasses import replace
from hashlib import sha256
import json
import os
from pathlib import Path
from types import SimpleNamespace
import socket
import sys
import tempfile
import yaml

from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_prefix

from check_m0 import check
from m4_common import model, timed
from m4_sim import (REFERENCE, STAGES, Simulation, TimedGate, pick_cycle, prepare, verify_reference)
from mtc_common import with_ticket
from plan_gate import StalePlan
from platform_planner import retime


def stopped(sim, action, prefix):
    try:
        action()
    except RuntimeError as error:
        reason = str(error)
    else:
        raise RuntimeError('expected a latched stop: ' + prefix)
    check(sim.session.state == 'stopped' and reason.startswith(prefix),
          f'wrong first failure: expected {prefix}, got {reason}')
    held = sim.hold_stopped()
    check(sim.gate.current() is None, 'stopped session retained its ticket')
    return {'reason': reason, 'index': sim.session.index, 'sends': sim.sends, 'sustained_stop': held}


def main():
    check([name for _, name in socket.if_nameindex()] == ['lo'] and os.getenv('ROS_DOMAIN_ID') == '96'
          and os.getenv('ROS_LOCALHOST_ONLY') == '1', 'use bash tools/check_m4.bash')
    case = Path(sys.argv[1])
    files = model()
    direct_doc = json.loads((case / 'preview_direct_timed.json').read_text())
    alt_doc = json.loads((case / 'preview_direct_timed_alt.json').read_text())
    untimed_doc = json.loads((case / 'preview_direct_untimed.json').read_text())
    direct_request, direct_result = direct_doc['request'], direct_doc['result']
    alt_result, untimed_result = alt_doc['result'], untimed_doc['result']
    prepared = prepare(direct_doc, files)
    direct_gate = TimedGate()
    direct_gate.issue(direct_request)
    direct_gate.accept(direct_result, expected_timing_version=direct_result['timing_version'],
                       expected_geometry_version=direct_result['geometry_version'])

    def simulation(plan_id=None):
        active = TimedGate()
        active.issue(direct_request)
        return Simulation(prepared, plan_id=plan_id, gate=active,
                          expected_timing_version=direct_result['timing_version'],
                          expected_geometry_version=direct_result['geometry_version'])

    reference_hashes = {path.name: sha256(path.read_bytes()).hexdigest()
                        for path in sorted((REFERENCE / 'yolo_arm_grasp').glob('*.py'))}
    summary = {'reference_commit': 'f9617bee1eb724dcd6adcbedd7411c0e70e66b6c',
               'reference_hashes': reference_hashes,
               'segment_shapes': {name: list(path.shape) for name, path in prepared.source_segments},
               'faults': {}}

    with simulation() as sim:
        check(sim.run_normal() == 'complete' and sim.session.state == 'complete', 'normal session incomplete')
        check(sim.session.index == 9 and sim.sends == 9, 'normal session did not execute nine stages')
        check(sim.record['completed'] == list(STAGES), 'completed stage list mismatch')
        check(sim.session.attached is False and
              abs(sim.record.get('blocked_close_width_m', 0.0) - sim.close_contact_width) < 1e-9,
              'normal final payload / measured width mismatch')
        settled = {event['stage']: event for event in sim.record['events'] if event.get('state') == 'settled'}
        confirmed = [event['stage'] for event in sim.record['events']
                     if event.get('state') == 'operator_confirmed']
        check(settled['close'].get('contact') is True and settled['close'].get('attached') is True,
              'close contact/attachment evidence missing')
        check(settled['release'].get('contact') is False and settled['release'].get('supported') is True
              and settled['release'].get('attached') is False, 'release support/contact evidence missing')
        check(settled['retreat'].get('contact') is False and settled['retreat'].get('supported') is True,
              'retreat contact/support evidence missing')
        running = {event['stage']: event for event in sim.record['events'] if event.get('state') == 'running'}
        for index, name in enumerate(STAGES):
            check(abs(running[name]['seconds'] - prepared.result['segments'][index]['duration_ns'] / 1e9) < 1e-9,
                  f'stage timing did not come from the platform: {name}')
        check(confirmed == ['transfer', 'release', 'retreat'],
              f'operator confirmation list mismatch: {confirmed}')
        close_stage = prepared.stages[STAGES.index('close')]
        close_target = close_stage.target[6]
        close_goal = close_stage.goal.trajectory.points[-1].positions[0]
        check(abs(close_target - close_goal) < 1e-12 and
              abs(close_target - prepared.result['segments'][STAGES.index('close')]['path'][-1][6]) < 1e-12,
              'close goal message and state target differ')
        check(close_target + prepared.settings.gripper_tolerance_m < sim.close_contact_width <
              close_stage.start[6], 'close contact width is not consistent with the target')
        check(len(sim.timeline) == len(STAGES) and
              all(entry['name'] == STAGES[index] and entry['samples'] >= 4 and
                  entry['end_ns'] - entry['start_ns'] ==
                      prepared.result['segments'][index]['duration_ns']
                  for index, entry in enumerate(sim.timeline)),
              'fake clock did not advance by platform segment durations')
        summary['normal'] = {'sends': sim.sends, 'completed': sim.record['completed'],
                             'confirmed': confirmed,
                             'blocked_close_width_m': sim.record['blocked_close_width_m'],
                             'close_target_m': close_target, 'timeline': sim.timeline}
        print('normal nine-stage simulated execution PASS', flush=True)

    with simulation() as sim:
        sim.run_until('transfer')
        sim.start_current()
        handle = sim.accept_current()
        sim.advance_action_clock()
        handle.result.set_result(SimpleNamespace(status=GoalStatus.STATUS_SUCCEEDED,
                                                 result=SimpleNamespace(error_code=0)))
        q = sim._start_q(sim.session.steps[sim.session.index])
        sim.tick(q, .55)
        sim.tick(q, .55)
        sim.clock.now_ns = int(sim.session.deadline * 1e9) + 1
        summary['faults']['success_without_feedback'] = stopped(sim, lambda: sim.tick(q, .55), 'stage_not_settled')
        print('success without settled feedback rejected', summary['faults']['success_without_feedback'], flush=True)

    with simulation() as sim:
        sim.run_until('close')
        sim.start_current()
        handle = sim.accept_current()
        sim.advance_action_clock()
        handle.result.set_result(SimpleNamespace(status=GoalStatus.STATUS_SUCCEEDED,
                                                 result=SimpleNamespace(error_code=0)))
        q = sim._start_q(sim.session.steps[sim.session.index])
        summary['faults']['empty_grasp'] = stopped(sim, lambda: sim.tick(q, .55), 'empty_grasp_close_width_')
        print('empty grasp rejected', summary['faults']['empty_grasp'], flush=True)

    with simulation() as sim:
        sim.run_until('transfer')
        sim.start_current()
        sim.accept_current()
        q = sim.advance_to_fraction(.25)
        summary['faults']['payload_lost'] = stopped(sim, lambda: sim.tick(q, 0.0), 'payload_lost')
        print('payload lost rejected', summary['faults']['payload_lost'], flush=True)

    with simulation() as sim:
        sim.run_until('release')
        check(sim.session.phase == 'confirm', 'release was not gated by support confirmation')
        before = sim.sends
        sim.tick(sim._start_q(sim.session.steps[sim.session.index]), .55)
        check(sim.sends == before and sim.session.phase == 'confirm', 'release sent without support confirmation')
        sim.stop('operator_cancel')
        held = sim.hold_stopped()
        summary['faults']['support_not_confirmed'] = {'reason': 'operator_cancel', 'index': sim.session.index,
                                                       'sends': sim.sends, 'sustained_stop': held}
        print('release without support confirmation blocked', flush=True)

    with simulation() as sim:
        sim.run_until('release')
        sim.start_current()
        sim.accept_current()
        sim.advance_action_clock()
        handle = sim.session.handle
        q = sim._target_q('release', sim.session.steps[sim.session.index])
        handle.result.set_result(SimpleNamespace(status=GoalStatus.STATUS_SUCCEEDED,
                                                 result=SimpleNamespace(error_code=0)))
        sim.tick(q, .55)
        sim.tick(q, .55)
        sim.clock.now_ns = int(sim.session.deadline * 1e9) + 1
        summary['faults']['contact_after_release'] = stopped(sim, lambda: sim.tick(q, .55), 'contact_after_release')
        print('contact after release rejected', summary['faults']['contact_after_release'], flush=True)

    for label, kwargs, prefix in [
        ('lock_lost', {'locked': False}, 'lost_target'),
        ('exclusive_conflict', {'exclusive': False}, 'control_conflict'),
        ('feedback_stale', {'stale': True}, 'stale_feedback'),
        ('health_stale', {'health': False}, 'driver_fault'),
    ]:
        with simulation() as sim:
            sim.run_until('transfer')
            sim.start_current()
            sim.accept_current()
            q = sim.advance_to_fraction(.5)
            summary['faults'][label] = stopped(sim, lambda: sim.tick(q, .55, **kwargs), prefix)
            print(label, 'rejected', summary['faults'][label], flush=True)

    with simulation() as sim:
        sim.run_until('transfer')
        sim.start_current()
        sim.accept_current()
        q = sim._start_q(sim.session.steps[sim.session.index])
        sim.clock.now_ns = int(sim.session.deadline * 1e9) + 1
        summary['faults']['timeout'] = stopped(sim, lambda: sim.tick(q, .55), 'result_timeout')
        print('timeout rejected', summary['faults']['timeout'], flush=True)

    with simulation() as sim:
        sim.run_until('transfer')
        sim.start_current()
        handle = sim.accept_current()
        sim.advance_to_fraction(.75)
        before = sim.sends
        sim.stop('operator_cancel')
        check(sim.session.state == 'stopped' and not sim.session.stop_finished(), 'cancel stop state mismatch')
        check(handle.cancel is not None, 'cancel was not requested from the accepted goal')
        check(sim.gate.current() is None, 'cancelled ticket is still active')
        handle.result.set_result(SimpleNamespace(status=GoalStatus.STATUS_SUCCEEDED,
                                                 result=SimpleNamespace(error_code=0)))
        now = sim.clock.now_ns
        samples, history = sim._samples(sim._start_q(sim.session.steps[sim.session.index]), .55, now)
        health = {key: now - 100_000 for key in pick_cycle.DIAGNOSTICS}
        sim.clock.now_ns += 1_000_000
        sim.session.tick(sim.ticket, sim.clock.now_ns, samples, history, locked=True, exclusive=True, health=health)
        check(sim.sends == before and sim.session.index == 5 and sim.session.state == 'stopped',
              'late completion or later stage was accepted after cancel')
        sim.clock.now_ns = int(sim.session.stop_deadline * 1e9) + 1
        check(sim.session.stop_finished(), 'cancel stop timeout did not settle')
        held = sim.hold_stopped()
        summary['faults']['cancel_late_result'] = {'reason': sim.session.reason, 'index': sim.session.index,
                                                    'sends': sim.sends, 'sustained_stop': held}
        print('cancel and late result rejected', summary['faults']['cancel_late_result'], flush=True)

    gate = TimedGate()
    gate.issue(direct_request)
    gate.accept(direct_result, expected_timing_version=direct_result['timing_version'],
                expected_geometry_version=direct_result['geometry_version'])
    rejects = {}
    for label, bad, expected in [
        ('wrong_ticket', dict(deepcopy(direct_result), ticket=dict(direct_result['ticket'], attempt_id='other')),
         'ticket_changed'),
        ('missing_ticket', {key: value for key, value in direct_result.items() if key != 'ticket'},
         'missing_result_ticket'),
        ('old_timing_version', dict(deepcopy(direct_result), timing_version='old'), 'timing_version_changed'),
        ('wrong_geometry_version', dict(deepcopy(direct_result), geometry_version='old'),
         'geometry_version_changed'),
    ]:
        try:
            gate.accept(bad, expected_timing_version=direct_result['timing_version'],
                        expected_geometry_version=direct_result['geometry_version'])
        except StalePlan as error:
            check(str(error) == expected, f'{label}: unexpected reason {error}')
            rejects[label] = str(error)
        else:
            raise RuntimeError(label + ' was accepted')
    try:
        gate.accept(untimed_result, expected_timing_version=direct_result['timing_version'],
                    expected_geometry_version=direct_result['geometry_version'])
    except StalePlan as error:
        check(str(error) == 'missing_timing_version', 'untimed result reason changed')
        rejects['missing_timing'] = str(error)
    else:
        raise RuntimeError('untimed result was accepted')
    summary['gate_rejects'] = rejects
    print('ticket/time-version/no-time gate rejects PASS', rejects, flush=True)

    def rejected_before_send(bad_result, expected, **overrides):
        options = dict(gate=direct_gate, expected_timing_version=direct_result['timing_version'],
                       expected_geometry_version=direct_result['geometry_version'])
        request = overrides.pop('request', direct_request)
        options.update(overrides)
        sim = Simulation(replace(prepared, result=bad_result, request=request), **options)
        try:
            with sim:
                raise RuntimeError('invalid plan entered simulation')
        except StalePlan as error:
            check(str(error).startswith(expected), f'before-send reason changed: {error}')
        check(sim.sends == 0, 'invalid plan sent a goal before rejection')
        return expected

    scaled = deepcopy(direct_result)
    scaled['segments'][5]['velocity_scale'] = 2.
    swapped = deepcopy(direct_result)
    retimed = json.loads((case / 'result_direct_retimed.json').read_text())
    swapped['segments'][5] = retimed['segments'][5]
    swapped['total_duration_ns'] = retimed['total_duration_ns']
    before_send = {
        'no_gate': rejected_before_send(direct_result, 'active_gate_required', gate=None),
        'no_expected_time': rejected_before_send(direct_result, 'expected_versions_required',
                                                 expected_timing_version=None),
        'no_expected_geometry': rejected_before_send(direct_result, 'expected_versions_required',
                                                     expected_geometry_version=None),
        'issued_request_changed': rejected_before_send(direct_result, 'issued_request_changed',
                                                       request=dict(direct_request, request_id='other')),
        'scale': rejected_before_send(scaled, 'invalid_timing_scale'),
        'swapped': rejected_before_send(swapped, 'timing_content_mismatch'),
        'wrong_ticket': rejected_before_send(
            dict(deepcopy(direct_result), ticket=dict(direct_result['ticket'], attempt_id='other')),
            'ticket_changed'),
        'missing_ticket': rejected_before_send(
            {key: value for key, value in direct_result.items() if key != 'ticket'},
            'missing_result_ticket'),
        'old_timing_version': rejected_before_send(
            dict(deepcopy(direct_result), timing_version='old'), 'timing_version_changed'),
        'wrong_geometry_version': rejected_before_send(
            dict(deepcopy(direct_result), geometry_version='old'), 'geometry_version_changed'),
        'missing_timing': rejected_before_send(untimed_result, 'missing_timing_version'),
    }
    summary['rejected_before_send'] = before_send
    print('invalid plans rejected before sending (0 goals) PASS', before_send, flush=True)

    for count in (0, 1):
        active = TimedGate()
        active.issue(direct_request)
        with Simulation(prepared, gate=active, expected_timing_version=direct_result['timing_version'],
                        expected_geometry_version=direct_result['geometry_version']) as sim:
            if count:
                sim.run_one()
            active.revoke('cancelled')
            summary['faults'][f'revoke_after_{count}'] = stopped(sim, sim.start_current, 'cancelled')
            check(sim.sends == count, 'another goal was sent after revocation')

    with simulation() as sim:
        sim.run_until('transfer')
        sim.start_current()
        handle = sim.accept_current()
        q = sim.advance_to_fraction(.5)
        sim.gate.revoke('cancelled')
        summary['faults']['revoke_during_transfer'] = stopped(sim, lambda: sim.tick(q, .55), 'cancelled')
        check(handle.cancel is not None and sim.sends == 6, 'revoked in-flight goal was not cancelled')

    with simulation() as sim:
        stage = deepcopy(sim.session.steps[0])
        sim.session.steps[0] = stage
        stage.goal.trajectory.points[-1].time_from_start.sec += 1
        summary['faults']['changed_goal'] = stopped(sim, sim.start_current, 'prepared_stage_changed')
        check(sim.sends == 0, 'modified goal sent')
    with simulation() as sim:
        sim.start_current()
        sim.gate.revoke('cancelled')
        stage = sim.session.steps[0]
        summary['faults']['late_accept'] = stopped(sim, lambda: sim.tick(stage.start, 0.), 'cancelled')
        check(sim.clients[stage.side].handle.cancel is not None and sim.session.stop_finished(),
              'late acceptance did not cancel and settle after a terminal result')

    # Check the first failed stage and the exact number of sends, including
    # stops before dispatch and before release confirmation.
    expected = {
        'empty_grasp': (3, 4), 'support_not_confirmed': (7, 7), 'contact_after_release': (7, 8),
        'revoke_after_0': (0, 0), 'revoke_after_1': (1, 1), 'changed_goal': (0, 0), 'late_accept': (0, 1),
    }
    for label, fault in summary['faults'].items():
        check((fault['index'], fault['sends']) == expected.get(label, (5, 6)),
              f'wrong stop stage or extra send: {label}')
    print('revocation, late acceptance and prepared goal mutation checks PASS', flush=True)

    tampered_request = deepcopy(direct_request)
    tampered_request['request_id'] = 'forged-without-ticket'
    digest_gate = TimedGate()
    try:
        digest_gate.issue(tampered_request)
    except StalePlan as error:
        check(str(error) == 'scene_digest_mismatch', f'scene digest reason changed: {error}')
        rejects['scene_digest_mismatch'] = str(error)
    else:
        raise RuntimeError('request with stale scene digest was accepted')
    print('request scene digest mismatch rejected', flush=True)

    lock_document = yaml.safe_load((Path(__file__).resolve().parents[1] / 'dependencies/platform.lock.yaml')
                                   .read_text(encoding='utf-8'))
    lock_document['simulation_reference']['files_sha256']['placement_cycle.py'] = 'wrong'
    bad_lock = case / 'wrong_reference_lock.yaml'
    bad_lock.write_text(yaml.safe_dump(lock_document), encoding='utf-8')
    try:
        verify_reference(bad_lock)
    except RuntimeError as error:
        check(str(error) == 'reference_digest_mismatch:placement_cycle.py',
              f'reference digest reason changed: {error}')
        summary['lock_rejection'] = str(error)
    else:
        raise RuntimeError('changed reference snapshot digest was accepted')
    print('reference snapshot digest mismatch rejected', flush=True)

    base = deepcopy(direct_request)
    base.pop('ticket')
    retry_request = with_ticket(base, 'm4_retry', 'm4')
    check(retry_request['ticket']['scene_sha256'] == direct_request['ticket']['scene_sha256'],
          'same scene retry changed the scene digest')
    gate.revoke('cancelled')
    gate.issue(retry_request)
    try:
        gate.accept(direct_result, expected_timing_version=direct_result['timing_version'],
                    expected_geometry_version=direct_result['geometry_version'])
    except StalePlan as error:
        rejects['old_ticket_after_cancel'] = str(error)
    else:
        raise RuntimeError('old ticket was accepted after cancel/retry')
    with (case / 'retry.log').open('w') as log:
        job, retry_result = retime(direct_result, retry_request['timing'], retry_request['ticket'], log)
    check(job.returncode == 0, 'same-scene retry retime failed')
    gate.accept(retry_result, expected_timing_version=direct_result['timing_version'],
                expected_geometry_version=direct_result['geometry_version'])
    retry_doc = {'request': retry_request, 'result': retry_result}
    with Simulation(prepare(retry_doc, files), plan_id='retry', gate=gate,
                    expected_timing_version=direct_result['timing_version'],
                    expected_geometry_version=direct_result['geometry_version']) as sim:
        sim.start_current()
        check(sim.session.state == 'running' and sim.sends == 1, 'new ticket/new session could not start')
    summary['retry'] = {'attempt_changed': retry_request['ticket']['attempt_id'] != direct_request['ticket']['attempt_id'],
                        'scene_same': True}
    print('same-scene cancel retry requires new ticket and new session PASS', flush=True)

    show_doc = json.loads((case / 'preview_show_timed.json').read_text())
    try:
        prepare(show_doc, files)
    except RuntimeError as error:
        check('nine_stage_placement_required' in str(error), 'held result gave an unexpected rejection')
        summary['held_rejected'] = str(error)
    else:
        raise RuntimeError('eight-stage held result was accepted by the nine-stage simulator')
    print('eight-stage held result rejected by nine-stage simulator', flush=True)

    (case / 'm4_sim_summary.json').write_text(json.dumps(summary, indent=1) + '\n', encoding='utf-8')
    print('M4 SIM PASS', flush=True)


if __name__ == '__main__':
    main()
