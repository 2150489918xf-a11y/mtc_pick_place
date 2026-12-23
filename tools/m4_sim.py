"""M4.4 offline nine-stage simulation using the locked P5.3.2 pure logic.

The old project modules are loaded from a read-only snapshot outside this
repository. Fake time, in-memory feedback and mock action clients replace all
ROS graph interaction. No action client, controller or hardware API is created.
"""
from __future__ import annotations

from bisect import bisect_right
from concurrent.futures import Future
from copy import deepcopy
from dataclasses import dataclass
from hashlib import sha256
import subprocess
import os
from pathlib import Path
import sys
from types import SimpleNamespace
import numpy as np
import yaml

REFERENCE = Path(os.environ.get('P532_REFERENCE', str(Path.home() / 'work/reference/p532_f9617bee')))
if not (REFERENCE / 'yolo_arm_grasp').is_dir():
    raise RuntimeError(f'P5.3.2 read-only reference snapshot missing: {REFERENCE}')
if str(REFERENCE) not in sys.path:
    sys.path.insert(0, str(REFERENCE))

from ament_index_python.packages import get_package_prefix
from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory
from rclpy.duration import Duration
from trajectory_msgs.msg import JointTrajectoryPoint
from m4_common import check_timing
from mtc_common import canonical, digest, verify_timed
from plan_gate import PlanGate, StalePlan
from run_m2 import old_request_from_generic, urdf_bounds

ROOT = Path(__file__).resolve().parents[1]


def verify_reference(lock_path=None):
    """Reject a changed reference snapshot or mismatched platform lock."""
    lock_file = Path(lock_path or ROOT / 'dependencies/platform.lock.yaml')
    lock = yaml.safe_load(lock_file.read_text(encoding='utf-8'))
    reference = lock.get('simulation_reference') or {}
    if reference.get('commit') != (lock.get('reference_project') or {}).get('commit'):
        raise RuntimeError('reference_commit_lock_mismatch')
    expected_platform = (lock.get('platform') or {}).get('commit')
    root = Path(get_package_prefix('cobot_magic_mtc')).parents[1]
    actual = subprocess.check_output(['git', '-C', str(root), 'rev-parse', 'HEAD'], text=True).strip()
    if expected_platform != actual or os.environ.get('PLATFORM_REV', actual) != actual:
        raise RuntimeError('platform_commit_lock_mismatch')
    field = os.environ.get('FIELD_REV')
    if field is not None and field != reference['commit']:
        raise RuntimeError('field_revision_mismatch')
    expected = reference.get('git_files_sha256' if field is not None else 'files_sha256') or {}
    if set(expected) != {'grasp_execution.py', 'grasp_session.py', 'object_model.py', 'pick_cycle.py',
                         'placement_cycle.py', 'placement_plan.py'}:
        raise RuntimeError('reference_digest_manifest_missing')
    for name, wanted in expected.items():
        file = REFERENCE / 'yolo_arm_grasp' / name
        if not file.is_file() or sha256(file.read_bytes()).hexdigest() != wanted:
            raise RuntimeError('reference_digest_mismatch:' + name)
    return lock


# Verify the snapshot before importing its pure Python modules.
verify_reference()
from yolo_arm_grasp import grasp_session, placement_cycle, pick_cycle
from yolo_arm_grasp.grasp_execution import ExecutionSettings, ExecutionStage
from yolo_arm_grasp.placement_plan import NAMES, STAGES


class TimedGate:
    """Ticket gate plus an explicit expected timing version."""

    def __init__(self):
        self._gate = PlanGate()

    def issue(self, request):
        ticket = request.get('ticket')
        if not isinstance(ticket, dict) or not isinstance(ticket.get('scene_sha256'), str):
            raise StalePlan('missing_scene_digest')
        if digest({key: value for key, value in request.items() if key != 'ticket'}) != ticket['scene_sha256']:
            raise StalePlan('scene_digest_mismatch')
        self._gate.issue(ticket)
        self._request = deepcopy(request)
        self._verified = None

    def revoke(self, reason='cancelled'):
        self._gate.revoke(reason)

    def current(self):
        return self._gate.current()

    def accept(self, result, expected_timing_version=None, expected_geometry_version=None):
        if not isinstance(result, dict) or result.get('status') != 'planned' or \
                result.get('executable') is not False:
            raise StalePlan('not_a_planned_result')
        if not isinstance(result.get('timing_version'), str) or not result['timing_version']:
            raise StalePlan('missing_timing_version')
        if not isinstance(result.get('geometry_version'), str) or not result['geometry_version']:
            raise StalePlan('missing_geometry_version')
        ticket = result.get('ticket')
        if not isinstance(ticket, dict):
            raise StalePlan('missing_result_ticket')
        self._gate.accept(ticket, result)
        if not expected_timing_version or not expected_geometry_version:
            raise StalePlan('expected_versions_required')
        if result['timing_version'] != expected_timing_version:
            raise StalePlan('timing_version_changed')
        if result['geometry_version'] != expected_geometry_version:
            raise StalePlan('geometry_version_changed')
        try:
            fingerprint = digest(result)
            if self._verified != fingerprint:
                check_timing(result)
                verify_timed(self._request, result)
                self._verified = fingerprint
        except (RuntimeError, ValueError, KeyError, TypeError, IndexError) as error:
            raise StalePlan(str(error)) from error
        return result

    def check_request(self, request):
        self._gate.accept(request.get('ticket'), request)
        if canonical(request) != canonical(self._request):
            raise StalePlan('issued_request_changed')


class FakeClock:
    def __init__(self):
        self.now_ns = 1_000_000_000

    def monotonic(self):
        return self.now_ns / 1e9

    def time_ns(self):
        return self.now_ns


class MockHandle:
    def __init__(self):
        self.accepted = True
        self.goal_id = SimpleNamespace(uuid=os.urandom(16))
        self.result = Future()
        self.cancel = None

    def get_result_async(self):
        return self.result

    def cancel_goal_async(self):
        self.cancel = Future()
        return self.cancel


class MockClient:
    def __init__(self, before_send):
        self.before_send = before_send
        self.pending = None
        self.handle = None
        self.sends = 0
        self.goals = []

    def send_goal_async(self, goal):
        self.before_send(goal)
        self.pending = Future()
        self.handle = None
        self.sends += 1
        self.goals.append(goal)
        return self.pending

    def accept(self):
        if self.pending is None or self.pending.done():
            raise RuntimeError('no pending goal to accept')
        self.handle = MockHandle()
        self.pending.set_result(self.handle)
        return self.handle


@dataclass
class Prepared:
    request: dict
    result: dict
    old_request: dict
    stages: list
    release_stage: object
    settings: object
    bounds: np.ndarray
    poses: np.ndarray
    source_segments: list


def _goal(segment, side):
    goal = FollowJointTrajectory.Goal()
    active = [6] if side == 'gripper' else list(range(6))
    goal.trajectory.joint_names = [NAMES[index] for index in active]
    for q, stamp in zip(segment['path'], segment['time_from_start_ns']):
        point = JointTrajectoryPoint()
        point.positions = [float(q[index]) for index in active]
        point.velocities = [0.0] * len(active)
        point.accelerations = [0.0] * len(active)
        point.time_from_start = Duration(nanoseconds=int(stamp)).to_msg()
        goal.trajectory.points.append(point)
    return goal


def _release_goal(segment, start_width):
    """Keep platform release times; start opening from the measured width."""
    goal = FollowJointTrajectory.Goal()
    goal.trajectory.joint_names = [NAMES[6]]
    original = [float(row[6]) for row in segment['path']]
    low, high = original[0], original[-1]
    if not (high - low > 0.0) or not (0.0 < start_width < high):
        raise ValueError('release_width_out_of_range')
    for value, stamp in zip(original, segment['time_from_start_ns']):
        point = JointTrajectoryPoint()
        point.positions = [start_width + (value - low) * (high - start_width) / (high - low)]
        point.velocities = [0.0]
        point.accelerations = [0.0]
        point.time_from_start = Duration(nanoseconds=int(stamp)).to_msg()
        goal.trajectory.points.append(point)
    return goal


def prepare(document, files):
    request, result = document['request'], document['result']
    check_timing(result)
    if request.get('template') != 'pick_place' or result.get('template') != 'pick_place' \
            or 'placement' not in request:
        raise RuntimeError('nine_stage_placement_required')
    old_request = old_request_from_generic(request)
    bounds = urdf_bounds(files['urdf'])
    geometry, poses = placement_cycle.placement_segments(old_request, result['legacy'], bounds)
    if [name for name, _ in geometry] != list(STAGES):
        raise RuntimeError('P5.3.2 placement_segments stage order changed')
    platform = {segment['name']: segment for segment in result['segments']}
    if [segment['name'] for segment in result['segments']] != list(STAGES):
        raise RuntimeError('platform nine-stage order changed')
    settings = ExecutionSettings()
    stages = []
    for name, path in geometry:
        pseg = platform[name]
        path = np.asarray(path, dtype=float)
        if path.shape != np.asarray(pseg['path'], dtype=float).shape or \
                not np.array_equal(path, np.asarray(pseg['path'], dtype=float)):
            raise RuntimeError(f'legacy/platform geometry differs: {name}')
        side = 'gripper' if name in ('preopen', 'close', 'release') else 'arm'
        target = path[-1].copy()
        stages.append(ExecutionStage(name=name, side=side, goal=_goal(pseg, side),
                                     start=path[0].copy(), target=target,
                                     seconds=pseg['duration_ns'] / 1e9))
    release_stage = next(stage for stage in stages if stage.name == 'release')
    return Prepared(request, result, old_request, stages, release_stage, settings, bounds, poses, geometry)


class Simulation:
    """One independent fake-clock session around the old GraspSession."""

    def __init__(self, prepared, plan_id=None, clock=None, *, gate=None,
                 expected_timing_version=None, expected_geometry_version=None):
        self.prepared = prepared
        self.clock = clock or FakeClock()
        self.clients = {side: MockClient(self._before_send) for side in ('arm', 'gripper')}
        self.record = {'completed': []}
        self.gate = gate
        self.expected_timing_version = expected_timing_version
        self.expected_geometry_version = expected_geometry_version
        request = prepared.request
        self.ticket = (plan_id or request.get('request_id') or 'plan',
                       request['ticket']['attempt_id'])
        self.session = None
        self._old_time = None
        self._old_measured = None
        self.stage_start_ns = None
        self.action_end_ns = None
        self.timeline = []
        self.close_contact_width = None

    def _validate(self):
        if not isinstance(self.gate, TimedGate):
            raise StalePlan('active_gate_required')
        self.gate.check_request(self.prepared.request)
        self.gate.accept(self.prepared.result, self.expected_timing_version, self.expected_geometry_version)

    def _before_send(self, goal):
        self._validate()
        index = self.session.index
        stage = self.session.steps[index]
        segment = self.prepared.result['segments'][index]
        side = 'gripper' if segment['name'] in ('preopen', 'close', 'release') else 'arm'
        start = np.array(segment['path'][0], dtype=float)
        if segment['name'] == 'release':
            start[6] = self.session.width
            expected = _release_goal(segment, self.session.width)
        else:
            expected = _goal(segment, side)
        if (stage.name != segment['name'] or stage.side != side or goal != expected
                or stage.seconds != segment['duration_ns'] / 1e9
                or not np.array_equal(stage.start, start)
                or not np.array_equal(stage.target, segment['path'][-1])):
            raise StalePlan('prepared_stage_changed')

    def __enter__(self):
        self._validate()
        self._old_time = grasp_session.time
        self._old_measured = grasp_session.measured_release
        grasp_session.time = self.clock
        release_stage = self.prepared.release_stage
        settings = self.prepared.settings
        require = pick_cycle.require
        release_segment = next(segment for segment in self.prepared.result['segments']
                               if segment['name'] == 'release')

        def platform_measured_release(stage, width, release_settings):
            require(stage.name == 'release' and width is not None and
                    release_stage.target[6] - width > release_settings.gripper_tolerance_m,
                    'insufficient_release_clearance')
            width = float(width)
            if abs(width - float(release_stage.start[6])) <= 1e-12:
                return release_stage
            start = release_stage.start.copy()
            start[6] = width
            return ExecutionStage('release', 'gripper', _release_goal(release_segment, width),
                                  start, release_stage.target.copy(), release_stage.seconds)

        grasp_session.measured_release = platform_measured_release
        self.session = grasp_session.GraspSession(
            self.ticket, list(self.prepared.stages), 'pick_place', settings, self.prepared.bounds,
            float(self.prepared.request['grasp_width']), self.clients, self.record)
        self.close_contact_width = float(self.session.model_width + settings.gripper_tolerance_m + 0.0005)
        return self

    def __exit__(self, exc_type, exc, traceback):
        grasp_session.time = self._old_time
        grasp_session.measured_release = self._old_measured

    @property
    def sends(self):
        return sum(client.sends for client in self.clients.values())

    def _samples(self, q, force, now, *, stale=False):
        q = np.asarray(q, dtype=float)
        if stale:
            stamps = [now - 400_000_000, now - 399_500_000, now - 399_000_000]
        else:
            stamps = [now - 200_000, now - 100_000, now]
        samples = [(int(stamp), q.copy()) for stamp in stamps]
        history = [(int(stamp), q.copy(), float(force)) for stamp in stamps]
        return samples, history

    def tick(self, q, force, advance=1_000_000, *, locked=True, exclusive=True, stale=False, health=True):
        if self.session.state not in ('stopped', 'complete'):
            try:
                self.gate.check_request(self.prepared.request)
            except StalePlan as error:
                self.stop(str(error))
                raise RuntimeError(self.session.reason) from error
        self.clock.now_ns += advance
        now = self.clock.now_ns
        samples, history = self._samples(q, force, now, stale=stale)
        stamps = {key: (now - 600_000_000 if not health else now - 100_000)
                  for key in pick_cycle.DIAGNOSTICS}
        self.session.tick(self.ticket, now, samples, history, locked=locked, exclusive=exclusive,
                          health=stamps)
        if self.session.state == 'stopped':
            self._revoke_current()
            raise RuntimeError(self.session.reason)

    def _start_force(self, name):
        return .55 if name in ('lift', 'transfer', 'lower', 'release') else 0.0

    def _target_force(self, name):
        return .55 if name in ('close', 'lift', 'transfer', 'lower') else 0.0

    def _start_q(self, stage):
        q = stage.start.copy()
        if self.session.width is not None:
            q[6] = self.session.width
        return q

    def start_current(self):
        name = self.session.moves[self.session.index]
        if self.session.phase == 'confirm':
            if not self.session.confirm(self.ticket, name):
                raise RuntimeError('operator confirmation was not accepted')
        stage = self.session.steps[self.session.index]
        self.tick(self._start_q(stage), self._start_force(name))
        if self.session.state == 'stopped':
            raise RuntimeError(self.session.reason)
        if self.session.phase != 'goal_response':
            raise RuntimeError(f'goal not sent: {name} phase {self.session.phase}')
        self.stage_start_ns = self.clock.now_ns
        self.sample_count = 0
        return name

    def accept_current(self):
        name = self.session.moves[self.session.index]
        stage = self.session.steps[self.session.index]
        if self.session.phase != 'goal_response':
            raise RuntimeError('not waiting for goal acceptance')
        handle = self.clients[stage.side].accept()
        self.tick(self._start_q(stage), self._start_force(name))
        if self.session.phase != 'result':
            raise RuntimeError(f'no result phase: {name} {self.session.phase}')
        return handle

    def _target_q(self, name, stage):
        q = stage.target.copy()
        if self.session.width is not None and name != 'release':
            q[6] = self.session.width
        return q

    def advance_to_fraction(self, fraction, *, contact=False):
        """Feed intermediate samples from the actual goal, including measured release."""
        if not 0 < fraction <= 1 or self.session.phase != 'result':
            raise RuntimeError('invalid_action_progress')
        stage = self.session.steps[self.session.index]
        points = stage.goal.trajectory.points
        times = [p.time_from_start.sec * 1_000_000_000 + p.time_from_start.nanosec for p in points]
        stop = round(times[-1] * fraction)
        elapsed = self.clock.now_ns - self.stage_start_ns
        if stop <= elapsed:
            raise RuntimeError('non_increasing_action_progress')
        stamps = set(range(elapsed + 100_000_000, stop, 100_000_000))
        stamps.update(t for t in times if elapsed < t <= stop)
        stamps.update(t for t in (round(times[-1] * part / 4) for part in (1, 2, 3)) if elapsed < t <= stop)
        stamps.add(stop)
        for stamp in sorted(stamps):
            index = min(bisect_right(times, stamp), len(times) - 1)
            u = (stamp - times[index - 1]) / (times[index] - times[index - 1])
            alpha = u ** 3 * (10 + u * (-15 + 6 * u))
            left = np.asarray(points[index - 1].positions)
            active = left + alpha * (np.asarray(points[index].positions) - left)
            q = self._start_q(stage)
            force = self._target_force(stage.name)
            if stage.side == 'arm':
                q[:6] = active
            else:
                q[6] = active[0]
                if stage.name == 'close':
                    force = 0.
                    if contact and q[6] <= self.close_contact_width:
                        q[6], force = self.close_contact_width, .55
            self.tick(q, force, advance=self.stage_start_ns + stamp - self.clock.now_ns)
            self.sample_count += 1
        return q

    def advance_action_clock(self, *, contact=False):
        self.advance_to_fraction(1., contact=contact)
        self.action_end_ns = self.clock.now_ns
        return self.action_end_ns

    def succeed_current(self, handle):
        name = self.session.moves[self.session.index]
        stage = self.session.steps[self.session.index]
        q = self._target_q(name, stage)
        self.advance_action_clock()
        handle.result.set_result(SimpleNamespace(status=GoalStatus.STATUS_SUCCEEDED,
                                                 result=SimpleNamespace(error_code=0)))
        self.tick(q, self._target_force(name))
        if self.session.state == 'stopped':
            raise RuntimeError(self.session.reason)
        self.tick(q, self._target_force(name))

    def complete_close(self, handle):
        if self.session.moves[self.session.index] != 'close':
            raise RuntimeError('not a close stage')
        name = 'close'
        stage = self.session.steps[self.session.index]
        q = self._start_q(stage)
        q[6] = self.close_contact_width
        contact_now = self.advance_action_clock(contact=True)
        history = []
        for i in range(8):
            stamp = int(contact_now - 220_000_000 + i * 220_000_000 / 7)
            history.append((stamp, q.copy(), .55))
        history[-1] = (int(contact_now), q.copy(), .55)
        samples = [(stamp, value) for stamp, value, _ in history[-3:]]
        self.clock.now_ns = contact_now
        self.action_end_ns = contact_now
        health = {key: contact_now - 100_000 for key in pick_cycle.DIAGNOSTICS}
        self.session.tick(self.ticket, contact_now, samples, history, locked=True, exclusive=True,
                          health=health)
        if self.session.contact is None:
            raise RuntimeError('close contact was not detected')
        handle.cancel.set_result(SimpleNamespace(
            return_code=0, goals_canceling=[SimpleNamespace(goal_id=handle.goal_id)]))
        handle.result.set_result(SimpleNamespace(status=GoalStatus.STATUS_CANCELED,
                                                 result=SimpleNamespace(error_code=0)))
        self.tick(q, .55)
        if self.session.state == 'stopped':
            raise RuntimeError(self.session.reason)
        self.tick(q, .55)

    def run_one(self):
        name = self.start_current()
        handle = self.accept_current()
        if name == 'close':
            self.complete_close(handle)
        else:
            self.succeed_current(handle)
        self.timeline.append({'name': name, 'start_ns': int(self.stage_start_ns),
                              'end_ns': int(self.action_end_ns), 'samples': self.sample_count})

    def run_until(self, name):
        while self.session.state != 'complete':
            if self.session.moves[self.session.index] == name:
                return name
            if self.session.state == 'stopped':
                raise RuntimeError(self.session.reason)
            self.run_one()
        raise RuntimeError('requested stage not reached: ' + name)

    def run_normal(self):
        while self.session.state != 'complete':
            if self.session.state == 'stopped':
                raise RuntimeError(self.session.reason)
            self.run_one()
        return self.session.state

    def stop(self, reason='operator_cancel'):
        self.session.stop(reason)
        self._revoke_current()

    def _revoke_current(self):
        if self.session.state == 'stopped' and self.gate.current() == self.prepared.request.get('ticket'):
            self.gate.revoke(self.session.reason)

    def hold_stopped(self, rounds=4):
        """Late feedback/results after a stop must not produce another send."""
        initial = (self.session.state, self.session.reason, self.session.index, self.sends)
        if self.session.state != 'stopped':
            raise RuntimeError('session is not stopped')
        # GraspSession transfers pending to a callback and clears its own
        # reference on stop. Resolve the original future held by the client.
        for client in self.clients.values():
            if client.pending is not None and not client.pending.done():
                late_handle = client.accept()
                if late_handle.cancel is None or self.session.result is not late_handle.result:
                    raise RuntimeError('late accepted goal was not cancelled')
        result_future = getattr(self.session, 'result', None)
        if isinstance(result_future, Future) and not result_future.done():
            result_future.set_result(SimpleNamespace(status=GoalStatus.STATUS_SUCCEEDED,
                                                     result=SimpleNamespace(error_code=0)))
        q = self._start_q(self.session.steps[min(self.session.index, len(self.session.steps) - 1)])
        for _ in range(rounds):
            self.clock.now_ns += 1_000_000
            samples, history = self._samples(q, .55, self.clock.now_ns)
            health = {key: self.clock.now_ns - 100_000 for key in pick_cycle.DIAGNOSTICS}
            self.session.tick(self.ticket, self.clock.now_ns, samples, history, locked=True,
                              exclusive=True, health=health)
            current = (self.session.state, self.session.reason, self.session.index, self.sends)
            if current != initial:
                raise RuntimeError(f'stopped session changed: {current}')
        return {'reason': self.session.reason, 'index': self.session.index, 'sends': self.sends}
