"""M4.4 offline nine-stage simulation using the locked P5.3.2 pure logic.

The old project modules are loaded from a read-only snapshot outside this
repository. Fake time, in-memory feedback and mock action clients replace all
ROS graph interaction. No action client, controller or hardware API is created.
"""
from __future__ import annotations

from concurrent.futures import Future
from dataclasses import dataclass
import json
import os
from pathlib import Path
import sys
from types import SimpleNamespace
import numpy as np

REFERENCE = Path(os.environ.get('P532_REFERENCE', str(Path.home() / 'work/reference/p532_f9617bee')))
if not (REFERENCE / 'yolo_arm_grasp').is_dir():
    raise RuntimeError(f'P5.3.2 read-only reference snapshot missing: {REFERENCE}')
if str(REFERENCE) not in sys.path:
    sys.path.insert(0, str(REFERENCE))

from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory
from rclpy.duration import Duration
from trajectory_msgs.msg import JointTrajectoryPoint
from yolo_arm_grasp import grasp_session, placement_cycle, pick_cycle
from yolo_arm_grasp.grasp_execution import ExecutionSettings, ExecutionStage
from yolo_arm_grasp.placement_plan import NAMES, STAGES

from m4_common import check_timing
from plan_gate import PlanGate, StalePlan
from run_m2 import old_request_from_generic, urdf_bounds


class TimedGate:
    """Ticket gate plus an explicit expected timing version."""

    def __init__(self):
        self._gate = PlanGate()

    def issue(self, request):
        self._gate.issue(request.get('ticket'))

    def revoke(self, reason='cancelled'):
        self._gate.revoke(reason)

    def current(self):
        return self._gate.current()

    def accept(self, result, expected_timing_version=None):
        if not isinstance(result, dict) or not isinstance(result.get('timing_version'), str) \
                or not result['timing_version']:
            raise StalePlan('missing_timing_version')
        ticket = result.get('ticket')
        if not isinstance(ticket, dict):
            raise StalePlan('missing_result_ticket')
        self._gate.accept(ticket, result)
        if expected_timing_version is not None and result['timing_version'] != expected_timing_version:
            raise StalePlan('timing_version_changed')
        check_timing(result)
        return result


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
    def __init__(self):
        self.pending = None
        self.handle = None
        self.sends = 0
        self.goals = []

    def send_goal_async(self, goal):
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
        if name == 'close':
            # The old executor stops closing when contact is detected. Keeping
            # its minimum-width target preserves that contact contract while
            # the goal points and all durations still come from the platform
            # timed segment (no old timed_goal call is made).
            target[6] = settings.close_target_width_m
        stages.append(ExecutionStage(name=name, side=side, goal=_goal(pseg, side),
                                     start=path[0].copy(), target=target,
                                     seconds=pseg['duration_ns'] / 1e9))
    release_stage = next(stage for stage in stages if stage.name == 'release')
    return Prepared(request, result, old_request, stages, release_stage, settings, bounds, poses, geometry)


class Simulation:
    """One independent fake-clock session around the old GraspSession."""

    def __init__(self, prepared, plan_id=None, clock=None):
        self.prepared = prepared
        self.clock = clock or FakeClock()
        self.clients = {'arm': MockClient(), 'gripper': MockClient()}
        self.record = {'completed': []}
        request = prepared.request
        self.ticket = (plan_id or request.get('request_id') or 'plan',
                       request['ticket']['attempt_id'])
        self.session = None
        self._old_time = None
        self._old_measured = None

    def __enter__(self):
        self._old_time = grasp_session.time
        self._old_measured = grasp_session.measured_release
        grasp_session.time = self.clock
        self._old_measured = grasp_session.measured_release
        release_stage = self.prepared.release_stage
        settings = self.prepared.settings
        require = pick_cycle.require

        def platform_measured_release(stage, width, release_settings):
            require(stage.name == 'release' and width is not None and
                    release_stage.target[6] - width > release_settings.gripper_tolerance_m,
                    'insufficient_release_clearance')
            require(abs(float(width) - float(release_stage.start[6])) <= release_settings.gripper_tolerance_m,
                    'platform_release_width_mismatch')
            return release_stage

        grasp_session.measured_release = platform_measured_release
        self.session = grasp_session.GraspSession(
            self.ticket, list(self.prepared.stages), 'pick_place', settings, self.prepared.bounds,
            float(self.prepared.request['grasp_width']), self.clients, self.record)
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
        self.clock.now_ns += advance
        now = self.clock.now_ns
        samples, history = self._samples(q, force, now, stale=stale)
        stamps = {key: (now - 600_000_000 if not health else now - 100_000)
                  for key in pick_cycle.DIAGNOSTICS}
        self.session.tick(self.ticket, now, samples, history, locked=locked, exclusive=exclusive,
                          health=stamps)
        if self.session.state == 'stopped':
            raise RuntimeError(self.session.reason)

    def _start_force(self, name):
        return .55 if name in ('close', 'lift', 'transfer', 'lower', 'release') else 0.0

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

    def succeed_current(self, handle):
        name = self.session.moves[self.session.index]
        stage = self.session.steps[self.session.index]
        q = self._target_q(name, stage)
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
        q[6] = float(self.session.model_width)
        contact_now = self.clock.now_ns + 220_000_000
        history = []
        for i in range(8):
            stamp = int(contact_now - 220_000_000 + i * 220_000_000 / 7)
            history.append((stamp, q.copy(), .55))
        history[-1] = (int(contact_now), q.copy(), .55)
        samples = [(stamp, value) for stamp, value, _ in history[-3:]]
        self.clock.now_ns = contact_now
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
