"""P5.3.2 state machine against private, synthetic ROS 2 action servers only."""
from copy import deepcopy
import json
from pathlib import Path
import sys
import time
from uuid import uuid4

import numpy as np
import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.task import Future
from control_msgs.action import FollowJointTrajectory as Trajectory

from ament_index_python.packages import get_package_prefix
from check_m0 import check
from check_m4_preview import timed_full
from m4_common import model
from m4_sim import Simulation, STAGES, grasp_session, pick_cycle
from m5_adapter import Review, isolated
from mtc_common import digest
from run_m5 import save


class Loopback:
    """An unguessable test endpoint. Only the harness can finish a goal."""

    def __init__(self, node, side, path):
        isolated()
        self.node = node
        self.side = side
        self.active = None
        self.received = []
        self.sends = 0
        self.server = ActionServer(node, Trajectory, path, self.execute,
                                   callback_group=ReentrantCallbackGroup(),
                                   cancel_callback=lambda _: CancelResponse.ACCEPT)
        self.client = ActionClient(node, Trajectory, path)
        check(self.client.wait_for_server(timeout_sec=5.), 'private action server not found')

    def wait(self, predicate):
        deadline = time.monotonic() + 5.
        while not predicate():
            check(time.monotonic() < deadline, 'private action timeout')
            rclpy.spin_once(self.node, timeout_sec=.01)

    async def execute(self, handle):
        self.active = handle
        self.completion = Future()
        await self.completion
        if handle.is_cancel_requested:
            handle.canceled()
        else:
            handle.succeed()
        self.active = None
        return Trajectory.Result(error_code=0)

    def send_goal_async(self, goal):
        self.guard(self.side, goal)
        check(self.active is None, 'overlapping goals')
        self.received = []
        self.sends += 1
        self.pending = self.client.send_goal_async(goal, feedback_callback=self.received.append)
        return self.pending

    def sample(self, positions):
        msg = Trajectory.Feedback()
        msg.joint_names = self.active.request.trajectory.joint_names
        msg.actual.positions = [float(x) for x in positions]
        count = len(self.received)
        self.active.publish_feedback(msg)
        self.wait(lambda: len(self.received) > count)
        frame = self.received[-1]
        check(bytes(frame.goal_id.uuid) == bytes(self.active.goal_id.uuid)
              and frame.feedback.joint_names == msg.joint_names, 'foreign feedback')
        return frame.feedback.actual.positions

    def finish(self, session, cancel=False):
        if cancel:
            self.wait(lambda: session.cancel is not None and session.cancel.done()
                      and self.active.is_cancel_requested)
        self.completion.set_result(True)
        self.wait(lambda: session.result.done() and self.active is None)

    def destroy(self):
        self.client.destroy()
        self.server.destroy()


class Trial(Simulation):
    """Use P5.3.2 execution_stages and measured_release without M4 time substitution."""

    def __init__(self, review, clients):
        super().__init__(review.prepared, gate=review.gate,
                         expected_timing_version=review.versions[0],
                         expected_geometry_version=review.versions[1])
        self.review = review
        self.clients = clients
        for client in clients.values():
            client.guard = self.guard

    def __enter__(self):
        self.review.validate()
        p = self.prepared
        self.session = grasp_session.GraspSession(self.ticket, deepcopy(p.stages), 'pick_place',
                                                 p.settings, p.bounds, float(p.request['grasp_width']),
                                                 self.clients, self.record)
        self._old_time = grasp_session.time
        grasp_session.time = self.clock
        return self

    def __exit__(self, *args):
        grasp_session.time = self._old_time

    def guard(self, side, goal):
        expected = self.review.expected(self.session.index, self.session.width)
        stage = self.session.steps[self.session.index]
        check(not any(c.active for c in self.clients.values()), 'another stage active')
        check(side == expected.side and goal == expected.goal and stage.name == expected.name
              and stage.seconds == expected.seconds and np.array_equal(stage.start, expected.start)
              and np.array_equal(stage.target, expected.target), 'unreviewed_goal')

    def begin(self):
        if self.session.phase == 'confirm':
            stage = self.session.steps[self.session.index]
            before = self.sends
            self.tick(self._start_q(stage), self._start_force(stage.name))
            check(self.sends == before and self.session.phase == 'confirm', 'confirmation bypassed')
        name = self.start_current()
        stage = self.session.steps[self.session.index]
        client = self.clients[stage.side]
        client.wait(lambda: self.session.pending.done() and client.active is not None)
        self.tick(self._start_q(stage), self._start_force(name))
        check(self.session.phase == 'result' and client.active.request == stage.goal
              and bytes(client.active.goal_id.uuid) == bytes(self.session.handle.goal_id.uuid),
              'action goal changed on wire')
        return client, stage

    def complete_stage(self):
        client, stage = self.begin()
        q = self._target_q(stage.name, stage)
        force = self._target_force(stage.name)
        contact = stage.name == 'close'
        if contact:
            # A synthetic obstruction, never a width command to hardware.
            q[6] = self.session.model_width + .001
        axes = slice(0, 6) if stage.side == 'arm' else slice(6, 7)
        q[axes] = client.sample(q[axes])
        self.clock.now_ns += round(stage.seconds * 1e9)
        if contact:
            now = self.clock.now_ns
            history = [(now - i * 30_000_000, q.copy(), force) for i in range(7, -1, -1)]
            self.session.tick(self.ticket, now, [(t, v) for t, v, _ in history[-3:]], history,
                              locked=True, exclusive=True, health={k: now for k in pick_cycle.DIAGNOSTICS})
            check(self.session.contact is not None, 'missing contact cancellation')
        client.finish(self.session, cancel=contact)
        self.tick(q, force)
        self.tick(q, force)
        check(self.record['completed'][-1] == stage.name, 'stage did not settle')
        return dict(stage=stage.name, duration_s=stage.seconds, feedback=q.tolist(),
                    status=self.record['events'][-1]['state'], cancelled_at_contact=contact)


def exercise(node, document, files):
    path = '/mtc_private_' + uuid4().hex
    clients = {s: Loopback(node, s, path + '/' + s) for s in ('arm', 'gripper')}

    def trial():
        return Trial(Review(document['request'], document['result'], files), clients)

    try:
        with trial() as sim:
            events = [sim.complete_stage() for _ in STAGES]
            confirmed = [e['stage'] for e in sim.record['events'] if e['state'] == 'operator_confirmed']
            check(sim.session.state == 'complete' and sim.sends == 9 and not sim.session.attached
                  and sim.record['completed'] == list(STAGES) and confirmed == ['transfer', 'release', 'retreat'],
                  'incomplete loopback')
            check(sim.session.steps[7].start[6] == events[3]['feedback'][6], 'release width mismatch')
        result = dict(executable=False, synthetic_confirmations=confirmed, stages=events,
                      timing_source='p532', normal_sends=9, faults={})
        for fault, reason in [('changed', 'unreviewed_goal'), ('revoked', 'cancelled'),
                              ('stale', 'stale_feedback'), ('timeout', 'result_timeout')]:
            with trial() as sim:
                before = sim.sends
                if fault == 'changed':
                    sim.session.steps[0].goal.trajectory.points[-1].positions[0] += .001
                else:
                    client, stage = sim.begin()
                    if fault == 'revoked':
                        sim.gate.revoke('cancelled')
                    if fault == 'timeout':
                        sim.clock.now_ns = round(sim.session.deadline * 1e9) + 1
                try:
                    if fault == 'changed':
                        sim.start_current()
                    else:
                        sim.tick(stage.start, 0., stale=fault == 'stale')
                except RuntimeError as error:
                    check(str(error) == reason, 'unexpected stop: ' + str(error))
                else:
                    raise RuntimeError('fault accepted: ' + fault)
                if fault != 'changed':
                    client.finish(sim.session, cancel=True)
                    check(sim.session.stop_finished(), 'cancel did not terminate')
                held = sim.hold_stopped()
                check(held['reason'] == reason and held['index'] == 0
                      and sim.sends - before == int(fault != 'changed'), 'stop did not latch')
                result['faults'][fault] = dict(reason=reason, sends=sim.sends - before)
        return result
    finally:
        for client in clients.values():
            client.destroy()


def main(case):
    isolated()
    document = json.loads((case / '9ef495e0.mtc.json').read_text())
    report = json.loads((case / 'comparison.json').read_text())
    check(report['cases']['9ef495e0']['request_sha256'] == document['request']['ticket']['scene_sha256'],
          'input changed')
    check(report['cases']['9ef495e0']['review_sha256'] == digest(document), 'review changed')
    rclpy.init(args=[])
    node = rclpy.create_node('mtc_loopback_' + uuid4().hex, use_global_arguments=False)
    try:
        preview = Path(get_package_prefix('mtc_pick_place')) / 'lib/mtc_pick_place/m2_preview'
        timed_full(preview, case / '9ef495e0.mtc.json', case)
        result = exercise(node, document, model())
        save(case / 'loopback.json', result)
        print('M5 LOOPBACK PASS', result['normal_sends'], result['faults'])
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main(Path(sys.argv[1]))
