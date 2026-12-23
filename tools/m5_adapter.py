"""Compare MTC geometry with the locked P5.3.2 executor in isolation."""
from copy import deepcopy
from dataclasses import replace
import os
import socket

import numpy as np

from check_m0 import check
from m4_sim import TimedGate, STAGES, prepare
from yolo_arm_grasp.grasp_execution import execution_stages, measured_release


def isolated():
    for kind in ('net', 'ipc'):
        host = os.environ.get('HOST_' + kind.upper())
        check(host and host != os.readlink('/proc/self/ns/' + kind), 'private namespace required')
    check(socket.if_nameindex() == [(1, 'lo')] and os.getenv('ROS_DOMAIN_ID') == '96'
          and os.getenv('ROS_LOCALHOST_ONLY') == '1', 'use bash tools/check_m5.bash')


def stamp(point):
    return point.time_from_start.sec * 1_000_000_000 + point.time_from_start.nanosec


class Review:
    """One issued request and reviewed result. Provides comparison stages only."""

    def __init__(self, request, result, files):
        isolated()
        self.gate = TimedGate()
        self.gate.issue(request)
        self.versions = (result['timing_version'], result['geometry_version'])
        self.gate.accept(result, *self.versions)
        source = prepare(dict(request=deepcopy(request), result=deepcopy(result)), files)
        # Use the actual P5.3.2 builder, including its active-close target.
        # It expects all nine stages. Limit scope only after checking the full plan.
        stages = execution_stages(source.old_request, source.result['legacy'], source.bounds,
                                  'pick_place', source.settings)
        check([s.name for s in stages] == list(STAGES), 'executor order mismatch')
        self.comparison = []
        for old, mtc in zip(stages, source.stages):
            points = old.goal.trajectory.points
            times = [stamp(p) for p in points]
            axes = slice(6, 7) if old.side == 'gripper' else slice(0, 6)
            check(old.side == mtc.side and old.goal.trajectory.joint_names == mtc.goal.trajectory.joint_names,
                  'executor joint mapping mismatch')
            check(len(times) >= 2 and times[0] == 0 and all(b > a for a, b in zip(times, times[1:]))
                  and times[-1] == round(old.seconds * 1e9), 'executor time mismatch')
            check(np.array_equal(old.start, mtc.start) and np.array_equal(points[0].positions, old.start[axes])
                  and np.array_equal(points[-1].positions, old.target[axes]), 'executor endpoints changed')
            if old.name != 'close':
                check(np.array_equal(old.target, mtc.target), 'unexpected executor target change')
            else:
                check(old.target[6] == source.settings.close_target_width_m < mtc.target[6],
                      'active_close_contract_changed')
            self.comparison.append(dict(stage=old.name, p532_ns=times[-1], mtc_ns=round(mtc.seconds * 1e9),
                                        p532_target=old.target.tolist(), mtc_target=mtc.target.tolist()))
        self.original = deepcopy(stages)
        self.prepared = replace(source, stages=stages, release_stage=stages[STAGES.index('release')])

    def validate(self):
        self.gate.check_request(self.prepared.request)
        self.gate.accept(self.prepared.result, *self.versions)

    def expected(self, index, width):
        self.validate()
        stage = self.original[index]
        if stage.name == 'release':
            return measured_release(stage, width, self.prepared.settings)
        return stage
