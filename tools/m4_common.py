"""Shared M4 helpers: model limits, timing references and timed requests."""
from copy import deepcopy
import json
import math
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
import yaml

from check_m0 import check, model as base_model
from mtc_common import with_ticket

TIMING = {'defaults': {'velocity_scale': .4, 'acceleration_scale': .3},
          'overrides': {'transfer': {'velocity_scale': .2}}}


def model():
    files = base_model()
    config = Path(get_package_share_directory('agx_arm_moveit')) / 'config'
    files['joint_limits'] = yaml.safe_load((config / 'joint_limits.yaml').read_text())['joint_limits']
    return files


def timed(request, timing, label, revision='m4'):
    request = deepcopy(request)
    request.pop('ticket', None)
    request['timing'] = deepcopy(timing)
    return with_ticket(request, label, revision)


def reference_times(result, segment):
    """Independent Python comparison using old pick_cycle.timed_goal constants."""
    names = result['joint_names']
    limits = result['timing_limits']
    times = [0]
    clock = 0
    for previous, current in zip(segment['path'], segment['path'][1:]):
        seconds = 0.0
        for index, name in enumerate(names):
            delta = abs(current[index] - previous[index])
            if delta == 0.0:
                continue
            vmax = limits[name]['velocity'] * segment['velocity_scale']
            amax = limits[name]['acceleration'] * segment['acceleration_scale']
            seconds = max(seconds, 1.875 * delta / vmax, math.sqrt(5.774 * delta / amax))
        clock += math.ceil(max(0.02, seconds) * 1e9)
        times.append(clock)
    return times


def check_timing(result):
    check(result.get('status') == 'planned' and result.get('executable') is False, 'not a timed plan')
    check(result.get('timing_algorithm') == 'quintic_zero_end_v1', 'unknown timing algorithm')
    check(result.get('timing_limits_source') == 'robot_model', 'unexpected limit source')
    check(result.get('minimum_step_ns') == 20000000, 'unexpected minimum step')
    check(isinstance(result.get('timing_version'), str) and result['timing_version'], 'missing time version')
    check(isinstance(result.get('geometry_version'), str) and result['geometry_version'], 'missing geometry version')
    limits = result['timing_limits']
    check(limits['joint1'] == {'velocity': 5.0, 'acceleration': 5.0}, 'joint1 model limits changed')
    check(limits['gripper'] == {'velocity': 1.0, 'acceleration': 1.0}, 'gripper model limits changed')
    total = 0
    rows = []
    for segment in result['segments']:
        times = segment.get('time_from_start_ns', [])
        duration = segment.get('duration_ns')
        check(all(type(x) is int for x in times) and type(duration) is int, 'invalid_timing_sequence')
        for key in ('velocity_scale', 'acceleration_scale'):
            value = segment.get(key)
            check(type(value) in (int, float) and math.isfinite(value) and 0 < value <= 1,
                  'invalid_timing_scale')
        check(len(times) == len(segment['path']) and len(times) >= 2, 'time/path length mismatch')
        check(times[0] == 0 and all(a < b for a, b in zip(times, times[1:])), 'time not increasing')
        check(times[-1] == duration and duration > 0, 'segment duration mismatch')
        check(times == reference_times(result, segment), f"reference timing mismatch: {segment['name']}")
        for previous, current, end, begin in zip(segment['path'], segment['path'][1:], times[1:], times):
            dt = (end - begin) * 1e-9
            for index, name in enumerate(result['joint_names']):
                delta = abs(current[index] - previous[index])
                if delta == 0.0:
                    continue
                velocity = limits[name]['velocity'] * segment['velocity_scale']
                acceleration = limits[name]['acceleration'] * segment['acceleration_scale']
                check(1.875 * delta / dt <= velocity * (1 + 1e-9), 'velocity bound exceeded')
                check(5.773502691896258 * delta / (dt * dt) <= acceleration * (1 + 1e-9),
                      'acceleration bound exceeded')
        total += duration
        rows.append({'name': segment['name'], 'duration_ns': duration,
                     'reference_ns': times[-1], 'velocity_scale': segment['velocity_scale'],
                     'acceleration_scale': segment['acceleration_scale'],
                     'velocity_scale_source': segment['velocity_scale_source'],
                     'acceleration_scale_source': segment['acceleration_scale_source']})
    check(result.get('total_duration_ns') == total, 'total duration mismatch')
    return rows
