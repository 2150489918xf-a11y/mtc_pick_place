#!/usr/bin/env python3
"""Preview one already-planned MTC pick-place result in RViz.

Display only: this node publishes /joint_states and RViz markers in the
isolated domain 96. It never publishes controller commands or action goals.
"""
import json
import math
import os
import sys
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import Point
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray

COLORS = [
    (0.16, 0.72, 1.00), (0.96, 0.60, 0.10), (0.20, 0.85, 0.66),
    (0.95, 0.35, 0.35), (0.67, 0.41, 1.00), (0.10, 0.85, 0.80),
    (0.45, 0.90, 0.30), (0.95, 0.85, 0.20), (0.90, 0.30, 0.75),
]
GROUPS = [
    ('pick', ['preopen', 'pregrasp', 'approach', 'close', 'attach']),
    ('carry', ['lift', 'transfer']),
    ('place', ['lower', 'detach', 'release', 'retreat']),
]
BUSINESS_TO_LEAVES = {
    'preopen': ('preopen',), 'pregrasp': ('pregrasp',), 'approach': ('approach',),
    'close': ('close',), 'attach': ('attach',), 'lift': ('liftoff', 'lift'),
    'transfer': ('transfer',), 'lower': ('lower', 'touchdown'),
    'detach': ('detach',), 'release': ('release',), 'retreat': ('retreat',),
}
MOTION = {'preopen', 'pregrasp', 'approach', 'close', 'lift', 'transfer', 'lower', 'release', 'retreat'}


def validate_timing(result):
    """Return True for a complete M4 timing, False for historical untimed plans.

    A partial, malformed or out-of-bound timing is rejected instead of being
    presented as a timed plan. Only the platform's documented M4 algorithm is
    accepted by this preview.
    """
    top = {'timing_version', 'geometry_version', 'timing_algorithm', 'timing_limits',
           'timing_limits_source', 'minimum_step_ns', 'minimum_step_source', 'total_duration_ns'}
    fields = {'time_from_start_ns', 'duration_ns', 'velocity_scale', 'acceleration_scale',
              'velocity_scale_source', 'acceleration_scale_source'}
    segments = result.get('segments') or []
    has_time = bool(top.intersection(result) or any(fields.intersection(s) for s in segments))
    if result.get('status') != 'planned':
        if has_time:
            raise ValueError('timing_on_non_planned_result')
        return False
    if not isinstance(segments, list) or not segments:
        raise ValueError('missing_segments')
    if not has_time:
        return False
    if not top.issubset(result):
        raise ValueError('partial_timing_metadata')
    if not all(fields.issubset(segment) for segment in segments):
        raise ValueError('partial_timing_segments')
    if result.get('timing_algorithm') != 'quintic_zero_end_v1':
        raise ValueError('unknown_timing_algorithm')
    if not isinstance(result.get('timing_version'), str) or not result['timing_version']:
        raise ValueError('missing_timing_version')
    if not isinstance(result.get('geometry_version'), str) or not result['geometry_version']:
        raise ValueError('missing_geometry_version')
    limits = result.get('timing_limits')
    joint_names = result.get('joint_names')
    if (not isinstance(limits, dict) or not isinstance(joint_names, list) or len(joint_names) != 7
            or any(name not in limits for name in joint_names)):
        raise ValueError('invalid_timing_limits')
    total = 0
    for segment in segments:
        times = segment.get('time_from_start_ns')
        path = segment.get('path')
        duration = segment.get('duration_ns')
        if (not isinstance(times, list) or not isinstance(path, list) or len(times) != len(path) or len(times) < 2
                or not all(type(t) is int for t in times) or times[0] != 0
                or any(a >= b for a, b in zip(times, times[1:]))
                or type(duration) is not int or duration != times[-1] or duration <= 0):
            raise ValueError('invalid_timing_sequence')
        velocity_scale, acceleration_scale = segment.get('velocity_scale'), segment.get('acceleration_scale')
        if (type(velocity_scale) not in (int, float) or type(acceleration_scale) not in (int, float)
                or not all(math.isfinite(value) and 0.0 < value <= 1.0
                           for value in (velocity_scale, acceleration_scale))):
            raise ValueError('invalid_timing_scale')
        for previous, current in zip(path, path[1:]):
            if not all(type(value) in (int, float) and math.isfinite(value) for value in previous + current):
                raise ValueError('invalid_timing_path')
        for previous, current, start_time, end_time in zip(path, path[1:], times, times[1:]):
            dt = end_time - start_time
            for index, name in enumerate(joint_names):
                delta = abs(current[index] - previous[index])
                if delta == 0.0:
                    continue
                limit = limits[name]
                velocity = float(limit['velocity']) * velocity_scale
                acceleration = float(limit['acceleration']) * acceleration_scale
                if 1.875 * delta / (dt * 1e-9) > velocity * (1 + 1e-9):
                    raise ValueError('timing_velocity_bound')
                if 5.773502691896258 * delta / ((dt * 1e-9) ** 2) > acceleration * (1 + 1e-9):
                    raise ValueError('timing_acceleration_bound')
        total += duration
    if result.get('total_duration_ns') != total:
        raise ValueError('timing_total_mismatch')
    return True


def validate_ticket(document):
    request = document.get('request') or {}
    result = document.get('result') or {}
    request_ticket, result_ticket = request.get('ticket'), result.get('ticket')
    timed = validate_timing(result)
    if request_ticket is not None or result_ticket is not None:
        if not isinstance(request_ticket, dict) or not isinstance(result_ticket, dict) or request_ticket != result_ticket:
            raise ValueError('ticket_mismatch')
    if result.get('status') == 'planned':
        request_has_timing = 'timing' in request
        if request_has_timing != timed:
            raise ValueError('timing_request_mismatch')
    if timed:
        from mtc_common import verify_timed
        verify_timed(request, result)
    return timed


def read_plan_file(path):
    with open(path, encoding='utf-8') as stream:
        document = json.load(stream)
    return document, validate_ticket(document)


def quat_from_matrix(rotation):
    trace = rotation[0][0] + rotation[1][1] + rotation[2][2]
    if trace > 0.0:
        s = math.sqrt(trace + 1.0) * 2.0
        w = 0.25 * s
        x = (rotation[2][1] - rotation[1][2]) / s
        y = (rotation[0][2] - rotation[2][0]) / s
        z = (rotation[1][0] - rotation[0][1]) / s
    elif rotation[0][0] > rotation[1][1] and rotation[0][0] > rotation[2][2]:
        s = math.sqrt(1.0 + rotation[0][0] - rotation[1][1] - rotation[2][2]) * 2.0
        w = (rotation[2][1] - rotation[1][2]) / s
        x = 0.25 * s
        y = (rotation[0][1] + rotation[1][0]) / s
        z = (rotation[0][2] + rotation[2][0]) / s
    elif rotation[1][1] > rotation[2][2]:
        s = math.sqrt(1.0 + rotation[1][1] - rotation[0][0] - rotation[2][2]) * 2.0
        w = (rotation[0][2] - rotation[2][0]) / s
        x = (rotation[0][1] + rotation[1][0]) / s
        y = 0.25 * s
        z = (rotation[1][2] + rotation[2][1]) / s
    else:
        s = math.sqrt(1.0 + rotation[2][2] - rotation[0][0] - rotation[1][1]) * 2.0
        w = (rotation[1][0] - rotation[0][1]) / s
        x = (rotation[0][2] + rotation[2][0]) / s
        y = (rotation[1][2] + rotation[2][1]) / s
        z = 0.25 * s
    return [x, y, z, w]


def matrix_pose(matrix):
    position = [float(matrix[0][3]), float(matrix[1][3]), float(matrix[2][3])]
    rotation = [[float(matrix[r][c]) for c in range(3)] for r in range(3)]
    return position, quat_from_matrix(rotation)


def pose7_pose(values):
    return [float(v) for v in values[:3]], [float(v) for v in values[3:7]]


def quat_multiply(a, b):
    return [
        a[3] * b[0] + a[0] * b[3] + a[1] * b[2] - a[2] * b[1],
        a[3] * b[1] - a[0] * b[2] + a[1] * b[3] + a[2] * b[0],
        a[3] * b[2] + a[0] * b[1] - a[1] * b[0] + a[2] * b[3],
        a[3] * b[3] - a[0] * b[0] - a[1] * b[1] - a[2] * b[2],
    ]


def rotate(q, v):
    x, y, z, w = q
    tx = 2.0 * (y * v[2] - z * v[1])
    ty = 2.0 * (z * v[0] - x * v[2])
    tz = 2.0 * (x * v[1] - y * v[0])
    return [v[0] + w * tx + (y * tz - z * ty),
            v[1] + w * ty + (z * tx - x * tz),
            v[2] + w * tz + (x * ty - y * tx)]


def compose(hand_pose, local_matrix):
    hp, hq = pose7_pose(hand_pose)
    lp, lq = matrix_pose(local_matrix)
    r = rotate(hq, lp)
    return [hp[0] + r[0], hp[1] + r[1], hp[2] + r[2]], quat_multiply(hq, lq)


def label_position(middle, side, occupied):
    # Project onto the right/up axes of the default m2_preview.rviz orbit.
    # Offset annotations only, never the underlying trajectory.
    yaw, pitch = -.9, .62
    right = (-math.sin(yaw), math.cos(yaw))
    x = middle.x + side * .145 * right[0]
    y = middle.y + side * .145 * right[1]
    z = middle.z + .045
    u = x * right[0] + y * right[1]
    v = (y * right[0] - x * right[1]) * math.sin(pitch) + z * math.cos(pitch)
    while any(abs(u - a) < .145 and abs(v - b) < .033 for a, b in occupied):
        z += .045
        v += .045 * math.cos(pitch)
    occupied.append((u, v))
    edge = Point(x=x - side * .055 * right[0], y=y - side * .055 * right[1], z=z)
    return [x, y, z], edge


class Preview(Node):
    def __init__(self):
        super().__init__('preview', namespace='mtc_preview')
        if os.environ.get('ROS_DOMAIN_ID') != '96' or os.environ.get('ROS_LOCALHOST_ONLY') != '1':
            raise RuntimeError('preview requires isolated ROS_DOMAIN_ID=96 and ROS_LOCALHOST_ONLY=1')
        self.declare_parameter('plan_file', '')
        self.declare_parameter('display_period_ms', 20)
        self.declare_parameter('playback_speed', 1.0)
        path = self.get_parameter('plan_file').value
        if not isinstance(path, str) or not path:
            raise RuntimeError('plan_file parameter is required')
        document, timed = read_plan_file(path)
        self.playback_speed = float(self.get_parameter('playback_speed').value)
        if not math.isfinite(self.playback_speed) or self.playback_speed <= 0.0:
            raise RuntimeError('playback_speed must be finite and positive')
        self.period = max(1, min(500, int(self.get_parameter('display_period_ms').value))) / 1000.0

        self.tree_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                   reliability=ReliabilityPolicy.RELIABLE)
        self.tree_publisher = self.create_publisher(String, 'task_tree', self.tree_qos)
        self.status_publisher = self.create_publisher(String, 'status', self.tree_qos)
        self.marker_publisher = self.create_publisher(MarkerArray, 'markers', 10)
        self.joint_publisher = self.create_publisher(JointState, '/joint_states', 10)
        self.create_subscription(String, 'command', self.command, 10)

        self._set_document(path, document, timed)
        self.timer = self.create_timer(self.period, self.tick)
        self.scene_timer = self.create_timer(1.0, self.refresh)
        self.publish_tree()
        self.refresh()
        self.publish_status('ready')
        self.get_logger().info(
            f"plan {path}: {self.result.get('status')} {self.result.get('failed_stage', '')} "
            f"{self.result.get('reason', '')}")

    def _set_document(self, path, document, timed):
        self.request = document['request']
        self.result = document['result']
        self.plan_file = path
        self.timed = timed
        ticket = self.request.get('ticket')
        self.plan_id = (ticket.get('attempt_id') if isinstance(ticket, dict)
                        and isinstance(ticket.get('attempt_id'), str) and ticket['attempt_id'] else str(path))
        self.segments = self.result.get('segments', [])
        self.stage_index = {segment['name']: segment for segment in self.segments}
        # Failed Piper plans have no result joint_names but retain the input state.
        self.joint_names = self.result.get('joint_names') or [f'joint{i}' for i in range(1, 7)] + ['gripper']
        self.current_joints = self.segments[0]['path'][0] if self.segments else self.request['start']
        self.queue = []
        self.queue_position = 0
        self.timed_queue = []
        self.timed_index = 0
        self.timed_start = 0.0
        self.playing_stage = ''
        self.play_mode = ''
        self.current_dynamic = self.dynamic_pose()

    def stamp(self):
        return self.get_clock().now().to_msg()

    def marker(self, namespace, identifier, kind, position, orientation, scale, color, alpha=0.8,
               points=None, text=''):
        marker = Marker()
        marker.header.frame_id = 'base_link'
        marker.header.stamp = self.stamp()
        marker.ns = namespace
        marker.id = identifier
        marker.type = kind
        marker.action = Marker.ADD
        marker.pose.position.x, marker.pose.position.y, marker.pose.position.z = position
        marker.pose.orientation.x, marker.pose.orientation.y = orientation[0], orientation[1]
        marker.pose.orientation.z, marker.pose.orientation.w = orientation[2], orientation[3]
        marker.scale.x, marker.scale.y, marker.scale.z = scale
        marker.color.r, marker.color.g, marker.color.b, marker.color.a = color[0], color[1], color[2], alpha
        if points:
            marker.points = points
        if text:
            marker.text = text
        return marker

    def target_scale(self):
        target = self.request['target']
        if target.get('shape', 'cylinder') == 'cylinder':
            return (float(target['diameter']), float(target['diameter']), float(target['height'])), Marker.CYLINDER
        return tuple(float(v) for v in target['size']), Marker.CUBE

    def scene_markers(self):
        markers = []
        support = self.request['scene']['support']
        position, quaternion = matrix_pose(support['pose'])
        markers.append(self.marker('scene', 1, Marker.CUBE, position, quaternion,
                                   tuple(float(v) for v in support['size']), (0.25, 0.53, 0.84), 0.38))
        for index, box in enumerate(self.request['scene'].get('obstacles', [])):
            position, quaternion = matrix_pose(box['pose'])
            markers.append(self.marker('scene', 10 + index, Marker.CUBE, position, quaternion,
                                       tuple(float(v) for v in box['size']), (1.0, 0.24, 0.22), 0.55))
        target = self.request['target']
        scale, kind = self.target_scale()
        top = float(scale[2]) / 2.0 + 0.035
        if 'placement' in self.request:
            position, quaternion = matrix_pose(self.request['placement']['object'])
            markers.append(self.marker('destination', 20, kind, position, quaternion, scale,
                                       (0.15, 0.85, 1.0), 0.35))
            markers.append(self.marker('destination', 21, Marker.TEXT_VIEW_FACING,
                                       [position[0], position[1], position[2] + top],
                                       [0.0, 0.0, 0.0, 1.0], (0.02, 0.02, 0.02), (0.15, 0.85, 1.0), 1.0,
                                       text='B'))
        if self.result.get('status') == 'planned':
            labels = []
            for index, segment in enumerate(self.segments):
                hands = segment.get('hands') or []
                points = []
                tcp = self.request.get('tcp')
                for hand in hands:
                    if tcp:
                        position, _ = compose(hand, tcp)
                    else:
                        position, _ = pose7_pose(hand)
                    points.append((position, None))
                polyline = []
                for position, _ in points:
                    point = Point()
                    point.x, point.y, point.z = position
                    polyline.append(point)
                color = COLORS[index % len(COLORS)]
                markers.append(self.marker('path', 100 + index, Marker.LINE_STRIP,
                                           [0.0, 0.0, 0.0], [0.0, 0.0, 0.0, 1.0],
                                           (0.004, 0.004, 0.004), color, 0.75, points=polyline))
                if polyline:
                    middle = polyline[len(polyline) // 2]
                    side = 1 if index < len(self.segments) / 2 else -1
                    position, edge = label_position(middle, side, labels)
                    markers.append(self.marker('leader', 400 + index, Marker.LINE_LIST,
                                               [0., 0., 0.], [0., 0., 0., 1.], (.0015, .0015, .0015),
                                               color, .8, points=[middle, edge]))
                    markers.append(self.marker('stage_label', 200 + index, Marker.TEXT_VIEW_FACING,
                                               position, [0., 0., 0., 1.], (.02, .02, .02),
                                               color, 1., text=segment['name']))
        elif self.result.get('status') == 'no_solution':
            position, _ = matrix_pose(target['pose'])
            text = 'FAILED ' + str(self.result.get('failed_stage_business') or self.result.get('failed_stage', ''))
            reason = str(self.result.get('reason', ''))
            if reason:
                text += ': ' + reason[:80]
            markers.append(self.marker('failure', 300, Marker.TEXT_VIEW_FACING,
                                       [position[0], position[1], position[2] + top + 0.02],
                                       [0.0, 0.0, 0.0, 1.0], (0.022, 0.022, 0.022), (1.0, 0.25, 0.25), 1.0,
                                       text=text))
        return markers

    def dynamic_pose(self):
        if self.segments:
            first = self.segments[0]
            return first['objects'][0], first['hands'][0]
        return self.result.get('initial_object', self.request['target']['pose']), None

    def dynamic_markers(self, object_pose, hand_pose):
        markers = []
        if isinstance(object_pose, list) and len(object_pose) == 7:
            position, quaternion = pose7_pose(object_pose)
        else:
            position, quaternion = matrix_pose(object_pose)
        scale, kind = self.target_scale()
        markers.append(self.marker('target', 30, kind, position, quaternion, scale, (1.0, 0.77, 0.26), 0.9))
        if hand_pose is not None:
            for index, box in enumerate(self.request['scene'].get('wrist', [])):
                position, quaternion = compose(hand_pose, box['pose'])
                markers.append(self.marker('wrist', 40 + index, Marker.CUBE, position, quaternion,
                                           tuple(float(v) for v in box['size']), (0.85, 0.55, 1.0), 0.55))
        return markers

    def refresh(self, *, clear=False):
        # A depth-one RViz subscriber must receive the entire scene in one message.
        markers = []
        if clear:
            reset = Marker()
            reset.header.frame_id = 'base_link'
            reset.action = Marker.DELETEALL
            markers.append(reset)
        markers.extend(self.scene_markers())
        markers.extend(self.dynamic_markers(*self.current_dynamic))
        self.marker_publisher.publish(MarkerArray(markers=markers))
        # robot_state_publisher and late TF listeners need an idle pose too.
        # Keep the last displayed sample on stop/done, without advancing time.
        self.publish_joints()

    def stage_tree(self):
        diagnostics = self.result.get('stage_diagnostics', {})
        planned = self.result.get('status') == 'planned'

        def leaf_status(name):
            if planned:
                return 'planned'
            entries = diagnostics.get(name)
            if entries is None:
                return 'not_reached'
            if entries.get('solutions', 0) > 0:
                return 'planned'
            if entries.get('failures', 0) > 0:
                return 'failed'
            return 'not_reached'

        def stage_status(name):
            statuses = [leaf_status(leaf) for leaf in BUSINESS_TO_LEAVES.get(name, (name,))]
            if 'failed' in statuses:
                return 'failed'
            if statuses and all(status == 'planned' for status in statuses):
                return 'planned'
            if 'planned' in statuses:
                return 'planned'
            return 'not_reached'

        groups = []
        # Preserve old recordings whose results predate stage metadata.
        layout = {}
        for stage in self.result.get('stages', []):
            layout.setdefault(stage['group'], []).append((stage['name'], stage['kind']))
        if not layout:
            layout = {group: [(name, 'motion' if name in MOTION else 'scene') for name in names]
                      for group, names in GROUPS}
        for group, names in layout.items():
            children = []
            for name, kind in names:
                segment = self.stage_index.get(name)
                samples = len(segment['path']) if segment else 0
                duration = int(segment.get('duration_ns', 0)) if segment and kind == 'motion' and self.timed else 0
                children.append({'name': name, 'kind': kind, 'status': stage_status(name), 'samples': samples,
                                 'duration_ns': duration})
            if any(child['status'] == 'failed' for child in children):
                status = 'failed'
            elif all(child['status'] == 'planned' for child in children):
                status = 'planned'
            else:
                status = 'not_reached'
            duration = sum(child['duration_ns'] for child in children)
            groups.append({'name': group, 'kind': 'container', 'status': status, 'duration_ns': duration,
                           'children': children})
        return {
            'task': self.result.get('template', 'pick_place'), 'schema': self.result.get('schema', ''),
            'status': self.result.get('status', 'error'),
            'failed_stage': self.result.get('failed_stage_business', self.result.get('failed_stage', '')),
            'reason': self.result.get('reason', ''), 'executable': False, 'stages': groups,
            'timed': bool(planned and self.timed),
            'timing_mode': 'trajectory' if planned and self.timed else ('fixed_period' if planned else 'none'),
            'total_duration_ns': int(self.result.get('total_duration_ns', 0)) if self.timed else 0,
            'playback_speed': self.playback_speed, 'plan_id': self.plan_id,
            'timing_version': self.result.get('timing_version', '') if self.timed else '',
            'geometry_version': self.result.get('geometry_version', '') if self.timed else '',
        }

    def publish_tree(self):
        message = String()
        message.data = json.dumps(self.stage_tree(), ensure_ascii=False, separators=(',', ':'))
        self.tree_publisher.publish(message)

    def publish_status(self, state, stage='', position=0, total=0):
        message = String()
        message.data = json.dumps({
            'state': state, 'stage': stage, 'mode': self.play_mode, 'sample': position, 'total': total,
            'plan_status': self.result.get('status', 'error'),
            'failed_stage': self.result.get('failed_stage_business', self.result.get('failed_stage', '')),
            'reason': self.result.get('reason', ''), 'executable': False,
            'timed': bool(self.timed), 'plan_id': self.plan_id, 'playback_speed': self.playback_speed,
            'total_duration_ns': int(self.result.get('total_duration_ns', 0)) if self.timed else 0,
        }, ensure_ascii=False, separators=(',', ':'))
        self.status_publisher.publish(message)

    def load_plan(self, path):
        document, timed = read_plan_file(path)
        self._set_document(path, document, timed)
        self.publish_tree()
        self.refresh(clear=True)
        self.publish_status('ready')

    def _timed_timeline(self, action, stage=None):
        entries = []
        base = 0
        if action == 'play_all':
            for segment in self.segments:
                times = segment.get('time_from_start_ns', [])
                paths = segment.get('path', [])
                hands = segment.get('hands', [])
                objects = segment.get('objects', [])
                start = 0 if not entries else 1
                for index in range(start, min(len(paths), len(times))):
                    entries.append((base + times[index], segment['name'], paths[index], objects[index],
                                    hands[index] if index < len(hands) else None))
                base += int(segment.get('duration_ns', 0))
            return entries, 'all'
        segment = self.stage_index.get(stage)
        if segment is None:
            return [], stage
        times = segment.get('time_from_start_ns', [])
        paths = segment.get('path', [])
        hands = segment.get('hands', [])
        objects = segment.get('objects', [])
        for index in range(min(len(paths), len(times))):
            entries.append((times[index], stage, paths[index], objects[index],
                            hands[index] if index < len(hands) else None))
        return entries, stage

    def command(self, message):
        try:
            command = json.loads(message.data)
            action = command.get('action')
            requested_plan = command.get('plan_id')
            if not requested_plan or requested_plan != self.plan_id:
                return  # late command for a previous plan
            if action == 'load_plan':
                path = command.get('plan_file')
                if not isinstance(path, str) or not path:
                    raise ValueError('plan_file is required')
                self.load_plan(path)
                return
            if action == 'set_speed':
                speed = command.get('speed')
                if type(speed) not in (int, float) or not math.isfinite(speed) or speed <= 0.0:
                    raise ValueError('invalid playback speed')
                speed = float(speed)
                if self.timed and self.timed_queue:
                    elapsed_ns = (time.monotonic() - self.timed_start) * 1e9 * self.playback_speed
                    self.timed_start = time.monotonic() - elapsed_ns / (1e9 * speed)
                self.playback_speed = speed
                self.publish_tree()
                if self.timed_queue:
                    self.publish_status('playing', stage=self.playing_stage, position=self.timed_index,
                                        total=len(self.timed_queue))
                else:
                    self.publish_status('ready')
                return
            if action == 'stop':
                self.queue = []
                self.queue_position = 0
                self.timed_queue = []
                self.timed_index = 0
                self.playing_stage = ''
                self.play_mode = ''
                self.publish_status('stopped')
                return
            if self.result.get('status') != 'planned':
                self.publish_status('error')
                return
            if action == 'play_all':
                stage = 'all'
            elif action == 'play_stage':
                stage = command.get('stage')
                if stage not in self.stage_index:
                    self.publish_status('error', stage=str(stage))
                    return
            else:
                self.publish_status('error')
                return
            if self.timed:
                queue, stage = self._timed_timeline(action, stage)
                if not queue:
                    self.publish_status('done', stage=stage)
                    return
                self.queue = []
                self.queue_position = 0
                self.timed_queue = queue
                self.timed_index = 0
                self.timed_start = time.monotonic()
                self.playing_stage = stage
                self.play_mode = 'all' if action == 'play_all' else 'stage'
                self.tick_timed()
                return
            queue = []
            if action == 'play_all':
                for segment in self.segments:
                    hands = segment.get('hands', [])
                    objects = segment.get('objects', [])
                    paths = segment.get('path', [])
                    start = 0 if not queue else 1
                    for index in range(start, len(paths)):
                        queue.append((segment['name'], paths[index], objects[index],
                                      hands[index] if index < len(hands) else None))
            else:
                segment = self.stage_index[stage]
                hands = segment.get('hands', [])
                objects = segment.get('objects', [])
                queue = [(stage, path, objects[index], hands[index] if index < len(hands) else None)
                         for index, path in enumerate(segment.get('path', []))]
            if not queue:
                self.publish_status('done', stage=stage)
                return
            self.queue, self.queue_position, self.playing_stage = queue, 0, stage
            self.play_mode = 'all' if action == 'play_all' else 'stage'
            self.step()
        except (TypeError, ValueError, KeyError, IndexError, OSError) as error:
            self.get_logger().warning(f'invalid preview command: {error}')
            self.publish_status('error')

    def tick(self):
        if self.timed:
            if self.timed_queue:
                self.tick_timed()
        elif self.queue:
            self.step()

    def publish_joints(self):
        message = JointState()
        message.header.stamp = self.stamp()
        message.name = list(self.joint_names)
        message.position = [float(v) for v in self.current_joints]
        self.joint_publisher.publish(message)

    def _publish_sample(self, stage, path, object_pose, hand_pose):
        self.current_joints = path
        self.current_dynamic = (object_pose, hand_pose)
        self.publish_joints()
        self.marker_publisher.publish(MarkerArray(markers=self.dynamic_markers(object_pose, hand_pose)))

    def step(self):
        if self.queue_position >= len(self.queue):
            self.queue = []
            self.queue_position = 0
            self.publish_status('done', stage=self.playing_stage)
            return
        stage, path, object_pose, hand_pose = self.queue[self.queue_position]
        self.queue_position += 1
        self._publish_sample(stage, path, object_pose, hand_pose)
        if self.queue_position == 1 or self.queue_position % 25 == 0:
            self.publish_status('playing', stage=stage, position=self.queue_position, total=len(self.queue))

    def tick_timed(self):
        if not self.timed_queue:
            return
        elapsed_ns = int((time.monotonic() - self.timed_start) * 1e9 * self.playback_speed)
        due = None
        while (self.timed_index < len(self.timed_queue)
               and self.timed_queue[self.timed_index][0] <= elapsed_ns):
            due = self.timed_queue[self.timed_index]
            self.timed_index += 1
        if due is not None:
            _, stage, path, object_pose, hand_pose = due
            self._publish_sample(stage, path, object_pose, hand_pose)
            if self.timed_index == 1 or self.timed_index % 25 == 0:
                self.publish_status('playing', stage=self.playing_stage, position=self.timed_index,
                                    total=len(self.timed_queue))
        if self.timed_index >= len(self.timed_queue) and elapsed_ns >= self.timed_queue[-1][0]:
            self.timed_queue = []
            self.timed_index = 0
            self.publish_status('done', stage=self.playing_stage)


def main(argv=None):
    rclpy.init(args=argv)
    node = Preview()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main(sys.argv[1:])
