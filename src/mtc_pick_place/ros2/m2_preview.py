#!/usr/bin/env python3
"""Preview one already-planned MTC pick-place result in RViz.

Display only: this node publishes /joint_states and RViz markers in the
isolated domain 96. It never publishes controller commands or action goals.
"""
import json
import math
import os
import sys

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


class Preview(Node):
    def __init__(self):
        super().__init__('preview', namespace='mtc_preview')
        if os.environ.get('ROS_DOMAIN_ID') != '96' or os.environ.get('ROS_LOCALHOST_ONLY') != '1':
            raise RuntimeError('preview requires isolated ROS_DOMAIN_ID=96 and ROS_LOCALHOST_ONLY=1')
        self.declare_parameter('plan_file', '')
        self.declare_parameter('display_period_ms', 20)
        path = self.get_parameter('plan_file').value
        if not isinstance(path, str) or not path:
            raise RuntimeError('plan_file parameter is required')
        with open(path, encoding='utf-8') as stream:
            document = json.load(stream)
        self.request = document['request']
        self.result = document['result']
        self.plan_file = path
        self.period = max(1, min(500, int(self.get_parameter('display_period_ms').value))) / 1000.0

        self.tree_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                   reliability=ReliabilityPolicy.RELIABLE)
        self.tree_publisher = self.create_publisher(String, 'task_tree', self.tree_qos)
        self.status_publisher = self.create_publisher(String, 'status', self.tree_qos)
        self.marker_publisher = self.create_publisher(MarkerArray, 'markers', 10)
        self.joint_publisher = self.create_publisher(JointState, '/joint_states', 10)
        self.create_subscription(String, 'command', self.command, 10)

        self.segments = self.result.get('segments', [])
        self.stage_index = {segment['name']: segment for segment in self.segments}
        self.joint_names = self.result.get('joint_names', [])
        self.queue = []
        self.queue_position = 0
        self.playing_stage = ''
        self.play_mode = ''
        self.initial_dynamic = self.dynamic_pose()
        self.current_dynamic = self.initial_dynamic
        self.timer = self.create_timer(self.period, self.tick)
        self.scene_timer = self.create_timer(1.0, self.refresh)
        self.publish_tree()
        self.publish_scene()
        self.publish_current_dynamic()
        self.publish_status('ready')
        self.get_logger().info(
            f"plan {path}: {self.result.get('status')} {self.result.get('failed_stage', '')} "
            f"{self.result.get('reason', '')}")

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

    def publish_scene(self):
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
        if 'placement' in self.request:
            position, quaternion = matrix_pose(self.request['placement']['object'])
            markers.append(self.marker('destination', 20, kind, position, quaternion, scale,
                                       (0.15, 0.85, 1.0), 0.35))
            top = float(scale[2]) / 2.0 + 0.035
            markers.append(self.marker('destination', 21, Marker.TEXT_VIEW_FACING,
                                       [position[0], position[1], position[2] + top],
                                       [0.0, 0.0, 0.0, 1.0], (0.02, 0.02, 0.02), (0.15, 0.85, 1.0), 1.0,
                                       text='B'))
        if self.result.get('status') == 'planned':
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
                    markers.append(self.marker('stage_label', 200 + index, Marker.TEXT_VIEW_FACING,
                                               [middle.x, middle.y, middle.z + 0.025],
                                               [0.0, 0.0, 0.0, 1.0], (0.018, 0.018, 0.018),
                                               color, 0.95, text=segment['name']))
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
        self.marker_publisher.publish(MarkerArray(markers=markers))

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

    def publish_current_dynamic(self):
        object_pose, hand_pose = self.current_dynamic
        self.marker_publisher.publish(MarkerArray(markers=self.dynamic_markers(object_pose, hand_pose)))

    def refresh(self):
        # RViz and the headless check start after this node. Republishing the
        # static scene and the current payload lets late subscribers join.
        self.publish_scene()
        self.publish_current_dynamic()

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
                children.append({'name': name, 'kind': kind, 'status': stage_status(name), 'samples': samples})
            if any(child['status'] == 'failed' for child in children):
                status = 'failed'
            elif all(child['status'] == 'planned' for child in children):
                status = 'planned'
            else:
                status = 'not_reached'
            groups.append({'name': group, 'kind': 'container', 'status': status, 'children': children})
        return {
            'task': self.result.get('template', 'pick_place'), 'schema': self.result.get('schema', ''),
            'status': self.result.get('status', 'error'),
            'failed_stage': self.result.get('failed_stage_business', self.result.get('failed_stage', '')),
            'reason': self.result.get('reason', ''), 'executable': False, 'stages': groups,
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
        }, ensure_ascii=False, separators=(',', ':'))
        self.status_publisher.publish(message)

    def command(self, message):
        try:
            command = json.loads(message.data)
            action = command.get('action')
            if action == 'stop':
                self.queue = []
                self.playing_stage = ''
                self.play_mode = ''
                self.publish_status('stopped')
                return
            if self.result.get('status') != 'planned':
                self.publish_status('error')
                return
            if action == 'play_all':
                queue = []
                for segment in self.segments:
                    hands = segment.get('hands', [])
                    objects = segment.get('objects', [])
                    paths = segment.get('path', [])
                    start = 0 if not queue else 1
                    for index in range(start, len(paths)):
                        queue.append((segment['name'], paths[index], objects[index],
                                      hands[index] if index < len(hands) else None))
                stage = 'all'
            elif action == 'play_stage':
                stage = command.get('stage')
                segment = self.stage_index.get(stage)
                if segment is None:
                    self.publish_status('error', stage=str(stage))
                    return
                hands = segment.get('hands', [])
                objects = segment.get('objects', [])
                queue = [(stage, path, objects[index], hands[index] if index < len(hands) else None)
                         for index, path in enumerate(segment.get('path', []))]
            else:
                self.publish_status('error')
                return
            if not queue:
                self.publish_status('done', stage=stage)
                return
            self.queue, self.queue_position, self.playing_stage = queue, 0, stage
            self.play_mode = 'all' if action == 'play_all' else 'stage'
            self.step()
        except (TypeError, ValueError, KeyError, IndexError) as error:
            self.get_logger().warning(f'invalid preview command: {error}')
            self.publish_status('error')

    def tick(self):
        if self.queue:
            self.step()

    def step(self):
        if self.queue_position >= len(self.queue):
            self.queue = []
            self.queue_position = 0
            self.publish_status('done', stage=self.playing_stage)
            return
        stage, path, object_pose, hand_pose = self.queue[self.queue_position]
        self.queue_position += 1
        self.current_dynamic = (object_pose, hand_pose)
        message = JointState()
        message.header.stamp = self.stamp()
        message.name = list(self.joint_names)
        message.position = [float(v) for v in path]
        self.joint_publisher.publish(message)
        self.marker_publisher.publish(MarkerArray(markers=self.dynamic_markers(object_pose, hand_pose)))
        if self.queue_position == 1 or self.queue_position % 25 == 0:
            self.publish_status('playing', stage=stage, position=self.queue_position, total=len(self.queue))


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
