"""Headless check of the M2 preview node: tree, scene markers, stage playback
and failure display. It runs in isolated domain 96 and never starts RViz.
"""
import json
import os
from pathlib import Path
import subprocess
import sys
import time

from ament_index_python.packages import get_package_prefix
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray


def wait(node, predicate, timeout, process, log_path):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.05)
        if predicate():
            return True
        if process.poll() is not None:
            text = Path(log_path).read_text(encoding='utf-8', errors='replace')[-2000:]
            raise RuntimeError(f'preview node exited early: {text}')
    return False


class Collector(Node):
    def __init__(self):
        super().__init__(f'm2_preview_check_{os.getpid()}_{time.time_ns()}')
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
        self.tree = None
        self.status = {}
        self.markers = {}
        self.target_poses = []
        self.joint_messages = 0
        self.joint_names = []
        self.positions = []
        self.frame = set()
        self.tree_sub = self.create_subscription(String, '/mtc_preview/task_tree', self.on_tree, qos)
        self.status_sub = self.create_subscription(String, '/mtc_preview/status', self.on_status, qos)
        self.marker_sub = self.create_subscription(MarkerArray, '/mtc_preview/markers', self.on_markers, 10)
        self.joint_sub = self.create_subscription(JointState, '/joint_states', self.on_joint, 10)
        self.command_pub = self.create_publisher(String, '/mtc_preview/command', 10)

    def on_tree(self, message):
        self.tree = json.loads(message.data)

    def on_status(self, message):
        self.status = json.loads(message.data)

    def on_markers(self, message):
        self.frame = {(m.ns, m.id) for m in message.markers if m.action == Marker.ADD}
        for marker in message.markers:
            if marker.action == Marker.DELETEALL:
                self.markers.clear()
                self.target_poses.clear()
                continue
            self.markers[(marker.ns, marker.id)] = marker
            if marker.ns == 'target' and marker.id == 30:
                pose = marker.pose
                self.target_poses.append((pose.position.x, pose.position.y, pose.position.z))

    def on_joint(self, message):
        self.joint_messages += 1
        self.joint_names = list(message.name)
        self.positions.append(tuple(message.position))

    def send(self, command):
        message = String()
        message.data = json.dumps({'plan_id': self.tree['plan_id'], **command})
        self.command_pub.publish(message)

    def flatten(self):
        stages = []
        for group in self.tree['stages']:
            stages.append((group['name'], group['status'], group.get('children', [])))
        return stages


def check_idle(node, process, log_path, expected=None):
    # Allow queued samples from before stop to drain, then check a full refresh.
    wait(node, lambda: False, .15, process, log_path)
    start = len(node.positions)
    pose = tuple(expected) if expected is not None else node.positions[-1]
    wait(node, lambda: False, 1.2, process, log_path)
    if not node.positions[start:] or any(q != pose for q in node.positions[start:]):
        raise RuntimeError('idle display lost or advanced the current pose')


def start_preview(executable, plan, case, label):
    log_path = case / f'{label}.preview.log'
    log = log_path.open('w')
    process = subprocess.Popen(
        [str(executable), '--ros-args', '-p', f'plan_file:={plan}', '-p', 'display_period_ms:=5'],
        stdout=log, stderr=subprocess.STDOUT)
    return process, log, log_path


def stop_preview(process, log):
    if process.poll() is None:
        process.terminate()
        try:
            process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait(timeout=5)
    log.close()


def check_planned(executable, plan, case, custom=False):
    process, log, log_path = start_preview(executable, plan, case, 'show' if custom else 'direct')
    node = Collector()
    try:
        if not wait(node, lambda: node.tree is not None, 25, process, log_path):
            raise RuntimeError('timeout waiting for preview tree')
        tree = node.tree
        if tree['status'] != 'planned' or tree['executable'] is not False:
            raise RuntimeError('preview tree did not report a plan-only result')
        motion = []
        for group, status, children in node.flatten():
            if status != 'planned':
                raise RuntimeError(f'group not planned: {group}')
            for child in children:
                if child['kind'] == 'motion':
                    motion.append(child['name'])
                    if child['status'] != 'planned' or child['samples'] < 2:
                        raise RuntimeError(f'bad stage in tree: {child}')
        expected = (['preopen', 'observe', 'pregrasp', 'approach', 'close', 'lift', 'inspect', 'show']
                    if custom else ['preopen', 'pregrasp', 'approach', 'close', 'lift',
                                    'transfer', 'lower', 'release', 'retreat'])
        if motion != expected:
            raise RuntimeError('preview tree motion order mismatch')
        if not wait(node, lambda: all(('path', 100 + i) in node.markers for i in range(len(expected))), 10,
                    process, log_path):
            raise RuntimeError('timeout waiting for stage path markers')
        if not wait(node, lambda: ('target', 30) in node.markers and len(node.target_poses) > 0, 10,
                    process, log_path):
            raise RuntimeError('target marker missing')
        rclpy.spin_once(node, timeout_sec=0.6)
        initial = node.target_poses[0]
        baseline = node.joint_messages
        node.send({'action': 'play_stage', 'stage': 'preopen'})
        if not wait(node, lambda: node.joint_messages > baseline, 5, process, log_path):
            raise RuntimeError('stage playback did not publish joint states')
        node.send({'action': 'play_all'})
        if not wait(node, lambda: node.status.get('state') == 'playing'
                    and node.status.get('mode') == 'all', 10, process, log_path):
            raise RuntimeError('full playback did not start')
        if not wait(node, lambda: node.status.get('state') == 'done'
                    and node.status.get('mode') == 'all', 30, process, log_path):
            raise RuntimeError('full playback did not finish')
        if custom:
            result = json.loads(plan.read_text())['result']
            final = result['final_object'][:3]
            if (tree['task'] != 'pick_show' or ('destination', 20) in node.markers or
                    not wait(node, lambda: sum((a - b)**2 for a, b in zip(node.target_poses[-1], final)) < 1e-10,
                             5, process, log_path)):
                raise RuntimeError('held preview did not finish at the display pose')
        if node.joint_messages < baseline + 50:
            raise RuntimeError('full playback published too few joint states')
        if len(node.joint_names) != 7:
            raise RuntimeError('joint state names do not match the plan')
        if node.target_poses and max(
                sum((a - b) ** 2 for a, b in zip(initial, pose)) ** 0.5 for pose in node.target_poses) < 1e-3:
            raise RuntimeError('target marker did not follow the trajectory')
        node.send({'action': 'play_stage', 'stage': 'approach'})
        if not wait(node, lambda: node.status.get('state') == 'playing'
                    and node.status.get('mode') == 'stage'
                    and node.status.get('stage') == 'approach', 10, process, log_path):
            raise RuntimeError('single-stage playback did not start')
        node.send({'action': 'stop'})
        if not wait(node, lambda: node.status.get('state') == 'stopped', 5, process, log_path):
            raise RuntimeError('stop command was not acknowledged')
        check_idle(node, process, log_path)
        print('preview tree, full playback and stop ok, joint messages', node.joint_messages, flush=True)
    finally:
        stop_preview(process, log)
        node.destroy_node()


def check_failure(executable, plan, case):
    process, log, log_path = start_preview(executable, plan, case, 'blocked')
    node = Collector()
    try:
        if not wait(node, lambda: node.tree is not None, 25, process, log_path):
            raise RuntimeError('timeout waiting for failure tree')
        tree = node.tree
        if tree['status'] != 'no_solution' or tree['failed_stage'] != 'transfer':
            raise RuntimeError(f'failure tree mismatch: {tree}')
        if not wait(node, lambda: ('failure', 300) in node.markers, 10, process, log_path):
            raise RuntimeError('failure marker missing')
        if not wait(node, lambda: ('target', 30) in node.markers, 10, process, log_path):
            raise RuntimeError('failure preview has no target marker')
        rclpy.spin_once(node, timeout_sec=0.6)
        check_idle(node, process, log_path, json.loads(plan.read_text())['request']['start'])
        node.send({'action': 'play_all'})
        if not wait(node, lambda: node.status.get('state') == 'error', 5, process, log_path):
            raise RuntimeError('failure preview accepted playback')
        print('preview failure tree ok', flush=True)
    finally:
        stop_preview(process, log)
        node.destroy_node()


def main():
    if os.getenv('ROS_LOCALHOST_ONLY') != '1' or os.getenv('ROS_DOMAIN_ID') != '96':
        raise RuntimeError('use bash tools/check_m2.bash')
    case = Path(sys.argv[1])
    executable = Path(get_package_prefix('mtc_pick_place')) / 'lib/mtc_pick_place/m2_preview'
    rclpy.init()
    try:
        check_planned(executable, case / 'preview_direct.json', case)
        check_failure(executable, case / 'preview_blocked.json', case)
        if (case / 'preview_show.json').exists():
            check_planned(executable, case / 'preview_show.json', case, custom=True)
    finally:
        rclpy.shutdown()
    print('M2 PREVIEW PASS', flush=True)


if __name__ == '__main__':
    main()
