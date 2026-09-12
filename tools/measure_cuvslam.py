#!/usr/bin/env python3
"""Measure cuVSLAM timing, tracking and relative error against Gazebo truth."""
import argparse
import json
import math
import statistics
import time
from pathlib import Path

import rclpy
from gazebo_msgs.msg import ModelStates
from isaac_ros_visual_slam_interfaces.msg import VisualSlamStatus
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import CameraInfo
from tf2_msgs.msg import TFMessage


CAMERAS = {
    # CameraInfo carries the exact sensor stamp without copying three complete
    # RGB frames through DDS just to measure cadence.
    'left': '/zed_mini/left/camera_info',
    'right': '/zed_mini/right/camera_info',
    'down': '/down_cam/camera_info',
}
CLOCK_QOS = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)


def percentile(values, fraction):
    if not values:
        return None
    ordered = sorted(values)
    return ordered[round((len(ordered) - 1) * fraction)]


def timing(stamps, arrivals):
    stamp_dt = [b - a for a, b in zip(stamps, stamps[1:]) if b > a]
    wall_dt = [b - a for a, b in zip(arrivals, arrivals[1:]) if b > a]
    return {
        'samples': len(stamps),
        'stamp_hz': 1.0 / statistics.mean(stamp_dt) if stamp_dt else 0.0,
        'wall_hz': 1.0 / statistics.mean(wall_dt) if wall_dt else 0.0,
        'stamp_gap_ms_p95': 1000.0 * percentile(stamp_dt, 0.95) if stamp_dt else None,
        'stamp_gap_ms_max': 1000.0 * max(stamp_dt) if stamp_dt else None,
        'wall_gap_ms_p95': 1000.0 * percentile(wall_dt, 0.95) if wall_dt else None,
        'wall_gap_ms_max': 1000.0 * max(wall_dt) if wall_dt else None,
        'non_increasing_stamps': sum(b <= a for a, b in zip(stamps, stamps[1:])),
    }


def quat_angle(a, b):
    dot = abs(sum(x * y for x, y in zip(a, b)))
    return 2.0 * math.acos(min(1.0, max(-1.0, dot)))


def quat_conjugate(q):
    return (-q[0], -q[1], -q[2], q[3])


def quat_multiply(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
            aw * bw - ax * bx - ay * by - az * bz)


def rotate(q, vector):
    result = quat_multiply(quat_multiply(q, (*vector, 0.0)), quat_conjugate(q))
    return result[:3]


class Probe(Node):
    def __init__(self):
        super().__init__('measure_cuvslam')
        self.clock = 0.0
        self.stamps = {name: [] for name in (*CAMERAS, 'odom', 'canonical_odom', 'ap_tf')}
        self.arrivals = {name: [] for name in self.stamps}
        self.status = []
        self.truth = None
        self.pairs = []
        self.create_subscription(Clock, '/clock', self.on_clock, CLOCK_QOS)
        self.create_subscription(ModelStates, '/model_states', self.on_truth, 10)
        self.create_subscription(Odometry, '/localization/backend/odom', self.on_odom,
                                 qos_profile_sensor_data)
        self.create_subscription(Odometry, '/localization/odom',
                                 self.camera_callback('canonical_odom'), qos_profile_sensor_data)
        self.create_subscription(TFMessage, '/ap/tf', self.on_ap_tf, qos_profile_sensor_data)
        self.create_subscription(VisualSlamStatus, '/visual_slam/status', self.on_status, 10)
        for name, topic in CAMERAS.items():
            self.create_subscription(CameraInfo, topic, self.camera_callback(name),
                                     qos_profile_sensor_data)

    @staticmethod
    def stamp(msg):
        return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

    def on_clock(self, msg):
        self.clock = msg.clock.sec + msg.clock.nanosec * 1e-9

    def record(self, name, msg):
        self.stamps[name].append(self.stamp(msg))
        self.arrivals[name].append(time.monotonic())

    def camera_callback(self, name):
        def callback(msg):
            self.record(name, msg)
        return callback

    def on_truth(self, msg):
        try:
            index = msg.name.index('iris_imav')
        except ValueError:
            return
        pose = msg.pose[index]
        self.truth = ((pose.position.x, pose.position.y, pose.position.z),
                      (pose.orientation.x, pose.orientation.y,
                       pose.orientation.z, pose.orientation.w))

    def on_odom(self, msg):
        self.record('odom', msg)
        if self.truth is None:
            return
        pose = msg.pose.pose
        odom = ((pose.position.x, pose.position.y, pose.position.z),
                (pose.orientation.x, pose.orientation.y,
                 pose.orientation.z, pose.orientation.w))
        self.pairs.append((odom, self.truth))

    def on_status(self, msg):
        self.status.append((msg.vo_state, msg.node_callback_execution_time,
                            msg.track_execution_time))

    def on_ap_tf(self, msg):
        for transform in msg.transforms:
            if transform.header.frame_id == 'odom' and transform.child_frame_id == 'base_link':
                self.record('ap_tf', transform)

    def report(self, duration, expected_hz, num_cameras=3):
        streams = {name: timing(self.stamps[name], self.arrivals[name])
                   for name in self.stamps}
        sync = {}
        for other in ('right', 'down'):
            offsets = [min(abs(value - candidate) for candidate in self.stamps[other])
                       for value in self.stamps['left']] if self.stamps[other] else []
            sync['left_' + other] = {
                'offset_ms_mean': 1000.0 * statistics.mean(offsets) if offsets else None,
                'offset_ms_max': 1000.0 * max(offsets) if offsets else None,
                'within_5ms_ratio': (sum(value <= 0.005 for value in offsets) / len(offsets)
                                     if offsets else 0.0),
            }
        errors = []
        angular = []
        path = 0.0
        if self.pairs:
            odom0, truth0 = self.pairs[0]
            previous_truth = truth0[0]
            for odom, truth in self.pairs:
                od = rotate(quat_conjugate(odom0[1]),
                            tuple(a - b for a, b in zip(odom[0], odom0[0])))
                gt = rotate(quat_conjugate(truth0[1]),
                            tuple(a - b for a, b in zip(truth[0], truth0[0])))
                errors.append(math.dist(od, gt))
                od_q = quat_multiply(quat_conjugate(odom0[1]), odom[1])
                gt_q = quat_multiply(quat_conjugate(truth0[1]), truth[1])
                angular.append(quat_angle(od_q, gt_q))
                path += math.dist(previous_truth, truth[0])
                previous_truth = truth[0]
        success = [entry[0] == 1 for entry in self.status]
        callbacks = [1000.0 * entry[1] for entry in self.status]
        tracking = [1000.0 * entry[2] for entry in self.status]
        report = {
            'duration_wall_s': duration,
            'num_cameras': num_cameras,
            'streams': streams,
            'synchronization': sync,
            'tracking': {
                'samples': len(success),
                'success_ratio': sum(success) / len(success) if success else 0.0,
                'callback_ms_mean': statistics.mean(callbacks) if callbacks else None,
                'callback_ms_p95': percentile(callbacks, 0.95),
                'track_ms_mean': statistics.mean(tracking) if tracking else None,
                'track_ms_p95': percentile(tracking, 0.95),
            },
            'trajectory': {
                'paired_samples': len(errors),
                'ground_truth_path_m': path,
                'translation_error_m_rmse': (math.sqrt(statistics.mean(v * v for v in errors))
                                             if errors else None),
                'translation_error_m_final': errors[-1] if errors else None,
                'translation_error_m_max': max(errors) if errors else None,
                'orientation_error_deg_mean': (math.degrees(statistics.mean(angular))
                                               if angular else None),
            },
        }
        # A 30 Hz sensor profile must not pass with a 10 Hz backend. Allow
        # 5% scheduling/measurement tolerance, in both simulation and wall time.
        # Count the entire window too: a short burst followed by silence fails.
        required = ['left', 'right', 'odom', 'canonical_odom', 'ap_tf']
        if num_cameras == 3:
            required.append('down')
        minimum_hz = expected_hz * 0.95
        cadence = {
            name: (streams[name]['wall_hz'] >= minimum_hz
                   and streams[name]['stamp_hz'] >= minimum_hz
                   and streams[name]['samples'] / duration >= minimum_hz
                   and streams[name]['non_increasing_stamps'] == 0)
            for name in required
        }
        report['cadence'] = {'expected_hz': expected_hz, 'minimum_hz': minimum_hz,
                             'streams_pass': cadence}
        enough = all(cadence.values()) and len(errors) >= 30
        synchronized = sync['left_right']['within_5ms_ratio'] >= 0.95
        if num_cameras == 3:
            synchronized = synchronized and sync['left_down']['within_5ms_ratio'] >= 0.95
        report['verdict_scope'] = 'runtime_pipeline_only'
        report['verdict'] = 'PASS' if (enough and report['tracking']['success_ratio'] >= 0.95
                                        and synchronized) else 'FAIL'
        return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--duration', type=float, default=30.0)
    parser.add_argument('--output')
    parser.add_argument('--num-cameras', type=int, choices=(2, 3), default=3)
    parser.add_argument('--expected-hz', type=float, required=True,
                        help='Target cadence from the resolved sensor profile')
    args = parser.parse_args()
    if not math.isfinite(args.duration) or args.duration <= 0:
        parser.error('--duration must be finite and positive')
    if not math.isfinite(args.expected_hz) or args.expected_hz <= 0:
        parser.error('--expected-hz must be finite and positive')
    root = Path(__file__).resolve().parents[1]
    output = Path(args.output) if args.output else root / 'artifacts/runs/latest/cuvslam_quality.json'
    rclpy.init()
    node = Probe()
    started = time.monotonic()
    try:
        while time.monotonic() - started < args.duration:
            rclpy.spin_once(node, timeout_sec=0.1)
        report = node.report(time.monotonic() - started, args.expected_hz, args.num_cameras)
    finally:
        node.destroy_node()
        rclpy.shutdown()
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(json.dumps(report, indent=2, sort_keys=True) + '\n')
    print(json.dumps(report, indent=2, sort_keys=True))
    print('report:', output.resolve())
    return 0 if report['verdict'] == 'PASS' else 1


if __name__ == '__main__':
    raise SystemExit(main())
