"""Forward validated canonical local odometry to ArduPilot ExternalNav.

Inputs: ``/localization/odom`` and ``/localization/status``.
Output: ``/ap/tf`` plus ``/localization/external_nav_status`` diagnostics.
Health: TRACKING status and fresh, continuous, bounded odometry are required.

This node deliberately knows no cuVSLAM, ZED or RTAB-Map topic. Backend
selection and adaptation belong to :mod:`imav_localization` launch files.
"""
import json
import math
import time

import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import FloatingPointRange, ParameterDescriptor
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage


def stamp_seconds(stamp):
    return stamp.sec + stamp.nanosec / 1e9


def quaternion_norm(q):
    return math.sqrt(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w)


def angular_distance(a, b):
    """Shortest rotation between two unit quaternions, in radians."""
    dot = abs(a.x*b.x + a.y*b.y + a.z*b.z + a.w*b.w)
    return 2.0 * math.acos(min(1.0, max(-1.0, dot)))


def validate_odom(msg, now, limits, previous=None):
    """Return ``(accepted, reason)`` without changing bridge state."""
    p, q = msg.pose.pose.position, msg.pose.pose.orientation
    stamp = stamp_seconds(msg.header.stamp)
    values = [p.x, p.y, p.z, q.x, q.y, q.z, q.w, *msg.pose.covariance]
    if not all(math.isfinite(value) for value in values):
        return False, 'non-finite pose or covariance'
    if msg.header.frame_id != 'odom' or msg.child_frame_id != 'base_link':
        return False, 'expected odom -> base_link frames'
    age = now - stamp
    if age < -0.05 or age > limits['max_latency']:
        return False, f'latency {age:.3f}s outside limit'
    norm = quaternion_norm(q)
    minimum = limits['min_quaternion_norm']
    if norm < minimum or norm > 1.0/minimum:
        return False, f'invalid quaternion norm {norm:.4f}'
    diagonal = [msg.pose.covariance[i] for i in (0, 7, 14, 21, 28, 35)]
    if any(value < 0.0 or value > limits['max_covariance'] for value in diagonal):
        return False, 'covariance exceeds configured limit'
    if previous is not None:
        previous_stamp, previous_pose = previous
        dt = stamp - previous_stamp
        if dt <= 0.0:
            return False, 'regressive or repeated timestamp'
        pp, pq = previous_pose.position, previous_pose.orientation
        jump = math.sqrt((p.x-pp.x)**2 + (p.y-pp.y)**2 + (p.z-pp.z)**2)
        if jump > limits['max_translation_jump']:
            return False, f'translational jump {jump:.3f}m'
        angle = angular_distance(q, pq)
        if angle > limits['max_angular_jump']:
            return False, f'angular jump {angle:.3f}rad'
    return True, 'valid'


class ExternalNavBridge(Node):
    PARAMETERS = (
        'odom_timeout', 'min_frequency', 'min_quaternion_norm',
        'max_covariance', 'max_latency', 'max_translation_jump',
        'max_angular_jump',
    )

    def __init__(self):
        super().__init__('external_nav_bridge')
        self.limits = {}
        for key in self.PARAMETERS:
            self.declare_parameter(
                key, rclpy.Parameter.Type.DOUBLE,
                ParameterDescriptor(
                    read_only=True,
                    description='Versioned profile; see docs/configuration.md',
                    floating_point_range=[FloatingPointRange(
                        from_value=0.0001, to_value=100000.0, step=0.0)]))
            self.limits[key] = float(self.get_parameter(key).value)
        if not all(math.isfinite(value) and value > 0 for value in self.limits.values()):
            raise ValueError('external_nav_bridge limits must be finite and positive')

        self.publisher = self.create_publisher(TFMessage, '/ap/tf', 10)
        self.diagnostics = self.create_publisher(
            String, '/localization/external_nav_status', 10)
        self.create_subscription(
            Odometry, '/localization/odom', self.on_odom, qos_profile_sensor_data)
        self.create_subscription(String, '/localization/status', self.on_status, 10)
        self.wall_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.last_received = -math.inf
        self.previous = None
        self.last_seen_stamp = -math.inf
        self.tracking_valid = False
        self.tracking_reason = 'waiting for /localization/status'
        self.reason = 'waiting for canonical odometry'
        self.state = 'HOLD'
        self.create_timer(0.1, self.report, clock=self.wall_clock)

    def on_status(self, msg):
        try:
            status = json.loads(msg.data)
            self.tracking_valid = bool(status['valid']) and status['tracking_state'] == 'TRACKING'
            self.tracking_reason = str(status.get('reason', status['tracking_state']))
        except (ValueError, TypeError, KeyError):
            self.tracking_valid = False
            self.tracking_reason = 'invalid localization status payload'

    def on_odom(self, msg):
        stamp = stamp_seconds(msg.header.stamp)
        if stamp <= self.last_seen_stamp:
            self.state = 'HOLD'
            self.reason = 'regressive or repeated timestamp'
            return
        self.last_seen_stamp = stamp
        if not self.tracking_valid:
            # The adapter evaluates frequency over a window.  Discard the
            # continuity baseline while that window is unhealthy so one late
            # sample cannot permanently prevent recovery.
            self.previous = None
            self.state = 'HOLD'
            self.reason = 'tracking invalid: ' + self.tracking_reason
            return
        now = self.get_clock().now().nanoseconds / 1e9
        accepted, reason = validate_odom(msg, now, self.limits, self.previous)
        if not accepted:
            severe = ('frame' in reason or 'covariance' in reason or
                      'jump' in reason or 'timestamp' in reason)
            self.state = 'HOLD' if severe else 'DEGRADED'
            self.reason = reason
            return

        q = msg.pose.pose.orientation
        norm = quaternion_norm(q)
        transform = TransformStamped()
        transform.header = msg.header
        transform.header.frame_id = 'odom'
        transform.child_frame_id = 'base_link'
        p = msg.pose.pose.position
        transform.transform.translation.x = p.x
        transform.transform.translation.y = p.y
        transform.transform.translation.z = p.z
        transform.transform.rotation.x = q.x/norm
        transform.transform.rotation.y = q.y/norm
        transform.transform.rotation.z = q.z/norm
        transform.transform.rotation.w = q.w/norm
        self.publisher.publish(TFMessage(transforms=[transform]))
        self.previous = (stamp_seconds(msg.header.stamp), msg.pose.pose)
        self.last_received = time.monotonic()
        self.state = 'NOMINAL'
        self.reason = 'valid canonical odometry forwarded'

    def report(self):
        if time.monotonic() - self.last_received > self.limits['odom_timeout']:
            self.state = 'HOLD'
            self.reason = 'canonical odometry unavailable or stale'
        payload = {
            'valid': self.state == 'NOMINAL',
            'state': self.state,
            'reason': self.reason,
            'stamp': self.previous[0] if self.previous else 0.0,
        }
        self.diagnostics.publish(String(data=json.dumps(payload, sort_keys=True)))


def main(args=None):
    rclpy.init(args=args)
    node = ExternalNavBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
