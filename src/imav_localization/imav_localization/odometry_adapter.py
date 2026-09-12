"""Canonicalize one selected backend odometry stream.

Input: ``/localization/backend/odom``. Outputs: ``/localization/odom``,
``/localization/status`` and TF ``odom -> base_link``. The input must already
use the canonical frames; calibration belongs at the sensor/backend source.
"""
from collections import deque
import copy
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
from tf2_ros import TransformBroadcaster
from tf2_ros import Buffer, TransformListener, TransformException


def stamp_seconds(stamp):
    return stamp.sec + stamp.nanosec / 1e9


def odom_rejection_reason(msg, now, max_latency, max_covariance,
                          expected_child='base_link'):
    p, q = msg.pose.pose.position, msg.pose.pose.orientation
    values = [p.x, p.y, p.z, q.x, q.y, q.z, q.w, *msg.pose.covariance]
    diagonal = [msg.pose.covariance[i] for i in (0, 7, 14, 21, 28, 35)]
    age = now - stamp_seconds(msg.header.stamp)
    if msg.header.frame_id != 'odom' or msg.child_frame_id != expected_child:
        return f'frames {msg.header.frame_id} -> {msg.child_frame_id} are not canonical'
    if not all(math.isfinite(value) for value in values):
        return 'non-finite pose or covariance'
    if not -0.05 <= age <= max_latency:
        return f'latency {age:.3f}s outside limit'
    norm_squared = q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w
    if abs(norm_squared - 1.0) > 0.02:
        return f'invalid quaternion squared norm {norm_squared:.4f}'
    if not all(0.0 <= value <= max_covariance for value in diagonal):
        return 'covariance outside configured limit'
    return None


def odom_valid(msg, now, max_latency, max_covariance, expected_child='base_link'):
    return odom_rejection_reason(
        msg, now, max_latency, max_covariance, expected_child) is None


class OdometryAdapter(Node):
    def __init__(self):
        super().__init__('odometry_adapter')
        self.declare_parameter('provider', rclpy.Parameter.Type.STRING,
                               ParameterDescriptor(read_only=True))
        self.declare_parameter('backend_child_frame', rclpy.Parameter.Type.STRING,
                               ParameterDescriptor(read_only=True))
        self.provider = self.get_parameter('provider').value
        self.backend_child_frame = self.get_parameter('backend_child_frame').value
        self.settings = {}
        for key in ('timeout', 'min_frequency', 'max_latency', 'max_covariance'):
            self.declare_parameter(
                key, rclpy.Parameter.Type.DOUBLE,
                ParameterDescriptor(
                    read_only=True,
                    description='Versioned profile; see docs/configuration.md',
                    floating_point_range=[FloatingPointRange(
                        from_value=0.0001, to_value=100000.0, step=0.0)]))
            self.settings[key] = float(self.get_parameter(key).value)
        if self.provider not in ('cuvslam', 'zed_sdk', 'rtabmap_legacy', 'sitl_gps'):
            raise ValueError('unsupported localization provider: ' + self.provider)
        if not all(math.isfinite(value) and value > 0 for value in self.settings.values()):
            raise ValueError('odometry adapter limits must be finite and positive')

        self.odom_pub = self.create_publisher(
            Odometry, '/localization/odom', qos_profile_sensor_data)
        self.status_pub = self.create_publisher(String, '/localization/status', 10)
        self.tf = TransformBroadcaster(self)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_subscription(
            Odometry, '/localization/backend/odom', self.on_odom,
            qos_profile_sensor_data)
        self.wall_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.arrivals = deque(maxlen=30)
        self.last_stamp = -math.inf
        self.last_valid = -math.inf
        self.reason = 'waiting for backend odometry'
        self.covariance_max = math.inf
        self.latency_ms = math.inf
        self.create_timer(0.1, self.publish_status, clock=self.wall_clock)

    @property
    def frequency(self):
        if len(self.arrivals) < 2:
            return 0.0
        elapsed = self.arrivals[-1] - self.arrivals[0]
        return (len(self.arrivals)-1)/elapsed if elapsed > 0 else 0.0

    def on_odom(self, msg):
        now = self.get_clock().now().nanoseconds/1e9
        stamp = stamp_seconds(msg.header.stamp)
        if stamp <= self.last_stamp:
            self.reason = 'regressive or repeated timestamp'
            return
        rejection = odom_rejection_reason(
            msg, now, self.settings['max_latency'],
            self.settings['max_covariance'], self.backend_child_frame)
        if rejection is not None:
            self.reason = rejection
            return
        canonical = self.to_base_link(msg)
        if canonical is None:
            return
        self.last_stamp = stamp
        self.last_valid = time.monotonic()
        self.arrivals.append(self.last_valid)
        self.latency_ms = max(0.0, (now-stamp)*1000.0)
        self.covariance_max = max(canonical.pose.covariance[i] for i in (0, 7, 14, 21, 28, 35))
        self.reason = 'valid'
        self.odom_pub.publish(canonical)
        transform = TransformStamped()
        transform.header = canonical.header
        transform.child_frame_id = 'base_link'
        transform.transform.translation.x = canonical.pose.pose.position.x
        transform.transform.translation.y = canonical.pose.pose.position.y
        transform.transform.translation.z = canonical.pose.pose.position.z
        transform.transform.rotation = canonical.pose.pose.orientation
        self.tf.sendTransform(transform)

    @staticmethod
    def _multiply(a, b):
        return (
            a.w*b.x + a.x*b.w + a.y*b.z - a.z*b.y,
            a.w*b.y - a.x*b.z + a.y*b.w + a.z*b.x,
            a.w*b.z + a.x*b.y - a.y*b.x + a.z*b.w,
            a.w*b.w - a.x*b.x - a.y*b.y - a.z*b.z,
        )

    @staticmethod
    def _rotate(q, vector):
        vx, vy, vz = vector
        pure = type(q)(x=vx, y=vy, z=vz, w=0.0)
        inverse = type(q)(x=-q.x, y=-q.y, z=-q.z, w=q.w)
        first = OdometryAdapter._multiply(q, pure)
        holder = type(q)(x=first[0], y=first[1], z=first[2], w=first[3])
        rotated = OdometryAdapter._multiply(holder, inverse)
        return rotated[:3]

    def to_base_link(self, msg):
        if msg.child_frame_id == 'base_link':
            return msg
        try:
            child_from_base = self.tf_buffer.lookup_transform(
                msg.child_frame_id, 'base_link', rclpy.time.Time())
        except TransformException as error:
            self.reason = f'missing calibrated base transform: {error}'
            return None
        out = copy.deepcopy(msg)
        out.child_frame_id = 'base_link'
        q = msg.pose.pose.orientation
        t = child_from_base.transform.translation
        dx, dy, dz = self._rotate(q, (t.x, t.y, t.z))
        out.pose.pose.position.x += dx
        out.pose.pose.position.y += dy
        out.pose.pose.position.z += dz
        rotation = self._multiply(q, child_from_base.transform.rotation)
        out.pose.pose.orientation.x, out.pose.pose.orientation.y = rotation[:2]
        out.pose.pose.orientation.z, out.pose.pose.orientation.w = rotation[2:]
        return out

    def publish_status(self):
        fresh = time.monotonic()-self.last_valid <= self.settings['timeout']
        enough_samples = len(self.arrivals) >= 3
        frequency_ok = enough_samples and self.frequency >= self.settings['min_frequency']
        valid = fresh and frequency_ok and self.reason == 'valid'
        if valid:
            tracking, reason = 'TRACKING', 'valid'
        elif fresh:
            tracking = 'DEGRADED'
            if not frequency_ok:
                reason = (f'frequency {self.frequency:.2f}Hz below '
                          f'{self.settings["min_frequency"]:.2f}Hz')
            else:
                reason = self.reason
        else:
            tracking, reason = 'LOST', 'backend odometry unavailable or stale'
        payload = {
            'schema_version': 1,
            'provider': self.provider,
            'valid': valid,
            'tracking_state': tracking,
            'reason': reason,
            'stamp': self.last_stamp if math.isfinite(self.last_stamp) else 0.0,
            'frequency_hz': self.frequency,
            'latency_ms': self.latency_ms if math.isfinite(self.latency_ms) else None,
            'covariance_max': self.covariance_max if math.isfinite(self.covariance_max) else None,
        }
        self.status_pub.publish(String(data=json.dumps(payload, sort_keys=True)))


def main(args=None):
    rclpy.init(args=args)
    node = OdometryAdapter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
