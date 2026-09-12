"""SITL-only AP EKF reference; VIO is an observer, never a feedback source.

Inputs: AP filtered ENU pose/velocity and NavSatFix. Output: backend Odometry.
No command, TF, ExternalNav or Gazebo ground-truth interfaces are used.
GPS covariance is a position proxy, not the unpublished EKF covariance.
"""
import copy
import math
import time

import rclpy
from geometry_msgs.msg import PoseStamped, TwistStamped
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import NavSatFix

from .odometry_adapter import OdometryAdapter, stamp_seconds


def compose(pose, velocity, fix, angular_variance):
    q = pose.pose.orientation
    p = pose.pose.position
    v, w = velocity.twist.linear, velocity.twist.angular
    values = [p.x, p.y, p.z, q.x, q.y, q.z, q.w,
              v.x, v.y, v.z, w.x, w.y, w.z, *fix.position_covariance]
    if (pose.header.frame_id != 'base_link' or velocity.header.frame_id != 'base_link'
            or fix.status.status < 0 or fix.position_covariance_type == 0
            or not all(math.isfinite(x) for x in values)
            or any(fix.position_covariance[i] < 0 for i in (0, 4, 8))
            or abs(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w-1) > .02):
        return None
    out = Odometry()
    out.header = copy.deepcopy(pose.header)
    out.header.frame_id = 'odom'
    out.child_frame_id = 'base_link'
    out.pose.pose = copy.deepcopy(pose.pose)
    # AP linear velocity is ENU despite the upstream base_link label.
    inverse = type(q)(x=-q.x, y=-q.y, z=-q.z, w=q.w)
    body = OdometryAdapter._rotate(inverse, (v.x, v.y, v.z))
    out.twist.twist.linear.x, out.twist.twist.linear.y, out.twist.twist.linear.z = body
    out.twist.twist.angular = copy.deepcopy(w)
    for i in range(3):
        for j in range(3):
            out.pose.covariance[6*i+j] = fix.position_covariance[3*i+j]
    for i in (21, 28, 35):
        out.pose.covariance[i] = angular_variance
    # Twist covariance is unavailable in AP_DDS (zeros mean unknown here).
    return out


class SITLGPSReference(Node):
    def __init__(self):
        super().__init__('sitl_gps_reference')
        if not self.get_parameter('use_sim_time').value:
            raise ValueError('sitl_gps_reference cannot run outside simulation')
        for name in ('timeout', 'angular_variance'):
            self.declare_parameter(name, rclpy.Parameter.Type.DOUBLE,
                                   ParameterDescriptor(read_only=True))
        self.timeout = self.get_parameter('timeout').value
        self.variance = self.get_parameter('angular_variance').value
        self.velocity = self.fix = None
        self.velocity_at = self.fix_at = self.last_stamp = -math.inf
        self.pub = self.create_publisher(Odometry, '/localization/backend/odom', qos_profile_sensor_data)
        self.create_subscription(PoseStamped, '/ap/pose/filtered', self.on_pose, qos_profile_sensor_data)
        self.create_subscription(TwistStamped, '/ap/twist/filtered', self.on_velocity, qos_profile_sensor_data)
        self.create_subscription(NavSatFix, '/ap/navsat', self.on_fix, qos_profile_sensor_data)

    def on_velocity(self, msg):
        self.velocity, self.velocity_at = msg, time.monotonic()

    def on_fix(self, msg):
        self.fix, self.fix_at = msg, time.monotonic()

    def on_pose(self, msg):
        now = self.get_clock().now().nanoseconds/1e9
        stamp = stamp_seconds(msg.header.stamp)
        if self.velocity is None or self.fix is None or stamp <= self.last_stamp:
            return
        if (any(not -.05 <= now-stamp_seconds(m.header.stamp) < self.timeout
                for m in (msg, self.velocity, self.fix))
                or time.monotonic()-min(self.fix_at, self.velocity_at) >= self.timeout):
            return
        out = compose(msg, self.velocity, self.fix, self.variance)
        if out is not None:
            self.last_stamp = stamp
            self.pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = SITLGPSReference()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
