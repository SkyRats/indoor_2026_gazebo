"""SITL-only AP EKF reference; VIO is an observer, never a feedback source.

Inputs: AP filtered ENU pose/velocity and NavSatFix. Output: backend Odometry.
No command, TF, ExternalNav or Gazebo ground-truth interfaces are used.
GPS covariance is a position proxy, not the unpublished EKF covariance.

O relogio do AP_DDS (`AP_HAL::micros64`, com `BRD_RTC_TYPES=0`) nao e o
`/clock` do Gazebo: medido no run `20260913T033431-sim-sim_m1_gps_full_attempt`,
o carimbo do AP ficou 0 ms atras no arranque, ~197 ms aos 7,6 min e 530 ms aos
14 min, com as taxas normais — deriva de relogio, nao latencia. O adapter le
"idade" como `/clock - carimbo`, entao aos 200 ms rejeitava a referencia e aos
500 ms este no parava de publicar; a pilha inteira caia em HOLD parecendo
percepcao travada. O desvio e estimado aqui pelo minimo recente de
`/clock - carimbo` (latencia de transporte e >= 0 em localhost), o carimbo
publicado e compensado e o valor medido sai em `/localization/backend/status`
em vez de ficar escondido.
"""
import collections
import copy
import json
import math
import time

import rclpy
from geometry_msgs.msg import PoseStamped, TwistStamped
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import NavSatFix
from std_msgs.msg import String

from .odometry_adapter import OdometryAdapter, stamp_seconds

#: Janela do minimo que estima o desvio AP <-> /clock. A deriva medida e de
#: ~0,4 ms por segundo, entao 2 s custam < 1 ms de erro; nao e parametro
#: publico porque nao ha decisao de hardware nem de cenario nele.
CLOCK_OFFSET_WINDOW_S = 2.0


class ClockOffset:
    """Desvio entre o carimbo do AP e o `/clock`, pelo minimo recente.

    `raw` e `/clock - carimbo` na recepcao: desvio de relogio mais latencia de
    transporte. Como a latencia nunca e negativa, o minimo numa janela curta
    e o desvio; picos de latencia nao o abaixam e a deriva lenta o acompanha.
    """

    def __init__(self, window=CLOCK_OFFSET_WINDOW_S):
        self.window = window
        self.samples = collections.deque()

    def update(self, now, raw):
        self.samples.append((now, raw))
        while now-self.samples[0][0] > self.window:
            self.samples.popleft()
        return self.value

    @property
    def value(self):
        return min(raw for _, raw in self.samples) if self.samples else 0.0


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
        self.velocity_at = self.fix_at = self.last_stamp = self.last_out_stamp = -math.inf
        self.clock_offset = ClockOffset()
        self.pub = self.create_publisher(Odometry, '/localization/backend/odom', qos_profile_sensor_data)
        self.status = self.create_publisher(String, '/localization/backend/status', 10)
        self.create_subscription(PoseStamped, '/ap/pose/filtered', self.on_pose, qos_profile_sensor_data)
        self.create_subscription(TwistStamped, '/ap/twist/filtered', self.on_velocity, qos_profile_sensor_data)
        self.create_subscription(NavSatFix, '/ap/navsat', self.on_fix, qos_profile_sensor_data)

    def now(self):
        return self.get_clock().now().nanoseconds/1e9

    def on_velocity(self, msg):
        self.velocity, self.velocity_at = msg, time.monotonic()

    def on_fix(self, msg):
        self.fix, self.fix_at = msg, time.monotonic()

    def on_pose(self, msg):
        now = self.now()
        stamp = stamp_seconds(msg.header.stamp)
        # Antes do primeiro /clock o relogio simulado vale 0: uma amostra ai
        # entraria no minimo como desvio de -stamp e carimbaria o passado.
        if now <= 0.0 or self.velocity is None or self.fix is None or stamp <= self.last_stamp:
            return
        offset = self.clock_offset.update(now, now-stamp)
        # Idade no relogio do AP: os tres carimbos vem do mesmo relogio, entao
        # o mesmo desvio vale para pose, velocidade e fix.
        ages = [now-stamp_seconds(m.header.stamp)-offset
                for m in (msg, self.velocity, self.fix)]
        if (any(not -.05 <= age < self.timeout for age in ages)
                or time.monotonic()-min(self.fix_at, self.velocity_at) >= self.timeout):
            self.report('STALE', now, stamp, offset, ages[0])
            return
        out = compose(msg, self.velocity, self.fix, self.variance)
        if out is None:
            self.report('INVALID', now, stamp, offset, ages[0])
            return
        corrected = stamp+offset
        # O desvio so muda por milissegundos entre amostras de 36 ms; a guarda
        # existe para que o adapter nunca veja carimbo regressivo mesmo assim.
        if corrected <= self.last_out_stamp:
            return
        out.header.stamp = rclpy.time.Time(seconds=corrected).to_msg()
        self.last_stamp, self.last_out_stamp = stamp, corrected
        self.pub.publish(out)
        self.report('OK', now, stamp, offset, ages[0])

    def report(self, state, now, stamp, offset, latency):
        self.status.publish(String(data=json.dumps({
            'schema_version': 1, 'state': state, 'stamp': now, 'ap_stamp': stamp,
            'clock_offset_s': offset, 'latency_s': latency,
            'offset_samples': len(self.clock_offset.samples)})))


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
