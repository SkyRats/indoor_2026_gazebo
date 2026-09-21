"""Atravessa o obstaculo de tubos: por cima da travessa, a esquerda, ao lado
do poste de tras. Propoe, nunca comanda.

Quarto comportamento do circuito; assume o veiculo pelo bastao do
`bar_under` e entrega a janela rearmada. A maquina de estados vive em
`tube_pass_policy.TubePassPolicy` (modulo puro); este no so faz o que a
politica nao pode: parametros, publishers, subscriptions e conversao de
mensagem em dados simples.
"""
import json
import math
import time

import rclpy
from ardupilot_msgs.msg import Status
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import LaserScan, Range
from std_msgs.msg import String
from std_srvs.srv import SetBool

from .tube_pass_policy import TubePassPolicy, STAGES, clamp
from ..runtime import Base, finite_odom, stamp_seconds

__all__ = ['TubePass', 'STAGES', 'clamp', 'main']


class TubePass(Base, TubePassPolicy):
    def __init__(self):
        super().__init__('tube_pass', [
            'standoff', 'distance_tolerance', 'approach_speed', 'approach_gain',
            'lateral_speed', 'lateral_gain', 'lateral_tolerance', 'crossing_speed',
            'entry_offset', 'exit_offset', 'pass_distance', 'pass_height', 'vertical_gain',
            'vertical_speed', 'vertical_tolerance', 'frame_width', 'frame_depth',
            'frame_tolerance', 'blocked_ahead', 'search_distance', 'corridor_radius',
            'clear_dwell', 'scan_max_age', 'proposal_ttl', 'stage_timeout',
            'baton_timeout', 'recentre_tolerance', 'recentre_offset', 'exit_height'])
        self.declare_parameter('stop_stage', rclpy.Parameter.Type.STRING)
        self.declare_parameter('handover', rclpy.Parameter.Type.BOOL)
        self.declare_parameter('pass_side', rclpy.Parameter.Type.STRING)
        TubePassPolicy.__init__(self, self.settings,
                                self.get_parameter('stop_stage').value,
                                self.get_parameter('handover').value,
                                self.get_parameter('pass_side').value)
        self.pub = self.create_publisher(String, '/autonomy/proposals/precision', 10)
        self.status = self.create_publisher(String, '/autonomy/tubes/status', 10)
        self.create_subscription(String, '/autonomy/under/status', self.on_bar_under, 10)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Range, '/range/down', self.on_range, qos_profile_sensor_data)
        self.create_subscription(Status, '/ap/status', self.on_ap,
                                 qos_profile_sensor_data, raw=True)
        self.create_subscription(Odometry, '/localization/odom', self.on_odom,
                                 qos_profile_sensor_data)
        self.create_service(SetBool, '/autonomy/tubes/enable', self.enable)
        self.tick(self.update)

    def on_ap(self, raw):
        try:
            self.ap = deserialize_message(raw, Status)
            self.ap_at = time.monotonic()
        except Exception:
            return

    def on_odom(self, msg):
        if (msg.header.frame_id == 'odom' and msg.child_frame_id == 'base_link'
                and finite_odom(msg, 1.0)
                and 0 <= self.now()-stamp_seconds(msg.header.stamp) < .5):
            self.odom, self.odom_at = msg, time.monotonic()

    def on_scan(self, msg):
        self.scan, self.scan_at = msg, time.monotonic()
        self.scan_stamp = stamp_seconds(msg.header.stamp)

    def on_range(self, msg):
        if math.isfinite(msg.range) and msg.min_range <= msg.range <= msg.max_range:
            self.height, self.height_at = float(msg.range), time.monotonic()

    def update(self):
        velocity, note = self.step()
        if velocity is not None:
            self.pub.publish(String(data=json.dumps({
                'source': 'precision', 'stamp': self.now(),
                'ttl': self.settings['proposal_ttl'], 'priority': 60,
                'frame': 'base_link', 'mode': 'velocity', 'velocity': list(velocity)})))
        self.report(note, velocity)

    def report(self, note, velocity):
        ahead = self.corridor() if self.odom is not None else None
        frame = self.frame if time.monotonic()-self.frame_at < 1.0 else None
        recalled = self.recall() if self.odom is not None else None
        self.status.publish(String(data=json.dumps({
            'stage': self.stage, 'note': note, 'stop_stage': self.stop_stage,
            'handover': self.handover,
            'enabled': self.enabled, 'completed_stages': list(self.completed),
            'abort': self.abort, 'baton': self.baton(),
            'flight_ready': self.flight_ready(), 'health': self.state,
            'corridor_m': None if ahead is None or not math.isfinite(ahead) else ahead,
            'frame_x_m': None if frame is None else frame[0],
            'frame_centre_m': None if frame is None else frame[1],
            'back_post_seen': None if frame is None else frame[2],
            # O quadro lembrado em odom, trazido ao corpo de agora (ADR 0020).
            'memory_x_m': None if recalled is None else recalled[0],
            'memory_centre_m': None if recalled is None else recalled[1],
            'side': self.side,
            'height_m': self.height if self.height_fresh() else None,
            'lateral_m': self.lateral() if self.odom is not None else None,
            'travelled_m': self.travelled() if self.odom is not None else None,
            'recentre_error_m': self.recentre_error(),
            'velocity': None if velocity is None else list(velocity)})))


def main():
    from ..perception.rgbd_nodes import run
    run(TubePass)
