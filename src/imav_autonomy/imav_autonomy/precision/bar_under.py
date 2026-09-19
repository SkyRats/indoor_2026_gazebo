"""Passa por baixo das barras azuis. Propoe, nunca comanda.

Terceiro comportamento do repositorio; assume o veiculo pelo bastao do
`bar_cross` e entrega ao `tube_pass`. A maquina de estados vive em
`bar_under_policy.BarUnderPolicy` (modulo puro); este no so faz o que a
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

from .bar_under_policy import BarUnderPolicy, STAGES, clamp
from ..runtime import Base, finite_odom, stamp_seconds

__all__ = ['BarUnder', 'STAGES', 'clamp', 'main']


class BarUnder(Base, BarUnderPolicy):
    def __init__(self):
        super().__init__('bar_under', [
            'standoff', 'distance_tolerance', 'lateral_tolerance', 'approach_speed',
            'cruise_speed', 'slow_distance', 'descend_speed', 'climb_speed',
            'crossing_speed', 'under_distance', 'under_clearance', 'search_distance', 'clear_dwell',
            'vertical_clearance', 'elevation_margin', 'lateral_gain', 'max_lateral_speed',
            'view_gain', 'corridor_radius', 'altitude_tolerance', 'min_height',
            'scan_max_age', 'detection_timeout', 'proposal_ttl',
            'stage_timeout', 'baton_timeout', 'bar_range_match', 'bar_height_min', 'bar_height_max', 'bars_required'])
        self.declare_parameter('stop_stage', rclpy.Parameter.Type.STRING)
        self.declare_parameter('handover', rclpy.Parameter.Type.BOOL)
        BarUnderPolicy.__init__(self, self.settings,
                                self.get_parameter('stop_stage').value,
                                self.get_parameter('handover').value)
        self.pub = self.create_publisher(String, '/autonomy/proposals/precision', 10)
        self.status = self.create_publisher(String, '/autonomy/under/status', 10)
        self.create_subscription(String, '/perception/bars', self.on_bars, 10)
        self.create_subscription(String, '/autonomy/bar/status', self.on_bar_cross, 10)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Range, '/range/down', self.on_range, qos_profile_sensor_data)
        self.create_subscription(Status, '/ap/status', self.on_ap,
                                 qos_profile_sensor_data, raw=True)
        self.create_subscription(Odometry, '/localization/odom', self.on_odom,
                                 qos_profile_sensor_data)
        self.create_service(SetBool, '/autonomy/under/enable', self.enable)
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

    def on_range(self, msg):
        if math.isfinite(msg.range) and msg.min_range <= msg.range <= msg.max_range:
            self.height, self.height_at = float(msg.range), time.monotonic()

    def on_scan(self, msg):
        self.scan, self.scan_at = msg, time.monotonic()
        self.scan_stamp = stamp_seconds(msg.header.stamp)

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
        self.status.publish(String(data=json.dumps({
            'stage': self.stage, 'note': note, 'stop_stage': self.stop_stage,
            'handover': self.handover,
            'enabled': self.enabled, 'completed_stages': list(self.completed),
            'abort': self.abort, 'baton': self.baton(),
            'flight_ready': self.flight_ready(), 'health': self.state,
            'corridor_m': None if ahead is None or not math.isfinite(ahead) else ahead,
            'blocked_at_m': self.blocked_at,
            'altitude_m': self.altitude() if self.odom is not None else None,
            'height_m': self.height if self.height_fresh() else None,
            'entry_altitude_m': self.entry_altitude,
            'bar_seen': self.fresh_bar(),
            'bar_tracking_state': self.bar_tracking_state,
            'bar_class': self.bar.get('class') if self.fresh_bar() else None,
            'bar_range_m': self.bar.get('range_geom_m') if self.fresh_bar() else None,
            'bar_elevation_rad': self.bar.get('elevation_rad') if self.fresh_bar() else None,
            'bar_bearing_rad': self.bar.get('bearing_rad') if self.fresh_bar() else None,
            'bar_bottom_z_m': self.bar_bottom_z,
            'scan_led': self.scan_led, 'standoff_distance_m': self.standoff_distance,
            'blue_bars_seen': self.distinct_bars_seen(),
            # Todas as barras publicadas no ultimo quadro: para ver, no trace,
            # se a da frente foi detectada e com que alcance (ADR 0022).
            'candidates': [[bar.get('class'), bar.get('range_geom_m'), bar.get('range_m')]
                           for bar in (self.bars_seen or [])],
            'bar_bottom_used_m': self.bottom(),
            'scan_cleared': self.last_clearance_evidence.get('scan_cleared'),
            'visual_cleared': self.last_clearance_evidence.get('visual_cleared'),
            'odom_cleared': self.last_clearance_evidence.get('odom_cleared'),
            'clearance_reason': self.last_clearance_reason,
            'travelled_m': self.travelled() if self.odom is not None else None,
            'under_end_m': self.under_end,
            'velocity': None if velocity is None else list(velocity)})))


def main():
    from ..perception.rgbd_nodes import run
    run(BarUnder)
