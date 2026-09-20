"""Pouso de precisao sobre um ArUco do fim das passagens. Propoe, nunca
comanda, e nunca troca o modo de voo.

Entradas: `/perception/aruco`, `/autonomy/hotbox_seek/status` (bastao),
`/autonomy/entry/status` (pose de decolagem), `/range/down`,
`/localization/odom`, `/ap/status`, `/autonomy/state`.
Saidas: `/autonomy/proposals/precision` e `/autonomy/precision_land/status`.
Servico: `/autonomy/precision_land/enable`.
Saude: `flight_ready` no status; sem isso fica em `HOLD` e nao propoe.

A maquina de estados vive em `precision_land_policy.PrecisionLandPolicy`.
"""
import json
import math
import time

import rclpy
from ardupilot_msgs.msg import Status
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Range
from std_msgs.msg import String
from std_srvs.srv import SetBool

from .precision_land_policy import PrecisionLandPolicy, STAGES
from ..runtime import Base, finite_odom, stamp_seconds

__all__ = ['PrecisionLand', 'STAGES', 'main']


class PrecisionLand(Base, PrecisionLandPolicy):
    def __init__(self):
        super().__init__('precision_land', [
            'markers_ahead_m', 'left_marker_left_m', 'right_marker_right_m',
            'left_marker_id', 'right_marker_id', 'transit_height', 'transit_speed',
            'arrive_tolerance', 'centre_gain', 'max_centre_speed', 'tolerance', 'cone',
            'descent_speed', 'commit_height', 'land_height', 'max_age', 'lost_timeout',
            'baton_timeout', 'stage_timeout', 'proposal_ttl',
            'marker_size_m', 'platform_ahead_m', 'platform_right_m', 'platform_marker_id',
            'platform_transit_height', 'platform_stroke_m', 'platform_speed_mps',
            'commit_margin_m', 'lead_time_s', 'tilt_observe_s', 'tilt_span_deg',
            'touchdown_lead_s', 'ambush_height'])
        self.declare_parameter('target', rclpy.Parameter.Type.STRING)
        self.declare_parameter('platform_strategy', rclpy.Parameter.Type.STRING)
        PrecisionLandPolicy.__init__(self, self.settings, self.get_parameter('target').value,
                                     self.get_parameter('platform_strategy').value)
        self.pub = self.create_publisher(String, '/autonomy/proposals/precision', 10)
        self.status = self.create_publisher(String, '/autonomy/precision_land/status', 10)
        self.create_subscription(String, '/autonomy/hotbox_seek/status', self.on_hotbox_seek, 10)
        self.create_subscription(String, '/autonomy/entry/status', self.on_entry, 10)
        self.create_subscription(String, '/perception/aruco', self.on_aruco, 10)
        self.create_subscription(Range, '/range/down', self.on_range, qos_profile_sensor_data)
        self.create_subscription(Status, '/ap/status', self.on_ap,
                                 qos_profile_sensor_data, raw=True)
        self.create_subscription(Odometry, '/localization/odom', self.on_odom,
                                 qos_profile_sensor_data)
        self.create_service(SetBool, '/autonomy/precision_land/enable', self.enable)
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

    def update(self):
        velocity, note = self.step()
        if velocity is not None:
            self.pub.publish(String(data=json.dumps({
                'source': 'precision', 'stamp': self.now(),
                'ttl': self.settings['proposal_ttl'], 'priority': 60,
                'frame': 'base_link', 'mode': 'velocity', 'velocity': list(velocity)})))
        self.status.publish(String(data=json.dumps({
            'stage': self.stage, 'note': note, 'enabled': self.enabled,
            'completed_stages': list(self.completed), 'abort': self.abort,
            'baton': self.baton(), 'flight_ready': self.flight_ready(), 'health': self.state,
            'target': None if self.target is None else list(self.target),
            'marker_seen': self.fresh_marker(),
            'marker_id': None if self.marker is None else self.marker.get('id'),
            'target_kind': self.target_kind,
            'marker_height_m': self.marker_height,
            'marker_velocity': list(self.marker_velocity),
            'course_remaining_m': self.course_remaining() if self.origin is not None else None,
            'strategy': self.strategy,
            'marker_age_s': self.now()-self.marker_stamp if self.marker is not None else None,
            'ambush': {'point': None if self.ambush_point is None else list(self.ambush_point),
                       'touch_in_s': None if self.touch_at is None else self.touch_at-self.now()},
            'plate_tilt': {'tilting': self.plate_tilting(),
                           'span_deg': self.tilt.span_deg(),
                           'half_period_s': self.tilt.half_period(),
                           'level_in_s': self.level_in()},
            'error_m': None if self.error_m is None else list(self.error_m),
            'locked': None if self.locked is None else list(self.locked),
            'height_m': self.height if self.height_fresh() else None,
            'velocity': None if velocity is None else list(velocity)})))


def main():
    from ..perception.rgbd_nodes import run
    run(PrecisionLand)
