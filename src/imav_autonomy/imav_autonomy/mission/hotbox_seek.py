"""Leva o drone da segunda janela ate a caixa quente e centraliza. Propoe,
nunca comanda, e nunca solta o cone.

Quinto no do circuito da Missao 3: assume o veiculo pelo bastao da segunda
travessia da janela (`window2_handover_complete`) e fica centralizando sobre
a regiao quente ate a guarda `mission.hotbox_release` decidir sozinha que
solta. A maquina de estados vive em
`hotbox_seek_policy.HotboxSeekPolicy` (modulo puro); este no so faz o que a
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
from sensor_msgs.msg import CameraInfo, Range
from std_msgs.msg import String
from std_srvs.srv import SetBool

from .hotbox_seek_policy import HotboxSeekPolicy, STAGES, clamp
from ..runtime import Base, finite_odom, stamp_seconds

__all__ = ['HotboxSeek', 'STAGES', 'clamp', 'main']


class HotboxSeek(Base, HotboxSeekPolicy):
    def __init__(self):
        super().__init__('hotbox_seek', [
            'search_height', 'circle_ahead_m', 'circle_lateral_m',
            'circle_radius_m', 'sweep_spacing_m', 'sweep_edge_margin_m', 'visit_speed', 'arrive_tolerance', 'dwell_s', 'max_age',
            'lost_timeout', 'centre_gain', 'max_centre_speed',
            'drop_back_m', 'drop_right_m',
            'baton_timeout', 'stage_timeout', 'proposal_ttl'])
        self.declare_parameter('stop_stage', rclpy.Parameter.Type.STRING)
        self.declare_parameter('require_baton', rclpy.Parameter.Type.BOOL)
        self.declare_parameter('handover', rclpy.Parameter.Type.BOOL)
        HotboxSeekPolicy.__init__(self, self.settings,
                                  self.get_parameter('stop_stage').value,
                                  self.get_parameter('require_baton').value,
                                  self.get_parameter('handover').value)
        self.pub = self.create_publisher(String, '/autonomy/proposals/precision', 10)
        self.status = self.create_publisher(String, '/autonomy/hotbox_seek/status', 10)
        self.create_subscription(String, '/autonomy/precision/status', self.on_window, 10)
        self.create_subscription(String, '/perception/hot_boxes', self.on_hotbox, 10)
        self.create_subscription(String, '/autonomy/hotbox/status', self.on_release, 10)
        self.create_subscription(Range, '/range/down', self.on_range, qos_profile_sensor_data)
        self.create_subscription(CameraInfo, '/thermal/camera_info', self.on_info,
                                 qos_profile_sensor_data)
        self.create_subscription(Status, '/ap/status', self.on_ap,
                                 qos_profile_sensor_data, raw=True)
        self.create_subscription(Odometry, '/localization/odom', self.on_odom,
                                 qos_profile_sensor_data)
        self.create_service(SetBool, '/autonomy/hotbox_seek/enable', self.enable)
        self.tick(self.update)

    # ---- entradas: conversao de mensagem ROS para dados simples ----------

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

    def on_info(self, msg):
        if msg.width > 0 and msg.height > 0:
            self.image_size = (msg.width, msg.height)
            self.focal = float(msg.k[0])

    # ---- laco: I/O apenas; a decisao e da HotboxSeekPolicy ----------------

    def update(self):
        velocity, note = self.step()
        if velocity is not None:
            self.pub.publish(String(data=json.dumps({
                'source': 'precision', 'stamp': self.now(),
                'ttl': self.settings['proposal_ttl'], 'priority': 60,
                'frame': 'base_link', 'mode': 'velocity', 'velocity': list(velocity)})))
        self.report(note, velocity)

    def report(self, note, velocity):
        self.status.publish(String(data=json.dumps({
            'stage': self.stage, 'note': note, 'stop_stage': self.stop_stage,
            'require_baton': self.require_baton,
            'enabled': self.enabled, 'completed_stages': list(self.completed),
            'abort': self.abort, 'baton': self.baton(),
            'flight_ready': self.flight_ready(), 'health': self.state,
            'hot_seen': self.fresh_single(),
            'visiting': self.visiting, 'visited': list(self.visited),
            'targets_m': [list(t) for t in self.targets],
            'search_height_m': self.settings['search_height'],
            'centre_error_px': self.centre_error_px,
            'ground_error_m': None if self.ground_error_m is None else list(self.ground_error_m),
            'height_m': self.height if self.height_fresh() else None,
            'travelled_m': self.travelled() if self.odom is not None else None,
            'release_state': self.release_state,
            'velocity': None if velocity is None else list(velocity)})))


def main():
    from ..perception.rgbd_nodes import run
    run(HotboxSeek)
