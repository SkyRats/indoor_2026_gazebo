"""Leva o drone da plataforma de decolagem ate diante da janela 1. Propoe,
nunca comanda.

Entradas: `/localization/odom`, `/ap/status`, `/autonomy/state`.
Saidas: `/autonomy/proposals/precision` (so em `transit`) e
`/autonomy/entry/status`. Servico: `/autonomy/entry/enable`.
Saude: `flight_ready` no status — GUIDED em voo, supervisor `NOMINAL` e
odometria recentes; sem isso fica em `HOLD` e nao propoe.

A maquina de estados vive em `course_entry_policy.CourseEntryPolicy` (modulo
puro); este no so faz o que a politica nao pode: parametros, publishers,
subscriptions e conversao de mensagem em dados simples.
"""
import json
import time

import rclpy
from ardupilot_msgs.msg import Status
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from rclpy.serialization import deserialize_message
from std_msgs.msg import String
from std_srvs.srv import SetBool

from .course_entry_policy import CourseEntryPolicy, STAGES
from ..runtime import Base, finite_odom, stamp_seconds

__all__ = ['CourseEntry', 'STAGES', 'main']


class CourseEntry(Base, CourseEntryPolicy):
    def __init__(self):
        super().__init__('course_entry', [
            'right_m', 'back_m', 'speed', 'arrive_tolerance', 'settle_s',
            'stage_timeout', 'proposal_ttl'])
        CourseEntryPolicy.__init__(self, self.settings)
        self.pub = self.create_publisher(String, '/autonomy/proposals/precision', 10)
        self.status = self.create_publisher(String, '/autonomy/entry/status', 10)
        self.create_subscription(Status, '/ap/status', self.on_ap,
                                 qos_profile_sensor_data, raw=True)
        self.create_subscription(Odometry, '/localization/odom', self.on_odom,
                                 qos_profile_sensor_data)
        self.create_service(SetBool, '/autonomy/entry/enable', self.enable)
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
            'flight_ready': self.flight_ready(), 'health': self.state,
            'error_m': None if self.error_m is None else list(self.error_m),
            # Pose de decolagem em odom: quem vem depois (precision_land)
            # conhece a arena em relacao a ela.
            'origin': None if self.origin is None else list(self.origin),
            'velocity': None if velocity is None else list(velocity)})))


def main():
    from ..perception.rgbd_nodes import run
    run(CourseEntry)
