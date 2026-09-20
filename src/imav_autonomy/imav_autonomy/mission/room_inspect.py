"""Missao 2: entra na sala escura, acende os LEDs, conta os bonecos e sai.
Propoe, nunca comanda.

Entradas: `/localization/odom`, `/ap/status`, `/range/down`, `/autonomy/precision/status`
(o `window_traverse`, que e quem atravessa o vao da sala),
`/perception/bright_openings` (o vao visto de dentro, para sair),
`/perception/babies`, `/autonomy/entry/status` (pose de decolagem, quando o
`course_entry` existe) e `/autonomy/state`.
Saidas: `/autonomy/proposals/precision`, `/autonomy/room_inspect/status`,
`/room_light/command` (std_msgs/Bool: o LED e de outro no — o GPIO no drone
real, a camera simulada no Gazebo) e `/mission2/baby_count` (JSON com o numero,
para a tela da estacao: `tools/show_baby_count.py`).
Servico: `/autonomy/room_inspect/enable`.
Saude: `flight_ready` no status — GUIDED em voo, supervisor `NOMINAL` e
odometria recentes; sem isso fica em `HOLD` e nao propoe.

A maquina de estados vive em `room_inspect_policy.RoomInspectPolicy` (modulo
puro).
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
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool

from .room_inspect_policy import RoomInspectPolicy, STAGES
from ..runtime import Base, finite_odom, stamp_seconds

__all__ = ['RoomInspect', 'STAGES', 'main']


class RoomInspect(Base, RoomInspectPolicy):
    def __init__(self):
        super().__init__('room_inspect', [
            'window_ahead_m', 'window_left_m', 'window_height', 'vertical_bias_m', 'standoff_m', 'inside_m',
            'room_centre_ahead_m', 'room_centre_left_m', 'survey_height', 'survey_offset_m',
            'dwell_s', 'transit_speed', 'cross_speed', 'arrive_tolerance', 'height_tolerance',
            'yaw_tolerance', 'confirm_frames', 'merge_m', 'max_age', 'stage_timeout',
            'proposal_ttl', 'inspect', 'camera_left_m', 'opening_width_m', 'realign_tolerance_m',
            'realign_settle_s', 'realign_timeout_s', 'bright_max_age'])
        RoomInspectPolicy.__init__(self, self.settings)
        self.pub = self.create_publisher(String, '/autonomy/proposals/precision', 10)
        self.status = self.create_publisher(String, '/autonomy/room_inspect/status', 10)
        self.light_pub = self.create_publisher(Bool, '/room_light/command', 10)
        self.count_pub = self.create_publisher(String, '/mission2/baby_count', 10)
        self.create_subscription(String, '/autonomy/entry/status', self.on_entry, 10)
        self.create_subscription(String, '/perception/babies', self.on_babies_msg, 10)
        self.create_subscription(Range, '/range/down', self.on_range, qos_profile_sensor_data)
        self.create_subscription(String, '/autonomy/precision/status', self.on_traverse_msg, 10)
        self.create_subscription(String, '/perception/bright_openings', self.on_bright_msg, 10)
        self.create_subscription(Status, '/ap/status', self.on_ap,
                                 qos_profile_sensor_data, raw=True)
        self.create_subscription(Odometry, '/localization/odom', self.on_odom,
                                 qos_profile_sensor_data)
        self.create_service(SetBool, '/autonomy/room_inspect/enable', self.enable)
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

    def on_bright_msg(self, msg):
        try:
            data = json.loads(msg.data)
            float(data['stamp']), float(data['focal_px']), list(data['openings']), data['image_size'][0]
        except (ValueError, KeyError, TypeError, IndexError):
            return
        self.on_bright(data)

    def on_traverse_msg(self, msg):
        try:
            self.on_traverse(json.loads(msg.data))
        except ValueError:
            return

    def on_entry(self, msg):
        try:
            origin = json.loads(msg.data).get('origin')
        except ValueError:
            return
        if origin and len(origin) == 3 and all(math.isfinite(float(v)) for v in origin):
            self.entry_origin = tuple(float(v) for v in origin)

    def on_babies_msg(self, msg):
        try:
            data = json.loads(msg.data)
            float(data['stamp']), float(data['height_m']), float(data['focal_px'])
            list(data['babies']), tuple(data['image_size'])
        except (ValueError, KeyError, TypeError):
            return
        self.on_babies(data)

    def update(self):
        velocity, note = self.step()
        if velocity is not None:
            self.pub.publish(String(data=json.dumps({
                'source': 'precision', 'stamp': self.now(),
                'ttl': self.settings['proposal_ttl'], 'priority': 60,
                'frame': 'base_link', 'mode': 'velocity', 'velocity': list(velocity)})))
        # O pedido ao LED e repetido a cada tick: quem perde uma mensagem nao
        # fica com a sala acesa (ou apagada) para sempre.
        self.light_pub.publish(Bool(data=bool(self.light and self.enabled)))
        count = self.tracks.count()
        final = self.stage == 'done'
        self.count_pub.publish(String(data=json.dumps(
            {'stamp': self.now(), 'count': count, 'final': final})))
        self.status.publish(String(data=json.dumps({
            'stage': self.stage, 'note': note, 'enabled': self.enabled,
            'completed_stages': list(self.completed), 'abort': self.abort,
            'flight_ready': self.flight_ready(), 'health': self.state,
            'light': self.light, 'count': count, 'final': final,
            'frames': self.frames,
            'tracks': [[t[0], t[1], t[2]] for t in self.tracks.tracks],
            'origin': None if self.origin is None else list(self.origin),
            'gate': None if self.gate is None else list(self.gate),
            'bright': None if self.bright is None else list(self.bright),
            'bright_fresh': self.bright_fresh(),
            'traverse_stage': self.traverse.get('stage'),
            'traverse_crossings': self.traverse.get('crossings'),
            'altitude_m': None if self.floor_z is None or self.odom is None else self.altitude(),
            'viewpoints_left': len(self.viewpoints),
            'error_m': None if self.error_m is None else list(self.error_m),
            'velocity': None if velocity is None else list(velocity)})))


def main():
    from ..perception.rgbd_nodes import run
    run(RoomInspect)
