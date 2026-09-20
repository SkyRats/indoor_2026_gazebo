"""Bonecos vistos pela camera inferior na sala escura. So observa; nunca comanda.

Entradas: a imagem da camera inferior (`image_topic`; no simulador, a da sala
com a iluminacao refeita), o `camera_info` ao lado dela e `/range/down` (a
escala metros/pixel sai da altura sobre o que esta embaixo).
Saidas: `/perception/babies` (JSON: carimbo, quadro, focal, altura e a lista de
bonecos), `/perception/babies/status` e `/perception/babies/debug` (a imagem
com cada boneco marcado, para o RViz e para a tela da estacao).
Saude: `STALE` sem quadro processado ha mais de 1 s; quadro sem boneco e
saudavel.
"""
import json
import math
import time

import cv2
import numpy as np
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, Range
from std_msgs.msg import String

from .baby_detection import detect_babies
from ..runtime import Base


class BabyDetector(Base):
    def __init__(self):
        super().__init__('baby_detector', [
            'max_rate', 'min_luma', 'cr_min', 'cr_max', 'cb_min', 'cb_max', 'thin_m',
            'merge_m', 'min_skin_m2', 'max_skin_m2', 'max_extent_m', 'min_height', 'max_height'])
        self.declare_parameter('image_topic', rclpy.Parameter.Type.STRING)
        topic = self.get_parameter('image_topic').value
        self.focal = None
        self.height = None
        self.height_at = -math.inf
        self.last_wall = -1e9
        self.pub = self.create_publisher(String, '/perception/babies', 10)
        self.status = self.create_publisher(String, '/perception/babies/status', 10)
        self.debug = self.create_publisher(Image, '/perception/babies/debug', 2)
        self.create_subscription(Image, topic, self.on_image, qos_profile_sensor_data)
        self.create_subscription(CameraInfo, topic.rsplit('/', 1)[0]+'/camera_info', self.on_info,
                                 qos_profile_sensor_data)
        self.create_subscription(Range, '/range/down', self.on_range, qos_profile_sensor_data)
        self.create_timer(0.5, self.watchdog, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def on_info(self, msg):
        if msg.k[0] > 0:
            self.focal = float(msg.k[0])

    def on_range(self, msg):
        if math.isfinite(msg.range) and msg.min_range <= msg.range <= msg.max_range:
            self.height, self.height_at = float(msg.range), time.monotonic()

    def on_image(self, msg):
        now = time.monotonic()
        if (msg.encoding not in ('rgb8', 'bgr8') or self.focal is None
                or now-self.last_wall < 1.0/self.settings['max_rate']):
            return
        if (self.height is None or now-self.height_at > 0.5
                or not self.settings['min_height'] <= self.height <= self.settings['max_height']):
            return
        frame = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)[
            :, :msg.width*3].reshape(msg.height, msg.width, 3)
        bgr = np.ascontiguousarray(frame[:, :, ::-1] if msg.encoding == 'rgb8' else frame)
        babies = detect_babies(bgr, self.focal/self.height, self.settings)
        stamp = msg.header.stamp.sec+msg.header.stamp.nanosec/1e9
        self.last_wall = now
        self.pub.publish(String(data=json.dumps({
            'schema_version': 1, 'stamp': stamp, 'frame_id': msg.header.frame_id,
            'image_size': [msg.width, msg.height], 'focal_px': self.focal,
            'height_m': self.height, 'babies': babies})))
        self.status.publish(String(data=json.dumps(
            {'state': 'OK', 'stamp': stamp, 'babies': len(babies)})))
        if self.debug.get_subscription_count():
            for baby in babies:
                centre = tuple(int(round(v)) for v in baby['centre_px'])
                cv2.circle(bgr, centre, int(0.25*self.focal/self.height), (0, 255, 0), 2)
            out = Image()
            out.header, out.height, out.width = msg.header, msg.height, msg.width
            out.encoding, out.step, out.data = 'bgr8', msg.width*3, bgr.tobytes()
            self.debug.publish(out)

    def watchdog(self):
        if time.monotonic()-self.last_wall > 1.0:
            self.status.publish(String(data=json.dumps({'state': 'STALE'})))


def main():
    from .rgbd_nodes import run
    run(BabyDetector)
