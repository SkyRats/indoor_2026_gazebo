"""A janela da sala escura vista de dentro, pela camera frontal. So observa.

Entradas: `image` e `camera_info` (remapeados para a camera esquerda da ZED).
Saida: `/perception/bright_openings` (JSON: carimbo, quadro, focal e os
retangulos claros) e `/perception/bright_openings/status`.
Saude: `STALE` sem quadro processado ha mais de 1 s.
"""
import json
import time

import numpy as np
from rclpy.clock import Clock, ClockType
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String

from .bright_opening import find_bright_openings
from ..runtime import Base


class BrightOpeningDetector(Base):
    def __init__(self):
        super().__init__('bright_opening_detector',
                         ['max_rate', 'bright_value', 'min_area_px', 'min_fill_ratio'])
        self.focal = None
        self.last_wall = -1e9
        self.pub = self.create_publisher(String, '/perception/bright_openings', 10)
        self.status = self.create_publisher(String, '/perception/bright_openings/status', 10)
        self.create_subscription(Image, 'image', self.on_image, qos_profile_sensor_data)
        self.create_subscription(CameraInfo, 'camera_info', self.on_info, qos_profile_sensor_data)
        self.create_timer(0.5, self.watchdog, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def on_info(self, msg):
        if msg.k[0] > 0:
            self.focal = float(msg.k[0])

    def on_image(self, msg):
        now = time.monotonic()
        channels = {'rgb8': 3, 'bgr8': 3, 'bgra8': 4, 'rgba8': 4}.get(msg.encoding)
        if channels is None or self.focal is None or now-self.last_wall < 1.0/self.settings['max_rate']:
            return
        frame = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)[
            :, :msg.width*channels].reshape(msg.height, msg.width, channels)[:, :, :3]
        openings = find_bright_openings(np.ascontiguousarray(frame), self.settings)
        stamp = msg.header.stamp.sec+msg.header.stamp.nanosec/1e9
        self.last_wall = now
        self.pub.publish(String(data=json.dumps({
            'schema_version': 1, 'stamp': stamp, 'image_size': [msg.width, msg.height],
            'focal_px': self.focal, 'openings': openings})))
        self.status.publish(String(data=json.dumps(
            {'state': 'OK', 'stamp': stamp, 'openings': len(openings)})))

    def watchdog(self):
        if time.monotonic()-self.last_wall > 1.0:
            self.status.publish(String(data=json.dumps({'state': 'STALE'})))


def main():
    from .rgbd_nodes import run
    run(BrightOpeningDetector)
