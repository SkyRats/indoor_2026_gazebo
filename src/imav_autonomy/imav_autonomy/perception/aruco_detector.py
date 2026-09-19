"""Marcadores ArUco vistos pela camera inferior. So observa; nunca comanda.

Entradas: `/down_cam/image_raw`, `/down_cam/camera_info`.
Saidas: `/perception/aruco` (JSON: carimbo, tamanho do quadro, focal e a lista
de marcadores) e `/perception/aruco/status`.
Saude: `STALE` sem quadro processado ha mais de 1 s; quadro sem marcador e
saudavel.
"""
import json
import time

import numpy as np
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String

from .aruco_detection import detect_markers

ENCODINGS = {'rgb8': 3, 'bgr8': 3, 'mono8': 1}


class ArucoDetectorNode(Node):
    def __init__(self):
        super().__init__('aruco_detector')
        self.focal = None
        self.last_wall = -1e9
        self.pub = self.create_publisher(String, '/perception/aruco', 10)
        self.status = self.create_publisher(String, '/perception/aruco/status', 10)
        self.create_subscription(Image, '/down_cam/image_raw', self.on_image,
                                 qos_profile_sensor_data)
        self.create_subscription(CameraInfo, '/down_cam/camera_info', self.on_info,
                                 qos_profile_sensor_data)
        self.create_timer(0.5, self.watchdog, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def on_info(self, msg):
        if msg.k[0] > 0:
            self.focal = float(msg.k[0])

    def on_image(self, msg):
        channels = ENCODINGS.get(msg.encoding)
        if channels is None or self.focal is None:
            return
        frame = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)[
            :, :msg.width*channels].reshape(msg.height, msg.width, channels)
        grey = frame[:, :, 0] if channels == 1 else frame.mean(axis=2).astype(np.uint8)
        markers = detect_markers(np.ascontiguousarray(grey))
        stamp = msg.header.stamp.sec+msg.header.stamp.nanosec/1e9
        self.last_wall = time.monotonic()
        self.pub.publish(String(data=json.dumps({
            'schema_version': 1, 'stamp': stamp, 'frame_id': msg.header.frame_id,
            'image_size': [msg.width, msg.height], 'focal_px': self.focal,
            'markers': markers})))
        self.status.publish(String(data=json.dumps({
            'state': 'OK', 'stamp': stamp, 'markers': [m['id'] for m in markers]})))

    def watchdog(self):
        if time.monotonic()-self.last_wall > 1.0:
            self.status.publish(String(data=json.dumps({'state': 'STALE'})))


def main():
    from .rgbd_nodes import run
    run(ArucoDetectorNode)
