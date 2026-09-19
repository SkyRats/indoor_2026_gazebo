"""Detector radiometrico de caixa quente, sem acesso ao estado do simulador.

Entrada: ``/thermal/image_raw`` (``32FC1``, graus Celsius).
Saidas: ``/perception/hot_boxes`` e ``/perception/thermal/status``.
Saude: cada imagem valida produz ``OK``; sem imagem processada por um segundo,
o watchdog publica ``STALE``. Cena valida sem hotspot continua saudavel.
"""
from dataclasses import asdict, dataclass
import json
import math
import time

import cv2
import numpy as np
import rclpy
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String


@dataclass(frozen=True)
class HotRegion:
    candidate_id: str
    bbox_px: tuple
    centre_px: tuple
    area_px: int
    max_celsius: float
    mean_celsius: float


def detect_hot_regions(image, min_celsius, min_delta_celsius, min_area_px):
    """Segmenta regioes quentes contra a mediana radiometrica do quadro."""
    data = np.asarray(image, dtype=np.float32)
    finite = np.isfinite(data)
    if data.ndim != 2 or not finite.any():
        return [], math.nan, math.nan
    background = float(np.median(data[finite]))
    threshold = max(float(min_celsius), background+float(min_delta_celsius))
    mask = (finite & (data >= threshold)).astype(np.uint8)
    count, labels, stats, centroids = cv2.connectedComponentsWithStats(mask, 8)
    regions = []
    for label in range(1, count):
        area = int(stats[label, cv2.CC_STAT_AREA])
        if area < min_area_px:
            continue
        values = data[labels == label]
        regions.append((
            float(values.max()),
            (int(stats[label, cv2.CC_STAT_LEFT]),
             int(stats[label, cv2.CC_STAT_TOP]),
             int(stats[label, cv2.CC_STAT_WIDTH]),
             int(stats[label, cv2.CC_STAT_HEIGHT])),
            (float(centroids[label, 0]), float(centroids[label, 1])),
            area, float(values.mean())))
    regions.sort(key=lambda region: (-region[0], -region[3]))
    return [HotRegion(f'thermal_{index}', bbox, centre, area, peak, mean)
            for index, (peak, bbox, centre, area, mean)
            in enumerate(regions, 1)], \
        background, threshold


def image_array(msg):
    if msg.encoding != '32FC1' or msg.step < msg.width*4:
        raise ValueError('esperado Image 32FC1 com step valido')
    dtype = '>f4' if msg.is_bigendian else '<f4'
    row_values = msg.step//4
    values = np.frombuffer(msg.data, dtype=dtype)
    if values.size < row_values*msg.height:
        raise ValueError('payload termico truncado')
    return values[:row_values*msg.height].reshape(
        msg.height, row_values)[:, :msg.width]


class ThermalDetectorNode(Node):
    def __init__(self):
        super().__init__('thermal_detector')
        self.cfg = {}
        for name, kind in (
                ('min_celsius', rclpy.Parameter.Type.DOUBLE),
                ('min_delta_celsius', rclpy.Parameter.Type.DOUBLE),
                ('min_area_px', rclpy.Parameter.Type.INTEGER),
                ('max_age', rclpy.Parameter.Type.DOUBLE)):
            self.declare_parameter(
                name, kind, ParameterDescriptor(read_only=True))
            self.cfg[name] = self.get_parameter(name).value
        self.last_stamp = -math.inf
        self.last_wall = -math.inf
        self.detections = self.create_publisher(
            String, '/perception/hot_boxes', 10)
        self.status = self.create_publisher(
            String, '/perception/thermal/status', 10)
        self.create_subscription(Image, '/thermal/image_raw', self.on_image,
                                 qos_profile_sensor_data)
        self.wall = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(0.5, self.watchdog, clock=self.wall)

    def watchdog(self):
        if time.monotonic()-self.last_wall > 1.0:
            self.status.publish(String(data=json.dumps({'state': 'STALE'})))

    def on_image(self, msg):
        stamp = msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
        age = self.get_clock().now().nanoseconds*1e-9-stamp
        if stamp <= self.last_stamp or not -0.05 <= age <= self.cfg['max_age']:
            return
        try:
            image = image_array(msg)
        except ValueError as error:
            self.status.publish(String(data=json.dumps({
                'state': 'INVALID', 'reason': str(error)})))
            return
        regions, background, threshold = detect_hot_regions(
            image, self.cfg['min_celsius'], self.cfg['min_delta_celsius'],
            self.cfg['min_area_px'])
        self.last_stamp = stamp
        self.last_wall = time.monotonic()
        payload = {
            'stamp': stamp, 'frame_id': msg.header.frame_id,
            'hot': bool(regions),
            'background_celsius': background, 'threshold_celsius': threshold,
            'candidates': [asdict(region) for region in regions],
        }
        self.detections.publish(String(data=json.dumps(payload)))
        self.status.publish(String(data=json.dumps({
            'state': 'OK', 'stamp': stamp, 'hot_regions': len(regions)})))


def main(args=None):
    # Laco guardado (ver rgbd_nodes.run): um `take` que falha na
    # desserializacao nao derruba o detector nem, por ele, a pilha.
    from .rgbd_nodes import run
    run(ThermalDetectorNode)
