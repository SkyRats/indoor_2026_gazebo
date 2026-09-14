"""Varredura horizontal a partir da profundidade estereo: o /scan sem LiDAR.

O LiDAR 2D queimou (13/set/2026) e nao ha outro sensor de distancia no plano
do voo. O contrato `/scan` fica (ADR 0005: muda de onde vem o dado, nunca o
contrato): supervisor, escudo e comportamentos continuam lendo uma
`LaserScan`. O que muda e a origem — uma faixa horizontal da imagem de
profundidade, com a altura do envelope do veiculo, projetada em eixos do
corpo e reduzida ao eco mais proximo por setor angular (ADR 0020).

O que isto **nao** e:

- 360 graus. So o campo de visao da camera. Fora dele nao ha raio nenhum, e
  o corredor de um rumo sem raios le "livre" — lateral e re ficam sem
  protecao pela varredura, como no veiculo real.
- Retorno em superficie sem textura. A estereo nao mede parede lisa; onde a
  profundidade e NaN a varredura devolve `inf`, que e "nada ate o alcance".
  O LiDAR media isso. O escudo nao tem como saber a diferenca.
- Alcance curto. Abaixo de `min_depth` a estereo nao mede. Um pixel `-inf`
  (a ZED marca assim o que esta perto demais) vira eco em `min_depth`, que e
  a leitura conservadora; um NaN, nao.

A faixa e o eco minimo por setor sao deliberados: o que o veiculo ocupa e o
envelope inteiro, nao um plano de 2 cm, e obstaculo em qualquer altura dele
conta.
"""
import json
import math
import time

import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.clock import Clock, ClockType
from rclpy.qos import qos_profile_sensor_data
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image, LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

from .rgbd_nodes import run, settings, stamp_seconds
from .window_geometry import transform_matrix

#: Setor angular de cada raio. 0.25 grau e o que o perfil de precisao pedia ao
#: LiDAR; a 3 m da 13 mm entre raios, menor que o poste de 50 mm.
ANGLE_STEP = math.radians(0.25)
#: Frame da varredura: eixos do corpo (safety/corridor.py::scan_readable).
FRAME = 'base_link'


def pixel_rays(matrix, height, width):
    """Direcoes (x/z, y/z) de cada pixel, a partir das intrinsecas."""
    fx, fy, cx, cy = matrix[0, 0], matrix[1, 1], matrix[0, 2], matrix[1, 2]
    u = (np.arange(width, dtype=np.float64)-cx)/fx
    v = (np.arange(height, dtype=np.float64)-cy)/fy
    return np.meshgrid(u, v)


def sector(matrix, width, rotation):
    """(angle_min, angle_max) no corpo: os raios pelas bordas esquerda e direita.

    A camera pode estar montada com guinada; o setor vem das bordas
    projetadas, nao de um FOV suposto simetrico.
    """
    fx, cx = matrix[0, 0], matrix[0, 2]
    edges = np.array([[(0-cx)/fx, 0.0, 1.0], [(width-1-cx)/fx, 0.0, 1.0]]) @ rotation.T
    angles = np.arctan2(edges[:, 1], edges[:, 0])
    return float(angles.min()), float(angles.max())


def scan_from_depth(depth, rays, matrix, rotation, translation, half_height,
                    range_min, range_max):
    """Eco mais proximo por setor, em eixos do corpo.

    `depth` e a imagem em metros (NaN/inf sem retorno; -inf perto demais),
    `rays` vem de `pixel_rays`, `rotation`/`translation` levam do frame
    optico da camera ao corpo. Devolve (angle_min, ranges) com `inf` onde
    nenhum pixel da faixa retornou.
    """
    angle_min, angle_max = sector(matrix, depth.shape[1], rotation)
    count = int(math.floor((angle_max-angle_min)/ANGLE_STEP))+1
    ranges = np.full(count, np.inf)
    z = np.where(np.isneginf(depth), range_min, depth).astype(np.float64)
    valid = np.isfinite(z) & (z > 0)
    if not valid.any():
        return angle_min, ranges
    z = z[valid]
    points = np.column_stack((rays[0][valid]*z, rays[1][valid]*z, z)) @ rotation.T + translation
    inside = np.abs(points[:, 2]) <= half_height
    if not inside.any():
        return angle_min, ranges
    points = points[inside]
    distance = np.hypot(points[:, 0], points[:, 1])
    keep = distance <= range_max
    if not keep.any():
        return angle_min, ranges
    points, distance = points[keep], distance[keep]
    bins = np.clip(np.rint((np.arctan2(points[:, 1], points[:, 0])-angle_min)/ANGLE_STEP)
                   .astype(int), 0, count-1)
    np.minimum.at(ranges, bins, distance)
    return angle_min, ranges


class DepthScanNode(Node):
    def __init__(self):
        super().__init__('depth_scan')
        self.cfg = settings(self, ('min_depth', 'max_depth', 'max_age', 'envelope_height'))
        self.bridge = CvBridge()
        self.info = None
        self.rays = None
        self.rays_key = None
        self.last_wall = -math.inf
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.pub = self.create_publisher(LaserScan, 'scan', qos_profile_sensor_data)
        self.status = self.create_publisher(String, '/perception/scan/status', 10)
        self.create_subscription(CameraInfo, 'camera_info', self.on_info, qos_profile_sensor_data)
        self.create_subscription(Image, 'depth', self.on_depth, qos_profile_sensor_data)
        self.wall_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(0.5, self.watchdog, clock=self.wall_clock)

    def on_info(self, msg):
        self.info = msg

    def watchdog(self):
        if time.monotonic()-self.last_wall > 1.0:
            self.status.publish(String(data=json.dumps({'state': 'STALE'})))

    def on_depth(self, msg):
        info = self.info
        if info is None or (info.width, info.height) != (msg.width, msg.height):
            return
        if info.header.frame_id != msg.header.frame_id:
            return
        stamp = stamp_seconds(msg.header)
        age = self.get_clock().now().nanoseconds/1e9-stamp
        if not -0.05 <= age <= self.cfg['max_age']:
            return
        if msg.encoding not in ('32FC1', '16UC1'):
            return
        try:
            tf = self.tf_buffer.lookup_transform(FRAME, msg.header.frame_id, rclpy.time.Time())
        except TransformException:
            self.status.publish(String(data=json.dumps({'state': 'WAITING_TF', 'stamp': stamp})))
            return
        started = time.monotonic()
        depth = self.bridge.imgmsg_to_cv2(msg).astype(np.float32)
        if msg.encoding == '16UC1':
            depth = np.where(depth == 0, np.nan, depth*0.001)
        matrix = np.asarray(info.p).reshape(3, 4)[:, :3]
        key = (msg.width, msg.height, tuple(np.round(matrix.ravel(), 6)))
        if key != self.rays_key:
            self.rays, self.rays_key = pixel_rays(matrix, msg.height, msg.width), key
        t, q = tf.transform.translation, tf.transform.rotation
        rotation, translation = transform_matrix((t.x, t.y, t.z), (q.x, q.y, q.z, q.w))
        angle_min, ranges = scan_from_depth(
            depth, self.rays, matrix, rotation, translation,
            0.5*self.cfg['envelope_height'], self.cfg['min_depth'], self.cfg['max_depth'])
        scan = LaserScan()
        scan.header.stamp = msg.header.stamp
        scan.header.frame_id = FRAME
        scan.angle_min = float(angle_min)
        scan.angle_max = float(angle_min+(len(ranges)-1)*ANGLE_STEP)
        scan.angle_increment = ANGLE_STEP
        scan.range_min = float(self.cfg['min_depth'])
        scan.range_max = float(self.cfg['max_depth'])
        scan.ranges = [float(r) for r in ranges]
        self.pub.publish(scan)
        self.last_wall = time.monotonic()
        self.status.publish(String(data=json.dumps({
            'state': 'OK', 'stamp': stamp, 'processing_ms': (self.last_wall-started)*1000,
            'rays': len(ranges), 'returns': int(np.isfinite(ranges).sum())})))


def main():
    run(DepthScanNode)
