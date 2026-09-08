"""Degrada sensores da simulacao de forma reproduzivel.

So roda quando o perfil pede alguma falha. Nesse caso o Gazebo passa a
publicar em /sim/raw/*. Para odometria a falha fica antes do adaptador:
backend -> /sim/raw/backend_odom -> /localization/backend/odom -> adaptador.

Reprodutibilidade: todo sorteio sai de random.Random(seed) e as janelas de
falha sao medidas a partir do primeiro carimbo de tempo recebido, nao do
relogio de parede. Mesmo seed e mesmo perfil dao a mesma sequencia de falhas.
"""
import math
import hashlib
import copy
import random

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rcl_interfaces.msg import ParameterDescriptor
from nav_msgs.msg import Odometry
from sensor_msgs.msg import CameraInfo, Image, LaserScan, Range

PARAMETERS = ('seed', 'latency', 'jitter', 'dropout', 'noise',
              'freeze_start', 'freeze_duration',
              'lidar_loss_start', 'lidar_loss_duration',
              'odom_loss_start', 'odom_loss_duration', 'stereo_offset')


def stamp_seconds(stamp):
    return stamp.sec + stamp.nanosec / 1e9


class Channel:
    """Fila de saida de um topico: atrasa, congela, perde e corta."""

    def __init__(self, node, publisher, loss_start, loss_duration):
        self.node = node
        self.publisher = publisher
        self.loss_start = loss_start
        self.loss_duration = loss_duration
        self.pending = []
        self.topic = publisher.topic_name
        self.frozen = None

    def blackout(self, elapsed):
        return self.loss_duration > 0 and \
            self.loss_start <= elapsed < self.loss_start + self.loss_duration

    def submit(self, msg, elapsed, now):
        settings = self.node.settings
        if self.blackout(elapsed):
            return
        rng = self.node.random_for(self.topic,msg)
        if settings['dropout'] > 0 and rng.random() < settings['dropout']:
            return
        frozen = settings['freeze_duration'] > 0 and \
            settings['freeze_start'] <= elapsed < settings['freeze_start'] + settings['freeze_duration']
        if frozen:
            # Congelamento e diferente de perda: o consumidor continua vendo
            # mensagens, e so o conteudo que parou de mudar.
            if self.frozen is None:
                self.frozen = msg
            msg = self.frozen
        else:
            self.frozen = None
        delay = settings['latency']
        if settings['jitter'] > 0:
            delay += rng.uniform(0.0, settings['jitter'])
        self.pending.append((stamp_seconds(msg.header.stamp) + delay, copy.deepcopy(msg)))

    def flush(self, now):
        ready = [item for item in self.pending if item[0] <= now]
        self.pending = [item for item in self.pending if item[0] > now]
        for _, msg in sorted(ready, key=lambda item: item[0]):
            self.publisher.publish(msg)


class FaultInjection(Node):
    def __init__(self):
        super().__init__('fault_injection')
        self.settings = {}
        for key in PARAMETERS:
            self.declare_parameter(key, rclpy.Parameter.Type.INTEGER if key == 'seed' else rclpy.Parameter.Type.DOUBLE, ParameterDescriptor(
                read_only=True, description='Perfil versionado; ver docs/configuration.md'))
            self.settings[key] = float(self.get_parameter(key).value)
        if not all(math.isfinite(v) and v >= 0 for v in self.settings.values()):
            raise ValueError('invalid fault settings')
        self.start = None

        scan = self.create_publisher(LaserScan, '/scan', qos_profile_sensor_data)
        down = self.create_publisher(Range, '/range/down', qos_profile_sensor_data)
        odom = self.create_publisher(
            Odometry, '/localization/backend/odom', qos_profile_sensor_data)
        self.scan = Channel(self, scan, self.settings['lidar_loss_start'],
                            self.settings['lidar_loss_duration'])
        self.range = Channel(self, down, 0.0, 0.0)
        self.odom = Channel(self, odom, self.settings['odom_loss_start'],
                            self.settings['odom_loss_duration'])
        self.channels = [self.scan, self.range, self.odom]

        self.create_subscription(LaserScan, '/sim/raw/scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Range, '/sim/raw/range/down', self.on_range, qos_profile_sensor_data)
        self.create_subscription(
            Odometry, '/sim/raw/backend_odom', self.on_odom, qos_profile_sensor_data)

        if self.settings['stereo_offset'] > 0:
            self.stereo = []
            for topic, kind in (('image_raw', Image), ('camera_info', CameraInfo)):
                publisher = self.create_publisher(kind, f'/zed_mini/right/{topic}',
                                                  qos_profile_sensor_data)
                channel = Channel(self, publisher, 0.0, 0.0)
                self.stereo.append(channel)
                self.create_subscription(
                    kind, f'/sim/raw/zed_mini/right/{topic}',
                    lambda msg, c=channel: self.on_stereo(c, msg), qos_profile_sensor_data)
            self.channels.extend(self.stereo)

        self.create_timer(0.005, self.flush)
        self.get_logger().info(
            'injecao de falhas ativa: ' +
            ', '.join(f'{k}={v:g}' for k, v in self.settings.items() if v))

    def elapsed(self, msg):
        stamp = stamp_seconds(msg.header.stamp)
        return stamp

    def now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def on_scan(self, msg):
        self.random = self.random_for('/scan',msg)
        if self.settings['noise'] > 0:
            msg.ranges = [self.perturb(r, msg.range_min, msg.range_max) for r in msg.ranges]
        self.scan.submit(msg, self.elapsed(msg), self.now())

    def on_range(self, msg):
        self.random = self.random_for('/range/down',msg)
        if self.settings['noise'] > 0:
            msg.range = self.perturb(msg.range, msg.min_range, msg.max_range)
        self.range.submit(msg, self.elapsed(msg), self.now())

    def on_odom(self, msg):
        self.odom.submit(msg, self.elapsed(msg), self.now())

    def on_stereo(self, channel, msg):
        shifted = copy.deepcopy(msg)
        stamp = stamp_seconds(msg.header.stamp)+self.settings['stereo_offset']
        shifted.header.stamp.sec = int(stamp)
        shifted.header.stamp.nanosec = int(round((stamp % 1)*1e9))
        if shifted.header.stamp.nanosec == 1000000000:
            shifted.header.stamp.sec += 1
            shifted.header.stamp.nanosec = 0
        channel.pending.append((stamp,shifted))

    def random_for(self,topic,msg):
        key = f"{int(self.settings['seed'])}:{topic}:{msg.header.stamp.sec}:{msg.header.stamp.nanosec}"
        return random.Random(int.from_bytes(hashlib.sha256(key.encode()).digest()[:8],'big'))

    def perturb(self, value, low, high):
        """Ruido gaussiano saturado na faixa do sensor; nao-finito passa intacto."""
        if not math.isfinite(value):
            return value
        return min(max(value + self.random.gauss(0.0, self.settings['noise']), low), high)

    def flush(self):
        now = self.now()
        for channel in self.channels:
            channel.flush(now)


def main(args=None):
    rclpy.init(args=args)
    node = FaultInjection()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
