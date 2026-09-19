"""Guarda de soltura do cone sobre uma unica assinatura termica.

Entradas: ``/perception/hot_boxes``, ``/thermal/camera_info``,
``/range/down``, ``/autonomy/state`` e ``/payload/status``.
Saidas: chamada unica a ``/payload/release`` e
``/autonomy/hotbox/status``. Este no nao publica movimento.

A liberacao so ocorre com sistema NOMINAL recente, exatamente uma regiao
quente recente, alvo centralizado, altura dentro do envelope e confirmacao
continua. Qualquer condicao desconhecida reinicia a confirmacao.
"""
import json
import math
import time

import rclpy
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Range
from std_msgs.msg import String
from std_srvs.srv import Trigger


def drop_target_px(width, height, focal_px, height_m, back_m, right_m):
    """Pixel onde o cone cai, nao o centro do quadro.

    A camera termica e o cone nao estao no mesmo lugar do corpo: o cone fica
    `back_m` atras e `right_m` a direita da camera (no iris, 0.0094 e
    0.130 m; positivos porque `runtime.Base` so declara parametros >= 0). Centralizar a caixa no pixel central centraliza a
    CAMERA sobre ela e o cone cai 13 cm ao lado — medido no run
    20260914T163949: soltura com o corpo em y=+0.03 sobre a caixa, cone em
    y=-0.14, 1.6 mm fora do topo. Convencao pixel -> corpo de
    `hotbox_seek_policy.ground_offset`: x_corpo = -(v-cy)*h/f,
    y_corpo = -(u-cx)*h/f; invertida aqui.
    """
    cx, cy = (width-1)/2.0, (height-1)/2.0
    if not focal_px or not height_m:
        return cx, cy
    return cx+right_m*focal_px/height_m, cy+back_m*focal_px/height_m


def centre_error(candidate, width, height, target_px=None):
    """Maior erro normalizado ao alvo (padrao: centro); 1.0 e meio quadro."""
    u, v = candidate['centre_px']
    tu, tv = target_px if target_px is not None else ((width-1)/2, (height-1)/2)
    ex = abs(float(u)-tu)/(width/2)
    ey = abs(float(v)-tv)/(height/2)
    return max(ex, ey)


def release_blocker(health, health_age, detection_age, candidates,
                    image_size, height_m, height_age, payload_state, cfg,
                    focal_px=None):
    """Primeira condicao que impede a acao; ``None`` significa elegivel."""
    if health != 'NOMINAL' or health_age >= 0.5:
        return 'saude'
    if not -0.05 <= detection_age <= cfg['detection_timeout']:
        return 'deteccao_velha'
    if len(candidates) != 1:
        return 'esperada_uma_regiao_quente'
    if image_size is None:
        return 'camera_info_ausente'
    if height_m is None or height_age >= cfg['detection_timeout']:
        return 'altura_ausente'
    if not cfg['min_release_height'] <= height_m <= cfg['max_release_height']:
        return 'altura_fora_do_envelope'
    target = drop_target_px(*image_size, focal_px, height_m,
                            cfg.get('drop_back_m', 0.0), cfg.get('drop_right_m', 0.0))
    error = centre_error(candidates[0], *image_size, target_px=target)
    if error > cfg['centre_tolerance_ratio']:
        return 'alinhar'
    if payload_state != 'ARMED':
        return 'atuador'
    return None


class HotboxReleaseNode(Node):
    def __init__(self):
        super().__init__('hotbox_release')
        self.cfg = {}
        for name in ('centre_tolerance_ratio', 'confirmation_time',
                     'detection_timeout', 'min_release_height',
                     'max_release_height', 'drop_back_m', 'drop_right_m'):
            self.declare_parameter(
                name, rclpy.Parameter.Type.DOUBLE,
                ParameterDescriptor(read_only=True))
            self.cfg[name] = self.get_parameter(name).value
        self.health = 'HOLD'
        self.health_at = -math.inf
        self.range = None
        self.range_at = -math.inf
        self.info = None
        self.payload_state = None
        self.eligible_since = None
        self.requested = False
        self.released = False
        self.release = self.create_client(Trigger, '/payload/release')
        self.status = self.create_publisher(
            String, '/autonomy/hotbox/status', 10)
        self.create_subscription(
            String, '/autonomy/state', self.on_health, 10)
        self.create_subscription(
            String, '/perception/hot_boxes', self.on_detection, 10)
        self.create_subscription(
            String, '/payload/status', self.on_payload, 10)
        self.create_subscription(
            CameraInfo, '/thermal/camera_info', self.on_info,
            qos_profile_sensor_data)
        self.create_subscription(
            Range, '/range/down', self.on_range, qos_profile_sensor_data)
        self.wall = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(0.5, self.watchdog, clock=self.wall)

    def on_health(self, msg):
        self.health = msg.data
        self.health_at = time.monotonic()

    def on_info(self, msg):
        if msg.width > 0 and msg.height > 0:
            self.info = msg

    def on_range(self, msg):
        if (math.isfinite(msg.range)
                and msg.min_range <= msg.range <= msg.max_range):
            self.range = msg.range
            self.range_at = time.monotonic()

    def on_payload(self, msg):
        try:
            self.payload_state = json.loads(msg.data).get('state')
        except (ValueError, TypeError):
            return
        if self.payload_state == 'RELEASED':
            self.released = True
            self.publish_status('RELEASED')

    def publish_status(self, state, **details):
        details.update({'state': state, 'payload': self.payload_state})
        self.status.publish(String(data=json.dumps(details)))

    def watchdog(self):
        if self.released:
            return
        now = time.monotonic()
        if self.health != 'NOMINAL' or now-self.health_at >= 0.5:
            self.eligible_since = None
            self.publish_status('HOLD', reason='saude')

    def on_detection(self, msg):
        if self.released or self.requested:
            return
        try:
            data = json.loads(msg.data)
            stamp = float(data['stamp'])
            candidates = data['candidates']
        except (ValueError, TypeError, KeyError):
            self.eligible_since = None
            return
        ros_age = self.get_clock().now().nanoseconds*1e-9-stamp
        now = time.monotonic()
        image_size = ((self.info.width, self.info.height)
                      if self.info is not None else None)
        reason = release_blocker(
            self.health, now-self.health_at, ros_age, candidates,
            image_size, self.range, now-self.range_at,
            self.payload_state, self.cfg,
            focal_px=(float(self.info.k[0]) if self.info is not None else None))
        if reason:
            self.eligible_since = None
            self.publish_status(reason.upper(), reason=reason)
            return
        if self.eligible_since is None:
            self.eligible_since = now
        elapsed = now-self.eligible_since
        if elapsed < self.cfg['confirmation_time']:
            self.publish_status('CONFIRMING', elapsed_s=elapsed)
            return
        if not self.release.service_is_ready():
            self.publish_status('WAITING_ACTUATOR')
            return
        self.requested = True
        self.publish_status('RELEASING')
        future = self.release.call_async(Trigger.Request())
        future.add_done_callback(self.on_release_response)

    def on_release_response(self, future):
        try:
            response = future.result()
        except Exception as error:  # rclpy transport failure is reported here
            self.requested = False
            self.eligible_since = None
            self.publish_status('ERROR', reason=str(error))
            return
        if not response.success:
            self.requested = False
            self.eligible_since = None
            self.publish_status('ERROR', reason=response.message)


def main(args=None):
    # O mesmo laco guardado dos outros nos: um `take` que falha na
    # desserializacao nao derruba a guarda — e com ela a pilha inteira
    # (run 20260914T221239: o no morreu com 'Unable to convert call argument'
    # e o supervisor declarou EMERGENCY).
    from ..perception.rgbd_nodes import run
    run(HotboxReleaseNode)
