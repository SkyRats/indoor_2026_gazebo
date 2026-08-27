"""
Nó de missão (DDS puro, sem MAVROS): atravessar a abertura azul (menor) do
portal ArUco.

Fase 1 (SEARCH_APPROACH): avança devagar pelo corredor procurando o marcador
ArUco (id definido em TARGET_MARKER_ID). Cada detecção é usada pra estimar a
posição da abertura azul; após LOCK_SAMPLES detecções, a média é travada como
alvo fixo.

Fase 2 (COMMIT): a partir daí, navega só por odometria (SLAM, via
/ap/pose/filtered) até o alvo travado, sem depender mais de enxergar o
marcador -- resolve o problema de o marcador sair do campo de visão da
câmera perto do portal.

Controle: publica velocidade (não posição -- o DDS do ArduPilot só aceita
comando de velocidade via /ap/cmd_vel, com frame_id="map" = ENU do mundo,
mesmo frame do /ap/pose/filtered) via um controlador proporcional simples
em direção ao alvo.

Premissas específicas desta arena (worlds/indoor_arena.world):
- o drone parte da origem (0,0,0) olhando para +X;
- o portal está alinhado com os eixos do mundo (sem rotação);
- o frame 'odom' nasce coincidente com a pose inicial do drone, então os
  deslocamentos fixos abaixo (marcador -> centro da abertura azul) podem
  ser somados direto em frame mundo sem rotação.
Se a geometria da arena mudar, ajuste as constantes de offset.
"""
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import PoseStamped, TwistStamped
from aruco_opencv_msgs.msg import ArucoDetection
from ardupilot_msgs.msg import Status

# O AP_DDS do ArduPilot publica em best effort (QoS de dado de sensor).
AP_DDS_QOS = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)

# ---- Geometria do portal (ver models/aruco_gate/model.sdf) ----
LATERAL_OFFSET = 1.0
VERTICAL_OFFSET = -1.8
# Inverta pra -1.0 se, no primeiro teste, o alvo travar do lado errado.
LATERAL_SIGN = 1.0

TARGET_MARKER_ID = 0
COMMIT_DISTANCE = 2.5      # m: abaixo disso, ignora o marcador e vai só por odometria
THROUGH_DISTANCE = 0.5     # m além do alvo, na direção do corredor (+X), pra confirmar travessia
LOCK_SAMPLES = 8           # nº de detecções usadas pra fixar o alvo (reduz ruído)
SEARCH_SPEED = 0.3         # m/s de avanço durante a busca
SEARCH_ALTITUDE = 1.5      # m
MAX_SEARCH_X = 5.0         # m: limite de segurança (parede frontal da arena está em x=6)
CONTROL_RATE_HZ = 10.0

# ---- Controlador de velocidade (P simples) ----
KP_POS = 0.6
MAX_SPEED_XY = 0.4         # m/s
MAX_SPEED_Z = 0.3          # m/s

ARDUCOPTER_MODE_GUIDED = 4


def clamp(value, limit):
    return max(-limit, min(limit, value))


class GateMission(Node):
    def __init__(self):
        super().__init__('gate_mission')

        self.state = 'WAIT_POSE'
        self.current_pose = None
        self.ap_status = None
        self.locked_target = None
        self._marker_samples = []
        self._search_target_x = None
        self._flight_active = False

        self.create_subscription(PoseStamped, '/ap/pose/filtered', self.on_pose, AP_DDS_QOS)
        self.create_subscription(ArucoDetection, '/aruco_detections', self.on_aruco, 10)
        self.create_subscription(Status, '/ap/status', self.on_status, AP_DDS_QOS)

        self.cmd_vel_pub = self.create_publisher(TwistStamped, '/ap/cmd_vel', AP_DDS_QOS)
        self.timer = self.create_timer(1.0 / CONTROL_RATE_HZ, self.on_timer)

        self.get_logger().info('gate_mission (DDS) iniciado, aguardando pose em /ap/pose/filtered...')

    def on_status(self, msg: Status):
        self.ap_status = msg

    def on_pose(self, msg: PoseStamped):
        self.current_pose = msg.pose
        if self.state == 'WAIT_POSE':
            self.state = 'SEARCH_APPROACH'
            self.get_logger().info(
                'Pose ok. Aguardando o drone ser armado e entrar em GUIDED '
                'antes de mover (fase 1: procurar marcador id=%d)' % TARGET_MARKER_ID)

    def on_aruco(self, msg: ArucoDetection):
        if self.state != 'SEARCH_APPROACH':
            return
        for marker in msg.markers:
            if marker.marker_id != TARGET_MARKER_ID:
                continue
            p = marker.pose.position
            self._marker_samples.append((p.x, p.y, p.z))
            self.get_logger().info(
                'Marcador detectado (%d/%d amostras)' % (len(self._marker_samples), LOCK_SAMPLES))
            if len(self._marker_samples) >= LOCK_SAMPLES:
                self._lock_target()

    def _lock_target(self):
        n = len(self._marker_samples)
        mx = sum(s[0] for s in self._marker_samples) / n
        my = sum(s[1] for s in self._marker_samples) / n
        mz = sum(s[2] for s in self._marker_samples) / n

        tx = mx
        ty = my + LATERAL_SIGN * LATERAL_OFFSET
        tz = mz + VERTICAL_OFFSET

        self.locked_target = (tx, ty, tz)
        self.state = 'COMMIT'
        self.get_logger().info(
            'Alvo travado em (%.2f, %.2f, %.2f). Fase 2: aproximação às cegas por odometria.' % (tx, ty, tz))

    def _armed_and_guided(self):
        return (
            self.ap_status is not None
            and self.ap_status.armed
            and self.ap_status.mode == ARDUCOPTER_MODE_GUIDED
        )

    def on_timer(self):
        if self.current_pose is None:
            return

        if not self._armed_and_guided():
            if self._flight_active:
                self.get_logger().warn('Drone desarmou ou saiu de GUIDED, pausando missão.')
            self._flight_active = False
            return

        if not self._flight_active:
            self._flight_active = True
            self._search_target_x = self.current_pose.position.x
            self.get_logger().info('Drone armado em GUIDED. Iniciando fase de busca.')

        if self.state == 'SEARCH_APPROACH':
            self._run_search()
        elif self.state == 'COMMIT':
            self._run_commit()
        elif self.state == 'THROUGH':
            self._send_velocity(0.0, 0.0, 0.0)  # segura posição, missão concluída

    def _distance_to(self, x, y, z):
        p = self.current_pose.position
        return math.sqrt((p.x - x) ** 2 + (p.y - y) ** 2 + (p.z - z) ** 2)

    def _run_search(self):
        step = SEARCH_SPEED / CONTROL_RATE_HZ
        self._search_target_x = min(self._search_target_x + step, MAX_SEARCH_X)
        if self._search_target_x >= MAX_SEARCH_X:
            self.get_logger().warn(
                'Atingiu o limite de segurança do corredor sem travar o marcador.', throttle_duration_sec=5.0)
        self._go_to(self._search_target_x, 0.0, SEARCH_ALTITUDE)

    def _run_commit(self):
        tx, ty, tz = self.locked_target
        self._go_to(tx, ty, tz)

        through_x = tx + THROUGH_DISTANCE
        if self._distance_to(through_x, ty, tz) <= 0.3:
            self.state = 'THROUGH'
            self.get_logger().info('Missão concluída: drone atravessou a abertura azul.')

    def _go_to(self, x, y, z):
        p = self.current_pose.position
        vx = clamp(KP_POS * (x - p.x), MAX_SPEED_XY)
        vy = clamp(KP_POS * (y - p.y), MAX_SPEED_XY)
        vz = clamp(KP_POS * (z - p.z), MAX_SPEED_Z)
        self._send_velocity(vx, vy, vz)

    def _send_velocity(self, vx, vy, vz):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'map'  # ENU do mundo, mesmo frame do /ap/pose/filtered
        msg.twist.linear.x = vx
        msg.twist.linear.y = vy
        msg.twist.linear.z = vz
        self.cmd_vel_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = GateMission()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
