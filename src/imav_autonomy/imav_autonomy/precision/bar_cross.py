"""Passa por cima da barra vermelha. Propoe, nunca comanda.

Segundo comportamento do repositorio, e o primeiro a pedir movimento
**vertical** — o que so foi possivel depois que o ADR 0015 deu ao eixo
vertical um limite e um veto proprios.

## Quem decide o que

O ADR 0016 mediu que a barra horizontal e mal vista pelo estereo justamente
de perto: baseline horizontal contra estrutura horizontal nao tem o que casar,
e a profundidade dela some abaixo de 0.8 m. Acima da barra, com a camera ja
subindo, a deteccao cai para 38%. Entao a camera **nao** pilota a subida.

O LiDAR 2D pilota. Ele mede exatamente o plano que o veiculo ocupa: enquanto
o veiculo estiver na altura da barra, ela aparece como parede atravessada no
corredor de avanco; quando o plano da varredura passa por cima dela, o
corredor abre para o fundo do hall. A transicao e de ~0.9 m para varios
metros, e e a pergunta certa — "a barra ainda esta no meu caminho" — medida
pelo sensor que a responde.

A camera entra duas vezes, e so:

1. **Confirmando a classe.** Subir e a manobra da barra *vermelha*. Uma barra
   azul pede o contrario, e o comportamento recusa em vez de adivinhar.
2. **Conferindo a altura.** Quando o topo da barra foi medido (erro de 0.02 m
   no dataset), a subida so termina se a altitude passar dele com folga. Sem
   medida, o LiDAR decide sozinho — e isso fica dito no status.

## O corredor e sempre o de avanco

As decisoes deste no leem o corredor na direcao **em que o veiculo pretende
viajar**, e nao na direcao comandada no instante. Durante a subida o comando
e puramente vertical, e perguntar "o que esta mais perto" devolveria o painel
da janela que ficou 0.6 m atras — que nao tem nada a ver com a decisao. A
pergunta e sobre o caminho, nao sobre a vizinhanca.

A conta e a mesma funcao que o `safety_shield` usa (`safety/corridor.py`), de
proposito: duas contas diferentes para a mesma pergunta poriam o comportamento
propondo avanco contra um veto, sem que nenhum dos dois dissesse por que.

## O bastao

Este no nao roda junto com o `window_traverse`: ele espera, propondo **nada**,
ate ver no status da janela que a travessia terminou. Duas fontes `precision`
publicando ao mesmo tempo seriam escolhidas pelo carimbo mais novo, alternando
entre as duas a cada tick — nem uma coisa nem outra. O `window_traverse` com
`handover` ligado para de propor ao chegar em `done`, e a autoridade passa
numa condicao observavel, nao num tempo.

## Adaptador fino

Toda a maquina de estados (estagios, dwell, consenso 2-de-3, teto/timeout)
vive em `bar_cross_policy.BarCrossPolicy`, um modulo puro sem `rclpy` nem
tipos de mensagem — e por isso testavel sem ROS instalado. Este no so faz
tres coisas que a politica nao pode fazer sozinha: falar com o ROS
(parametros, publishers, subscriptions), converter mensagens recebidas em
dados simples, e publicar o resultado da decisao.
"""
import json
import math
import time

import rclpy
from ardupilot_msgs.msg import Status
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import LaserScan, Range
from std_msgs.msg import String
from std_srvs.srv import SetBool

from .bar_cross_policy import BarCrossPolicy, STAGES, clamp, clearance_consensus
from ..runtime import Base, finite_odom, stamp_seconds

__all__ = ['BarCross', 'STAGES', 'clamp', 'clearance_consensus', 'main']


class BarCross(Base, BarCrossPolicy):
    def __init__(self):
        super().__init__('bar_cross', [
            'standoff', 'distance_tolerance', 'lateral_tolerance', 'approach_speed',
            'cruise_speed', 'slow_distance', 'climb_speed', 'descend_speed',
            'crossing_speed', 'over_distance', 'search_distance', 'clear_dwell',
            'vertical_clearance', 'elevation_margin', 'lateral_gain', 'max_lateral_speed',
            'corridor_radius', 'altitude_tolerance', 'ceiling_margin', 'max_altitude',
            'scan_max_age', 'detection_timeout', 'proposal_ttl', 'stage_timeout',
            'baton_timeout', 'bar_range_match', 'bar_height_min', 'bar_height_max',
            'exit_height', 'exit_back_m'])
        self.declare_parameter('stop_stage', rclpy.Parameter.Type.STRING)
        stop_stage = self.get_parameter('stop_stage').value
        self.declare_parameter('handover', rclpy.Parameter.Type.BOOL)
        BarCrossPolicy.__init__(self, self.settings, stop_stage,
                                self.get_parameter('handover').value)
        self.pub = self.create_publisher(String, '/autonomy/proposals/precision', 10)
        self.status = self.create_publisher(String, '/autonomy/bar/status', 10)
        self.create_subscription(String, '/perception/bars', self.on_bars, 10)
        self.create_subscription(String, '/autonomy/precision/status', self.on_window, 10)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Range, '/range/down', self.on_range, qos_profile_sensor_data)
        self.create_subscription(Status, '/ap/status', self.on_ap,
                                 qos_profile_sensor_data, raw=True)
        self.create_subscription(Odometry, '/localization/odom', self.on_odom,
                                 qos_profile_sensor_data)
        self.create_service(SetBool, '/autonomy/bar/enable', self.enable)
        self.tick(self.update)

    # ---- entradas: conversao de mensagem ROS para dados simples ----------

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

    def on_scan(self, msg):
        self.scan, self.scan_at = msg, time.monotonic()
        self.scan_stamp = stamp_seconds(msg.header.stamp)

    # ---- laco: I/O apenas; a decisao e da BarCrossPolicy ------------------

    def update(self):
        velocity, note = self.step()
        if velocity is not None:
            self.pub.publish(String(data=json.dumps({
                'source': 'precision', 'stamp': self.now(),
                'ttl': self.settings['proposal_ttl'], 'priority': 60,
                'frame': 'base_link', 'mode': 'velocity', 'velocity': list(velocity)})))
        self.report(note, velocity)

    def report(self, note, velocity):
        ahead = self.corridor() if self.odom is not None else None
        self.status.publish(String(data=json.dumps({
            'stage': self.stage, 'note': note, 'stop_stage': self.stop_stage,
            'handover': self.handover,
            'enabled': self.enabled, 'completed_stages': list(self.completed),
            'abort': self.abort, 'baton': self.baton(),
            'flight_ready': self.flight_ready(), 'health': self.state,
            'corridor_m': None if ahead is None or not math.isfinite(ahead) else ahead,
            'corridor_clear': ahead is not None and not math.isfinite(ahead),
            'blocked_at_m': self.blocked_at,
            'altitude_m': self.altitude() if self.odom is not None else None,
            'height_m': self.height if self.height_fresh() else None,
            'entry_altitude_m': self.entry_altitude,
            'bar_seen': self.fresh_bar(),
            'bar_tracking_state': self.bar_tracking_state,
            'visual_cleared': self.last_clearance_evidence.get('visual_cleared'),
            'scan_cleared': self.last_clearance_evidence.get('scan_cleared'),
            'odom_cleared': self.last_clearance_evidence.get('odom_cleared'),
            'clearance_reason': self.last_clearance_reason,
            'blocking_class': (None if ahead is None else self.blocking_class(ahead)),
            'bar_class': self.bar.get('class') if self.fresh_bar() else None,
            'bar_range_m': self.bar.get('range_geom_m') if self.fresh_bar() else None,
            'bar_elevation_rad': self.bar.get('elevation_rad') if self.fresh_bar() else None,
            'bar_bearing_rad': self.bar.get('bearing_rad') if self.fresh_bar() else None,
            'bar_top_z_m': self.bar_top_z,
            'bar_top_used_m': self.top(),
            'travelled_m': self.travelled() if self.odom is not None else None,
            'velocity': None if velocity is None else list(velocity)})))


def main():
    from ..perception.rgbd_nodes import run
    run(BarCross)
