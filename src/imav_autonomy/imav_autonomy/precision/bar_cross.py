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
"""
import json
import math
import time

import rclpy
from ardupilot_msgs.msg import Status
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import SetBool

from ..runtime import Base, finite_odom, stamp_seconds
from ..safety.corridor import scan_corridor

#: Ordem dos estagios. Parar antes do fim e o caso normal em bancada, igual
#: ao `window_traverse`: cada etapa produz o numero que a seguinte precisa.
STAGES = ('waiting', 'approach', 'climb', 'over', 'descend', 'done')


def clamp(value, limit):
    return max(-limit, min(limit, value))


class BarCross(Base):
    def __init__(self):
        super().__init__('bar_cross', [
            'standoff', 'distance_tolerance', 'approach_speed', 'climb_speed',
            'descend_speed', 'crossing_speed', 'over_distance', 'search_distance',
            'detection_range', 'clear_margin', 'clear_dwell', 'vertical_clearance',
            'corridor_radius', 'altitude_tolerance', 'ceiling_margin',
            'lidar_max_age', 'detection_timeout', 'proposal_ttl', 'stage_timeout',
            'baton_timeout', 'max_altitude', 'bar_range_match'])
        self.declare_parameter('stop_stage', rclpy.Parameter.Type.STRING)
        self.stop_stage = self.get_parameter('stop_stage').value
        if self.stop_stage not in STAGES:
            raise ValueError('stop_stage desconhecido: '+str(self.stop_stage))
        self.stage = 'waiting'
        self.entered = time.monotonic()
        self.enabled = False
        self.abort = None
        self.completed = []
        self.stable_since = None
        self.ap = None
        self.ap_at = self.odom_at = self.scan_at = self.bar_at = -math.inf
        self.baton_at = -math.inf
        self.odom = None
        self.scan = None
        self.scan_stamp = -math.inf
        self.bar = None
        self.bar_stamp = -math.inf
        self.bar_top_z = None
        self.blocked_at = None
        self.entry_altitude = None
        self.stage_origin = None
        self.pub = self.create_publisher(String, '/autonomy/proposals/precision', 10)
        self.status = self.create_publisher(String, '/autonomy/bar/status', 10)
        self.create_subscription(String, '/perception/bars', self.on_bars, 10)
        self.create_subscription(String, '/autonomy/precision/status', self.on_window, 10)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Status, '/ap/status', self.on_ap,
                                 qos_profile_sensor_data, raw=True)
        self.create_subscription(Odometry, '/localization/odom', self.on_odom,
                                 qos_profile_sensor_data)
        self.create_service(SetBool, '/autonomy/bar/enable', self.enable)
        self.tick(self.update)

    # ---- entradas -------------------------------------------------------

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

    def on_scan(self, msg):
        self.scan, self.scan_at = msg, time.monotonic()
        self.scan_stamp = stamp_seconds(msg.header.stamp)

    def on_window(self, msg):
        """O bastao: a janela so entrega quando a travessia terminou de fato."""
        try:
            data = json.loads(msg.data)
        except ValueError:
            return
        if data.get('stage') == 'done' and 'traverse' in data.get('completed_stages', []):
            self.baton_at = time.monotonic()

    def on_bars(self, msg):
        """A barra mais alta publicada, com a altura do topo quando medida."""
        try:
            data = json.loads(msg.data)
            stamp = float(data['stamp'])
            if (data['frame_id'] != 'odom' or data['schema_version'] != 1
                    or not self.bar_stamp < stamp <= self.now()+.05):
                return
            found = data['bars']
        except (ValueError, KeyError, TypeError):
            return
        if not found:
            return
        # A lista ja vem com a faixa mais alta primeiro (ADR 0016): subir
        # acima da coisa mais alta do caminho livra tambem o que esta abaixo.
        self.bar = found[0]
        self.bar_at = time.monotonic()
        self.bar_stamp = stamp
        point = self.bar.get('top_point')
        if point and all(math.isfinite(v) for v in point):
            self.bar_top_z = float(point[2])

    # ---- estado ---------------------------------------------------------

    def flight_ready(self):
        return (self.healthy() and self.ap is not None and self.ap.armed
                and self.ap.flying and self.ap.mode == 4 and not self.ap.failsafe
                and time.monotonic()-self.ap_at < 1.0
                and self.odom is not None and time.monotonic()-self.odom_at < .5
                and 0 <= self.now()-stamp_seconds(self.odom.header.stamp) < .5)

    def enable(self, request, response):
        if request.data and not self.flight_ready():
            response.success, response.message = (
                False, 'exige GUIDED em voo, saude e odometria recentes')
            return response
        self.enabled = request.data
        response.success, response.message = True, (
            'habilitado' if request.data else 'desabilitado')
        return response

    def baton(self):
        return time.monotonic()-self.baton_at < self.settings['baton_timeout']

    def fresh_bar(self):
        return (self.bar is not None
                and time.monotonic()-self.bar_at < self.settings['detection_timeout'])

    def corridor(self):
        """Metros livres no caminho a frente, ou None se a varredura nao serve.

        Sempre na direcao de viagem, e nao na comandada: durante a subida o
        comando e vertical e o minimo global devolveria o painel que ficou
        para tras.
        """
        if (self.scan is None
                or time.monotonic()-self.scan_at >= self.settings['lidar_max_age']
                or not 0 <= self.now()-self.scan_stamp < self.settings['lidar_max_age']):
            return None
        return scan_corridor(self.scan, 1.0, 0.0, self.settings['corridor_radius'],
                             start=self.settings['corridor_radius'])

    def altitude(self):
        return self.odom.pose.pose.position.z

    def travelled(self):
        """Avanco desde o inicio do estagio, projetado no rumo daquele instante."""
        if self.stage_origin is None:
            return 0.0
        (x0, y0), (cos, sin) = self.stage_origin
        p = self.odom.pose.pose.position
        return (p.x-x0)*cos+(p.y-y0)*sin

    def advance(self, stage):
        if self.stage not in self.completed and self.stage != 'waiting':
            self.completed.append(self.stage)
        self.stage = stage
        self.entered = time.monotonic()
        self.stable_since = None
        self.mark_origin()

    def mark_origin(self):
        if self.odom is None:
            self.stage_origin = None
            return
        p = self.odom.pose.pose.position
        q = self.odom.pose.pose.orientation
        yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        self.stage_origin = ((p.x, p.y), (math.cos(yaw), math.sin(yaw)))

    def hold(self, good):
        """Dwell sobre uma condicao; devolve se ela se manteve tempo bastante."""
        self.stable_since = (self.stable_since or time.monotonic()) if good else None
        return (self.stable_since is not None
                and time.monotonic()-self.stable_since >= self.settings['clear_dwell'])

    # ---- laco -----------------------------------------------------------

    def update(self):
        if not self.enabled or not self.flight_ready():
            self.stable_since = None
            return self.report('HOLD', None)
        velocity, note = self.behave()
        if velocity is None:
            return self.report(note, None)
        self.pub.publish(String(data=json.dumps({
            'source': 'precision', 'stamp': self.now(),
            'ttl': self.settings['proposal_ttl'], 'priority': 60,
            'frame': 'base_link', 'mode': 'velocity', 'velocity': list(velocity)})))
        self.report(note, velocity)

    def behave(self):
        if self.abort is not None:
            return (0.0, 0.0, 0.0, 0.0), self.abort
        stop = STAGES.index(self.stop_stage)
        if self.stage == 'done' or STAGES.index(self.stage) > stop:
            return (0.0, 0.0, 0.0, 0.0), 'PARADO'
        if self.stage == 'waiting':
            # Propor zero aqui disputaria a autoridade com a janela, que ainda
            # esta atravessando. Nao propor e o unico jeito de esperar.
            if not self.baton() or STAGES.index('approach') > stop:
                return None, 'AGUARDANDO_JANELA'
            self.advance('approach')
        # Daqui para baixo o veiculo ja e nosso, e zero significa pare.
        if time.monotonic()-self.entered > self.settings['stage_timeout']:
            return self.give_up(f'ESTOURO_{self.stage.upper()}')
        ahead = self.corridor()
        if ahead is None:
            self.stable_since = None
            return (0.0, 0.0, 0.0, 0.0), 'LIDAR_VELHO'
        return getattr(self, self.stage)(ahead)

    def give_up(self, reason):
        self.abort = reason
        self.stable_since = None
        return (0.0, 0.0, 0.0, 0.0), reason

    def blocking_class(self, ahead):
        """A cor do que esta **fechando o corredor**, ou None se nao se sabe.

        Perguntar 'ha algo azul na cena?' e a pergunta errada, e custou um
        aborto: a travessa de cima da janela azul e uma barra azul legitima
        aos olhos do detector, e ela fica no portao que este comportamento
        precisa atravessar antes de chegar na barra. O que decide a manobra e
        a cor **do obstaculo que esta no caminho**, e obstaculo no caminho tem
        distancia: a do corredor.
        """
        if not self.fresh_bar() or self.bar.get('range_m') is None:
            return None
        if abs(self.bar['range_m']-ahead) > self.settings['bar_range_match']:
            return None
        return self.bar.get('class')

    def approach(self, ahead):
        """Avanca devagar ate a barra estar a `standoff` do corpo."""
        if self.blocking_class(ahead) == 'blue':
            # Barra azul pede o contrario desta manobra. Recusar e melhor que
            # supor: a missao pontua por passar do lado certo.
            return self.give_up('BARRA_AZUL')
        if ahead > self.settings['detection_range']:
            if self.travelled() > self.settings['search_distance']:
                return self.give_up('BARRA_NAO_ENCONTRADA')
            return (self.settings['approach_speed'], 0.0, 0.0, 0.0), 'PROCURANDO'
        self.blocked_at = ahead
        error = ahead-self.settings['standoff']
        if self.hold(abs(error) <= self.settings['distance_tolerance']):
            self.entry_altitude = self.altitude()
            self.advance('climb')
            return (0.0, 0.0, 0.0, 0.0), 'PRONTO_PARA_SUBIR'
        return ((clamp(.6*error, self.settings['approach_speed']), 0.0, 0.0, 0.0),
                'APROXIMANDO')

    def climb(self, ahead):
        """Sobe ate o caminho abrir. O LiDAR decide; a camera confere."""
        ceiling = self.settings['max_altitude']-self.settings['ceiling_margin']
        if self.altitude() >= ceiling:
            return self.give_up('TETO_SEM_LIBERAR')
        # `blocked_at` e a distancia em que a barra foi vista fechando o
        # caminho. Sem essa referencia, "aberto" nao significa nada: um
        # corredor que nunca esteve fechado ja estava aberto.
        opened = (self.blocked_at is not None
                  and ahead >= self.blocked_at+self.settings['clear_margin'])
        above = (self.bar_top_z is None
                 or self.altitude() >= self.bar_top_z+self.settings['vertical_clearance'])
        if self.hold(opened and above):
            self.advance('over')
            return (0.0, 0.0, 0.0, 0.0), 'CAMINHO_ABERTO'
        note = 'SUBINDO' if not opened else 'SUBINDO_ATE_A_FOLGA'
        return (0.0, 0.0, self.settings['climb_speed'], 0.0), note

    def over(self, ahead):
        """Avanca por cima. Se o caminho fechar de novo, volta a subir."""
        if (self.blocked_at is not None
                and ahead < self.blocked_at+self.settings['clear_margin']):
            # Altura perdida no meio da passagem: subir de novo e a resposta,
            # e ela precisa vir antes de continuar avancando.
            self.advance('climb')
            return (0.0, 0.0, 0.0, 0.0), 'CAMINHO_FECHOU'
        if self.travelled() >= self.settings['over_distance']:
            self.advance('descend')
            return (0.0, 0.0, 0.0, 0.0), 'PASSOU'
        return (self.settings['crossing_speed'], 0.0, 0.0, 0.0), 'PASSANDO'

    def descend(self, ahead):
        """Volta a altura de entrada. Quem protege a descida e o rangefinder."""
        if self.entry_altitude is None:
            self.advance('done')
            return (0.0, 0.0, 0.0, 0.0), 'SEM_ALTURA_DE_ENTRADA'
        error = self.entry_altitude-self.altitude()
        if abs(error) <= self.settings['altitude_tolerance']:
            self.advance('done')
            return (0.0, 0.0, 0.0, 0.0), 'NA_ALTURA'
        return ((0.0, 0.0, clamp(.6*error, self.settings['descend_speed']), 0.0),
                'DESCENDO')

    def report(self, note, velocity):
        ahead = self.corridor() if self.odom is not None else None
        self.status.publish(String(data=json.dumps({
            'stage': self.stage, 'note': note, 'stop_stage': self.stop_stage,
            'enabled': self.enabled, 'completed_stages': list(self.completed),
            'abort': self.abort, 'baton': self.baton(),
            'flight_ready': self.flight_ready(), 'health': self.state,
            'corridor_m': None if ahead is None or not math.isfinite(ahead) else ahead,
            'corridor_clear': ahead is not None and not math.isfinite(ahead),
            'blocked_at_m': self.blocked_at,
            'altitude_m': self.altitude() if self.odom is not None else None,
            'entry_altitude_m': self.entry_altitude,
            'bar_seen': self.fresh_bar(),
            'blocking_class': (None if ahead is None else self.blocking_class(ahead)),
            'bar_class': self.bar.get('class') if self.fresh_bar() else None,
            'bar_range_m': self.bar.get('range_m') if self.fresh_bar() else None,
            'bar_top_z_m': self.bar_top_z,
            'travelled_m': self.travelled() if self.odom is not None else None,
            'velocity': None if velocity is None else list(velocity)})))


def main():
    from ..perception.rgbd_nodes import run
    run(BarCross)
