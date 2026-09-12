"""Aligns on the window by image bearing and advances. Proposes, never commands.

This is the first behaviour node in the repository, so it is also the first
real exercise of `/autonomy/proposals/*` -> arbiter -> shield -> bridge. It
publishes a `precision` proposal and nothing else; it never touches
`/ap/cmd_vel`, and it never arms or changes mode.

Why bearing and not a waypoint. Flying along the ray to the window centre
reaches the centre whatever the window's orientation, so the normal is not
needed at all. A waypoint approach needs it: entry = centre - normal x 0.6 m
turns 16 deg of normal error into 165 mm of lateral displacement, which is
more than the whole 133 mm clearance of the blue window. The hard-to-measure
quantity was only hard to measure because the architecture asked for it.

Vertical is not ours to command. The bridge's envelope is horizontal plus
yaw, and it drops any proposal carrying vertical velocity, so the height of
the approach is the autopilot's to hold and the vertical bearing error is
reported rather than acted on.

Staging exists because two numbers that decide whether a crossing is possible
have never been measured: lateral control error while translating, and drift
over the blind segment. Each stage produces the number the next one needs, so
`stop_stage` is a real experiment knob and not a debug leftover.
"""
import collections
import json
import math
import time

import rclpy
from ardupilot_msgs.msg import Status
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from rclpy.serialization import deserialize_message
from std_msgs.msg import String
from std_srvs.srv import SetBool

from ..runtime import Base, finite_odom, stamp_seconds

#: Ordem dos estagios. Parar antes do fim e o caso normal em bancada.
STAGES = ('hover', 'align', 'approach', 'traverse', 'done')


def confidence(passage):
    """Evidencia conjunta de que esta passagem e a janela.

    Fracao do anel com a cor da classe vezes fracao do depth da borda que
    confirma o plano do PnP. As duas estao em [0,1] e as duas significam
    'quanto do que foi medido apoia esta hipotese', entao o produto e apoio
    conjunto e nao uma ponderacao inventada.

    Escolher pelo mais proximo, como antes, entrega o alvo a qualquer falso
    positivo que apareca na frente — e como o alvo trava depois da primeira
    aquisicao, o erro nao se corrige sozinho.
    """
    return (float(passage.get('border_colour_ratio', 0.0))
            * float(passage.get('depth_support_ratio', 0.0)))


class WindowTraverse(Base):
    def __init__(self):
        super().__init__('window_traverse', [
            'align_gain', 'lateral_tolerance', 'coast_timeout',
            'approach_speed', 'crossing_speed', 'max_lateral_speed',
            'standoff', 'blind_distance', 'detection_timeout', 'proposal_ttl',
            'align_distance', 'distance_tolerance', 'vertical_tolerance',
            'hold_duration', 'acquisition_range', 'association_distance',
            'max_vertical_speed'])
        self.declare_parameter('stop_stage', rclpy.Parameter.Type.STRING)
        self.stop_stage = self.get_parameter('stop_stage').value
        if self.stop_stage not in STAGES:
            raise ValueError('stop_stage desconhecido: '+str(self.stop_stage))
        self.declare_parameter('handover', rclpy.Parameter.Type.BOOL)
        self.handover = self.get_parameter('handover').value
        self.stage = 'hover'
        self.entered = time.monotonic()
        self.passage = None
        self.passage_at = -math.inf
        self.blind_from = None
        self.travelled = 0.0
        self.last_tick = None
        self.enabled = False
        self.ap = None
        self.ap_at = self.odom_at = -math.inf
        self.odom = None
        self.target = None
        self.passage_stamp = -math.inf
        self.stable_since = None
        self.segment_start = self.segment_direction = None
        self.segment_length = None
        self.completed = []
        self.candidates = 0
        self.rejected = collections.Counter()
        self.pub = self.create_publisher(String, '/autonomy/proposals/precision', 10)
        self.status = self.create_publisher(String, '/autonomy/precision/status', 10)
        self.create_subscription(String, '/perception/passages', self.on_passages, 10)
        self.create_subscription(Status, '/ap/status', self.on_ap,
                                 qos_profile_sensor_data, raw=True)
        self.create_subscription(Odometry, '/localization/odom', self.on_odom,
                                 qos_profile_sensor_data)
        self.create_service(SetBool, '/autonomy/precision/enable', self.enable)
        self.tick(self.update)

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

    def flight_ready(self):
        return (self.healthy() and self.ap is not None and self.ap.armed
                and self.ap.flying and self.ap.mode == 4 and not self.ap.failsafe
                and time.monotonic()-self.ap_at < 1.0
                and self.odom is not None and time.monotonic()-self.odom_at < .5
                and 0 <= self.now()-stamp_seconds(self.odom.header.stamp) < .5)

    def enable(self, request, response):
        if request.data and not self.flight_ready():
            response.success, response.message = False, 'exige GUIDED em voo, saude e odometria recentes'
            return response
        self.enabled = request.data
        response.success, response.message = True, 'habilitado' if request.data else 'desabilitado'
        return response

    def on_passages(self, msg):
        """Guarda a janela azul mais proxima. Vermelha nao cabe no envelope.

        Conta por que cada passagem foi descartada. Sem isto, um voo em que a
        janela piscava 94 vezes nao dizia se o detector deixou de publicar ou
        se o filtro daqui recusou o que chegou — causas diferentes, correcoes
        opostas, e nenhuma das duas mensuravel pelo relatorio.
        """
        try:
            data = json.loads(msg.data)
            stamp = float(data['stamp'])
            if (data['frame_id'] != 'odom' or data['schema_version'] != 1
                    or not self.passage_stamp < stamp <= self.now()+.05
                    or self.now()-stamp >= self.settings['detection_timeout']):
                self.rejected['carimbo'] += 1
                return
            passages = data['passages']
            self.rejected['publicadas'] += len(passages)
            if not passages:
                self.rejected['vazio'] += 1
            blue = []
            for p in passages:
                if p.get('class') != 'blue':
                    self.rejected['classe'] += 1
                elif not p.get('geometric_fit'):
                    self.rejected['nao_cabe'] += 1
                elif p.get('state') != 'DEPTH_VERIFIED':
                    self.rejected['sem_depth'] += 1
                elif not (len(p['center']) == 3 and len(p['center_camera']) == 3
                          and all(math.isfinite(v) for v in
                                  [*p['center'], *p['center_camera'], p['distance_m']])):
                    self.rejected['numerico'] += 1
                elif not 0 < p['distance_m'] <= self.settings['acquisition_range']:
                    self.rejected['fora_de_alcance'] += 1
                elif not (self.target is None or math.dist(p['center'], self.target)
                          <= self.settings['association_distance']):
                    self.rejected['nao_associou'] += 1
                else:
                    blue.append(p)
        except (ValueError, KeyError, TypeError):
            self.rejected['malformada'] += 1
            return
        if not blue:
            return
        # Melhor classificada primeiro; distancia so desempata.
        self.passage = max(blue, key=lambda p: (confidence(p), -p['distance_m']))
        self.candidates = len(blue)
        if self.enabled and self.target is None:
            self.target = list(self.passage['center'])
        self.passage_at = time.monotonic()
        self.passage_stamp = stamp

    def fresh(self):
        return (self.passage is not None
                and time.monotonic()-self.passage_at < self.settings['detection_timeout']
                and -.05 <= self.now()-self.passage_stamp < self.settings['detection_timeout'])

    def offset(self):
        """Alvo em metros no corpo: (lateral, vertical, frente) e a origem.

        Perception quando ha deteccao fresca; senao a posicao travada em
        `odom`, enquanto o silencio couber em `coast_timeout`. A janela e um
        marco estatico: uma piscada de 0.35 s nao apaga onde ela esta, e
        parar a cada piscada foi o que fez o voo andar aos tropecos — 94
        perdas em 240 s, com o dwell de 3 s nunca acumulando.
        """
        if self.fresh():
            x, y, z = self.passage['center_camera']
            if z > 0.05:
                return -x, -y, z, 'VISTA'
        gap = time.monotonic()-self.passage_at
        if (self.target is None or self.odom is None
                or time.monotonic()-self.odom_at > .5
                or not 0 <= gap <= self.settings['coast_timeout']):
            return None
        pose = self.odom.pose.pose
        q = pose.orientation
        yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        dx = self.target[0]-pose.position.x
        dy = self.target[1]-pose.position.y
        forward = dx*math.cos(yaw)+dy*math.sin(yaw)
        lateral = -dx*math.sin(yaw)+dy*math.cos(yaw)
        if forward <= 0.05:
            return None
        return lateral, self.target[2]-pose.position.z, forward, 'ODOM'

    def bearing(self):
        """Erro angular do centro da janela, em base_link.

        O frame optico tem X a direita, Y para baixo, Z a frente; base_link
        tem X a frente, Y a esquerda, Z para cima. O angulo e o que a imagem
        mede bem: nao depende de escala, de profundidade nem da normal.
        """
        x, y, z = self.passage['center_camera']
        if z <= 0.05:
            return None
        return -math.atan2(x, z), -math.atan2(y, z)

    def advance(self, stage):
        self.stage = stage
        self.entered = time.monotonic()
        self.stable_since = None

    def update(self):
        now = time.monotonic()
        elapsed = 0.0 if self.last_tick is None else now-self.last_tick
        self.last_tick = now
        # Invariante 3: condicao desconhecida e insegura. Sem supervisor
        # recente e NOMINAL o no nao propoe nada, e o arbitro cai no envelope.
        if not self.enabled or not self.flight_ready():
            self.stable_since = None
            return self.report('HOLD', None)
        velocity, note = self.behave(elapsed)
        if velocity is None:
            return self.report(note, None)
        self.pub.publish(String(data=json.dumps({
            'source': 'precision', 'stamp': self.now(),
            'ttl': self.settings['proposal_ttl'], 'priority': 60,
            'frame': 'base_link', 'mode': 'velocity', 'velocity': list(velocity)})))
        self.report(note, velocity)

    def behave(self, elapsed):
        stop = STAGES.index(self.stop_stage)
        if STAGES.index(self.stage) > stop or self.stage == 'done':
            # Com `handover`, terminar significa **calar**, e nao propor zero.
            # Duas fontes `precision` publicando ao mesmo tempo sao escolhidas
            # pelo carimbo mais novo, entao um fluxo de zeros daqui alternaria
            # com o comportamento seguinte a cada tick e cancelaria metade dos
            # comandos dele. Calar devolve o veiculo a cadeia, que segura zero
            # sozinha ate a proxima proposta chegar.
            if self.handover and self.stage == 'done':
                return None, 'ENTREGUE'
            return (0.0, 0.0, 0.0, 0.0), 'PARADO'
        if self.stage == 'hover':
            if STAGES.index('align') <= stop and self.fresh():
                self.advance('align')
            # Pairando o comportamento nao pede nada, e propor zero nao e a
            # mesma coisa que nao pedir: a cadeia so assume autoridade na
            # primeira proposta, e enquanto ela nao vem o autopiloto decola
            # sem disputa. Ver ADR 0011.
            return None, 'PAIRANDO'
        if self.stage == 'traverse' and self.segment_start is not None:
            position = self.position()
            self.travelled = sum((p-s)*d for p, s, d in
                                 zip(position, self.segment_start, self.segment_direction))
            if self.travelled >= self.segment_length:
                self.completed.append('traverse')
                self.advance('done')
                return (0.0, 0.0, 0.0, 0.0), 'ATRAVESSOU_ODOM'
            # No time integration: a veto by the shield cannot look like progress.
            if not self.fresh():
                return (self.settings['crossing_speed'], 0.0, 0.0, 0.0), 'CEGO_ODOM'
        target = self.offset()
        if target is None:
            # Silencio longo demais para extrapolar: parar, nao adivinhar.
            self.stable_since = None
            return (0.0, 0.0, 0.0, 0.0), 'JANELA_PERDIDA'
        lateral, vertical, distance, source = target
        limit = self.settings['max_lateral_speed']
        gain = self.settings['align_gain']
        # Ganho sobre deslocamento em metros, nao sobre angulo: o mesmo erro
        # lateral vira um angulo maior conforme a janela se aproxima, entao
        # ganho angular cresce como 1/distancia justo no trecho sem margem.
        vy = max(-limit, min(limit, gain*lateral))
        # Correcao vertical propria. Antes isto era zero literal, porque o
        # bridge descartava em silencio qualquer proposta com subida; desde o
        # ADR 0015 o eixo vertical tem limite e veto proprios, e o ADR 0017
        # diz por que deixar a altura com o autopiloto travava o voo:
        #
        #   medido em pilha limpa, decolagem pedida 1.60 m, pairado a 1.817 m,
        #   centro da janela em 1.600 m -> erro 0.217 m contra tolerancia de
        #   0.080 m. O comportamento recusava avancar e nao tinha como
        #   corrigir. Duas execucoes que funcionaram pairaram a 1.613 m: a
        #   diferenca entre atravessar e travar era onde a decolagem parava.
        rise = self.settings['max_vertical_speed']
        vz = max(-rise, min(rise, gain*vertical))
        # Tolerancia em metros, comparavel aos 133 mm de folga do vao. O teto
        # angular anterior, 0.02 rad, valia 30 mm a 1.5 m — mais apertado que
        # o ruido medido de 3.12 graus, entao o portao de avanco quase nunca
        # abria e o veiculo andava aos passinhos.
        aligned = abs(lateral) <= self.settings['lateral_tolerance']
        vertical_ok = abs(vertical) <= self.settings['vertical_tolerance']
        if self.stage in ('align', 'approach'):
            target_distance = self.settings['align_distance' if self.stage == 'align' else 'standoff']
            distance_error = distance-target_distance
            in_position = abs(distance_error) <= self.settings['distance_tolerance']
            good = aligned and vertical_ok and in_position
            self.stable_since = (self.stable_since or time.monotonic()) if good else None
            held = (self.stable_since is not None and
                    time.monotonic()-self.stable_since >= self.settings['hold_duration'])
            # Etapa so fecha com deteccao real. Extrapolar mantem o veiculo
            # andando; nao serve como prova de que ele chegou.
            if held and source == 'VISTA':
                if self.stage not in self.completed:
                    self.completed.append(self.stage)
                if STAGES.index(self.stage) < stop:
                    next_stage = STAGES[STAGES.index(self.stage)+1]
                    if next_stage == 'traverse':
                        self.start_segment()
                    self.advance(next_stage)
            vx = max(-self.settings['approach_speed'], min(self.settings['approach_speed'], .5*distance_error))
            if not aligned or not vertical_ok or in_position:
                vx = 0.0
            note = 'ALTURA_FORA' if not vertical_ok else 'SEGURANDO' if good else 'ALINHANDO'
            return (vx, vy, vz, 0.0), note if source == 'VISTA' else note+'_ODOM'
        # Veto de altura tambem na travessia, enquanto a janela ainda e
        # visivel: o runbook promete que nao ha avanco frontal com erro
        # vertical fora de tolerancia, e ate aqui isso valia so para align e
        # approach. Depois de cegar, linha acima, o veiculo ja esta comprometido
        # e parar dentro do vao e pior que seguir pela odometria.
        if not vertical_ok:
            self.stable_since = None
            return (0.0, vy, vz, 0.0), 'ALTURA_FORA'
        # Deriva acumula com tempo, nao com distancia: atravessar depressa
        # gasta menos do orcamento de 133 mm do que atravessar devagar.
        #
        # Dentro do vao a altura fica congelada de proposito: a correcao
        # vertical serve para *chegar* na altura certa, e mexer nela no trecho
        # cego, com 133 mm de folga por lado, so gastaria orcamento.
        self.blind_from = distance
        return (self.settings['crossing_speed'], vy, 0.0, 0.0), 'ATRAVESSANDO'

    def position(self):
        p = self.odom.pose.pose.position
        return (p.x, p.y, p.z)

    def start_segment(self):
        self.segment_start = self.position()
        delta = [b-a for a, b in zip(self.segment_start[:2], self.passage['center'][:2])]
        distance = math.hypot(*delta)
        self.segment_direction = (delta[0]/distance, delta[1]/distance, 0.0)
        self.segment_length = distance+self.settings['blind_distance']
        self.blind_from = distance

    def report(self, note, velocity):
        angles = self.bearing() if self.fresh() else None
        self.status.publish(String(data=json.dumps({
            'stage': self.stage, 'note': note, 'stop_stage': self.stop_stage,
            'handover': self.handover,
            'enabled': self.enabled, 'completed_stages': list(self.completed),
            'flight_ready': self.flight_ready(),
            'health': self.state,
            'ap_recent': time.monotonic()-self.ap_at < 1.0,
            'odom_recent': time.monotonic()-self.odom_at < .5,
            'ap_flying': bool(self.ap is not None and self.ap.flying),
            'ap_mode': self.ap.mode if self.ap is not None else None,
            'window': self.fresh(),
            'distance_m': self.passage['distance_m'] if self.fresh() else None,
            'confidence': confidence(self.passage) if self.fresh() else None,
            'candidates': self.candidates,
            'bearing_deg': None if angles is None else [math.degrees(a) for a in angles],
            'blind_from_m': self.blind_from, 'blind_travelled_m': self.travelled,
            'rejected': dict(self.rejected),
            'velocity': None if velocity is None else list(velocity)})))


def main():
    from ..perception.rgbd_nodes import run
    run(WindowTraverse)
