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
from sensor_msgs.msg import LaserScan, Range
from std_msgs.msg import String
from std_srvs.srv import SetBool

from ..runtime import Base, finite_odom, guarded_subscription, stamp_seconds
from ..safety.corridor import scan_corridor, scan_gap_centre

#: Ordem dos estagios. Parar antes do fim e o caso normal em bancada, igual
#: ao `window_traverse`: cada etapa produz o numero que a seguinte precisa.
STAGES = ('waiting', 'approach', 'climb', 'over', 'descend',
          'seek_blue', 'duck', 'under', 'recover', 'done')
#: Estagios em que o veiculo passa **entre** os postes, com eles no plano da
#: varredura o tempo todo. Por cima da barra vermelha isso nao acontece: ali
#: ele voa a 2.1 m, acima dos postes de 2.0 m, e eles nem existem para o LiDAR.
BETWEEN_POSTS = ('seek_blue', 'duck', 'under')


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
            'baton_timeout', 'max_altitude', 'bar_range_match',
            'duck_clearance', 'floor_guard', 'duck_speed', 'under_distance',
            'range_max_age', 'lateral_gain', 'max_lateral_speed', 'range_jump',
            'gap_forward_max', 'gap_lateral_max', 'stamp_slack'])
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
        self.bar_bottom_z = None
        self.height = None
        self.height_at = -math.inf
        self.pending = None
        self.blue_range = None
        self.blue_found_at = None
        self.blue_bottom = None
        self.cruise_altitude = None
        self.corridor_at_entry = None
        self.lateral_origin = None
        self.blocked_at = None
        self.entry_altitude = None
        self.stage_origin = None
        self.pub = self.create_publisher(String, '/autonomy/proposals/precision', 10)
        self.status = self.create_publisher(String, '/autonomy/bar/status', 10)
        self.create_subscription(String, '/perception/bars', self.on_bars, 10)
        self.create_subscription(String, '/autonomy/precision/status', self.on_window, 10)
        guarded_subscription(self, LaserScan, '/scan', self.on_scan,
                             qos_profile_sensor_data)
        self.create_subscription(Range, '/range/down', self.on_range, qos_profile_sensor_data)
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

    def on_range(self, msg):
        """Altura ate o que estiver embaixo. Leitura fora de faixa e desconhecido.

        A descida por baixo das barras azuis se mede por aqui, e nao pelo
        LiDAR: descendo, o plano da varredura so cruza uma barra de 50 mm de
        diametro por 50 mm de altura, o que a 0.15 m/s sao tres varreduras.
        Fino demais para decidir. O rangefinder aponta para o chao e devolve
        a mesma coisa o tempo todo.
        """
        if not (math.isfinite(msg.range) and msg.min_range <= msg.range <= msg.max_range):
            return
        # Medido em voo, no meio de leituras de 1.3 m apareceram duas de
        # 0.09 m. Um salto desses aceito de primeira faria o comportamento
        # achar que chegou ao chao. Uma leitura isolada que discorda da
        # anterior nao vira verdade: ela precisa se repetir.
        if (self.height is not None
                and abs(msg.range-self.height) > self.settings['range_jump']):
            if self.pending and abs(msg.range-self.pending[0]) <= self.settings['range_jump']:
                self.pending = (msg.range, self.pending[1]+1)
            else:
                self.pending = (msg.range, 1)
            # Tres, e nao duas: medido em voo, as leituras espurias de 0.09 m
            # apareciam **em pares** no meio de leituras de 1.30 m.
            if self.pending[1] < 3:
                return
        self.pending = None
        self.height, self.height_at = msg.range, time.monotonic()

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
        base = self.bar.get('bottom_point')
        if base and all(math.isfinite(v) for v in base):
            self.bar_bottom_z = float(base[2])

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

        A tolerancia negativa no carimbo nao e frouxidao: com tempo de
        simulacao o carimbo da varredura chega a frente do relogio do no por
        alguns milissegundos, e exigir idade nao-negativa descartava leitura
        boa. Medido em voo, `LIDAR_VELHO` em **420 de 802 ticks** da subida,
        enquanto uma sonda no mesmo topico lia 298 amostras seguidas sem uma
        unica malformada. O no de percepcao ja usava essa tolerancia; o
        comportamento e o escudo nao.

        Sempre na direcao de viagem, e nao na comandada: durante a subida o
        comando e vertical e o minimo global devolveria o painel que ficou
        para tras.
        """
        if (self.scan is None
                or time.monotonic()-self.scan_at >= self.settings['lidar_max_age']
                or not -self.settings['stamp_slack'] <= self.now()-self.scan_stamp
                < self.settings['lidar_max_age']):
            return None
        return scan_corridor(self.scan, 1.0, 0.0, self.settings['corridor_radius'],
                             start=self.settings['corridor_radius'])

    def altitude(self):
        return self.odom.pose.pose.position.z

    def lateral_error(self):
        """Desvio lateral em relacao a linha assumida ao receber o bastao.

        O comportamento propunha `vy = 0` em tudo, e nada segurava a deriva.
        Medido em tres voos, a margem lateral no plano da barra vermelha foi
        +130 mm, +67 mm e **-89 mm** — no terceiro o envelope do veiculo
        invadiu o poste. A linha nao precisa ser o centro: precisa ser a mesma
        do inicio ao fim, e a que o veiculo herdou da travessia da janela ja
        estava dentro do vao entre os postes.
        """
        if self.odom is None or self.lateral_origin is None:
            return None
        x0, y0, yaw0 = self.lateral_origin
        p = self.odom.pose.pose.position
        # Distancia a **linha**, e nao ao ponto de origem, decomposta pelo
        # rumo de quando a linha foi capturada. Usar o rumo atual mistura a
        # distancia ja percorrida dentro do desvio lateral: medido em voo,
        # `lateral_error` chegou a **-5.73 m** depois de alguns metros de
        # avanco, a correcao saturou em 0.25 m/s o voo inteiro e levou o
        # veiculo para cima do poste da barra vermelha, que ele cruzou em
        # y = -0.811 com o poste em -0.75.
        return -(p.x-x0)*math.sin(yaw0)+(p.y-y0)*math.cos(yaw0)

    def gap_centre(self):
        """Meio do vao entre os postes, em eixos do corpo, ou None."""
        if (self.scan is None
                or time.monotonic()-self.scan_at >= self.settings['lidar_max_age']):
            return None
        return scan_gap_centre(self.scan, self.settings['gap_forward_max'],
                               self.settings['gap_lateral_max'])

    def hold_lateral(self):
        """Segura a linha, ou centra no vao quando a passagem e entre postes.

        Sao duas perguntas diferentes. Por cima da barra a linha herdada da
        janela serve, e o que importa e nao derivar. Por baixo, os postes
        estao no plano da varredura o voo inteiro e a linha herdada nao tem
        por que estar entre eles — medido, ela deixava o poste a 0.32 m, e o
        escudo vetava o avanco a qualquer velocidade acima de 0.15 m/s.
        """
        if self.stage in BETWEEN_POSTS:
            centro = self.gap_centre()
            if centro is not None:
                return clamp(self.settings['lateral_gain']*centro,
                             self.settings['max_lateral_speed'])
        desvio = self.lateral_error()
        if desvio is None:
            return 0.0
        # Voltar para a linha: desvio positivo (a esquerda dela) pede vy
        # negativo. O sinal errado aqui afasta em vez de aproximar.
        return clamp(-self.settings['lateral_gain']*desvio,
                     self.settings['max_lateral_speed'])

    def ground_clearance(self):
        """Metros ate o chao, ou None se a leitura nao e recente."""
        if (self.height is None
                or time.monotonic()-self.height_at >= self.settings['range_max_age']):
            return None
        return self.height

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
            p = self.odom.pose.pose.position
            q = self.odom.pose.pose.orientation
            self.lateral_origin = (p.x, p.y, math.atan2(
                2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z)))
            self.cruise_altitude = p.z
        # Daqui para baixo o veiculo ja e nosso, e zero significa pare.
        if time.monotonic()-self.entered > self.settings['stage_timeout']:
            return self.give_up(f'ESTOURO_{self.stage.upper()}')
        ahead = self.corridor()
        if ahead is None:
            self.stable_since = None
            return (0.0, 0.0, 0.0, 0.0), 'LIDAR_VELHO'
        velocity, note = getattr(self, self.stage)(ahead)
        if velocity is None:
            return velocity, note
        # A correcao lateral entra em **todos** os estagios, e por fora deles:
        # e manutencao de linha, nao decisao de etapa, e escreve-la em cada
        # estagio seria repeti-la cinco vezes e esquece-la numa.
        vx, _, vz, yaw = velocity
        # Na aproximacao a altura tambem se segura. Medido, o veiculo afundou
        # 0.64 m entre a janela e a barra e saiu do plano em que o LiDAR a
        # enxerga. Nos outros estagios quem manda em vz e o proprio estagio.
        if self.stage == 'approach' and self.cruise_altitude is not None:
            vz = clamp(self.settings['lateral_gain']*(self.cruise_altitude-self.altitude()),
                       self.settings['climb_speed'])
        return (vx, self.hold_lateral(), vz, yaw), note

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

    def red_ahead(self):
        """Barra vermelha fresca com alcance medido, ou None."""
        if not self.fresh_bar() or self.bar.get('class') != 'red':
            return None
        return self.bar.get('range_m')

    def approach(self, ahead):
        """Avanca devagar ate a barra vermelha estar a `standoff` do corpo.

        Os **dois** sensores procuram, e nao so o LiDAR. Medido em voo: o
        veiculo afundou de 1.667 m para 1.03 m entre a janela e a barra, e a
        1.03 m o plano da varredura passa **por baixo** da barra, que fica em
        1.57-1.63. O corredor lia 3.77 m, limpo; o comportamento concluiu que
        nao havia barra, avancou procurando e entrou nela.

        E justamente nesse regime que a camera e forte: o ADR 0016 mediu 93%
        de acerto com a camera na altura da barra ou **abaixo** dela.
        """
        if self.blocking_class(ahead) == 'blue':
            # Barra azul pede o contrario desta manobra. Recusar e melhor que
            # supor: a missao pontua por passar do lado certo.
            return self.give_up('BARRA_AZUL')
        pela_camera = self.red_ahead()
        if ahead > self.settings['detection_range'] and pela_camera is None:
            if self.travelled() > self.settings['search_distance']:
                return self.give_up('BARRA_NAO_ENCONTRADA')
            return (self.settings['approach_speed'], 0.0, 0.0,
                    0.0), 'PROCURANDO'
        if ahead > self.settings['detection_range']:
            # Só a camera viu: o alcance dela e que vale, porque o corredor
            # esta olhando por baixo da barra.
            ahead = pela_camera
        self.blocked_at = ahead
        # Perto o bastante **basta**, e nao ha dwell numa distancia exata.
        # Exigir assentar dentro de 0.10 m por 0.5 s parecia mais preciso e
        # criou uma classe inteira de travamento: voando rente a altura da
        # barra, o plano da varredura raspa a borda dela, a leitura pisca
        # entre 0.8 m e 3.7 m e o erro nunca assenta. Medido, 802 ticks em
        # `approach` sem nunca fechar, e o veiculo acabou raspando a barra.
        #
        # A subida e vertical e parada: o que a aproximacao precisa entregar
        # e "perto, e nao perto demais", nao uma cota de distancia.
        if ahead <= self.settings['standoff']+self.settings['distance_tolerance']:
            self.entry_altitude = self.altitude()
            self.advance('climb')
            return (0.0, 0.0, 0.0, 0.0), 'PRONTO_PARA_SUBIR'
        return ((clamp(.6*(ahead-self.settings['standoff']),
                       self.settings['approach_speed']), 0.0, 0.0, 0.0),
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
            self.advance('seek_blue')
            return (0.0, 0.0, 0.0, 0.0), 'NA_ALTURA'
        return ((0.0, 0.0, clamp(.6*error, self.settings['descend_speed']), 0.0),
                'DESCENDO')

    def blue_ahead(self):
        """Barra azul fresca com alcance medido, ou None.

        A azul e vista de baixo para cima na aproximacao — o regime em que o
        ADR 0016 mediu 93% de acerto — e e a camera, nao o LiDAR, que sabe a
        que distancia ela esta: na altura de cruzeiro o plano da varredura
        passa muito acima delas e nao as encontra.
        """
        if not self.fresh_bar() or self.bar.get('class') != 'blue':
            return None
        return self.bar.get('range_m')

    def seek_blue(self, ahead):
        """Desce parado ate a **camera** medir a borda de baixo da barra azul.

        Duas coisas foram aprendidas em voo aqui, nesta ordem.

        A primeira: nao se procura avancando. Da altura de cruzeiro a camera
        olha as barras de cima, o regime de 38% do ADR 0016, e o veiculo
        andava 1.54 m sem ver nada e passava por cima das duas.

        A segunda: o LiDAR **nao serve** para marcar a altura delas. Ele nao
        distingue barra de poste, e os postes vao de 0 a 1.5 m — estao no
        plano da varredura em qualquer altura. Medido: o corredor fechou nos
        postes, o comportamento gravou a propria altitude de 1.23 m como se
        fosse a da barra, desceu 0.30 m abaixo disso e passou por cima das
        barras, que estavam em 0.8 m.

        Quem mede o que precisamos e a camera: ela ve a **cor** e a **borda**.
        O LiDAR continua servindo para o que ele mede bem — se ha algo no
        caminho — e isso quem usa e o escudo.
        """
        chao = self.ground_clearance()
        if chao is None:
            self.stable_since = None
            return (0.0, 0.0, 0.0, 0.0), 'SEM_RANGEFINDER'
        alcance = self.blue_ahead()
        base = self.bar_bottom_z
        # So vale como achado se der para passar por baixo a partir daqui: a
        # borda medida tem de estar abaixo do veiculo com a folga da manobra.
        # Uma borda na altura do proprio veiculo nao e coisa de passar por
        # baixo, e foi exatamente o que o LiDAR fazia acreditar.
        cabe = (alcance is not None and base is not None
                and base <= self.altitude()-self.settings['duck_clearance'])
        if cabe:
            self.blue_bottom = base
            self.blue_range = alcance
            if self.entry_altitude is None:
                self.entry_altitude = self.altitude()
            self.advance('duck')
            return (0.0, 0.0, 0.0, 0.0), 'AZUL_PELA_CAMERA'
        if chao <= self.settings['floor_guard']:
            return self.give_up('AZUL_NAO_ENCONTRADA')
        return (0.0, 0.0, -self.settings['duck_speed'], 0.0), 'PROCURANDO_AZUL'

    def duck(self, ahead):
        """Desce mais um pouco abaixo de onde a barra foi encontrada.

        Duas medidas independentes, cada uma do sensor que a mede bem: a
        **altura** vem do rangefinder, que aponta para o chao; a **liberacao**
        vem do LiDAR, que precisa voltar a enxergar alem da barra. O ciclo
        completo e livre -> fechado (achou) -> livre (passou por baixo), e o
        terceiro estado e o que autoriza avancar.
        """
        chao = self.ground_clearance()
        if chao is None:
            self.stable_since = None
            return (0.0, 0.0, 0.0, 0.0), 'SEM_RANGEFINDER'
        # Alvo em odom contra a cota **medida** da barra, e nao contra a
        # altura em que ela foi avistada. Os dois lados vem do mesmo odom,
        # entao um vies comum entre eles se cancela.
        alvo = self.blue_bottom-self.settings['duck_clearance']
        baixo = self.altitude() <= alvo
        # **Nao** se exige que o corredor reabra. Por cima da barra vermelha
        # ele reabria porque o caminho descortinava o fundo do hall; aqui os
        # postes que seguram as barras ficam praticamente na mesma distancia
        # que elas, e o veiculo tem de passar **entre** eles — entao eles
        # nunca saem do corredor, em altura nenhuma.
        #
        # Medido em voo: o veiculo desceu ate a altura certa, no meio entre o
        # chao e a barra, e ficou 545 ticks parado esperando o corredor passar
        # de 2.05 m enquanto ele lia 0.98 m em 308 de 327 leituras,
        # independente da altura. A condicao era impossivel por construcao.
        #
        # O que autoriza avancar e a altura medida, e quem impede bater e o
        # escudo: se houvesse algo mesmo no caminho, ele vetaria o avanco.
        # Chegando no alvo, **para de descer** e confirma parado. Continuar
        # descendo durante o dwell de 0.5 s custa 7.5 cm a 0.15 m/s, e medido
        # em voo isso bastou para furar o piso de 0.40 m antes de a
        # confirmacao fechar: o veiculo chegava na altura certa e desistia
        # dela enquanto a confirmava.
        if baixo:
            if self.hold(True):
                self.advance('under')
                return (0.0, 0.0, 0.0, 0.0), 'ALTURA_DE_PASSAGEM'
            return (0.0, 0.0, 0.0, 0.0), 'CONFIRMANDO_ALTURA'
        self.stable_since = None
        # O alvo cabe no que o escudo deixa descer? Perguntar antes de gastar
        # a descida inteira para descobrir que nao. O deslocamento entre odom
        # e rangefinder e medido agora, com os dois olhando para o mesmo
        # instante, entao um vies constante entre eles se cancela.
        alvo_no_chao = alvo+(chao-self.altitude())
        if alvo_no_chao <= self.settings['floor_guard']:
            return self.give_up('ALTURA_NAO_CABE')
        if chao <= self.settings['floor_guard']:
            return self.give_up('CHAO_ANTES_DA_ALTURA')
        return (0.0, 0.0, -self.settings['duck_speed'], 0.0), 'ABAIXANDO'

    def under(self, ahead):
        """Avanca por baixo, comprometido, como a passagem por cima."""
        if self.travelled() >= self.settings['under_distance']:
            self.advance('recover')
            return (0.0, 0.0, 0.0, 0.0), 'PASSOU_POR_BAIXO'
        return (self.settings['crossing_speed'], 0.0, 0.0, 0.0), 'PASSANDO_EMBAIXO'

    def recover(self, ahead):
        """Volta a altura de entrada. Subir tem teto de perfil (ADR 0015)."""
        if self.entry_altitude is None:
            self.advance('done')
            return (0.0, 0.0, 0.0, 0.0), 'SEM_ALTURA_DE_ENTRADA'
        error = self.entry_altitude-self.altitude()
        if abs(error) <= self.settings['altitude_tolerance']:
            self.advance('done')
            return (0.0, 0.0, 0.0, 0.0), 'NA_ALTURA'
        return ((0.0, 0.0, clamp(.6*error, self.settings['climb_speed']), 0.0),
                'SUBINDO_DE_VOLTA')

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
            'ground_clearance_m': self.ground_clearance(),
            'blue_range_m': self.blue_range,
            'blue_found_at_m': self.blue_found_at,
            'blue_bottom_z_m': self.blue_bottom,
            'bar_bottom_z_m': self.bar_bottom_z,
            'corridor_at_entry_m': self.corridor_at_entry,
            'lateral_origin_m': self.lateral_origin,
            'cruise_altitude_m': self.cruise_altitude,
            'lateral_error_m': self.lateral_error(),
            'gap_centre_m': self.gap_centre(),
            'travelled_m': self.travelled() if self.odom is not None else None,
            'velocity': None if velocity is None else list(velocity)})))


def main():
    from ..perception.rgbd_nodes import run
    run(BarCross)
