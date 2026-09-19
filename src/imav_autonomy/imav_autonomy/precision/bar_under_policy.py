"""Politica pura da passagem POR BAIXO das barras azuis. Sem rclpy nem msgs.

Espelho do `BarCrossPolicy` com o eixo vertical invertido. A referencia e a
**posicao** da barra medida pela camera: alcance pela espessura aparente
(`range_geom_m`, o diametro do tubo e fixo), rumo e elevacao do centro, e o
centro em `odom` (`centre_point_geom`); o fundo e `centro - diametro/2`,
filtrado quadro a quadro.

A barra azul fica abaixo do eixo optico na altura de entrada e sairia do
quadro na aproximacao (run 20260913T052923: alcance congelado, veiculo
passou POR CIMA). Por isso a aproximacao **desce enquanto avanca**, servando
a elevacao da barra para o centro do quadro: chega ao standoff com a camera
a altura da barra, onde a medida e melhor.

O LiDAR 2D nao procura a barra (ADR 0019, revisao 2); so veta.

Liberacao para passar por baixo: odom (altitude <= fundo - folga) **e**
visual (a barra claramente acima do eixo optico). Piso proprio
(`min_height`, pelo rangefinder): abaixo dele o comportamento desiste em vez de confiar no
veto do escudo.
"""
import json
import math
import time

from ..safety.corridor import scan_corridor
from .handover import bar_handover_complete

STAGES = ('waiting', 'approach', 'descend', 'under', 'climb', 'done')
#: Raio em odom dentro do qual uma medida nova e "a mesma barra" da memoria;
#: fora dele, quantos quadros seguidos ela precisa insistir para substituir a
#: memoria (0.5 s a 20 Hz). Ver `choose`.
MEMORY_M = 0.3
REPLACE_FRAMES = 10
#: Quanto o alcance geometrico de perto pode exceder o eco do LiDAR e ainda ser
#: a mesma barra: medido 0.90 contra 0.59 (run 20260913T194517) e 0.38 contra
#: 0.60 (075635). Mais que isso e outra coisa no caminho.
LIDAR_BAR_SLACK = 0.4

#: Par de barras azuis (Rulebook V5: dois modulos a 1.0 m): mesma altura
#: dentro de PAIR_LEVEL_M e afastadas entre PAIR_GAP_MIN_M e PAIR_GAP_MAX_M,
#: por PAIR_HITS mensagens seguidas. Constantes internas: descrevem o que
#: conta como "as duas barras", nao algo que varie por cenario.
PAIR_LEVEL_M = 0.25
PAIR_GAP_MIN_M = 0.5
PAIR_GAP_MAX_M = 1.6
PAIR_HITS = 3
#: Quanto tempo o rangefinder precisa ler abaixo de `min_height` para ser piso.
FLOOR_DWELL_S = 0.25


def _stamp_seconds(stamp):
    return stamp.sec + stamp.nanosec / 1e9


def clamp(value, limit):
    return max(-limit, min(limit, value))


class BarUnderPolicy:
    """Everything about *when to do what*; nothing about how it gets there."""

    COLOUR = 'blue'

    def __init__(self, settings, stop_stage, handover=False):
        if stop_stage not in STAGES:
            raise ValueError('stop_stage desconhecido: '+str(stop_stage))
        self.settings = settings
        self.stop_stage = stop_stage
        self.handover = handover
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
        self.bars_seen = []
        self.bar_stamp = -math.inf
        self.bar_bottom_z = None
        self.bar_tracking_state = 'UNSEEN'
        self.last_clearance_reason = 'nao_avaliado'
        self.last_clearance_evidence = {}
        self.blocked_at = None
        self.blocked_since = None
        self.bar_centre = None
        self.far_frames = 0
        self.floor_since = None
        self.height = None
        self.height_at = -math.inf
        self.entry_altitude = None
        self.stage_origin = None
        self.under_end = None
        #: Distancia entre a primeira e a ultima azul vistas juntas (V5).
        self.bar_gap = None
        #: Horizontal ate a PRIMEIRA azul, medido junto com `bar_gap`.
        self.pair_near = None
        self.pair_hits = 0

    # ---- defaults for standalone (non-ROS) use ---------------------------

    def now(self):
        return time.time()

    def healthy(self):
        return True

    # ---- entradas ---------------------------------------------------------

    def flight_ready(self):
        return (self.healthy() and self.ap is not None and self.ap.armed
                and self.ap.flying and self.ap.mode == 4 and not self.ap.failsafe
                and time.monotonic()-self.ap_at < 1.0
                and self.odom is not None and time.monotonic()-self.odom_at < .5
                and 0 <= self.now()-_stamp_seconds(self.odom.header.stamp) < .5)

    def enable(self, request, response):
        if request.data and not self.flight_ready():
            response.success, response.message = (
                False, 'exige GUIDED em voo, saude e odometria recentes')
            return response
        self.enabled = request.data
        response.success, response.message = True, (
            'habilitado' if request.data else 'desabilitado')
        return response

    def on_bar_cross(self, msg):
        """O bastao: a barra vermelha so entrega quando desceu de volta."""
        try:
            data = json.loads(msg.data)
        except ValueError:
            return
        if bar_handover_complete(data):
            self.baton_at = time.monotonic()

    def on_bars(self, msg):
        """A barra azul mais alta, com o fundo medido pela geometria."""
        try:
            data = json.loads(msg.data)
            stamp = float(data['stamp'])
            if (data['frame_id'] != 'odom' or data['schema_version'] != 1
                    or not self.bar_stamp < stamp <= self.now()+.05):
                return
            self.bars_seen = list(data['bars'])
            found = [bar for bar in self.bars_seen if bar.get('class') == self.COLOUR]
            raw = [bar for bar in data.get('raw_bars', []) if bar.get('class') == self.COLOUR]
            # `bars` traz uma barra por cor, e nao necessariamente a mais
            # proxima: no run 20260919T184553 era a SEGUNDA azul, e o veiculo
            # voou contra a primeira. Com o rastreador confirmando, a escolha
            # (mais proxima, com memoria) e feita sobre todas as vistas.
            if found and raw:
                found = raw
            tracking = data.get('trackers', {}).get(self.COLOUR, data.get('tracker', {}))
            tracking_state = tracking.get('tracking_state', data.get('tracking_state', 'UNSEEN'))
        except (ValueError, KeyError, TypeError):
            return
        self.bar_stamp = stamp
        self.bar_tracking_state = tracking_state
        # A barra a passar por baixo esta ABAIXO do veiculo quando ele chega, e
        # e a mais proxima — nao a faixa azul mais alta do quadro. No run
        # 20260913T065718 a "mais alta" era a travessa de cima da moldura azul
        # da janela 2, a 5 m: o comportamento "passou por baixo" de uma barra
        # a 1.63 m em odom e sobrevoou as azuis de verdade.
        plausible = [bar for bar in found if self.plausible(bar)]
        self.note_pair(plausible)
        if not plausible:
            return
        chosen = self.choose(plausible)
        if chosen is None:
            return
        self.bar_at = time.monotonic()
        self.bar = chosen
        self.remember_edge(self.bar)

    def choose(self, plausible):
        """A mais proxima entre as que batem com a memoria.

        "A mais proxima" sozinha e fragil: no run 20260913T075635 uma
        mancha azul deu alcance geometrico de 0.155 m para a barra a 0.9 m,
        ganhou por ser "a mais proxima", e o fundo estimado desceu junto com
        o veiculo ate o piso (PISO_SEM_LIBERAR). Com memoria, uma medida a
        mais de `MEMORY_M` do centro lembrado nao e a barra desta manobra —
        a nao ser que insista por `REPLACE_FRAMES` quadros seguidos, que e o
        caso da memoria errada (faixa do piso, run 070542) e precisa ser
        substituida.
        """
        def centre(bar):
            point = bar.get('centre_point_geom')
            return None if not point else [float(v) for v in point]
        if self.bar_centre is None:
            self.far_frames = 0
            return min(plausible, key=lambda bar: float(bar['range_geom_m']))
        near = [bar for bar in plausible if centre(bar) is not None
                and math.dist(centre(bar), self.bar_centre) <= MEMORY_M]
        if near:
            self.far_frames = 0
            return min(near, key=lambda bar: float(bar['range_geom_m']))
        self.far_frames += 1
        if self.far_frames < REPLACE_FRAMES:
            return None
        self.far_frames = 0
        return min(plausible, key=lambda bar: float(bar['range_geom_m']))


    def note_pair(self, plausible):
        """Distancia horizontal entre a primeira e a ultima barra azul a frente.

        Rulebook V5: as azuis sao dois modulos a 1 m um do outro. So se mede
        antes da manobra vertical (`waiting`/`approach`), com as duas no
        quadro e a mesma altura, por `PAIR_HITS` mensagens seguidas.
        """
        if self.stage not in ('waiting', 'approach'):
            return
        def horizontal(bar):
            return float(bar['range_geom_m'])*math.cos(float(bar.get('elevation_rad') or 0.0))
        bars = sorted(plausible, key=horizontal)
        gap = None
        if len(bars) >= 2:
            near, far = bars[0], bars[-1]
            level = abs(float(near['centre_point_geom'][2])-float(far['centre_point_geom'][2]))
            span = horizontal(far)-horizontal(near)
            if level <= PAIR_LEVEL_M and PAIR_GAP_MIN_M <= span <= PAIR_GAP_MAX_M:
                gap = span
        if gap is None:
            self.pair_hits = 0
            return
        self.pair_hits += 1
        if self.pair_hits >= PAIR_HITS:
            self.bar_gap = gap
            self.pair_near = horizontal(bars[0])

    def remember_edge(self, bar):
        """Fundo em odom: centro geometrico - diametro/2, filtrado quadro a quadro."""
        centre = bar.get('centre_point_geom')
        diameter = bar.get('diameter_m')
        if not centre or diameter is None or not all(math.isfinite(float(v)) for v in centre):
            return
        centre = [float(v) for v in centre]
        # Longe da memoria (> 0.3 m) e outra barra, ou a memoria estava errada:
        # substitui em vez de filtrar — filtrar prenderia a manobra ao erro.
        far = (self.bar_centre is not None
               and math.dist(self.bar_centre, centre) > MEMORY_M)
        self.bar_centre = (centre if self.bar_centre is None or far
                           else [.7*a+.3*b for a, b in zip(self.bar_centre, centre)])
        if far:
            self.bar_top_z = None if hasattr(self, 'bar_top_z') else None
            if hasattr(self, 'bar_bottom_z'):
                self.bar_bottom_z = None
        bottom = float(centre[2])-float(diameter)/2
        self.bar_bottom_z = bottom if self.bar_bottom_z is None else .7*self.bar_bottom_z+.3*bottom

    def floor_z(self):
        """Cota do chao em odom, pelo rangefinder: altitude - altura. Sem leitura
        recente nao ha referencia — e sem referencia nao se adquire barra."""
        if not self.height_fresh():
            return None
        return self.altitude()-self.height

    def plausible(self, bar):
        """A barra desta manobra tem uma altura do rulebook: entre
        `bar_height_min` e `bar_height_max` acima do chao. Run 20260913T070542:
        uma faixa azul do piso floral foi "a barra" e o veiculo mergulhou para
        ela; run 065718: a travessa da moldura da janela 2, a 1.85 m, foi
        "a barra" e o veiculo passou por baixo dela — por cima das azuis."""
        centre = bar.get('centre_point_geom')
        floor = self.floor_z()
        if (not centre or bar.get('range_geom_m') is None or floor is None
                or not all(math.isfinite(float(v)) for v in centre)):
            return False
        above = float(centre[2])-floor
        return self.settings['bar_height_min'] <= above <= self.settings['bar_height_max']

    # ---- estado ---------------------------------------------------------

    def baton(self):
        return time.monotonic()-self.baton_at < self.settings['baton_timeout']

    def fresh_bar(self):
        return (self.bar is not None
                and time.monotonic()-self.bar_at < self.settings['detection_timeout'])

    def measured(self):
        """(alcance, rumo, elevacao) da barra fresca, ou None."""
        if not self.fresh_bar():
            return None
        distance = self.bar.get('range_geom_m')
        bearing = self.bar.get('bearing_rad')
        elevation = self.bar.get('elevation_rad')
        if distance is None or bearing is None or elevation is None:
            return None
        return float(distance), float(bearing), float(elevation)


    def estimate(self):
        """(alcance, rumo, elevacao, fonte): camera se fresca, senao odom contra
        o centro lembrado da barra.

        Sem isto a busca era cega: no run 20260913T063128 a camera nao
        confirmou a azul a partir de 1.5 m de altura e o veiculo avancou a
        0.25 m/s por cima dela. O centro medido antes (no fim da barra
        vermelha) e uma posicao em odom; ir ate ela, descendo, e o que traz a
        barra de volta ao quadro. Fechar o estagio continua exigindo camera.
        """
        seen = self.measured()
        if seen is not None:
            return seen+('camera',)
        if self.bar_centre is None or self.odom is None:
            return None
        p = self.odom.pose.pose.position
        q = self.odom.pose.pose.orientation
        yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        dx, dy, dz = self.bar_centre[0]-p.x, self.bar_centre[1]-p.y, self.bar_centre[2]-p.z
        forward = dx*math.cos(yaw)+dy*math.sin(yaw)
        lateral = -dx*math.sin(yaw)+dy*math.cos(yaw)
        if forward <= .05:
            return None
        flat = math.hypot(forward, lateral)
        return math.hypot(flat, dz), math.atan2(lateral, forward), math.atan2(dz, flat), 'odom'

    def bottom(self):
        return self.bar_bottom_z

    def odom_clearance(self):
        """True/False/None: abaixo do fundo com folga, ainda nao, ou sem fundo."""
        if self.bar_bottom_z is None:
            return None
        return self.altitude() <= self.bar_bottom_z-self.settings['vertical_clearance']

    def visual_clearance(self):
        """True/False/None: a barra acima do eixo optico, abaixo, ou sem evidencia."""
        seen = self.measured()
        if seen is None:
            return None
        elevation = seen[2]
        if elevation >= self.settings['elevation_margin']:
            return True
        if elevation <= -self.settings['elevation_margin']:
            return False
        return None

    def blocking_class(self, ahead):
        if not self.fresh_bar():
            return None
        matches = [bar for bar in (self.bars_seen or [self.bar])
                   if bar.get('range_geom_m') is not None
                   and abs(float(bar['range_geom_m'])-ahead) <= self.settings['bar_range_match']]
        if not matches:
            return None
        return min(matches, key=lambda bar: abs(float(bar['range_geom_m'])-ahead)).get('class')

    def corridor(self):
        if (self.scan is None
                or time.monotonic()-self.scan_at >= self.settings['scan_max_age']
                or not -0.05 <= self.now()-self.scan_stamp < self.settings['scan_max_age']):
            return None
        return scan_corridor(self.scan, 1.0, 0.0, self.settings['corridor_radius'],
                             start=self.settings['corridor_radius'])

    def altitude(self):
        return self.odom.pose.pose.position.z

    def travelled(self):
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
        self.stable_since = (self.stable_since or time.monotonic()) if good else None
        return (self.stable_since is not None
                and time.monotonic()-self.stable_since >= self.settings['clear_dwell'])

    def lateral(self, distance, bearing):
        offset = distance*math.tan(bearing)
        return clamp(self.settings['lateral_gain']*offset, self.settings['max_lateral_speed'])

    def forward(self, error):
        limit = (self.settings['cruise_speed'] if error > self.settings['slow_distance']
                 else self.settings['approach_speed'])
        return max(-self.settings['approach_speed'], min(limit, .6*error))

    def height_fresh(self):
        return self.height is not None and time.monotonic()-self.height_at < .5

    def at_floor(self):
        """Piso pelo rangefinder, nao por odom: a cota z do EKF-GPS chegou a
        0.27 m de diferenca da verdade no run 20260913T063856 e o piso em odom
        parou a descida 5 cm antes da folga, com o corpo ainda 1.5 cm abaixo
        do fundo real da barra. Sem leitura recente, a condicao e desconhecida
        e desconhecido e piso (invariante 3).

        Com persistencia: no run 20260913T202905 uma unica leitura de 0.096 m
        entre leituras de 0.60 abortou a manobra a 0.42 m de altitude. Uma
        leitura nao e o piso; `FLOOR_DWELL_S` seguidos abaixo de `min_height`
        sao."""
        if not self.height_fresh():
            return True
        if self.height <= self.settings['min_height']:
            self.floor_since = self.floor_since or time.monotonic()
            return time.monotonic()-self.floor_since >= FLOOR_DWELL_S
        self.floor_since = None
        return False

    # ---- laco -----------------------------------------------------------

    def step(self):
        if not self.enabled or not self.flight_ready():
            self.stable_since = None
            return None, 'HOLD'
        return self.behave()

    def behave(self):
        if self.abort is not None:
            return (0.0, 0.0, 0.0, 0.0), self.abort
        stop = STAGES.index(self.stop_stage)
        if self.stage == 'done' or STAGES.index(self.stage) > stop:
            if self.handover and self.stage == 'done':
                return None, 'ENTREGUE'
            return (0.0, 0.0, 0.0, 0.0), 'PARADO'
        if self.stage == 'waiting':
            if not self.baton() or STAGES.index('approach') > stop:
                return None, 'AGUARDANDO_BARRA_VERMELHA'
            self.entry_altitude = self.altitude()
            self.advance('approach')
        if time.monotonic()-self.entered > self.settings['stage_timeout']:
            return self.give_up(f'ESTOURO_{self.stage.upper()}')
        return getattr(self, self.stage)(self.corridor())

    def give_up(self, reason):
        self.abort = reason
        self.stable_since = None
        return (0.0, 0.0, 0.0, 0.0), reason

    def approach(self, ahead):
        """Aproxima descendo, com a barra servada para o centro do quadro."""
        if self.settings['required_bars'] >= 2 and self.bar_gap is None:
            # So se mexe depois de ver as duas azuis juntas: sem saber onde
            # esta a segunda, a passagem por baixo nao tem onde terminar
            # (pedido do dono do projeto, 19/set/2026). Parado; se nunca as
            # vir, o estouro do estagio aborta.
            return (0.0, 0.0, 0.0, 0.0), 'AGUARDANDO_DUAS_BARRAS'
        if self.settings['required_bars'] >= 2:
            # Com as duas vistas NAO se avanca: a primeira azul esta a ~0.6 m
            # e na altura do veiculo — no run 20260919T192005 a aproximacao
            # andou 0.6 m em 2.8 s e bateu nela antes de descer. Aqui o
            # veiculo fica onde esta e so desce (`descend`); o avanco so
            # existe em `under`, ja abaixo do fundo (pedido do dono do
            # projeto, 19/set/2026).
            if self.bar_bottom_z is None:
                return (0.0, 0.0, 0.0, 0.0), 'MEDINDO_FUNDO'
            self.advance('descend')
            return (0.0, 0.0, 0.0, 0.0), 'DUAS_BARRAS_VISTAS'
        seen = self.estimate()
        # O LiDAR so veta com referencia: algo claramente mais perto do que a
        # barra que a camera mede. Sem medida da camera, um eco a ~standoff e
        # provavelmente a propria barra (run 20260913T062555: a janela entregou
        # o veiculo a 0.85 m da vermelha e o veto disparou contra ela).
        expected = min(seen[0], self.settings['standoff']) if seen is not None else None
        if (ahead is not None and expected is not None
                and ahead < expected-self.settings['distance_tolerance']):
            if self.blocking_class(ahead) == 'red':
                return self.give_up('BARRA_VERMELHA')
            # Com o fundo ja medido, um eco perto e a propria barra entrando
            # no plano da varredura enquanto o veiculo desce ate a altura
            # dela: o alcance geometrico de perto superestima (run
            # 20260913T194517: camera 0.90 m, LiDAR 0.55 m, verdade 0.59 m) e
            # a aproximacao passou do standoff. A barra esta aqui: desce.
            if (self.bar_bottom_z is not None and seen is not None
                    and seen[0]-ahead <= LIDAR_BAR_SLACK):
                self.blocked_since = None
                self.advance('descend')
                return (0.0, 0.0, 0.0, 0.0), 'BARRA_NO_LIDAR'
            self.blocked_since = self.blocked_since or time.monotonic()
            if time.monotonic()-self.blocked_since >= self.settings['clear_dwell']:
                return self.give_up('OBSTACULO_INESPERADO')
            return (0.0, 0.0, 0.0, 0.0), 'CORREDOR_FECHADO'
        self.blocked_since = None
        if seen is None:
            if self.travelled() > self.settings['search_distance']:
                return self.give_up('BARRA_AZUL_NAO_ENCONTRADA')
            return (self.settings['approach_speed'], 0.0, 0.0, 0.0), 'PROCURANDO'
        distance, bearing, elevation, source = seen
        if (distance <= self.settings['standoff']+self.settings['bar_range_match']
                and self.bar.get('class') != self.COLOUR):
            return self.give_up('BARRA_VERMELHA')
        self.blocked_at = distance
        error = distance-self.settings['standoff']
        vy = self.lateral(distance, bearing)
        # Servo de elevacao: a barra fica no centro do quadro, o veiculo chega
        # ao standoff a altura dela. Nunca abaixo do piso da manobra.
        vz = clamp(self.settings['view_gain']*distance*math.sin(elevation), self.settings['descend_speed'])
        # Clamp instantaneo: nao empurrar abaixo do piso custa nada; desistir
        # (at_floor) exige persistencia.
        if not self.height_fresh() or self.height <= self.settings['min_height']:
            vz = max(vz, 0.0)
        centred = abs(distance*math.tan(bearing)) <= self.settings['lateral_tolerance']
        levelled = abs(elevation) <= self.settings['elevation_margin']
        # Fechar o estagio exige a camera: a memoria em odom leva ate la, nao prova.
        if self.hold(source == 'camera' and abs(error) <= self.settings['distance_tolerance']
                     and centred and levelled):
            self.advance('descend')
            return (0.0, 0.0, 0.0, 0.0), 'PRONTO_PARA_DESCER'
        return (self.forward(error), vy, vz, 0.0), 'APROXIMANDO' if source == 'camera' else 'APROXIMANDO_ODOM'

    def descend(self, ahead):
        """Desce ate o odom dizer que o corpo esta abaixo do fundo medido.

        A camera nao e exigida para fechar: de perto e por baixo a barra sai
        do quadro, e esperar por ela era esperar o impossivel (run
        20260913T075635, PISO_SEM_LIBERAR). A versao que passou tres vezes
        (7ca1516) fechava por odom contra a cota medida, confirmando parado.
        A camera so **veta**: barra ainda abaixo do eixo e contradicao.
        """
        odom_cleared = self.odom_clearance()
        visual_cleared = self.visual_clearance()
        allowed = odom_cleared is True and visual_cleared is not False
        reason = ('consenso:odom+visual' if allowed and visual_cleared is True
                  else 'odom_confirmado' if allowed
                  else 'sem_fundo_medido' if odom_cleared is None
                  else 'contradicao:visual' if visual_cleared is False
                  else 'aguardando:odom')
        self.last_clearance_reason = reason
        self.last_clearance_evidence = {'scan_cleared': None, 'odom_cleared': odom_cleared,
                                        'visual_cleared': visual_cleared}
        seen = self.estimate()
        vy = self.lateral(seen[0], seen[1]) if seen is not None else 0.0
        if allowed:
            if self.hold(True):
                # Fim de `under` relativo a barra, nao a origem do estagio: a
                # aproximacao para onde o LiDAR ou a camera mandam, nao no
                # standoff exato (run 025237.802894Z: parou 0.52 m antes da
                # barra em vez de 0.80, e under_distance contado dali passava
                # rente demais a segunda barra). `seen` e a ultima estimativa
                # (camera ou odom contra a memoria), calculada no topo deste
                # metodo, no mesmo instante em que a origem do estagio `under`
                # sera marcada por `advance` — por isso o horizontal aqui e o
                # horizontal que falta percorrer a partir dessa origem.
                if self.pair_near is not None:
                    # V5: a descida foi vertical, entao o horizontal ate a
                    # primeira azul e o medido junto com o par, pela camera —
                    # nao a memoria em odom, que no run 20260919T192005
                    # superestimou 0.47 m e terminou a 0.3 m dos tubos.
                    self.under_end = (self.pair_near+self.bar_gap
                                      + self.settings['under_clearance'])
                else:
                    self.under_end = (seen[0]*math.cos(seen[2])+self.settings['under_clearance']
                                      if seen is not None else None)
                self.advance('under')
                return (0.0, 0.0, 0.0, 0.0), 'LIBERADO_POR_BAIXO'
            return (0.0, vy, 0.0, 0.0), 'SEGURANDO_CONSENSO'
        self.hold(False)
        if self.at_floor():
            return self.give_up('PISO_SEM_LIBERAR' if self.height_fresh() else 'SEM_RANGEFINDER')
        if self.bar_bottom_z is None:
            return self.give_up('FUNDO_NAO_MEDIDO')
        target = self.bar_bottom_z-self.settings['vertical_clearance']
        vz = -clamp(.6*(self.altitude()-target)+.02, self.settings['descend_speed'])
        note = 'DESCENDO_CONTRADICAO' if visual_cleared is False else 'DESCENDO_PARA_O_FUNDO'
        return (0.0, vy, min(vz, 0.0), 0.0), note

    def under(self, ahead):
        """Avanca por baixo ate `under_end` (barra + under_clearance, medido na
        entrada do estagio) ou, sem estimativa nenhuma naquele instante, ate
        `under_distance` a partir da origem do estagio (fallback)."""
        if ahead is not None and ahead < self.settings['standoff']-self.settings['distance_tolerance']:
            return (0.0, 0.0, 0.0, 0.0), 'CAMINHO_FECHOU'
        target = self.under_end if self.under_end is not None else self.settings['under_distance']
        if self.travelled() >= target:
            self.advance('climb')
            return (0.0, 0.0, 0.0, 0.0), 'PASSOU'
        seen = self.estimate()
        vy = self.lateral(seen[0], seen[1]) if seen is not None else 0.0
        note = 'PASSANDO_POR_BAIXO' if self.under_end is not None else 'PASSANDO_POR_BAIXO_SEM_BARRA'
        return (self.settings['crossing_speed'], vy, 0.0, 0.0), note

    def climb(self, ahead):
        """Volta a altura de entrada; o teto do escudo protege a subida."""
        if self.entry_altitude is None:
            self.advance('done')
            return (0.0, 0.0, 0.0, 0.0), 'SEM_ALTURA_DE_ENTRADA'
        error = self.entry_altitude-self.altitude()
        if abs(error) <= self.settings['altitude_tolerance']:
            self.advance('done')
            return (0.0, 0.0, 0.0, 0.0), 'NA_ALTURA'
        return ((0.0, 0.0, clamp(.6*error, self.settings['climb_speed']), 0.0), 'SUBINDO')
