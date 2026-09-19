"""Pure decision policy for the bar-crossing behaviour. No rclpy/msgs here.

`bar_cross.py` is the ROS node: it declares parameters, wires
publishers/subscriptions, deserialises messages and calls into
`BarCrossPolicy` for every decision. This module never imports `rclpy` or any
message package, so its tests run without ROS installed (see
`tests/unit/test_bar_cross_policy.py`).

A referencia e uma **posicao** medida pela camera (ADR 0019, revisao 2): o
detector de barras devolve, por barra, o alcance pela espessura aparente
(`range_geom_m`: o diametro do tubo e fixo no rulebook, so a altura muda), a
elevacao e o rumo do centro em relacao ao eixo optico, e o centro em `odom`
(`centre_point_geom`). O topo e `centro + diametro/2`, filtrado quadro a
quadro; de perto a medida so melhora — o contrario do estereo, que dava
0.4-0.6 m a mais nestes tubos finos.

O LiDAR 2D **nao** procura a barra: um plano de 2 cm caçando um cilindro
horizontal de 5 cm cuja altura em odom deriva foi uma moeda (runs
20260913T051448/055453). Aqui ele so veta — algo mais perto do que o
esperado fecha o corredor e o comportamento para.

Liberacao para passar por cima: duas evidencias, as duas obrigatorias —
odom (altitude >= topo + folga) e visual (a barra saiu pela borda de baixo
do quadro, `CLEARED_VISUAL`, ou esta claramente abaixo do eixo optico).
"""
import json
import math
import time

from ..safety.corridor import scan_corridor
from ..perception.window_geometry import window_handover_complete

#: Ordem dos estagios. Parar antes do fim e o caso normal em bancada, igual
#: ao `window_traverse`: cada etapa produz o numero que a seguinte precisa.
STAGES = ('waiting', 'approach', 'climb', 'over', 'descend', 'done')
#: Ver bar_under_policy: raio de "mesma barra" em odom e quadros de insistencia
#: para uma medida longe da memoria substitui-la.
MEMORY_M = 0.3
#: Amortecimento do avanco pela velocidade medida (ver `forward`).
FORWARD_DAMPING = 0.8
REPLACE_FRAMES = 10
#: Quanto tempo a aproximacao espera parada pela camera antes de rastejar.
SEARCH_HOLD_S = 3.0
#: Liberacao pela varredura: o corredor tem de abrir pelo menos isto alem de
#: onde a barra fechava a varredura. A faixa da varredura tem a altura do
#: envelope (ADR 0020), entao "abriu" significa o envelope inteiro acima da
#: barra; 1 m separa isso de uma medida ruidosa do mesmo tubo.
SCAN_CLEAR_MARGIN_M = 1.0


def _stamp_seconds(stamp):
    return stamp.sec + stamp.nanosec / 1e9


def clamp(value, limit):
    return max(-limit, min(limit, value))


def clearance_consensus(visual, lidar, odom):
    """Two-of-three clearance, with any fresh contradiction blocking release."""
    evidence = {'visual': visual, 'scan': lidar, 'odom': odom}
    positives = [name for name, value in evidence.items() if value is True]
    contradictions = [name for name, value in evidence.items() if value is False]
    allowed = len(positives) >= 2 and not contradictions
    if contradictions:
        reason = 'contradicao:'+','.join(contradictions)
    elif allowed:
        reason = 'consenso:'+ '+'.join(positives)
    else:
        reason = 'evidencia_insuficiente:'+(','.join(positives) or 'nenhuma')
    return allowed, reason, positives, contradictions


class BarCrossPolicy:
    """Everything about *when to do what*; nothing about how it gets there."""

    COLOUR = 'red'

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
        self.bar_top_z = None
        self.bar_top_source = None
        self.bar_top_uncertainty_m = None
        self.bar_tracking_state = 'UNSEEN'
        self.visual_clear_stamp = None
        self.last_clearance_reason = 'nao_avaliado'
        self.last_clearance_evidence = {}
        self.blocked_at = None
        self.blocked_since = None
        self.bar_centre = None
        #: Corredor medido pela varredura com a barra dentro dele (a menos de
        #: standoff + bar_range_match), nesta manobra: referencia para dizer
        #: que a varredura "abriu" ao subir. Sem isso, "livre" pode ser so a
        #: varredura nao enxergar o tubo.
        self.scan_blocked_at = None
        #: `travelled()` no fim da espera parada de `approach`: a busca
        #: rastejante conta a partir daqui, nao do embalo da janela.
        self.search_from = None
        self.far_frames = 0
        self.visual_latched = False
        self.height = None
        self.height_at = -math.inf
        self.entry_altitude = None
        self.stage_origin = None

    # ---- defaults for standalone (non-ROS) use ---------------------------
    # The real node mixes `Base` in ahead of this class, so `now`/`healthy`
    # resolve to the ROS-clock/supervisor implementations there instead.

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

    def on_window(self, msg):
        """O bastao: a janela so entrega quando a travessia terminou de fato."""
        try:
            data = json.loads(msg.data)
        except ValueError:
            return
        if window_handover_complete(data):
            self.baton_at = time.monotonic()

    def on_bars(self, msg):
        """A barra da propria cor mais alta, com o topo medido pela geometria."""
        try:
            data = json.loads(msg.data)
            stamp = float(data['stamp'])
            if (data['frame_id'] != 'odom' or data['schema_version'] != 1
                    or not self.bar_stamp < stamp <= self.now()+.05):
                return
            self.bars_seen = list(data['bars'])
            found = [bar for bar in self.bars_seen if bar.get('class') == self.COLOUR]
            tracking = data.get('trackers', {}).get(self.COLOUR, data.get('tracker', {}))
            tracking_state = tracking.get('tracking_state', data.get('tracking_state', 'UNSEEN'))
        except (ValueError, KeyError, TypeError):
            return
        self.bar_stamp = stamp
        self.bar_tracking_state = tracking_state
        clear_stamp = tracking.get('clearance_stamp')
        self.visual_clear_stamp = (None if clear_stamp is None else float(clear_stamp))
        plausible = [bar for bar in found if self.plausible(bar)]
        if not plausible:
            return
        # A mais proxima, nao a mais alta: o topo vermelho do quadro de tubos a
        # 2.5 m e "mais alto" que a barra a 0.8 m. E entre as proximas, a que
        # bate com a memoria (ver `choose`).
        chosen = self.choose(plausible)
        if chosen is None:
            return
        self.bar_at = time.monotonic()
        self.bar = chosen
        self.remember_edge(self.bar)

    def choose(self, plausible):
        """A mais proxima entre as que batem com a memoria; uma medida a mais
        de `MEMORY_M` do centro lembrado so substitui a memoria depois de
        `REPLACE_FRAMES` quadros seguidos (mesma regra do bar_under)."""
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

    def remember_edge(self, bar):
        """Topo em odom: centro geometrico + diametro/2, filtrado quadro a quadro."""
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
        top = float(centre[2])+float(diameter)/2
        self.bar_top_z = top if self.bar_top_z is None else .7*self.bar_top_z+.3*top
        self.bar_top_source = 'geometry'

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

    def height_fresh(self):
        return self.height is not None and time.monotonic()-self.height_at < .5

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

    def visual_clearance(self):
        """True/False/None: acima da barra, ainda nao, ou sem evidencia."""
        if not self.fresh_bar():
            return None
        if (self.bar_tracking_state == 'CLEARED_VISUAL'
                and self.visual_clear_stamp is not None
                and 0 <= self.now()-self.visual_clear_stamp
                < self.settings['detection_timeout']):
            return True
        seen = self.measured()
        if seen is None:
            return None
        elevation = seen[2]
        if elevation <= -self.settings['elevation_margin']:
            return True
        if elevation >= self.settings['elevation_margin']:
            return False
        return None

    def scan_clearance(self, ahead):
        """True/False/None pela varredura de profundidade (ADR 0020, faixa com
        a altura do envelope): a barra fecha o corredor a ~standoff enquanto
        parte do envelope esta na altura dela e o corredor abre quando o
        envelope inteiro passa do topo. So conta depois de a varredura ter
        visto a barra nesta manobra (`scan_blocked_at`): corredor livre sem
        nunca ter fechado pode ser a varredura nao enxergar o tubo.

        Run 20260914T222714 (arena cotada): a janela entrega a 0.4 m da
        vermelha, a camera perde a barra de perto sem o evento
        CLEARED_VISUAL e a subida ficava sem consenso ate o estouro, com o
        corredor em 0.66 m abaixo do topo e 4 m acima dele.
        """
        if ahead is None:
            return None
        # getattr: a bancada de bar_cross.py monta o no sem passar por
        # __init__ (test_bar_cross.py).
        blocked_at = getattr(self, 'scan_blocked_at', None)
        if ahead <= self.settings['standoff']+self.settings['bar_range_match']:
            self.scan_blocked_at = ahead
            return False
        if blocked_at is None:
            return None
        return ahead >= blocked_at+SCAN_CLEAR_MARGIN_M

    def odom_clearance(self):
        """True/False/None: acima do topo com folga, ainda nao, ou sem topo."""
        if self.bar_top_z is None:
            return None
        return self.altitude() >= self.bar_top_z+self.settings['vertical_clearance']

    def top(self):
        return self.bar_top_z

    def blocking_class(self, ahead):
        """A cor da barra fresca mais proxima do que fecha o corredor, ou None."""
        if not self.fresh_bar():
            return None
        matches = [bar for bar in (self.bars_seen or [self.bar])
                   if bar.get('range_geom_m') is not None
                   and abs(float(bar['range_geom_m'])-ahead) <= self.settings['bar_range_match']]
        if not matches:
            return None
        return min(matches, key=lambda bar: abs(float(bar['range_geom_m'])-ahead)).get('class')

    def corridor(self):
        """Metros livres a frente pelo LiDAR, ou None se a varredura nao serve."""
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
        self.visual_latched = False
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
        """Correcao lateral (corpo, esquerda +) para centrar a barra no quadro."""
        offset = distance*math.tan(bearing)
        return clamp(self.settings['lateral_gain']*offset, self.settings['max_lateral_speed'])

    def forward(self, error):
        """Longe anda, perto aproxima devagar; nunca recua mais que approach_speed.

        P com amortecimento pela velocidade medida (odom, eixo do corpo), como
        o lateral do window_traverse: o P puro sobre a malha de velocidade
        atrasada do autopiloto oscilava em torno do standoff (operador,
        14/set: "subamortecido"). FORWARD_DAMPING 0.8 com ganho 0.6 deixa a
        resposta perto do critico.
        """
        limit = (self.settings['cruise_speed'] if error > self.settings['slow_distance']
                 else self.settings['approach_speed'])
        twist = getattr(self.odom, 'twist', None)
        measured = 0.0 if twist is None else float(twist.twist.linear.x)
        return max(-self.settings['approach_speed'], min(limit, .6*error-FORWARD_DAMPING*measured))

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
                return None, 'AGUARDANDO_JANELA'
            self.advance('approach')
        if time.monotonic()-self.entered > self.settings['stage_timeout']:
            return self.give_up(f'ESTOURO_{self.stage.upper()}')
        # Varredura velha e neutra: o LiDAR aqui so veta quando mede.
        return getattr(self, self.stage)(self.corridor())

    def give_up(self, reason):
        self.abort = reason
        self.stable_since = None
        return (0.0, 0.0, 0.0, 0.0), reason

    def approach(self, ahead):
        """Aproxima ate a barra estar a `standoff` pela camera, centrada no quadro."""
        seen = self.estimate()
        self.scan_clearance(ahead)   # so anota onde a varredura ve a barra
        # O LiDAR so veta com referencia: algo claramente mais perto do que a
        # barra que a camera mede. Sem medida da camera, um eco a ~standoff e
        # provavelmente a propria barra (run 20260913T062555: a janela entregou
        # o veiculo a 0.85 m da vermelha e o veto disparou contra ela).
        expected = min(seen[0], self.settings['standoff']) if seen is not None else None
        if (ahead is not None and expected is not None
                and ahead < expected-self.settings['distance_tolerance']):
            if self.blocking_class(ahead) == 'blue':
                return self.give_up('BARRA_AZUL')
            self.blocked_since = self.blocked_since or time.monotonic()
            if time.monotonic()-self.blocked_since >= self.settings['clear_dwell']:
                return self.give_up('OBSTACULO_INESPERADO')
            return (0.0, 0.0, 0.0, 0.0), 'CORREDOR_FECHADO'
        self.blocked_since = None
        if seen is None:
            # Primeiro parado: a janela entrega a 0.4-0.9 m da barra, o embalo
            # da travessia ja gasta 0.2-0.3 m, e o tracker leva 1.5-5 s para
            # confirmar a barra que a camera ja ve daqui. Run 20260913T212119:
            # avancando desde o primeiro tick, BARRA_NAO_ENCONTRADA em 1.4 s.
            # O embalo nao e procura: `search_distance` conta a partir do fim
            # da espera (run 20260914T220852, arena cotada: 0.20 m de embalo
            # estouraram os 0.20 m de busca em 0.5 s, e o tracker confirmou a
            # barra 1.5 s depois do aborto).
            if time.monotonic()-self.entered < SEARCH_HOLD_S:
                self.search_from = None
                return (0.0, 0.0, 0.0, 0.0), 'PROCURANDO_PARADO'
            # Rastejar so com corredor livre alem do standoff: com a varredura
            # acusando algo a menos que isso, e a propria barra sem alcance da
            # camera (arena cotada: 0.35-0.45 m depois da janela) — avancar e
            # bater nela (runs 20260914T215206 e 222221). Parado, a camera
            # continua tentando ate o stage_timeout.
            if ahead is not None and ahead <= self.settings['standoff']+self.settings['distance_tolerance']:
                return (0.0, 0.0, 0.0, 0.0), 'PROCURANDO_PARADO'
            if self.search_from is None:
                self.search_from = self.travelled()
            if self.travelled()-self.search_from > self.settings['search_distance']:
                return self.give_up('BARRA_NAO_ENCONTRADA')
            return (self.settings['approach_speed'], 0.0, 0.0, 0.0), 'PROCURANDO'
        distance, bearing, _, source = seen
        if (distance <= self.settings['standoff']+self.settings['bar_range_match']
                and self.bar.get('class') != self.COLOUR):
            return self.give_up('BARRA_AZUL')
        self.blocked_at = distance
        error = distance-self.settings['standoff']
        vy = self.lateral(distance, bearing)
        centred = abs(distance*math.tan(bearing)) <= self.settings['lateral_tolerance']
        if self.hold(source == 'camera' and abs(error) <= self.settings['distance_tolerance'] and centred):
            self.entry_altitude = self.altitude()
            self.advance('climb')
            return (0.0, 0.0, 0.0, 0.0), 'PRONTO_PARA_SUBIR'
        return (self.forward(error), vy, 0.0, 0.0), 'APROXIMANDO' if source == 'camera' else 'APROXIMANDO_ODOM'

    def climb(self, ahead):
        """Sobe ate o topo medido + folga, e ate a camera confirmar a barra abaixo."""
        ceiling = self.settings['max_altitude']-self.settings['ceiling_margin']
        odom_cleared = self.odom_clearance()
        visual_cleared = self.visual_clearance()
        # A liberacao visual e um **evento** (a barra saiu pela borda de baixo,
        # CLEARED_VISUAL) e a do odom e um **estado** que chega depois, no fim
        # de uma subida que rasteja nos ultimos centimetros. Run
        # 20260913T193907: visual True a 1.60-1.69 m, alvo 1.71; quando o odom
        # liberou a camera ja nao tinha barra e o estagio estourou. Dentro do
        # estagio a liberacao visual fica travada ate uma contradicao (barra
        # vista acima do eixo) ou a troca de estagio (`advance`).
        if visual_cleared is True:
            self.visual_latched = True
        elif visual_cleared is False:
            self.visual_latched = False
        scan_cleared = self.scan_clearance(ahead)
        allowed, reason, positives, contradictions = clearance_consensus(
            True if self.visual_latched else visual_cleared, scan_cleared, odom_cleared)
        self.last_clearance_reason = reason
        self.last_clearance_evidence = {
            'visual_cleared': visual_cleared, 'scan_cleared': scan_cleared,
            'odom_cleared': odom_cleared, 'positive': positives,
            'contradictory': contradictions}
        seen = self.measured()
        vy = self.lateral(seen[0], seen[1]) if seen is not None else 0.0
        if allowed:
            if self.hold(True):
                self.advance('over')
                return (0.0, 0.0, 0.0, 0.0), 'CONSENSO_'+'_'.join(name.upper() for name in positives)
            # Consenso em curso: segurar a altitude — passar rente e pontuar.
            return (0.0, vy, 0.0, 0.0), 'SEGURANDO_CONSENSO'
        self.hold(False)
        if self.altitude() >= ceiling:
            return self.give_up('TETO_SEM_LIBERAR')
        if self.bar_top_z is None:
            # Sem topo medido nao ha alvo: sobe devagar so enquanto a camera
            # ainda ve a barra, para ela ganhar alcance e elevacao.
            if seen is None:
                return self.give_up('TOPO_NAO_MEDIDO')
            return (0.0, vy, .5*self.settings['climb_speed'], 0.0), 'SUBINDO_SEM_TOPO'
        target = self.bar_top_z+self.settings['vertical_clearance']
        # Piso de 0.10 m/s fora do alvo: com +0.02 os ultimos 10 cm levavam
        # 5 s, tempo em que a liberacao visual expirava (run 20260913T193907).
        vz = clamp(.6*(target-self.altitude())+.10, self.settings['climb_speed'])
        # Odom 'ainda nao' nao e contradicao; a camera ver a barra acima, sim.
        note = 'SUBINDO_CONTRADICAO' if visual_cleared is False else 'SUBINDO_PARA_O_TOPO'
        return (0.0, vy, max(vz, 0.0), 0.0), note

    def over(self, ahead):
        """Avanca por cima; algo no corredor a altura de passagem para o veiculo."""
        if ahead is not None and ahead < self.settings['standoff']-self.settings['distance_tolerance']:
            return (0.0, 0.0, 0.0, 0.0), 'CAMINHO_FECHOU'
        if self.travelled() >= self.settings['over_distance']:
            self.advance('descend')
            return (0.0, 0.0, 0.0, 0.0), 'PASSOU'
        seen = self.measured()
        vy = self.lateral(seen[0], seen[1]) if seen is not None else 0.0
        return (self.settings['crossing_speed'], vy, 0.0, 0.0), 'PASSANDO'

    def descend(self, ahead):
        """Desce ate `exit_height` acima do chao (rangefinder), nao ate a altura
        de entrada: dali a barra azul (0.80 m) fica no quadro da camera frontal
        e a travessa da moldura da janela 2 (1.85 m) sai dele. Run
        20260913T070542: entregue a 1.6 m, o veiculo nao viu as azuis a tempo.
        """
        if not self.height_fresh():
            return (0.0, 0.0, 0.0, 0.0), 'SEM_RANGEFINDER'
        error = self.settings['exit_height']-self.height
        vz = clamp(.6*error, self.settings['descend_speed'])
        if abs(error) > self.settings['altitude_tolerance']:
            return (0.0, 0.0, vz, 0.0), 'DESCENDO'
        # Recuo, ja abaixo da barra (arena cotada, ADR 0022): `over` so pode
        # terminar ~0.4 m depois da vermelha (corpo livre) e a primeira azul
        # esta 1.0 m depois dela — a entrega ficava a 0.55 m da azul, onde a
        # camera nao a distingue (runs 20260914T221823 a 225631: o tracker
        # ficou na SEGUNDA azul e o veiculo bateu na primeira). Recuando
        # `exit_back_m` por baixo da vermelha a entrega volta a ~0.9 m da
        # azul, como no circuito antigo. So depois da altura: recuar a 1.9 m
        # seria bater na vermelha por tras.
        if self.settings['exit_back_m'] > 0 and self.travelled() > -self.settings['exit_back_m']:
            return (-self.settings['approach_speed'], 0.0, vz, 0.0), 'RECUANDO'
        self.advance('done')
        return (0.0, 0.0, 0.0, 0.0), 'NA_ALTURA'
