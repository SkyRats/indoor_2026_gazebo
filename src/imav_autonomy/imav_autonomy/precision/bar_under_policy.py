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
#: Amortecimento do avanco pela velocidade medida (ver `forward`).
FORWARD_DAMPING = 0.8
REPLACE_FRAMES = 10
#: Quadros seguidos (a 8 Hz da percepcao, ADR 0020) com uma barra plausivel
#: nitidamente mais perto que a lembrada para a manobra trocar para ela. Menos
#: que REPLACE_FRAMES de proposito: a candidata esta na frente, com alcance,
#: e o veiculo avanca contra ela enquanto espera (run 20260914T224006: em
#: 1.5 s de aproximacao a 8 Hz nem dez quadros cabiam e o corredor fechou na
#: primeira azul, ainda seguindo a segunda).
NEARER_FRAMES = 3
#: Quanto tempo `approach` fica parado, na altura em que a vermelha entregou,
#: antes de se mexer: da camera acima das barras a azul da frente aparece
#: abaixo da de tras no quadro e `choose` troca para ela (NEARER_FRAMES a
#: 8 Hz cabem folgados em 1 s). Nivelar antes disso sobrepoe as duas barras
#: no horizonte da imagem e a da frente some (run 20260914T225226).
OBSERVE_HOLD_S = 1.0
#: Eco da varredura ate esta distancia, com o fundo ja medido, e a barra da
#: frente; a posicao dele fica em odom por SCAN_BAR_MEMORY_S, porque a
#: varredura estereo so ve o tubo fino de forma intermitente (run
#: 20260914T230922: eco a 0.64-0.93 m num tick, nenhum no seguinte).
SCAN_BAR_MAX_M = 2.0
SCAN_BAR_MEMORY_S = 1.0
#: Janela em que uma barra azul vista (posicao em odom) continua contando
#: para `bars_required`: o tracker alterna entre as duas barras, entao elas
#: raramente estao no mesmo quadro.
BARS_WINDOW_S = 3.0
#: Quanto o alcance geometrico de perto pode exceder o eco do LiDAR e ainda ser
#: a mesma barra: medido 0.90 contra 0.59 (run 20260913T194517) e 0.38 contra
#: 0.60 (075635). Mais que isso e outra coisa no caminho.
LIDAR_BAR_SLACK = 0.4
#: Quanto do fim de `under` pode faltar quando o caminho fecha e ainda assim o
#: corpo ja esta fora de baixo da barra: `under_clearance` leva 0.19 de meio
#: envelope + raio da barra e o resto e folga; 0.10 e metade dessa folga.
UNDER_SLACK_M = 0.10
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
        #: Quadros seguidos com uma barra plausivel nitidamente mais perto que
        #: a lembrada (ver `choose`).
        self.nearer_frames = 0
        self.nearer_centre = None
        #: A distancia da barra veio da varredura (barra da frente que a camera
        #: nao segue), e a distancia usada ao fechar `approach`.
        self.scan_led = False
        self.standoff_distance = None
        self.scan_bar = None
        self.scan_bar_at = -math.inf
        #: Barras azuis plausiveis vistas, por posicao em odom: [(spot, ultimo
        #: instante)]. Duas posicoes a mais de MEMORY_M sao duas barras.
        self.blue_spots = []
        self.floor_since = None
        self.height = None
        self.height_at = -math.inf
        self.entry_altitude = None
        self.stage_origin = None
        self.under_end = None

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
        if not plausible:
            return
        self.note_spots(plausible)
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

        Arena cotada (ADR 0022): as duas azuis ficam 1,0 m uma da outra e a
        camera adquire a de TRAS durante a descida da vermelha (a da frente,
        a 0,6 m, ainda esta abaixo do quadro). A memoria prendia a manobra
        a segunda barra enquanto ela continuasse visivel, e o veiculo ia
        direto contra a primeira (runs 20260914T221823 e 223303). Uma barra
        plausivel mais de `MEMORY_M` mais perto que a lembrada, insistindo
        por `NEARER_FRAMES` quadros, e a barra desta manobra: a passagem
        por baixo e sempre pela mais proxima.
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
            remembered = min(near, key=lambda bar: float(bar['range_geom_m']))
            nearest = min(plausible, key=lambda bar: float(bar['range_geom_m']))
            if float(nearest['range_geom_m']) < float(remembered['range_geom_m'])-MEMORY_M:
                # Uma barra de verdade fica parada em odom; um fantasma que
                # acompanha o veiculo (run 075635) muda de lugar. Conta so a
                # candidata que insiste no mesmo lugar.
                spot = centre(nearest)
                if (spot is None or self.nearer_centre is None
                        or math.dist(spot, self.nearer_centre) > MEMORY_M):
                    self.nearer_centre, self.nearer_frames = spot, 0
                self.nearer_frames += 1
                if self.nearer_frames >= NEARER_FRAMES:
                    self.nearer_frames, self.nearer_centre = 0, None
                    return nearest
            else:
                self.nearer_frames, self.nearer_centre = 0, None
            return remembered
        self.nearer_frames, self.nearer_centre = 0, None
        self.far_frames += 1
        if self.far_frames < REPLACE_FRAMES:
            return None
        self.far_frames = 0
        return min(plausible, key=lambda bar: float(bar['range_geom_m']))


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

    def body_axes(self):
        p = self.odom.pose.pose.position
        q = self.odom.pose.pose.orientation
        yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        return (p.x, p.y), (math.cos(yaw), math.sin(yaw))

    def note_spots(self, plausible):
        """Guarda onde (odom) cada barra plausivel foi vista, fundindo o que
        cai a menos de MEMORY_M de uma posicao ja vista."""
        now = time.monotonic()
        for bar in plausible:
            point = bar.get('centre_point_geom')
            if not point:
                continue
            spot = [float(v) for v in point]
            for entry in self.blue_spots:
                if math.dist(entry[0], spot) <= MEMORY_M:
                    entry[0] = [.7*a+.3*b for a, b in zip(entry[0], spot)]
                    entry[1] = now
                    break
            else:
                self.blue_spots.append([spot, now])
        self.blue_spots = [entry for entry in self.blue_spots if now-entry[1] <= BARS_WINDOW_S]

    def distinct_bars_seen(self):
        """Quantas barras azuis distintas foram vistas em BARS_WINDOW_S."""
        now = time.monotonic()
        return sum(1 for entry in self.blue_spots if now-entry[1] <= BARS_WINDOW_S)

    def nearer_by_scan(self, seen, ahead):
        """A varredura manda na distancia quando discorda da camera.

        Arena cotada (ADR 0022): as duas azuis ficam 1,0 m uma da outra, o
        tracker azul e de alvo unico e fica na de TRAS (adquirida de cima,
        durante a descida da vermelha); nivelado com elas, as duas se
        sobrepoem no horizonte da imagem e o alcance pela espessura do blob
        sai errado (0,2 m para a barra a 0,6 m). A camera alternava 2,0 m e
        0,23 m e a aproximacao avancava e recuava sem fechar (runs
        20260914T230239 e 230922). A faixa da varredura tem a altura do
        envelope (ADR 0020): nivelado com a barra, o eco mais perto no
        corredor esta na altura dela — e a distancia da barra da frente. O
        eco e intermitente num tubo fino, entao a posicao dele fica em odom
        por `SCAN_BAR_MEMORY_S`. Rumo e elevacao continuam da camera. Exige
        o fundo ja medido (e o que a descida usa) e nada vermelho no eco.
        """
        now = time.monotonic()
        if (ahead is not None and math.isfinite(ahead) and ahead < SCAN_BAR_MAX_M
                and self.bar_bottom_z is not None and self.odom is not None
                and self.blocking_class(ahead) != 'red'):
            (x, y), (cos, sin) = self.body_axes()
            self.scan_bar, self.scan_bar_at = (x+ahead*cos, y+ahead*sin), now
        if seen is None or self.scan_bar is None or now-self.scan_bar_at > SCAN_BAR_MEMORY_S:
            self.scan_led = False
            return seen
        (x, y), (cos, sin) = self.body_axes()
        distance = (self.scan_bar[0]-x)*cos+(self.scan_bar[1]-y)*sin
        if distance <= 0.05 or abs(distance-seen[0]) <= LIDAR_BAR_SLACK:
            self.scan_led = False
            return seen
        self.scan_led = True
        return (distance,)+tuple(seen[1:])

    def approach(self, ahead):
        """Aproxima descendo, com a barra servada para o centro do quadro."""
        seen = self.nearer_by_scan(self.estimate(), ahead)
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
        enough_bars = self.distinct_bars_seen() >= int(round(self.settings['bars_required']))
        if self.hold(source == 'camera' and abs(error) <= self.settings['distance_tolerance']
                     and centred and levelled and enough_bars):
            self.standoff_distance = distance
            self.advance('descend')
            return (0.0, 0.0, 0.0, 0.0), 'PRONTO_PARA_DESCER'
        # Arena cotada (ADR 0022, azuis a 0,40 m): a camera nao confirma a
        # azul da frente parada no standoff (de perto o tracker fica na de
        # tras ou o blob das duas da alcance errado — runs 20260914T221823 a
        # 231942), e o veiculo ficava pairando na altura da barra ate bater
        # ou estourar. Com o fundo ja medido e a barra estimada dentro de
        # standoff+slow_distance (camera, varredura ou memoria em odom), nao
        # ha o que esperar: desce daqui. Perto demais recua antes (acima). O
        # fim de `under` fica limitado por `under_distance` (ver descend).
        near_enough = (self.settings['standoff']-self.settings['distance_tolerance']
                       <= distance <= self.settings['standoff']+self.settings['slow_distance'])
        if (time.monotonic()-self.entered >= OBSERVE_HOLD_S and self.bar_bottom_z is not None
                and near_enough and enough_bars):
            self.standoff_distance = distance
            self.advance('descend')
            return (0.0, 0.0, 0.0, 0.0), 'DESCER_DAQUI'
        # Arena cotada (ADR 0022): as duas azuis ficam 1,0 m uma da outra e,
        # na entrega da vermelha, o tracker ja esta na de TRAS (adquirida
        # durante a descida; a da frente, 0,6 m adiante, ainda estava abaixo
        # do quadro). Avancar de imediato levou o veiculo contra a da frente
        # (runs 20260914T221823, 223303, 224006, 224514); nivelar com a de
        # tras sobrepos as duas no horizonte da imagem e a da frente sumiu
        # (run 225226). Por isso o estagio comeca PARADO, na altura da
        # entrega: dali a da frente aparece abaixo da de tras, e `choose`
        # troca para ela. Recuar (error < 0) e sempre permitido.
        vx = self.forward(error)
        if time.monotonic()-self.entered < OBSERVE_HOLD_S:
            return (min(vx, 0.0), 0.0, 0.0, 0.0), 'OBSERVANDO' if source == 'camera' else 'OBSERVANDO_ODOM'
        # So avanca depois de ter visto `bars_required` barras azuis distintas
        # (operador, 14/set: "so ir pra frente quando enxergar as duas"). Ate
        # la desce e centra parado; recuar continua permitido.
        if not enough_bars:
            return (min(vx, 0.0), vy, vz, 0.0), 'AGUARDANDO_BARRAS' if source == 'camera' else 'AGUARDANDO_BARRAS_ODOM'
        return (vx, vy, vz, 0.0), 'APROXIMANDO' if source == 'camera' else 'APROXIMANDO_ODOM'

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
                # Nunca alem do que a aproximacao mediu ao parar (a descida nao
                # avanca): com a camera na segunda azul o horizontal seria o
                # dela, e `under` levaria o veiculo baixo ate a travessa dos
                # tubos (ADR 0022).
                horizontal = None if seen is None else seen[0]*math.cos(seen[2])
                if self.standoff_distance is not None:
                    horizontal = (self.standoff_distance if horizontal is None
                                  else min(horizontal, self.standoff_distance))
                # E nunca alem de `under_distance`: com a distancia vinda da
                # segunda azul o veiculo baixo iria ate a travessa dos tubos.
                self.under_end = (min(horizontal+self.settings['under_clearance'],
                                      self.settings['under_distance'])
                                  if horizontal is not None else None)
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
        target = self.under_end if self.under_end is not None else self.settings['under_distance']
        if self.travelled() >= target:
            self.advance('climb')
            return (0.0, 0.0, 0.0, 0.0), 'PASSOU'
        if ahead is not None and ahead < self.settings['standoff']-self.settings['distance_tolerance']:
            # Com os tubos a 1,0 m da segunda azul (arena de 21/set/2026) o fim
            # de `under` fica a ~0,5 m da travessa, que esta a altura do
            # veiculo: o veto fecha nos ultimos centimetros e, sem isto, o
            # estagio ficava parado ate estourar. Se o corpo ja saiu de baixo
            # da barra (so falta a folga de `under_clearance`), subir e o
            # certo; antes disso, parado continua sendo.
            if self.travelled() >= target-UNDER_SLACK_M:
                self.advance('climb')
                return (0.0, 0.0, 0.0, 0.0), 'PASSOU_CAMINHO_FECHADO'
            return (0.0, 0.0, 0.0, 0.0), 'CAMINHO_FECHOU'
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
