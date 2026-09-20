"""Politica pura do pouso de precisao sobre um ArUco. Sem rclpy, sem I/O.

Ultimo comportamento do circuito: recebe o bastao quando a guarda solta o
cone (`precision.handover.hotbox_handover_complete`) e leva o veiculo ate
sobre um dos dois ArUcos do fim das passagens laterais (ids 2 e 3 na arena do
Rulebook V5). A ideia vem de `outdoor_2026/shared/navigation/
precision_landing.py` (centralizar pelo pixel convertido em metros pela
altura; descer so dentro de um cone que aperta com a altura) e de
`indoor_2026`, branch `aruco-landing`. Aqui o comportamento **propoe**
velocidade e nunca troca modo: quem manda LAND e quem voa a missao.

Estagios:

* `waiting` - espera o bastao (cone solto) e a pose de decolagem, publicada
  pelo `course_entry`: os marcadores sao conhecidos em relacao a ela.
* `transit` - por odometria, na altura `transit_height`, ate o marcador mais
  proximo do veiculo. Marcador alvo visto no caminho encurta para `centre`.
* `acquire` - parado sobre o ponto esperado, esperando a camera ver o alvo.
* `centre` - servo visual: o erro em pixels vira metros pela altura do
  rangefinder e a focal; desce a `descent_speed` so enquanto o erro cabe em
  max(`tolerance`, `cone` x altura). A `commit_height` o marcador de 0,80 m
  esta para sair do quadro de 90 graus: a posicao dele e travada em odom.
* `descend` - P de posicao em odom contra o ponto travado, descendo ate
  `land_height`.
* `done` - propoe zero (nao ha sucessor) ate quem voa mandar LAND.

Plataforma movel (`target: platform`, ArUco id 1 do rulebook: 1.5 pt
transladando a 0,1 m/s, 2 pt com pitch de 15 graus). Muda o que um alvo que se
mexe exige, e so isso:

* a volta ate ela e longa (fica no INICIO da arena): o veiculo vai primeiro a
  faixa lateral do alvo, VIRA para o destino e avanca de frente — o escudo so
  enxerga na direcao em que a ZED olha, e voar de re seria voar as cegas;
* a altura ate o marcador vem do TAMANHO dele na imagem: o rangefinder le o
  chao enquanto o veiculo nao esta sobre o prato, 0,66 m acima dele;
* o P de posicao sozinho fica v/ganho atrasado (0,125 m a 0,1 m/s): a
  velocidade do marcador em odom e estimada e somada como antecipacao;
* abaixo de `commit_height` o marcador sai do quadro: a descida segue a
  previsao posicao + velocidade x tempo, e so e comprometida com pelo menos
  `commit_margin_m` de curso a frente — nas pontas o prato inverte.
"""
import json
import math
import time

from ..precision.handover import hotbox_handover_complete
from .platform_tilt import TiltPhase, tilt_sines

STAGES = ('waiting', 'transit', 'acquire', 'centre', 'descend', 'done')
TARGETS = ('side_markers', 'platform')
#: Como pousar na plataforma movel. `follow` acompanha o prato na descida;
#: `ambush` fica PARADO num ponto do curso, vendo o prato de cima, e desce
#: cronometrado para chegar embaixo junto com o centro dele (ADR 0026).
STRATEGIES = ('follow', 'ambush')

#: Amostras seguidas do marcador alvo para confiar na deteccao.
STREAK_REQUIRED = 3
POSITION_GAIN = 0.8
VERTICAL_GAIN = 0.6
#: Guinada para o destino antes de avancar: P com teto, e so anda alinhado.
YAW_GAIN = 0.8
YAW_RATE_CAP = 0.30
YAW_ALIGNED_RAD = 0.20
#: Trechos mais curtos que isto nao justificam virar (o marcador lateral fica
#: a ~2 m do circulo das caixas; a plataforma, a ~9 m).
TURN_MIN_LEG_M = 3.0
#: Filtro da velocidade do marcador em odom (diferenca finita entre deteccoes).
VELOCITY_ALPHA = 0.25
VELOCITY_CAP = 0.30
#: Descida final: a velocidade cai com a altura que falta ate `land_height`.
#: O escudo so deixa descer enquanto altura > frenagem(vz) + raio, e quando
#: veta troca o comando INTEIRO por zeros: a 0,3 m/s ele vetou a 0,42 m, o
#: veiculo parou de acompanhar o prato por 3,5 s e pousou na borda (run
#: 20260920T065348). Com esta rampa o pedido cabe na regra ate `land_height`.
#: Inclinacao do veiculo acima da qual a medida do pitch do prato nao conta.
VEHICLE_LEVEL_DEG = 2.5
FINAL_DESCENT_MIN = 0.08
#: Emboscada: o que a descida real demora alem da rampa ideal (aceleracao do
#: autopiloto; medido nos voos de 20/set: ~3,0 s reais para ~1,9 s de rampa).
#: Chegar cedo so custa espera parada; chegar tarde perde a passagem.
DESCENT_LAG_S = 1.0
#: Janela (s) para largar a descida: o laco e de 20 Hz, a camera de ~15 Hz.
AMBUSH_WINDOW_S = 0.5
#: Quanto o toque previsto pode distar do instante de prato nivelado (s).
LEVEL_MATCH_S = 0.3
#: Sem ver o prato por este tempo, a emboscada desiste e volta a procurar.
AMBUSH_BLIND_S = 25.0
#: Rangefinder tao acima do menor ja lido nesta descida quer dizer piso: o
#: prato nao esta embaixo.
PLATE_GONE_M = 0.25
FINAL_DESCENT_GAIN = 0.8


def clamp(value, limit):
    return max(-limit, min(limit, value))


def yaw_of(orientation):
    q = orientation
    return math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def bounce(offset, half):
    """Onde esta quem vai e volta entre -half e +half (onda triangular), dado
    o deslocamento que teria sem as pontas."""
    s = (offset+half) % (4*half)
    return s-half if s <= 2*half else 3*half-s


def descent_time(height, land_height, speed):
    """Segundos da rampa da descida final, de `height` ate `land_height`."""
    elapsed, step = 0.0, 0.02
    while height > land_height and elapsed < 60.0:
        height -= step*min(speed, FINAL_DESCENT_MIN+FINAL_DESCENT_GAIN*(height-land_height))
        elapsed += step
    return elapsed


def height_from_marker(side_px, focal_px, marker_size_m):
    """Distancia camera-marcador pelo tamanho aparente (pinhole): nao depende
    do que o rangefinder esta vendo embaixo do veiculo."""
    return focal_px*marker_size_m/max(side_px, 1e-6)


def rotate(q, v):
    """Vetor `v` do corpo para o mundo pelo quaternion `q` (x, y, z, w)."""
    x, y, z, w = q.x, q.y, q.z, q.w
    vx, vy, vz = v
    # v' = v + 2w(u x v) + 2 u x (u x v), com u = (x, y, z)
    cx, cy, cz = y*vz-z*vy, z*vx-x*vz, x*vy-y*vx
    ccx, ccy, ccz = y*cz-z*cy, z*cx-x*cz, x*cy-y*cx
    return vx+2*(w*cx+ccx), vy+2*(w*cy+ccy), vz+2*(w*cz+ccz)


def ground_offset(centre_px, image_size, focal_px, height_m):
    """Pixel do centro do marcador -> (a frente, a esquerda) em metros, corpo.

    A camera inferior aponta para baixo com o topo da imagem para a frente do
    corpo e a direita da imagem para a direita do corpo (`iris_imav.sdf.in`,
    pitch +90 graus): alvo acima do centro esta a frente, alvo a direita do
    centro esta a direita (y-esquerda negativo). Mesma convencao, provada com
    a cena sintetica, do `hotbox_seek_policy.ground_offset`.
    """
    u, v = centre_px
    width, height_px = image_size
    cx, cy = (width-1)/2.0, (height_px-1)/2.0
    return -(v-cy)*height_m/focal_px, -(u-cx)*height_m/focal_px


class PrecisionLandPolicy:
    """Everything about *when to do what*; nothing about how it gets there."""

    def __init__(self, settings, target='side_markers', strategy='follow'):
        if target not in TARGETS:
            raise ValueError('target desconhecido: '+str(target))
        if strategy not in STRATEGIES:
            raise ValueError('platform_strategy desconhecida: '+str(strategy))
        self.strategy = strategy
        self.ambush_point = None    # onde espera parado (odom)
        self.ambush_planned_for = None  # instante de nivel para o qual o ponto foi escolhido
        self.touch_at = None        # instante previsto do toque
        self.descend_from = None    # menor rangefinder lido na descida em curso
        self.settings = settings
        self.target_kind = target
        self.stage = 'waiting'
        self.entered = time.monotonic()
        self.enabled = False
        self.abort = None
        self.completed = []
        self.ap = None
        self.ap_at = self.odom_at = self.height_at = self.seen_at = -math.inf
        self.baton_at = -math.inf
        self.odom = None
        self.height = None
        self.origin = None          # pose de decolagem (x, y, yaw), do course_entry
        self.target = None          # (x, y, id) em odom do marcador escolhido
        self.marker = None          # ultima deteccao do alvo
        self.marker_stamp = -math.inf
        self.image_size = None
        self.focal = None
        self.streak = 0
        self.lost_since = None
        self.locked = None          # posicao do marcador travada em odom
        self.locked_at = None       # instante (relogio do no) em que foi travada
        self.locked_velocity = (0.0, 0.0)
        self.error_m = None
        self.route = []             # pontos em odom ate o alvo (faixa lateral, alvo)
        self.marker_odom = None     # ultima posicao medida do marcador em odom
        self.marker_velocity = (0.0, 0.0)
        self.raw_velocity = (0.0, 0.0)  # diferenca finita filtrada, so para o sentido
        self.marker_height = None   # altura camera-marcador, pelo tamanho na imagem
        self.nominal = None         # centro nominal do alvo em odom
        self.tilt = TiltPhase()     # fase do pitch do prato (so plataforma)
        self.turning = False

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

    def on_hotbox_seek(self, msg):
        """O bastao: o hotbox_seek terminou com o cone solto."""
        try:
            data = json.loads(msg.data)
        except ValueError:
            return
        if hotbox_handover_complete(data):
            self.baton_at = time.monotonic()

    def on_entry(self, msg):
        """Pose de decolagem em odom, travada pelo `course_entry`."""
        try:
            origin = json.loads(msg.data).get('origin')
        except ValueError:
            return
        if origin and len(origin) == 3 and all(math.isfinite(float(v)) for v in origin):
            self.origin = tuple(float(v) for v in origin)

    def on_aruco(self, msg):
        try:
            data = json.loads(msg.data)
            stamp = float(data['stamp'])
            self.image_size = tuple(data['image_size'])
            self.focal = float(data['focal_px'])
            markers = list(data['markers'])
        except (ValueError, KeyError, TypeError):
            return
        wanted = None if self.target is None else self.target[2]
        ids = self.marker_ids() if wanted is None else (wanted,)
        found = [m for m in markers if m.get('id') in ids]
        if not found:
            self.streak = 0
            return
        self.marker = max(found, key=lambda m: m.get('side_px', 0.0))
        previous_stamp = self.marker_stamp
        self.marker_stamp = stamp
        self.seen_at = time.monotonic()
        self.streak += 1
        self.track(stamp-previous_stamp)

    def track(self, dt):
        """Posicao e velocidade do marcador em odom, a partir desta deteccao."""
        if self.odom is None or self.focal is None:
            return
        self.marker_height = height_from_marker(
            float(self.marker.get('side_px', 0.0)), self.focal, self.settings['marker_size_m'])
        q = self.odom.pose.pose.orientation
        level = 1.0-2.0*(q.x*q.x+q.y*q.y) >= math.cos(math.radians(VEHICLE_LEVEL_DEG))
        # A camera mede o pitch do prato EM RELACAO a ela: manobrando, o veiculo
        # inclina varios graus e isso viraria pitch do prato. So conta nivelado.
        if self.target_kind == 'platform' and level:
            self.tilt.add(self.marker_stamp, tilt_sines(
                self.marker.get('corners_px'), self.marker_height,
                self.settings['marker_size_m']))
        ahead, left = ground_offset(self.marker['centre_px'], self.image_size, self.focal,
                                    self.marker_height)
        p = self.odom.pose.pose.position
        # O raio ate o marcador sai do CORPO inclinado: quando o veiculo rola ou
        # arfa para se mexer, a camera inclina junto e o marcador "anda" na
        # imagem sem ter saido do lugar (run 20260920T062505: 0.25 m/s medidos
        # num prato a 0.10). O quaternion da odometria leva o raio ao mundo.
        east, north, _ = rotate(self.odom.pose.pose.orientation,
                                (ahead, left, -self.marker_height))
        position = (p.x+east, p.y+north)
        if self.marker_odom is not None and 0.0 < dt < 0.5:
            raw = [clamp((position[i]-self.marker_odom[i])/dt, VELOCITY_CAP) for i in (0, 1)]
            self.raw_velocity = tuple(
                (1-VELOCITY_ALPHA)*self.raw_velocity[i]+VELOCITY_ALPHA*raw[i] for i in (0, 1))
        elif dt >= 0.5:
            self.raw_velocity = (0.0, 0.0)          # deteccao antiga: nao extrapola
        self.marker_velocity = self.constrained_velocity()
        self.marker_odom = position

    def stroke_axis(self):
        """Direcao do curso da plataforma em odom: a lateral da decolagem."""
        _, _, yaw0 = self.origin
        return -math.sin(yaw0), math.cos(yaw0)

    def constrained_velocity(self):
        """A velocidade que o rulebook permite ao alvo, nao a medida crua.

        Marcador fixo nao anda. A plataforma so translada no eixo do curso, a
        `platform_speed_mps` constante (0,1 m/s): da medida filtrada aproveita-se
        o SENTIDO. A diferenca finita crua trazia 0,08 m/s em x num prato que nao
        anda em x, e a descida cega levou o veiculo 0,3 m para a borda (run
        20260920T062505).
        """
        if self.target_kind != 'platform' or self.origin is None:
            return (0.0, 0.0)
        ax, ay = self.stroke_axis()
        along = self.raw_velocity[0]*ax+self.raw_velocity[1]*ay
        speed = self.settings['platform_speed_mps']
        if abs(along) < 0.4*speed:
            return (0.0, 0.0)
        sign = math.copysign(1.0, along)
        return (sign*speed*ax, sign*speed*ay)

    def marker_ids(self):
        if self.target_kind == 'platform':
            return (int(self.settings['platform_marker_id']),)
        return (int(self.settings['left_marker_id']), int(self.settings['right_marker_id']))

    def fresh_marker(self):
        return (self.marker is not None
                and -0.05 <= self.now()-self.marker_stamp < self.settings['max_age'])

    def height_fresh(self):
        return self.height is not None and time.monotonic()-self.height_at < .5

    def baton(self):
        return time.monotonic()-self.baton_at < self.settings['baton_timeout']

    # ---- geometria --------------------------------------------------------

    def from_takeoff(self, ahead, left):
        """Ponto em odom a partir da pose de decolagem e do rumo dela."""
        x0, y0, yaw = self.origin
        cos, sin = math.cos(yaw), math.sin(yaw)
        return x0+ahead*cos-left*sin, y0+ahead*sin+left*cos

    def markers_in_odom(self):
        """Os alvos possiveis em odom, a partir da pose de decolagem."""
        if self.target_kind == 'platform':
            x, y = self.from_takeoff(self.settings['platform_ahead_m'],
                                     -self.settings['platform_right_m'])
            return [(x, y, int(self.settings['platform_marker_id']))]
        ahead = self.settings['markers_ahead_m']
        out = []
        for left, marker_id in ((self.settings['left_marker_left_m'], self.settings['left_marker_id']),
                                (-self.settings['right_marker_right_m'], self.settings['right_marker_id'])):
            out.append(self.from_takeoff(ahead, left)+(int(marker_id),))
        return out

    def plan_route(self):
        """Primeiro a faixa lateral do alvo (na altura em x onde o veiculo
        esta, ja depois da janela 2, caminho livre), depois ao longo dela."""
        p = self.odom.pose.pose.position
        _, _, yaw0 = self.origin
        # componente lateral (no rumo da decolagem) que falta ate a faixa do alvo
        ex, ey = self.target[0]-p.x, self.target[1]-p.y
        lateral = -ex*math.sin(yaw0)+ey*math.cos(yaw0)
        lane = (p.x-lateral*math.sin(yaw0), p.y+lateral*math.cos(yaw0))
        self.route = [lane, (self.target[0], self.target[1])]

    def transit_height(self):
        return (self.settings['platform_transit_height'] if self.target_kind == 'platform'
                else self.settings['transit_height'])

    def course_remaining(self):
        """Quanto de curso o prato ainda tem na direcao em que vai (m); None
        se nao se mexe. O curso e lateral no rumo da decolagem."""
        if self.target_kind != 'platform' or self.marker_odom is None:
            return None
        axis = self.stroke_axis()
        speed = self.marker_velocity[0]*axis[0]+self.marker_velocity[1]*axis[1]
        if abs(speed) < 0.03:
            return None
        offset = ((self.marker_odom[0]-self.nominal[0])*axis[0]
                  + (self.marker_odom[1]-self.nominal[1])*axis[1])
        return self.settings['platform_stroke_m']/2.0-offset*math.copysign(1.0, speed)

    def body_error(self, point):
        """(a frente, a esquerda) de um ponto em odom, no corpo."""
        p = self.odom.pose.pose.position
        yaw = yaw_of(self.odom.pose.pose.orientation)
        ex, ey = point[0]-p.x, point[1]-p.y
        return ex*math.cos(yaw)+ey*math.sin(yaw), -ex*math.sin(yaw)+ey*math.cos(yaw)

    def vertical(self, target, cap):
        if not self.height_fresh():
            return 0.0
        return clamp(VERTICAL_GAIN*(target-self.height), cap)

    # ---- estado -----------------------------------------------------------

    def advance(self, stage):
        if self.stage not in self.completed and self.stage != 'waiting':
            self.completed.append(self.stage)
        self.stage = stage
        self.entered = time.monotonic()
        self.lost_since = None

    def give_up(self, reason):
        self.abort = reason
        return (0.0, 0.0, 0.0, 0.0), reason

    # ---- laco -------------------------------------------------------------

    def step(self):
        if not self.enabled or not self.flight_ready():
            return None, 'HOLD'
        return self.behave()

    def behave(self):
        if self.abort is not None:
            return (0.0, 0.0, 0.0, 0.0), self.abort
        if self.stage == 'done':
            # Ate quem voa mandar LAND: acompanha o prato (zero num alvo parado).
            ffx, ffy = self.feed_forward(self.locked_velocity)
            return (ffx, ffy, 0.0, 0.0), 'SOBRE_O_MARCADOR'
        if self.stage == 'waiting':
            if not self.baton():
                return None, 'AGUARDANDO_CONE'
            if self.origin is None:
                return (0.0, 0.0, 0.0, 0.0), 'SEM_POSE_DE_DECOLAGEM'
            p = self.odom.pose.pose.position
            self.target = min(self.markers_in_odom(),
                              key=lambda m: math.hypot(m[0]-p.x, m[1]-p.y))
            self.nominal = (self.target[0], self.target[1])
            self.plan_route()
            self.streak = 0
            self.advance('transit')
        if time.monotonic()-self.entered > self.settings['stage_timeout']:
            return self.give_up(f'ESTOURO_{self.stage.upper()}')
        return getattr(self, self.stage)()

    def go_to(self, point, note):
        """P de posicao ate `point`, de FRENTE quando o trecho e longo: vira
        para o destino e so entao avanca (o escudo enxerga para onde a ZED olha)."""
        ahead, left = self.body_error(point)
        distance = math.hypot(ahead, left)
        cap = self.settings['transit_speed']
        vz = self.vertical(self.transit_height(), self.settings['descent_speed'])
        if distance > TURN_MIN_LEG_M or (self.turning and distance > self.settings['arrive_tolerance']):
            self.turning = True
            bearing = math.atan2(left, ahead)
            yaw_rate = clamp(YAW_GAIN*bearing, YAW_RATE_CAP)
            if abs(bearing) > YAW_ALIGNED_RAD:
                return (0.0, 0.0, vz, yaw_rate), 'VIRANDO_PARA_O_DESTINO'
            return (clamp(POSITION_GAIN*ahead, cap), clamp(POSITION_GAIN*left, cap), vz, yaw_rate), note
        return (clamp(POSITION_GAIN*ahead, cap), clamp(POSITION_GAIN*left, cap), vz, 0.0), note

    def transit(self):
        if self.streak >= STREAK_REQUIRED and self.fresh_marker() and len(self.route) <= 1:
            self.advance('centre')
            return (0.0, 0.0, 0.0, 0.0), 'MARCADOR_ADQUIRIDO'
        point = self.route[0]
        if math.hypot(*self.body_error(point)) <= self.settings['arrive_tolerance']:
            self.route.pop(0)
            self.turning = False
            if not self.route:
                self.advance('acquire')
                return (0.0, 0.0, 0.0, 0.0), 'NO_PONTO_ESPERADO'
            return (0.0, 0.0, 0.0, 0.0), 'NA_FAIXA_DO_ALVO'
        return self.go_to(point, 'INDO_PARA_O_MARCADOR' if len(self.route) == 1 else 'INDO_PARA_A_FAIXA')

    def acquire(self):
        vz = self.vertical(self.transit_height(), self.settings['descent_speed'])
        if self.streak >= STREAK_REQUIRED and self.fresh_marker():
            self.advance('centre')
            return (0.0, 0.0, vz, 0.0), 'MARCADOR_ADQUIRIDO'
        ahead, left = self.body_error(self.nominal)
        cap = self.settings['transit_speed']
        return (clamp(POSITION_GAIN*ahead, cap), clamp(POSITION_GAIN*left, cap), vz, 0.0), 'PROCURANDO_MARCADOR'

    def feed_forward(self, velocity):
        """Velocidade do marcador (odom) nos eixos do corpo."""
        yaw = yaw_of(self.odom.pose.pose.orientation)
        vx, vy = velocity
        return vx*math.cos(yaw)+vy*math.sin(yaw), -vx*math.sin(yaw)+vy*math.cos(yaw)

    def ambushing(self):
        return self.target_kind == 'platform' and self.strategy == 'ambush'

    def along(self, point):
        """Coordenada de `point` no eixo do curso, a partir do centro nominal."""
        ax, ay = self.stroke_axis()
        return (point[0]-self.nominal[0])*ax+(point[1]-self.nominal[1])*ay

    def descent_needs(self):
        """Segundos entre largar a descida e o toque. O rangefinder vale quando
        le o prato (menor que a altura pela camera); senao a da camera, que
        erra para mais — e para mais e o lado seguro."""
        height = self.marker_height
        if self.height_fresh() and self.height < height:
            height = self.height
        return (descent_time(height, self.settings['land_height'], self.settings['descent_speed'])
                + DESCENT_LAG_S+self.settings['touchdown_lead_s'])

    def plan_ambush(self):
        """Prato que arfa: o toque precisa de prato EMBAIXO e NIVELADO no mesmo
        instante. No meio do curso isso pode nunca coincidir (com 8 s de pitch e
        10 s entre passagens, o prato cruza o meio sempre a +-10,6 graus). Entao
        o ponto de espera e onde o prato ESTARA num instante de nivel: o
        primeiro que de tempo de chegar la e descer, longe das pontas."""
        half = self.settings['platform_stroke_m']/2.0
        ax, ay = self.stroke_axis()
        speed = self.marker_velocity[0]*ax+self.marker_velocity[1]*ay
        if abs(speed) < 1e-6 or self.marker_odom is None:
            return False
        now, here = self.now(), self.along(self.marker_odom)
        lead_in = self.descent_needs()+AMBUSH_WINDOW_S
        level = self.tilt.next_level(now+lead_in+3.0)
        for _ in range(8):
            if level is None:
                return False
            free = here+speed*(level-now)                 # sem as pontas
            before = here+speed*(level-lead_in-now)
            same_leg = math.floor((free+half)/(2*half)) == math.floor((before+half)/(2*half))
            where = bounce(free, half)
            if same_leg and abs(where) <= half-0.2:
                self.ambush_point = (self.nominal[0]+where*ax, self.nominal[1]+where*ay)
                self.ambush_planned_for = level
                return True
            level = self.tilt.next_level(level+0.5)
        return False

    def ambush(self):
        """Espera PARADO, na altura em que a camera ainda enquadra o marcador, e
        larga a descida quando o tempo ate o centro do prato passar por baixo e o
        tempo de descer. Nao persegue nada."""
        ax, ay = self.stroke_axis()
        fresh = self.fresh_marker() and self.marker_odom is not None and self.marker_height
        if self.ambush_point is None:
            self.ambush_point = self.nominal
        if fresh:
            self.lost_since = None
            # O prato nao anda de lado: a coordenada transversal do ponto de
            # espera e a medida, nao a da odometria desde a decolagem.
            off = (self.marker_odom[0]-self.ambush_point[0], self.marker_odom[1]-self.ambush_point[1])
            slip = off[0]*ax+off[1]*ay
            self.ambush_point = (self.ambush_point[0]+0.2*(off[0]-slip*ax),
                                 self.ambush_point[1]+0.2*(off[1]-slip*ay))
        else:
            self.lost_since = self.lost_since or time.monotonic()
            if time.monotonic()-self.lost_since >= AMBUSH_BLIND_S:
                self.streak, self.ambush_point = 0, None
                self.advance('acquire')
                return (0.0, 0.0, 0.0, 0.0), 'MARCADOR_PERDIDO'
        ahead, left = self.body_error(self.ambush_point)
        self.error_m = (ahead, left)
        gain, cap = self.settings['centre_gain'], self.settings['max_centre_speed']
        vx, vy = clamp(gain*ahead, cap), clamp(gain*left, cap)
        vz = (clamp(VERTICAL_GAIN*(self.settings['ambush_height']-self.marker_height),
                    self.settings['descent_speed']) if fresh else 0.0)
        hold = (vx, vy, vz, 0.0)
        tilting = self.plate_tilting()
        if tilting is None or (tilting and self.tilt.half_period() is None):
            return hold, 'MEDINDO_PITCH_DO_PRATO'
        if tilting and (self.ambush_planned_for is None
                        or self.now() > self.ambush_planned_for-self.descent_needs()+AMBUSH_WINDOW_S):
            if fresh and not self.plan_ambush():
                return hold, 'ESCOLHENDO_PONTO_DE_ESPERA'
            return hold, 'INDO_PARA_O_PONTO_DE_ESPERA'
        settled = (math.hypot(ahead, left) <= self.settings['tolerance']
                   and fresh and abs(self.marker_height-self.settings['ambush_height']) <= 0.15)
        if not settled:
            return hold, 'ESPERANDO_O_PRATO'
        speed = self.marker_velocity[0]*ax+self.marker_velocity[1]*ay
        gap = self.along(self.ambush_point)-self.along(self.marker_odom)
        if abs(speed) < 1e-6 or gap*speed <= 0:
            return hold, 'ESPERANDO_O_PRATO'                   # parado, ou indo embora
        # A posicao do marcador e a do instante da IMAGEM: ate ser usada o prato
        # ja andou. Sem descontar, o toque saiu 0,5 s atrasado, com o prato 7 cm
        # adiante (run 20260920T083202).
        arrives_in, needs = gap/speed-(self.now()-self.marker_stamp), self.descent_needs()
        if not needs-AMBUSH_WINDOW_S <= arrives_in <= needs:
            return hold, 'ESPERANDO_O_PRATO'
        touch = self.now()+arrives_in
        if tilting:
            level = self.tilt.next_level(touch-LEVEL_MATCH_S)
            if level is None or level > touch+LEVEL_MATCH_S:
                return hold, 'PASSAGEM_SEM_PRATO_NIVELADO'
            touch = level
        self.touch_at, self.locked, self.locked_velocity = touch, self.ambush_point, (0.0, 0.0)
        self.locked_at, self.descend_from = self.now(), self.height if self.height_fresh() else None
        self.advance('descend')
        return (vx, vy, 0.0, 0.0), 'DESCIDA_LARGADA'

    def ambush_descend(self):
        ahead, left = self.body_error(self.locked)
        self.error_m = (ahead, left)
        cap = self.settings['max_centre_speed']
        vx, vy = clamp(POSITION_GAIN*ahead, cap), clamp(POSITION_GAIN*left, cap)
        if not self.height_fresh():
            return (vx, vy, 0.0, 0.0), 'SEM_RANGEFINDER'
        remaining = self.touch_at-self.settings['touchdown_lead_s']-self.now()
        self.descend_from = min(self.height, self.descend_from or math.inf)
        gone = self.height > self.descend_from+PLATE_GONE_M
        low = self.height <= self.settings['land_height']
        if gone or remaining < -AMBUSH_WINDOW_S or (remaining <= 0.0 and not low
                                                   and self.height > self.settings['land_height']+0.04):
            # O rangefinder ve o piso (o prato nao veio) ou a hora passou sem o
            # veiculo estar embaixo: nao se corta motor no escuro. Sobe e espera
            # a proxima passagem.
            self.ambush_planned_for = None
            self.advance('centre')
            return (vx, vy, 0.0, 0.0), 'PASSAGEM_PERDIDA'
        if remaining <= 0.0:
            self.advance('done')
            return (vx, vy, 0.0, 0.0), 'NA_ALTURA_DE_POUSO'
        if low:
            return (vx, vy, 0.0, 0.0), 'AGUARDANDO_O_PRATO_EMBAIXO'
        vz = min(self.settings['descent_speed'], FINAL_DESCENT_MIN
                 + FINAL_DESCENT_GAIN*(self.height-self.settings['land_height']))
        return (vx, vy, -vz, 0.0), 'DESCENDO_PARADO'

    def centre(self):
        if self.ambushing():
            return self.ambush()
        if not self.fresh_marker():
            self.lost_since = self.lost_since or time.monotonic()
            if time.monotonic()-self.lost_since >= self.settings['lost_timeout']:
                self.streak = 0
                self.advance('acquire')
                return (0.0, 0.0, 0.0, 0.0), 'MARCADOR_PERDIDO'
            return (0.0, 0.0, 0.0, 0.0), 'AGUARDANDO_DETECCAO'
        self.lost_since = None
        if self.marker_height is None:
            return (0.0, 0.0, 0.0, 0.0), 'SEM_ALTURA_DO_MARCADOR'
        height = self.marker_height
        ahead, left = self.body_error(self.marker_odom)      # ja compensado de atitude
        self.error_m = (ahead, left)
        error = math.hypot(ahead, left)
        gain, cap = self.settings['centre_gain'], self.settings['max_centre_speed']
        ffx, ffy = self.feed_forward(self.marker_velocity)
        vx, vy = clamp(gain*ahead+ffx, cap), clamp(gain*left+ffy, cap)
        inside = error <= max(self.settings['tolerance'], self.settings['cone']*height)
        if height <= self.settings['commit_height'] and error <= self.settings['tolerance']:
            if self.target_kind == 'platform' and (
                    self.plate_tilting() is None
                    or (self.plate_tilting() and self.tilt.half_period() is None)):
                # Ainda nao da para dizer se o prato arfa, ou arfa e a fase nao
                # foi medida: a descida cega so comeca sabendo a hora do toque.
                return (vx, vy, 0.0, 0.0), 'MEDINDO_PITCH_DO_PRATO'
            remaining = self.course_remaining()
            if remaining is not None and remaining < self.settings['commit_margin_m']:
                # Perto da ponta o prato inverte durante a descida cega: espera
                # na altura, acompanhando, ate ele voltar para o meio do curso.
                return (vx, vy, 0.0, 0.0), 'AGUARDANDO_MEIO_DO_CURSO'
            self.locked = self.marker_odom
            self.locked_velocity = self.marker_velocity
            self.locked_at = self.now()
            self.advance('descend')
            return (vx, vy, 0.0, 0.0), 'POSICAO_TRAVADA'
        floor = height <= self.settings['commit_height']
        vz = -self.settings['descent_speed'] if inside and not floor else 0.0
        return (vx, vy, vz, 0.0), 'DESCENDO_CENTRADO' if vz else 'CENTRALIZANDO'

    def plate_tilting(self):
        return self.tilt.tilting(self.settings['tilt_observe_s'], self.settings['tilt_span_deg'])

    def level_in(self):
        """Segundos ate a hora de largar para tocar o prato nivelado; None se
        ele nao arfa. `touchdown_lead_s` e o tempo do corte mais o da queda; a
        janela de 0,1 s e para o laco de 20 Hz nao pular a hora."""
        if self.target_kind != 'platform' or not self.plate_tilting():
            return None
        lead = self.settings['touchdown_lead_s']
        level = self.tilt.next_level(self.now()+lead-0.1)
        return None if level is None else level-lead-self.now()

    def predict(self, elapsed):
        """(posicao, velocidade) do alvo travado, `elapsed` s depois da trava.
        O prato inverte nas pontas do curso: a previsao inverte junto, em vez de
        seguir reto para fora do trilho."""
        vx, vy = self.locked_velocity
        target = (self.locked[0]+vx*elapsed, self.locked[1]+vy*elapsed)
        if self.target_kind != 'platform' or self.nominal is None:
            return target, (vx, vy)
        ax, ay = self.stroke_axis()
        half = self.settings['platform_stroke_m']/2.0
        along = (target[0]-self.nominal[0])*ax+(target[1]-self.nominal[1])*ay
        if abs(along) <= half:
            return target, (vx, vy)
        shift = bounce(along, half)-along
        return (target[0]+shift*ax, target[1]+shift*ay), (-vx, -vy)

    def descend(self):
        if self.ambushing():
            return self.ambush_descend()
        # Enquanto o marcador ainda aparece, a trava e refeita; depois vale a
        # previsao: onde estava + velocidade x tempo decorrido, adiantada de
        # `lead_time_s` para o toque cair sobre o centro e nao atras dele.
        if self.fresh_marker() and self.marker_odom is not None:
            self.locked, self.locked_velocity, self.locked_at = (
                self.marker_odom, self.marker_velocity, self.now())
        elapsed = self.now()-self.locked_at+self.settings['lead_time_s']
        target, velocity = self.predict(elapsed)
        ahead, left = self.body_error(target)
        self.error_m = (ahead, left)
        cap = self.settings['max_centre_speed']
        ffx, ffy = self.feed_forward(velocity)
        vx, vy = clamp(POSITION_GAIN*ahead+ffx, cap), clamp(POSITION_GAIN*left+ffy, cap)
        if not self.height_fresh():
            return (vx, vy, 0.0, 0.0), 'SEM_RANGEFINDER'
        if self.height <= self.settings['land_height']:
            wait = self.level_in()
            if wait is not None and wait > 0.0:
                # Prato que arfa: o toque (queda com motor cortado) tem de cair
                # no instante em que ele passa pelo nivel. Espera acompanhando.
                return (vx, vy, 0.0, 0.0), 'AGUARDANDO_PRATO_NIVELADO'
            self.advance('done')
            return (vx, vy, 0.0, 0.0), 'NA_ALTURA_DE_POUSO'
        vz = min(self.settings['descent_speed'], FINAL_DESCENT_MIN
                 + FINAL_DESCENT_GAIN*(self.height-self.settings['land_height']))
        return (vx, vy, -vz, 0.0), 'DESCENDO_TRAVADO'


def _stamp_seconds(stamp):
    return stamp.sec + stamp.nanosec / 1e9
