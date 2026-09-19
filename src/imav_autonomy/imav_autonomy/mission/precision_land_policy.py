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
"""
import json
import math
import time

from ..precision.handover import hotbox_handover_complete

STAGES = ('waiting', 'transit', 'acquire', 'centre', 'descend', 'done')

#: Amostras seguidas do marcador alvo para confiar na deteccao.
STREAK_REQUIRED = 3
POSITION_GAIN = 0.8
VERTICAL_GAIN = 0.6


def clamp(value, limit):
    return max(-limit, min(limit, value))


def yaw_of(orientation):
    q = orientation
    return math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))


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

    def __init__(self, settings):
        self.settings = settings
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
        self.error_m = None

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
        self.marker_stamp = stamp
        self.seen_at = time.monotonic()
        self.streak += 1

    def marker_ids(self):
        return (int(self.settings['left_marker_id']), int(self.settings['right_marker_id']))

    def fresh_marker(self):
        return (self.marker is not None
                and -0.05 <= self.now()-self.marker_stamp < self.settings['max_age'])

    def height_fresh(self):
        return self.height is not None and time.monotonic()-self.height_at < .5

    def baton(self):
        return time.monotonic()-self.baton_at < self.settings['baton_timeout']

    # ---- geometria --------------------------------------------------------

    def markers_in_odom(self):
        """Os dois marcadores em odom, a partir da pose de decolagem."""
        x0, y0, yaw = self.origin
        cos, sin = math.cos(yaw), math.sin(yaw)
        ahead = self.settings['markers_ahead_m']
        out = []
        for left, marker_id in ((self.settings['left_marker_left_m'], self.settings['left_marker_id']),
                                (-self.settings['right_marker_right_m'], self.settings['right_marker_id'])):
            out.append((x0+ahead*cos-left*sin, y0+ahead*sin+left*cos, int(marker_id)))
        return out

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
            return (0.0, 0.0, 0.0, 0.0), 'SOBRE_O_MARCADOR'
        if self.stage == 'waiting':
            if not self.baton():
                return None, 'AGUARDANDO_CONE'
            if self.origin is None:
                return (0.0, 0.0, 0.0, 0.0), 'SEM_POSE_DE_DECOLAGEM'
            p = self.odom.pose.pose.position
            self.target = min(self.markers_in_odom(),
                              key=lambda m: math.hypot(m[0]-p.x, m[1]-p.y))
            self.streak = 0
            self.advance('transit')
        if time.monotonic()-self.entered > self.settings['stage_timeout']:
            return self.give_up(f'ESTOURO_{self.stage.upper()}')
        return getattr(self, self.stage)()

    def transit(self):
        if self.streak >= STREAK_REQUIRED and self.fresh_marker():
            self.advance('centre')
            return (0.0, 0.0, 0.0, 0.0), 'MARCADOR_ADQUIRIDO'
        ahead, left = self.body_error(self.target)
        cap = self.settings['transit_speed']
        vz = self.vertical(self.settings['transit_height'], self.settings['descent_speed'])
        if math.hypot(ahead, left) <= self.settings['arrive_tolerance']:
            self.advance('acquire')
            return (0.0, 0.0, vz, 0.0), 'NO_PONTO_ESPERADO'
        return (clamp(POSITION_GAIN*ahead, cap), clamp(POSITION_GAIN*left, cap), vz, 0.0), 'INDO_PARA_O_MARCADOR'

    def acquire(self):
        vz = self.vertical(self.settings['transit_height'], self.settings['descent_speed'])
        if self.streak >= STREAK_REQUIRED and self.fresh_marker():
            self.advance('centre')
            return (0.0, 0.0, vz, 0.0), 'MARCADOR_ADQUIRIDO'
        ahead, left = self.body_error(self.target)
        cap = self.settings['transit_speed']
        return (clamp(POSITION_GAIN*ahead, cap), clamp(POSITION_GAIN*left, cap), vz, 0.0), 'PROCURANDO_MARCADOR'

    def centre(self):
        if not self.fresh_marker():
            self.lost_since = self.lost_since or time.monotonic()
            if time.monotonic()-self.lost_since >= self.settings['lost_timeout']:
                self.streak = 0
                self.advance('acquire')
                return (0.0, 0.0, 0.0, 0.0), 'MARCADOR_PERDIDO'
            return (0.0, 0.0, 0.0, 0.0), 'AGUARDANDO_DETECCAO'
        self.lost_since = None
        if not self.height_fresh():
            return (0.0, 0.0, 0.0, 0.0), 'SEM_RANGEFINDER'
        ahead, left = ground_offset(self.marker['centre_px'], self.image_size,
                                    self.focal, self.height)
        self.error_m = (ahead, left)
        error = math.hypot(ahead, left)
        gain, cap = self.settings['centre_gain'], self.settings['max_centre_speed']
        vx, vy = clamp(gain*ahead, cap), clamp(gain*left, cap)
        inside = error <= max(self.settings['tolerance'], self.settings['cone']*self.height)
        if self.height <= self.settings['commit_height'] and error <= self.settings['tolerance']:
            p = self.odom.pose.pose.position
            yaw = yaw_of(self.odom.pose.pose.orientation)
            self.locked = (p.x+ahead*math.cos(yaw)-left*math.sin(yaw),
                           p.y+ahead*math.sin(yaw)+left*math.cos(yaw))
            self.advance('descend')
            return (vx, vy, 0.0, 0.0), 'POSICAO_TRAVADA'
        floor = self.height <= self.settings['commit_height']
        vz = -self.settings['descent_speed'] if inside and not floor else 0.0
        return (vx, vy, vz, 0.0), 'DESCENDO_CENTRADO' if vz else 'CENTRALIZANDO'

    def descend(self):
        ahead, left = self.body_error(self.locked)
        self.error_m = (ahead, left)
        cap = self.settings['max_centre_speed']
        vx, vy = clamp(POSITION_GAIN*ahead, cap), clamp(POSITION_GAIN*left, cap)
        if not self.height_fresh():
            return (vx, vy, 0.0, 0.0), 'SEM_RANGEFINDER'
        if self.height <= self.settings['land_height']:
            self.advance('done')
            return (0.0, 0.0, 0.0, 0.0), 'NA_ALTURA_DE_POUSO'
        return (vx, vy, -self.settings['descent_speed'], 0.0), 'DESCENDO_TRAVADO'


def _stamp_seconds(stamp):
    return stamp.sec + stamp.nanosec / 1e9
