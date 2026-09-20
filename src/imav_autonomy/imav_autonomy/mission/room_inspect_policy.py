"""Politica pura da Missao 2: inspecionar a sala escura e contar os bonecos.
Sem rclpy, sem I/O.

Rulebook V5 4.4.3: sala de 2,5 m com duas janelas na parede da frente (azul,
a maior, e vermelha); entrar, contar os "bebes" automaticamente, mostrar o
numero numa tela e sair. Contar A MAIS zera a pontuacao da contagem; contar a
menos so perde proporcional — por isso tudo aqui erra para o lado de juntar.

Estagios (propoe, nunca comanda; a altura e por odometria porque dentro da sala
o rangefinder ve ora o piso, ora uma cama):

* `waiting`  - habilitado e em voo. A origem e a pose de decolagem do
  `course_entry` quando ele existe; num voo so da Missao 2, a pose de agora.
* `approach` - vai, de FRENTE quando o trecho e longo (o escudo enxerga para
  onde a ZED olha), ate `standoff_m` antes do vao azul, na altura do vao, e
  alinha a guinada com a da decolagem. Isto e odometria: serve para CHEGAR. So
  por ela o veiculo chegou 0,32 m ao lado do vao e raspou na parede (run
  20260920T102924).
* `enter`    - **cala** e PEDE a travessia (`handover.room_crossing_requested`):
  quem atravessa o vao azul e o `window_traverse`, exatamente como nas janelas
  do percurso (decisao da equipe, 20/set/2026) — ele se rearma e a percepcao
  libera o tracker de janela por este pedido, como fazem pelo bastao dos tubos
  para a janela 2. Os LEDs acendem aqui. Quando `crossings` do
  `window_traverse` aumenta e ele volta a `done`, este comportamento reassume,
  ja dentro, e trava o referencial da sala (`gate`): a LINHA e o RUMO sao os da
  travessia que acabou de acontecer; so a posicao da parede ao longo dela vem
  da odometria, onde 10 cm nao fazem diferenca numa sala de 2,5 m.
* `survey`   - dentro, sobe a `survey_height` e visita quatro pontos em volta do
  centro da sala, parando `dwell_s` em cada: a camera inferior de 90 graus nao
  enquadra a sala inteira de um ponto so. Cada deteccao vira um ponto em odom;
  pontos a menos de `merge_m` sao o mesmo boneco, e um boneco so conta depois de
  `confirm_frames` deteccoes.
* `survey`   - so com `inspect` ligado (a contagem ficou para depois: primeiro
  entrar e sair). Desligado, passa direto.
* `turn`     - gira 180 graus NO LUGAR onde o `window_traverse` o deixou. La
  dentro a ZED so ve preto e o VIO nao tem o que rastrear: quanto menos se anda
  por odometria no escuro, melhor. De frente para a parede, o hall iluminado
  aparece pelo vao — e volta a haver textura para o VIO.
* `realign`  - alinha de lado pelo RETANGULO CLARO do vao na camera frontal
  (`perception/bright_opening`): por dentro nao ha moldura nem profundidade, ha
  a janela acesa numa parede preta. Nao depende de odometria. Sem ver o vao por
  `realign_timeout_s`, segue pela linha da entrada (na primeira saida so por
  odometria, 47 s la dentro custaram 10 cm e sobrou 1 cm de folga — run
  20260920T112547).
* `exit`     - atravessa de volta, na altura em que entrou, corrigindo de lado
  pela janela enquanto ela couber no quadro. Apaga os LEDs.
* `done`     - **cala** e publica o numero final.
"""
import math
import time

from .precision_land_policy import ground_offset, rotate
from ..perception.bright_opening import lateral_offset

STAGES = ('waiting', 'approach', 'enter', 'survey', 'turn', 'realign', 'exit', 'done')

POSITION_GAIN = 0.8
VERTICAL_GAIN = 0.8
VERTICAL_CAP = 0.30
YAW_GAIN = 0.8
YAW_RATE_CAP = 0.30
YAW_ALIGNED_RAD = 0.20
#: Trechos mais curtos que isto nao justificam virar para o destino.
TURN_MIN_LEG_M = 3.0
#: Inclinacao do veiculo acima da qual a deteccao nao conta: a projecao no piso
#: supoe a camera olhando para baixo.
LEVEL_DEG = 6.0
#: O vao azul e 0.60 x 0.50 (1.2 : 1); visto de dentro, a ate 2.5 m (a sala).
BRIGHT_ASPECT = (0.9, 1.6)
BRIGHT_RANGE_M = (0.45, 2.6)


def clamp(value, limit):
    return max(-limit, min(limit, value))


def yaw_of(orientation):
    q = orientation
    return math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


class BabyTracks:
    """Bonecos ja vistos, em odom. Juntar e a regra; separar, a excecao."""

    def __init__(self, merge_m, confirm_frames):
        self.merge_m, self.confirm = merge_m, int(confirm_frames)
        self.tracks = []            # [x, y, vezes]

    def add(self, point):
        near = min(self.tracks, key=lambda t: math.hypot(t[0]-point[0], t[1]-point[1]),
                   default=None)
        if near is not None and math.hypot(near[0]-point[0], near[1]-point[1]) <= self.merge_m:
            near[2] += 1
            weight = 1.0/near[2]
            near[0] += weight*(point[0]-near[0])
            near[1] += weight*(point[1]-near[1])
        else:
            self.tracks.append([point[0], point[1], 1])

    def confirmed(self):
        return [t for t in self.tracks if t[2] >= self.confirm]

    def count(self):
        return len(self.confirmed())


class RoomInspectPolicy:
    """Everything about *when to do what*; nothing about how it gets there."""

    def __init__(self, settings):
        self.settings = settings
        self.stage = 'waiting'
        self.entered = time.monotonic()
        self.enabled = False
        self.abort = None
        self.completed = []
        self.ap = None
        self.ap_at = self.odom_at = self.height_at = -math.inf
        self.odom = None
        self.height = None
        self.entry_origin = None    # pose de decolagem do course_entry, se houver
        self.origin = None          # (x, y, yaw) em odom
        self.floor_z = None         # z do piso em odom
        self.light = False          # o que este comportamento PEDE ao LED
        self.tracks = BabyTracks(settings['merge_m'], settings['confirm_frames'])
        self.viewpoints = []
        self.dwell_since = None
        self.turning = False
        self.error_m = None
        self.frames = 0             # quadros de deteccao aproveitados
        self.gate = None            # (x, y, rumo) em odom: meio do vao NA PAREDE, olhando para dentro
        self.traverse = {}          # ultimo status do window_traverse
        self.traverse_at = -math.inf
        self.crossings_before = None  # `crossings` dele quando a travessia foi pedida
        self.cross_altitude = None  # altura (sobre o piso) em que o window_traverse cruzou
        self.hold_point = None      # onde o window_traverse o deixou, la dentro
        self.bright = None          # ultima vista do vao por dentro (lateral_m, distancia_m)
        self.bright_at = -math.inf
        self.stable_since = None
        self.exit_from = None       # de onde a saida comecou, e quanto falta andar
        self.exit_length = None
        self.deep_enough = False    # ja se afastou da parede o bastante para enquadrar o vao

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
                and self.odom is not None and time.monotonic()-self.odom_at < .5)

    def enable(self, request, response):
        if request.data and not self.flight_ready():
            response.success, response.message = (
                False, 'exige GUIDED em voo, saude e odometria recentes')
            return response
        self.enabled = request.data
        response.success, response.message = True, (
            'habilitado' if request.data else 'desabilitado')
        return response

    def height_fresh(self):
        return self.height is not None and time.monotonic()-self.height_at < .5

    def inside_survey(self):
        return self.stage == 'survey'

    def on_babies(self, data):
        """Deteccoes de um quadro -> pontos em odom. So conta em `survey`, com o
        LED pedido, quadro recente e veiculo nivelado."""
        if not self.inside_survey() or not self.light or self.odom is None:
            return
        if not -0.05 <= self.now()-float(data['stamp']) < self.settings['max_age']:
            return
        q = self.odom.pose.pose.orientation
        if 1.0-2.0*(q.x*q.x+q.y*q.y) < math.cos(math.radians(LEVEL_DEG)):
            return
        p = self.odom.pose.pose.position
        height = float(data['height_m'])
        self.frames += 1
        for baby in data['babies']:
            ahead, left = ground_offset(baby['centre_px'], data['image_size'],
                                        float(data['focal_px']), height)
            east, north, _ = rotate(q, (ahead, left, -height))
            self.tracks.add((p.x+east, p.y+north))

    # ---- geometria --------------------------------------------------------

    def from_takeoff(self, ahead, left):
        x0, y0, yaw = self.origin
        cos, sin = math.cos(yaw), math.sin(yaw)
        return x0+ahead*cos-left*sin, y0+ahead*sin+left*cos

    @staticmethod
    def from_gate(gate, ahead, left):
        x0, y0, yaw = gate[:3]
        cos, sin = math.cos(yaw), math.sin(yaw)
        return x0+ahead*cos-left*sin, y0+ahead*sin+left*cos

    def outside_point(self):
        """Por odometria, para chegar; o alinhamento refaz isto pelo vao."""
        s = self.settings
        return self.from_takeoff(s['window_ahead_m']-s['standoff_m'], s['window_left_m'])

    def inside_point(self):
        return self.from_gate(self.gate, self.settings['inside_m'], 0.0)

    def plan_survey(self):
        s = self.settings
        off = s['survey_offset_m']
        ahead = s['room_centre_ahead_m']-s['window_ahead_m']
        left = s['room_centre_left_m']-s['window_left_m']
        # em volta do centro, comecando e terminando do lado do vao
        return [self.from_gate(self.gate, ahead+da, left+dl)
                for da, dl in ((-off, off), (off, off), (off, -off), (-off, -off))]

    def body_error(self, point):
        p = self.odom.pose.pose.position
        yaw = yaw_of(self.odom.pose.pose.orientation)
        ex, ey = point[0]-p.x, point[1]-p.y
        return ex*math.cos(yaw)+ey*math.sin(yaw), -ex*math.sin(yaw)+ey*math.cos(yaw)

    def altitude(self):
        return self.odom.pose.pose.position.z-self.floor_z

    def crossing_height(self):
        """Altura do base_link para cruzar o vao. Na SAIDA e a mesma em que o
        `window_traverse` entrou — a que a percepcao centrou e o escudo deixou
        passar; sair 13 cm acima dela fez o escudo vetar o corredor ate o estouro
        (run 20260920T111709). Antes da entrada e so a altura de CHEGADA diante
        da parede; o `window_traverse` a corrige pelo que ve."""
        if self.cross_altitude is not None:
            return self.cross_altitude
        return self.settings['window_height']+self.settings['vertical_bias_m']

    def vertical(self, target):
        return clamp(VERTICAL_GAIN*(target-self.altitude()), VERTICAL_CAP)

    def yaw_rate_to(self, heading):
        return clamp(YAW_GAIN*wrap(heading-yaw_of(self.odom.pose.pose.orientation)), YAW_RATE_CAP)

    def yaw_error(self, heading):
        return abs(wrap(heading-yaw_of(self.odom.pose.pose.orientation)))

    # ---- estado -----------------------------------------------------------

    def advance(self, stage):
        if self.stage not in self.completed and self.stage != 'waiting':
            self.completed.append(self.stage)
        self.stage = stage
        self.entered = time.monotonic()
        self.dwell_since = None
        self.turning = False

    def give_up(self, reason):
        self.abort = reason
        self.light = False
        return (0.0, 0.0, 0.0, 0.0), reason

    def step(self):
        if not self.enabled or not self.flight_ready():
            return None, 'HOLD'
        return self.behave()

    def behave(self):
        if self.abort is not None:
            return (0.0, 0.0, 0.0, 0.0), self.abort
        if self.stage == 'done':
            return None, 'ENTREGUE'
        if self.stage == 'waiting':
            if not self.height_fresh():
                return (0.0, 0.0, 0.0, 0.0), 'SEM_RANGEFINDER'
            p = self.odom.pose.pose.position
            self.origin = self.entry_origin or (p.x, p.y, yaw_of(self.odom.pose.pose.orientation))
            self.floor_z = p.z-self.height
            self.advance('approach')
        if time.monotonic()-self.entered > self.settings['stage_timeout']:
            return self.give_up(f'ESTOURO_{self.stage.upper()}')
        return getattr(self, self.stage)()

    def go_to(self, point, height, speed, heading, note):
        """P de posicao ate `point` na altura `height`. Trecho longo: vira para o
        destino e so entao avanca; trecho curto: segura `heading`."""
        ahead, left = self.body_error(point)
        self.error_m = (ahead, left)
        distance = math.hypot(ahead, left)
        vz = self.vertical(height)
        if distance > TURN_MIN_LEG_M or (self.turning and distance > 1.0):
            self.turning = True
            bearing = math.atan2(left, ahead)
            yaw_rate = clamp(YAW_GAIN*bearing, YAW_RATE_CAP)
            if abs(bearing) > YAW_ALIGNED_RAD:
                return (0.0, 0.0, vz, yaw_rate), 'VIRANDO_PARA_O_DESTINO'
            return (clamp(POSITION_GAIN*ahead, speed), clamp(POSITION_GAIN*left, speed),
                    vz, yaw_rate), note
        self.turning = False
        return (clamp(POSITION_GAIN*ahead, speed), clamp(POSITION_GAIN*left, speed),
                vz, self.yaw_rate_to(heading)), note

    def arrived(self, point, height, heading=None):
        s = self.settings
        return (math.hypot(*self.body_error(point)) <= s['arrive_tolerance']
                and abs(height-self.altitude()) <= s['height_tolerance']
                and (heading is None or self.yaw_error(heading) <= s['yaw_tolerance']))

    def approach(self):
        s, heading = self.settings, self.origin[2]
        point = self.outside_point()
        if self.arrived(point, self.crossing_height(), heading):
            self.light = True
            self.advance('enter')
            return (0.0, 0.0, 0.0, 0.0), 'DIANTE_DA_PAREDE'
        return self.go_to(point, self.crossing_height(), s['transit_speed'], heading, 'INDO_PARA_A_SALA')

    def on_traverse(self, data):
        self.traverse, self.traverse_at = data, time.monotonic()

    def enter(self):
        """Calado: o veiculo e do `window_traverse` ate ele atravessar."""
        fresh = time.monotonic()-self.traverse_at < 1.0
        crossings = int(self.traverse.get('crossings', 0)) if fresh else None
        if self.crossings_before is None:
            if crossings is None:
                return (0.0, 0.0, 0.0, 0.0), 'SEM_WINDOW_TRAVERSE'
            self.crossings_before = crossings
        if fresh and self.traverse.get('abort'):
            return self.give_up('TRAVESSIA_ABORTOU')
        if (crossings is not None and crossings > self.crossings_before
                and self.traverse.get('stage') == 'done'):
            s = self.settings
            p = self.odom.pose.pose.position
            heading = yaw_of(self.odom.pose.pose.orientation)
            cos, sin = math.cos(heading), math.sin(heading)
            wall = self.from_takeoff(s['window_ahead_m'], s['window_left_m'])
            back = (p.x-wall[0])*cos+(p.y-wall[1])*sin       # quanto ja se entrou, pela odometria
            self.gate = (p.x-back*cos, p.y-back*sin, heading)
            self.cross_altitude = self.altitude()
            self.hold_point = (p.x, p.y)
            self.viewpoints = self.plan_survey() if s['inspect'] >= 0.5 else []
            self.advance('survey')
            return (0.0, 0.0, 0.0, 0.0), 'DENTRO_DA_SALA'
        return None, 'ATRAVESSANDO_COMO_JANELA'

    def survey(self):
        s, heading = self.settings, self.gate[2]
        if not self.viewpoints:
            self.advance('turn')
            return (0.0, 0.0, 0.0, 0.0), 'SALA_INSPECIONADA'
        point = self.viewpoints[0]
        velocity, _ = self.go_to(point, s['survey_height'], s['transit_speed'], heading, '')
        if self.arrived(point, s['survey_height']):
            self.dwell_since = self.dwell_since or time.monotonic()
            if time.monotonic()-self.dwell_since >= s['dwell_s']:
                self.viewpoints.pop(0)
                self.dwell_since = None
            return velocity, 'CONTANDO'
        self.dwell_since = None
        return velocity, 'INDO_AO_PONTO_DE_VISTA'

    def on_bright(self, data):
        """O vao visto de dentro: o maior retangulo claro inteiro no quadro."""
        s = self.settings
        if not -0.05 <= self.now()-float(data['stamp']) < s['bright_max_age'] or not data['openings']:
            return
        # So vale um retangulo com a PROPORCAO do vao e a uma distancia em que ele
        # pode estar: pedacos do hall vistos ao longe pelo vao sairam como "janela a
        # 4.7 m" e empurraram o veiculo de lado contra a borda (run 20260920T113415).
        for opening in data['openings']:
            lateral, distance = lateral_offset(opening, data['image_size'][0],
                                               float(data['focal_px']), s['opening_width_m'])
            aspect = opening['width_px']/max(1.0, opening['height_px'])
            if (BRIGHT_ASPECT[0] <= aspect <= BRIGHT_ASPECT[1]
                    and BRIGHT_RANGE_M[0] <= distance <= BRIGHT_RANGE_M[1]
                    and abs(lateral) <= s['opening_width_m']):
                self.bright = (lateral+s['camera_left_m'], distance)
                self.bright_at = time.monotonic()
                return

    def bright_fresh(self):
        return self.bright is not None and time.monotonic()-self.bright_at < self.settings['bright_max_age']

    def turn(self):
        s = self.settings
        if not self.deep_enough:
            # O window_traverse entrega a ~0.35 m da parede; dali, virado para
            # sair, a janela de 0.60 m nao cabe no quadro (run 20260920T113415).
            # Avanca, de frente, ate `inside_m` da parede; so entao gira.
            point = self.inside_point()
            if math.hypot(*self.body_error(point)) <= s['arrive_tolerance']:
                self.deep_enough, self.hold_point = True, point
            else:
                return self.go_to(point, self.crossing_height(), s['cross_speed'], self.gate[2],
                                  'AFASTANDO_DA_PAREDE')
        heading = wrap(self.gate[2]+math.pi)
        ahead, left = self.body_error(self.hold_point)
        self.error_m = (ahead, left)
        if self.yaw_error(heading) <= s['yaw_tolerance']:
            self.advance('realign')
            return (0.0, 0.0, 0.0, 0.0), 'DE_FRENTE_PARA_A_PAREDE'
        return (clamp(POSITION_GAIN*ahead, s['cross_speed']), clamp(POSITION_GAIN*left, s['cross_speed']),
                self.vertical(self.crossing_height()), self.yaw_rate_to(heading)), 'GIRANDO_PARA_SAIR'

    def start_exit(self, note):
        p = self.odom.pose.pose.position
        s = self.settings
        distance = self.bright[1] if self.bright_fresh() else s['inside_m']
        self.exit_from, self.exit_length = (p.x, p.y), distance+s['standoff_m']
        self.advance('exit')
        return (0.0, 0.0, 0.0, 0.0), note

    def realign(self):
        s = self.settings
        heading = wrap(self.gate[2]+math.pi)
        vz, wz = self.vertical(self.crossing_height()), self.yaw_rate_to(heading)
        if not self.bright_fresh():
            self.stable_since = None
            if time.monotonic()-self.entered > s['realign_timeout_s']:
                return self.start_exit('SEM_VER_O_VAO_SAI_PELA_LINHA_DA_ENTRADA')
            return (0.0, 0.0, vz, wz), 'PROCURANDO_O_VAO_CLARO'
        lateral = self.bright[0]
        self.error_m = (self.bright[1], lateral)
        velocity = (0.0, clamp(POSITION_GAIN*lateral, s['cross_speed']), vz, wz)
        if abs(lateral) > s['realign_tolerance_m'] or self.yaw_error(heading) > s['yaw_tolerance']:
            self.stable_since = None
            return velocity, 'ALINHANDO_COM_O_VAO_CLARO'
        self.stable_since = self.stable_since or time.monotonic()
        if time.monotonic()-self.stable_since < s['realign_settle_s']:
            return velocity, 'ASSENTANDO_DIANTE_DO_VAO'
        return self.start_exit('ALINHADO_PELA_JANELA')

    def exit(self):
        s = self.settings
        heading = wrap(self.gate[2]+math.pi)
        p = self.odom.pose.pose.position
        travelled = math.hypot(p.x-self.exit_from[0], p.y-self.exit_from[1])
        if travelled >= self.exit_length:
            self.light = False
            self.advance('done')
            return (0.0, 0.0, 0.0, 0.0), 'FORA_DA_SALA'
        # de lado: pela janela enquanto ela cabe no quadro; depois, nada (linha reta)
        lateral = clamp(POSITION_GAIN*self.bright[0], 0.5*s['cross_speed']) if self.bright_fresh() else 0.0
        return (s['cross_speed'], lateral, self.vertical(self.crossing_height()),
                self.yaw_rate_to(heading)), 'SAINDO_PELO_VAO'
