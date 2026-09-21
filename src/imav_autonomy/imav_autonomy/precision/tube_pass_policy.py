"""Politica pura da passagem pelo obstaculo de tubos. Sem rclpy nem msgs.

O obstaculo D do rulebook V4 (Fig. 13b): dois postes frontais a 1,0 m, uma
travessa horizontal a 0,461 m, uma diagonal a 45 graus que sai de um poste a
0,922 m e sobe ate o alto do outro, e um terceiro poste, central, 1,0 m atras
— tres postes num plano para a camera, dois planos em profundidade. Passa-se
**por cima da travessa**, deslocado para o lado `pass_side`, e ao lado do
poste de tras (ideia do operador). O lado e o do ALTO da diagonal: a deriva
lateral comeca com a cauda ainda sob ela, e para o lado do pe o teto desce
junto. A figura poe o alto a esquerda; a arena montada em 21/set/2026 veio
espelhada (alto a direita), e a trajetoria espelha com ela.

Quem mede o que:

- **A varredura mede o quadro.** Nela os postes sao ecos compactos; dois
  deles a ~1,0 m um do outro no mesmo alcance sao o plano frontal
  (`find_frame`) e um terceiro ~1,0 m atras confirma. Os postes das janelas
  estao a 1,5 m e nao casam. Desde o ADR 0020 a varredura vem da estereo e
  cobre so ~70 graus: a menos de ~0,9 m do plano os dois postes saem do
  campo de visao, e o bastao chega a ~0,5 m dele (run 20260914T020244:
  1,09 m "procurando" ate parar no poste de tras). Por isso o quadro visto
  de longe — ainda em `waiting`, por baixo das barras azuis — fica
  **lembrado em odom** e a aproximacao o usa quando os postes somem. A camera nao mede: a travessa e um
  tubo vermelho sobre um tapete vermelho, e no dataset
  `artifacts/datasets/travessa_tubos` (72 poses) o detector por cor a achou
  em 1 de 66 quadros (`bar_min_aspect`, `bar_min_span_px`,
  `bar_axis_vertical`: travessa, postes, diagonal e tapete viram um blob).
- **A altura vem do rulebook.** A travessa esta a 0,461 m (cota fixa da
  figura, ao contrario das barras, que sao ajustaveis). Passa-se a
  `pass_height` = 0,461 + 0,05 + 0,25 = 0,76 m acima do chao, pelo
  rangefinder: 0,17 m sobre a travessa e, no pior lado da diagonal, 0,21 m
  sob ela a 0,32 m do centro.
- **Em diagonal entre os planos.** Cruza o plano frontal a `entry_offset`
  (0,10 m a esquerda do centro; 0,18 m de folga do poste frontal) e chega ao
  poste de tras a `exit_offset` (0,32 m; 0,10 m de folga). Uma lateral so
  nos dois planos deixaria 33 mm por lado, e 5 cm de deriva por odom
  fecharam o corredor no poste (run 20260913T200343).

Estagios: `approach` chega a `standoff` do plano frontal ja na altura e na
lateral de entrada (postes pelo LiDAR, altura pelo rangefinder); `pass`
avanca `pass_distance` seguindo a diagonal por odom; `recentre` volta por
odom a linha central do quadro (a diagonal deixa o veiculo `exit_offset` ao
lado dela) antes de entregar; `done` entrega a janela rearmada. Nada aqui
depende de tempo.
"""
import json
import math
import time

from ..safety.corridor import scan_corridor, scan_points
from .handover import under_handover_complete

STAGES = ('waiting', 'approach', 'pass', 'recentre', 'done')
#: Lado do poste de tras por onde se passa, no sinal do y do corpo (esquerda +).
SIDES = {'left': 1, 'right': -1}
#: Menor eco util a frente e maior distancia em que o quadro e procurado.
NEAR_M, FAR_M = 0.30, 3.5
#: Quebra de agrupamento entre ecos vizinhos (tubo de 0,10 m da 2 a 6 ecos).
CLUSTER_GAP_M = 0.12
#: Um poste nao mede mais que isto no plano.
CLUSTER_MAX_M = 0.25
#: Raio do tubo de PVC (Rulebook: diametro 100 mm).
POST_RADIUS_M = 0.05
#: Rangefinder mais que isto abaixo da altura de passagem: e a travessa sob o nariz.
OVER_TUBE_M = 0.25
#: A deriva lateral vai de `entry_offset` a `exit_offset` entre DRIFT_START_M e
#: DRIFT_END_M DEPOIS do plano frontal (o poste de tras esta a 1.0 m). Arena
#: cotada (ADR 0022, postes a 0.75 m): comecar 0.3 m antes do plano punha o
#: veiculo ja 0.19-0.24 m fora do eixo ao cruzar os postes frontais e a margem
#: ficou negativa (run 20260914T233938, -0.077 m). 0.15 e meio corpo mais folga
#: depois do plano; 0.65 deixa 0.35 m ate o poste de tras com a deriva feita.
DRIFT_START_M = 0.15
DRIFT_END_M = 0.65


def _stamp_seconds(stamp):
    return stamp.sec + stamp.nanosec / 1e9


def clamp(value, limit):
    return max(-limit, min(limit, value))


def groups(points):
    """Ecos vizinhos agrupados, na ordem da varredura."""
    found, current = [], []
    for point in points:
        if current and math.dist(point, current[-1]) > CLUSTER_GAP_M:
            found.append(current)
            current = []
        current.append(point)
    if current:
        found.append(current)
    return found


def clusters(points):
    """Ecos vizinhos agrupados em (x, y) medios, na ordem da varredura."""
    result = []
    for group in groups(points):
        xs = [p[0] for p in group]
        ys = [p[1] for p in group]
        if max(xs)-min(xs) <= CLUSTER_MAX_M and max(ys)-min(ys) <= CLUSTER_MAX_M:
            result.append((sum(xs)/len(xs), sum(ys)/len(ys)))
    return result


def post_ends(points, width, tolerance=0.0):
    """Pontas de grupos largos demais para um poste e estreitos para parede.

    A diagonal do quadro nasce NUM dos postes frontais e sobe para o outro:
    na faixa de altura da varredura, poste e comeco da diagonal viram um eco
    so, de 0.27-0.32 m (medido no run 20260919T200216, a 1.07 m do plano),
    que `clusters` descarta por passar de CLUSTER_MAX_M — e sem os dois
    postes frontais `find_frame` casava pares falsos (poste de tras + poste
    da janela 2) e o veiculo contornou o quadro por fora. O poste e a ponta
    do grupo; qual das duas, quem decide e o par em `find_frame`.

    Com a camera a altura da travessa (0,461 m) — e onde o veiculo esta ao
    passar por baixo das barras azuis, e com os tubos a 1,0 m delas (arena de
    21/set/2026) e o unico lugar de onde o quadro ainda cabe no campo de visao
    — a travessa une os dois postes num grupo so, de `width` + um diametro.
    As duas pontas dele sao os dois postes; por isso o teto e a largura do
    quadro mais o diametro e a tolerancia, nao `width`. Os modulos das barras
    e os paineis das janelas tem 1,5 m e continuam de fora.
    """
    ends = []
    for group in groups(points):
        xs = [p[0] for p in group]
        ys = [p[1] for p in group]
        span = max(ys)-min(ys)
        if (max(xs)-min(xs) > CLUSTER_MAX_M
                or not CLUSTER_MAX_M < span <= width+2*POST_RADIUS_M+tolerance):
            continue
        ordered = sorted(group, key=lambda p: p[1])
        for tip, inward in ((ordered[:5], 1.0), (ordered[-5:], -1.0)):
            x = sum(p[0] for p in tip)/len(tip)
            y = (min(p[1] for p in tip) if inward > 0 else max(p[1] for p in tip))+inward*POST_RADIUS_M
            ends.append((x, y))
    return ends


def find_frame(points, width, depth, tolerance):
    """O quadro no frame do corpo: (x do plano frontal, y do centro, poste de tras visto).

    Dois postes compactos a `width` um do outro em y e no mesmo x sao o plano
    frontal; um terceiro a `depth` atras, perto do centro, confirma. Sem o
    par nao ha quadro — um poste sozinho pode ser qualquer coisa.
    """
    posts = [c for c in clusters(points)+post_ends(points, width, tolerance)
             if NEAR_M < c[0] < FAR_M and abs(c[1]) < width+.5]
    best = None
    for i, a in enumerate(posts):
        for b in posts[i+1:]:
            # Invariante a guinada: o que identifica o par e a distancia entre
            # os postes, nao o alinhamento em x. Com |xa-xb| <= tolerancia,
            # 9 graus de guinada (1.0 m * sen 9 = 0.16) ja escondiam o quadro
            # (run 20260913T205051). Transversal "aproximadamente": ate 30 graus.
            if (abs(math.dist(a, b)-width) <= tolerance
                    and abs(a[0]-b[0]) <= .5*width):
                x = (a[0]+b[0])/2
                if best is None or x < best[0]:
                    best = (x, (a[1]+b[1])/2)
    if best is None:
        return None
    x, y = best
    back = any(abs(math.dist(c, (x, y))-depth) <= tolerance and c[0] > x for c in posts)
    return x, y, back


def find_inside(points, width, depth, tolerance):
    """O veiculo ja entre os planos: (x do plano frontal <= 0, y do centro).

    Os postes frontais ficam ao lado (|x| pequeno, y ~ +-width/2) e o poste
    central a frente, a `depth` do plano deles. E o mesmo triangulo isosceles
    de `find_frame`, visto de dentro. Run 20260913T205051: o veiculo passou o
    plano frontal sem o reconhecer e ficou parado diante do poste central.
    """
    beside = [c for c in clusters(points) if abs(c[0]) <= .45 and abs(abs(c[1])-width/2) <= tolerance]
    if len(beside) < 2 or not any(c[1] > 0 for c in beside) or not any(c[1] < 0 for c in beside):
        return None
    left = min((c for c in beside if c[1] > 0), key=lambda c: abs(c[0]))
    right = min((c for c in beside if c[1] < 0), key=lambda c: abs(c[0]))
    x, y = (left[0]+right[0])/2, (left[1]+right[1])/2
    ahead = [c for c in clusters(points) if c[0] > NEAR_M and abs(c[1]-y) <= tolerance*2
             and abs(math.dist(c, (x, y))-depth) <= tolerance]
    if not ahead:
        return None
    return x, y


class TubePassPolicy:
    """Everything about *when to do what*; nothing about how it gets there."""

    def __init__(self, settings, stop_stage, handover=False, pass_side='left'):
        if stop_stage not in STAGES:
            raise ValueError('stop_stage desconhecido: '+str(stop_stage))
        if pass_side not in SIDES:
            raise ValueError('pass_side desconhecido: '+str(pass_side))
        self.settings = settings
        self.stop_stage = stop_stage
        self.handover = handover
        #: +1 passa a esquerda do poste de tras, -1 a direita (`pass_side`).
        self.preferred_side = SIDES[pass_side]
        self.stage = 'waiting'
        self.entered = time.monotonic()
        self.enabled = False
        self.abort = None
        self.completed = []
        self.stable_since = None
        self.blocked_since = None
        self.ap = None
        self.ap_at = self.odom_at = self.scan_at = -math.inf
        self.baton_at = -math.inf
        self.odom = None
        self.scan = None
        self.scan_stamp = -math.inf
        self.height = None
        self.height_at = -math.inf
        self.frame = None
        self.frame_at = -math.inf
        #: Centro do plano frontal em odom (x, y) e se o poste de tras foi visto.
        self.memory = None
        self.side = 0
        self.course = None
        #: Linha central do quadro em odom (ponto, direcao), gravada ao
        #: entrar em `pass`; `recentre` volta a ela antes de entregar.
        self.centre_line = None
        self.stage_origin = None
        self.progress_bias = 0.0
        self.memory_discarded = False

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

    def on_bar_under(self, msg):
        """O bastao: as barras azuis so entregam depois de subir de volta."""
        try:
            data = json.loads(msg.data)
        except ValueError:
            return
        if under_handover_complete(data):
            self.baton_at = time.monotonic()

    # ---- estado ---------------------------------------------------------

    def baton(self):
        return time.monotonic()-self.baton_at < self.settings['baton_timeout']

    def scan_usable(self):
        return not (self.scan is None
                    or time.monotonic()-self.scan_at >= self.settings['scan_max_age']
                    or not -0.05 <= self.now()-self.scan_stamp < self.settings['scan_max_age'])

    def corridor(self, vx=1.0, vy=0.0):
        if not self.scan_usable():
            return None
        return scan_corridor(self.scan, vx, vy, self.settings['corridor_radius'],
                             start=self.settings['corridor_radius'])

    def measure_frame(self):
        """Quadro visto agora, ou None; guarda o ultimo visto para o status."""
        if not self.scan_usable():
            return None
        points = scan_points(self.scan, self.settings['corridor_radius'])
        if points is None:
            return None
        frame = find_frame([tuple(p) for p in points], self.settings['frame_width'],
                           self.settings['frame_depth'], self.settings['frame_tolerance'])
        if frame is not None and not self.agrees_with_memory(frame):
            # Run 20260914T023305: na travessia um par a 2.7 m (a moldura da
            # segunda janela) passou por quadro e sobrescreveu a memoria.
            return None
        if frame is not None:
            self.frame, self.frame_at = frame, time.monotonic()
            self.remember(frame)
        return frame

    def agrees_with_memory(self, frame):
        """Na travessia um quadro novo so vale se for o lembrado.

        Antes dela vale o que concorda com a memoria ou esta MAIS PERTO que
        ela; um quadro mais longe que discorda nao a substitui enquanto ela
        estiver a frente. O quadro de verdade e sempre a primeira estrutura
        adiante, e uma memoria falsa some sozinha: `recall` a descarta quando
        fica para tras (run 20260914T025237: memoria 3.8 m atras do veiculo na
        entrega, e o quadro real, visto de 2.2 m, recusado por discordar dela).

        Era "a ultima vista vence", e com os tubos a 1,0 m das azuis isso
        deixou de servir: o bastao chega a ~0,5 m do plano, os postes de
        verdade ja sairam do campo de visao e so sobra para ver o que esta
        atras deles. Run 20260921T075051: memoria certa na entrega (0,50 m,
        centro 0,01) trocada no tick seguinte por um par falso a 2,34 m, centro
        0,36 — o painel da janela 2 recortado pelo vao de 1,0 m do proprio
        quadro. O veiculo atravessou os tubos 0,25 m fora do eixo, a 3 cm do
        poste de tras, e passou por baixo do painel.
        """
        recalled = self.recall()
        if recalled is None:
            return True
        tolerance = 2*self.settings['frame_tolerance']
        agrees = abs(frame[0]-recalled[0]) <= tolerance and abs(frame[1]-recalled[1]) <= tolerance
        if self.stage == 'pass':
            return agrees
        return agrees or frame[0] < recalled[0]-tolerance

    def remember(self, frame):
        """Guarda o centro do plano frontal em odom, para quando os postes sumirem.

        So memoriza um quadro plausivel: a FRENTE do veiculo (x>0) e dentro de
        `search_distance`. Sem isto, um par de postes visto ainda em `waiting`
        podia ser outra coisa (run 20260914T025237: memoria gravada em
        `waiting` a frame_x=3.01 eram os postes da janela/barra vermelha, e no
        handover valia -3.79 m, ATRAS do veiculo, e a aproximacao a usou).
        """
        if self.odom is None:
            return
        x, centre, back = frame
        if not 0.0 <= x <= self.settings['search_distance']:
            return
        px, py, yaw = self.pose()
        cos, sin = math.cos(yaw), math.sin(yaw)
        self.memory = (px+x*cos-centre*sin, py+x*sin+centre*cos, back)

    def recall(self):
        """O quadro lembrado no corpo de agora: (x do plano, y do centro, poste de tras).

        So o centro e lembrado; o plano e suposto perpendicular ao rumo, que o
        comportamento nao muda. A odometria deriva 10-20 cm ao longo do run
        (ADR 0019), e da vista de longe ao standoff sao menos de 2 m.

        Descarta memoria que ja ficou para tras (x<=0) ou alem de
        `search_distance`: nao e mais o quadro desta aproximacao (mesmo caso
        do run 20260914T025237 acima, visto do lado de quem chega a usar a
        memoria em vez de grava-la). `memory_discarded` avisa uma vez, para o
        chamador trocar a nota por `MEMORIA_DESCARTADA` em vez de silenciosamente
        seguir procurando.
        """
        if self.memory is None:
            return None
        mx, my, back = self.memory
        px, py, yaw = self.pose()
        dx, dy = mx-px, my-py
        x = dx*math.cos(yaw)+dy*math.sin(yaw)
        y = -dx*math.sin(yaw)+dy*math.cos(yaw)
        if not 0.0 <= x <= self.settings['search_distance']:
            self.memory = None
            self.memory_discarded = True
            return None
        return (x, y, back)

    def measure_inside(self):
        if not self.scan_usable():
            return None
        points = scan_points(self.scan, self.settings['corridor_radius'])
        if points is None:
            return None
        return find_inside([tuple(p) for p in points], self.settings['frame_width'],
                           self.settings['frame_depth'], self.settings['frame_tolerance'])

    def find_back_post(self):
        """O poste central visto sozinho, ja dentro do quadro: (x, y) no corpo, ou None.

        Depois do plano frontal os postes da frente ficam ao lado (x ~ 0) e
        saem do filtro; o que sobra a frente, perto do eixo e a menos de
        `frame_depth`+`standoff`, e o poste de tras.
        """
        if not self.scan_usable():
            return None
        points = scan_points(self.scan, self.settings['corridor_radius'])
        if points is None:
            return None
        reach = self.settings['frame_depth']+self.settings['standoff']
        found = clusters([tuple(p) for p in points])
        recalled = self.recall()
        if recalled is not None:
            # Com o quadro lembrado o poste de tras tem lugar previsto: a
            # `frame_depth` do plano, no centro. Sem isto, a 0.5 m do plano a
            # estereo ve um so poste frontal (o outro esta fora dos ~70
            # graus) e ele passava por poste de tras — run 20260914T021720:
            # o veiculo seguiu "o centro" ate bater no poste esquerdo.
            x, centre, _ = recalled
            tolerance = 2*self.settings['frame_tolerance']
            posts = [c for c in found
                     if NEAR_M < c[0] and abs(c[0]-(x+self.settings['frame_depth'])) <= tolerance
                     and abs(c[1]-centre) <= tolerance]
        else:
            posts = [c for c in found
                     if NEAR_M < c[0] < reach and abs(c[1]) < self.settings['frame_width']*.25]
        return min(posts, key=lambda c: c[0]) if posts else None

    def lateral_reference(self, past_front=False):
        """Centro do quadro no frame do corpo (y a esquerda) e a fonte.

        Run 20260913T211706: com a lateral por odom a partir da linha do
        alinhamento, o veiculo entrou a y ~ 0 e chegou ao poste de tras a
        0.22 onde a diagonal pedia 0.38. Os postes sao ecos limpos: quem
        os ve os usa.

        Depois do plano frontal (`past_front`) o par de postes ficou para tras:
        o que aparecer "a frente" como quadro e outra coisa. Run
        20260921T075932: ja entre os planos, com a memoria descartada por ter
        ficado para tras, um par a 1,64 m (centro -0,14) — o painel da janela
        2 visto pelo vao — virou referencia lateral. Dali em diante so o poste
        de tras e a odometria servem.
        """
        frame = None if past_front else self.measure_frame()
        if frame is not None:
            return frame[1], 'postes'
        post = self.find_back_post()
        if post is not None:
            return post[1], 'poste_de_tras'
        return None, 'odom'

    def height_fresh(self):
        return self.height is not None and time.monotonic()-self.height_at < .5

    def pose(self):
        p = self.odom.pose.pose.position
        q = self.odom.pose.pose.orientation
        yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        return p.x, p.y, yaw

    def travelled(self):
        if self.stage_origin is None:
            return 0.0
        (x0, y0), (cos, sin) = self.stage_origin
        x, y, _ = self.pose()
        return (x-x0)*cos+(y-y0)*sin

    def lateral(self):
        """Deslocamento a esquerda da linha capturada no alinhamento, em metros."""
        if self.course is None:
            return 0.0
        (x0, y0), (cos, sin) = self.course
        x, y, _ = self.pose()
        return -(x-x0)*sin+(y-y0)*cos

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
        x, y, yaw = self.pose()
        self.stage_origin = ((x, y), (math.cos(yaw), math.sin(yaw)))

    def mark_centre_line(self, centre):
        """Grava em odom o eixo do quadro (`centre` no corpo de agora).

        Capturado ao entrar em `pass`, antes do deslocamento de
        `entry_offset`/`exit_offset` que a diagonal usa para desviar dos
        postes. `recentre` volta a esta linha antes de entregar, para a
        proxima janela nao herdar o desvio (o mesmo formato de `self.course`:
        um ponto em odom e a direcao do rumo naquele instante).
        """
        if self.odom is None:
            self.centre_line = None
            return
        px, py, yaw = self.pose()
        cos, sin = math.cos(yaw), math.sin(yaw)
        self.centre_line = ((px-centre*sin, py+centre*cos), (cos, sin))

    def hold(self, good):
        self.stable_since = (self.stable_since or time.monotonic()) if good else None
        return (self.stable_since is not None
                and time.monotonic()-self.stable_since >= self.settings['clear_dwell'])

    def vertical(self):
        """vz para a altura de passagem, pelo rangefinder; None sem leitura.

        Sobre a travessa o rangefinder do nariz le o tubo, nao o chao (run
        20260913T203850: 0.26 m a 0.78 m de altura, e a politica subiu
        0.25 m/s para "recuperar"). Uma leitura mais de `OVER_TUBE_M` abaixo
        da altura de passagem e a travessa: segura a altitude e segue.
        """
        if not self.height_fresh():
            return None
        error = self.settings['pass_height']-self.height
        if error > OVER_TUBE_M:
            return 0.0
        return clamp(self.settings['vertical_gain']*error, self.settings['vertical_speed'])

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
            # Por baixo das barras azuis os dois postes ainda cabem no campo
            # de visao; e daqui que o quadro fica lembrado.
            self.measure_frame()
            if not self.baton() or STAGES.index('approach') > stop:
                return None, 'AGUARDANDO_BARRAS_AZUIS'
            self.advance('approach')
        if time.monotonic()-self.entered > self.settings['stage_timeout']:
            return self.give_up(f'ESTOURO_{self.stage.upper()}')
        ahead = self.corridor()
        if ahead is None:
            return (0.0, 0.0, 0.0, 0.0), 'LIDAR_VELHO'
        return getattr(self, 'pass_' if self.stage == 'pass' else self.stage)(ahead)

    def give_up(self, reason):
        self.abort = reason
        self.stable_since = None
        return (0.0, 0.0, 0.0, 0.0), reason

    def approach(self, ahead):
        """Chega a `standoff` do plano frontal, na altura e na lateral de entrada."""
        vz = self.vertical()
        if vz is None:
            return (0.0, 0.0, 0.0, 0.0), 'SEM_RANGEFINDER'
        frame, source = self.measure_frame(), ''
        if frame is None:
            recalled = self.recall()
            if recalled is not None and recalled[0] > NEAR_M:
                frame, source = recalled, '_MEMORIA'
            elif self.memory_discarded:
                # recall() acabou de jogar fora uma memoria atras do veiculo
                # ou alem de search_distance (run 20260914T025237: valia
                # -3.79 m no handover e foi usada mesmo assim). Avisa uma vez;
                # nos ticks seguintes, sem memoria, e so PROCURANDO.
                self.memory_discarded = False
                return (0.0, 0.0, vz, 0.0), 'MEMORIA_DESCARTADA'
        if frame is None:
            inside = self.measure_inside()
            if inside is not None:
                # Ja entre os planos: a linha e a de agora, o progresso ja
                # conta o que ficou para tras do plano frontal.
                x_front, centre = inside
                self.side = self.side or self.preferred_side
                px, py, yaw = self.pose()
                self.course = ((px, py), (math.cos(yaw), math.sin(yaw)))
                self.mark_centre_line(centre)
                self.advance('pass')
                self.progress_bias = self.settings['standoff']-x_front
                return (0.0, 0.0, 0.0, 0.0), 'JA_DENTRO'
            if self.travelled() > self.settings['search_distance']:
                return self.give_up('QUADRO_NAO_ENCONTRADO')
            if ahead < self.settings['standoff']:
                return (0.0, 0.0, vz, 0.0), 'PARADO_SEM_QUADRO'
            return (self.settings['approach_speed'], 0.0, vz, 0.0), 'PROCURANDO'
        x, centre, back = frame
        if self.side == 0:
            # Lado fixo pelo perfil (`pass_side`): o do alto da diagonal. A
            # folga aos postes e simetrica; o teto durante a deriva nao.
            self.side = self.preferred_side
        gap = centre+self.side*self.settings['entry_offset']
        error = x-self.settings['standoff']
        vx = clamp(self.settings['approach_gain']*error, self.settings['approach_speed'])
        vy = clamp(self.settings['lateral_gain']*gap, self.settings['lateral_speed'])
        aligned = (abs(error) <= self.settings['distance_tolerance']
                   and abs(gap) <= self.settings['lateral_tolerance']
                   and abs(self.settings['pass_height']-self.height) <= self.settings['vertical_tolerance'])
        if self.hold(aligned):
            px, py, yaw = self.pose()
            self.course = ((px, py), (math.cos(yaw), math.sin(yaw)))
            self.mark_centre_line(centre)
            self.advance('pass')
            self.progress_bias = 0.0
            return (0.0, 0.0, 0.0, 0.0), 'ALINHADO_NA_ENTRADA'
        return (vx, vy, vz, 0.0), ('ALINHANDO' if abs(error) <= self.settings['distance_tolerance']
                                   else 'APROXIMANDO')+source

    def pass_(self, ahead):
        """Por cima da travessa e em diagonal ate a lateral de saida, por odom.

        A deriva de `entry_offset` para `exit_offset` e proporcional ao avanco
        entre o plano frontal (a `standoff` da linha capturada) e o poste de
        tras (`frame_depth` adiante). Os postes ficam fora do corredor de
        0,17 nesta trajetoria; so o que esta **no caminho**, mais perto que
        `blocked_ahead`, para o veiculo — e, com dwell, desiste.
        """
        if ahead < self.settings['blocked_ahead']:
            self.blocked_since = self.blocked_since or time.monotonic()
            if time.monotonic()-self.blocked_since >= self.settings['clear_dwell']:
                return self.give_up('CAMINHO_FECHOU')
            return (0.0, 0.0, 0.0, 0.0), 'PARADO_NO_QUADRO'
        self.blocked_since = None
        advanced = self.travelled()+self.progress_bias
        if advanced >= self.settings['pass_distance']:
            self.advance('recentre')
            return (0.0, 0.0, 0.0, 0.0), 'ATRAVESSOU'
        # A deriva comeca `DRIFT_START_M` depois do plano frontal e termina
        # `DRIFT_END_M` depois dele, nao no poste de tras: com o alvo no
        # poste o P lateral chegava 6 cm atrasado (runs 20260913T204725,
        # 211251 e 211706) e a borda do poste (raio 0.05) entrava no
        # corredor de 0.17. No plano frontal o alvo ja e ~0.24, e o poste
        # frontal ainda fica a 0.04 m do envelope; o atraso trabalha a favor.
        past = advanced-self.settings['standoff']
        t = max(0.0, min(1.0, (past-DRIFT_START_M)/(DRIFT_END_M-DRIFT_START_M)))
        wanted = self.settings['entry_offset']+t*(self.settings['exit_offset']-self.settings['entry_offset'])
        centre, source = self.lateral_reference(past_front=past > 0.0)
        if centre is not None:
            error = centre+self.side*wanted
        else:
            error = self.side*(wanted-self.settings['entry_offset'])-self.lateral()
        vy = clamp(self.settings['lateral_gain']*error, self.settings['lateral_speed'])
        vz = self.vertical()
        if vz is None:
            return (0.0, vy, 0.0, 0.0), 'SEM_RANGEFINDER'
        return (self.settings['crossing_speed'], vy, vz, 0.0), 'ATRAVESSANDO_'+source.upper()

    def recentre_error(self):
        """Desvio atual (m, positivo a esquerda) da linha central do quadro, ou None."""
        if self.centre_line is None or self.odom is None:
            return None
        (x0, y0), (cos, sin) = self.centre_line
        x, y, _ = self.pose()
        return -(x-x0)*sin+(y-y0)*cos

    def recentre(self, ahead):
        """Volta, sem avancar, a linha da janela seguinte e a altura de saida
        antes de entregar.

        Depois de `ATRAVESSOU` o veiculo esta a `exit_offset` a esquerda do
        eixo do quadro (`mark_centre_line`, gravada ao entrar em `pass`) e a
        `pass_height` (0,76 m). A janela 2 fica 1,0 m depois do poste de tras
        (arena cotada, ADR 0022): dali a camera nao a ve nem de lado (o vao
        azul esta 0,35 m a direita do eixo) nem de baixo (centro a 1,6 m,
        50 graus acima do eixo optico a 0,7 m). Por isso este estagio leva o
        veiculo, por odom e rangefinder, a `recentre_offset` da linha central
        (esquerda positivo; -0,35 para a janela azul, +0,35 para a vermelha)
        e a `exit_height`, com `vx=0`: um P lateral
        (`lateral_gain`/`lateral_speed`) e um P vertical
        (`vertical_gain`/`vertical_speed`). Fecha quando o desvio cabe em
        `recentre_tolerance` **e** a velocidade lateral medida (odom, eixo do
        corpo) cai abaixo de 0.05 m/s **e** a altura cabe em
        `vertical_tolerance` — so o erro de posicao deixava `hold()` fechar
        no meio da freada, com o veiculo ainda deslizando por cima da linha.
        Sem linha gravada (nao deveria acontecer: todo caminho para `pass`
        grava uma) entrega direto, com a nota `SEM_LINHA_CENTRAL`.
        """
        error = self.recentre_error()
        if error is None:
            self.advance('done')
            return (0.0, 0.0, 0.0, 0.0), 'SEM_LINHA_CENTRAL'
        error -= self.settings['recentre_offset']
        vy = clamp(-self.settings['lateral_gain']*error, self.settings['lateral_speed'])
        measured = 0.0
        twist = getattr(self.odom, 'twist', None)
        if twist is not None:
            measured = twist.twist.linear.y
        vz, at_height = self.exit_vertical()
        aligned = (abs(error) <= self.settings['recentre_tolerance'] and abs(measured) < 0.05
                   and at_height)
        if self.hold(aligned):
            self.advance('done')
            return (0.0, 0.0, 0.0, 0.0), 'RECENTRADO'
        return (0.0, vy, vz, 0.0), 'RECENTRANDO'

    def exit_vertical(self):
        """(vz, na altura?) para `exit_height` pelo rangefinder. Sem leitura
        fresca nao sobe nem fecha: entregar a janela sem saber a altura e
        entregar as cegas."""
        if not self.height_fresh():
            return 0.0, False
        error = self.settings['exit_height']-self.height
        return (clamp(self.settings['vertical_gain']*error, self.settings['vertical_speed']),
                abs(error) <= self.settings['vertical_tolerance'])
