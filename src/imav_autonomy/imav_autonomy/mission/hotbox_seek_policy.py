"""Politica pura de busca e centralizacao sobre a caixa quente. Sem rclpy.

Quinto comportamento do circuito (Missao 3): assume o veiculo pelo bastao da
segunda janela (`precision.handover.window2_handover_complete`) e nao
entrega a ninguem — quem solta o cone e a guarda `mission.hotbox_release`,
um no separado que decide sozinho quando os requisitos dela estao
satisfeitos. Este comportamento so tem de **levar o drone ate la e
centralizar**.

Dois sensores, dois estagios depois da espera:

- `search`: varre por odometria, a partir da pose do bastao, o circulo
  virtual de 3 m onde as tres caixas sao colocadas ao acaso (ADR 0022) —
  nao ha posicao esperada para visitar. A camera termica real tem 32x32
  pixels: a 1,2 m de altura as tres caixas juntas cabem no quadro mas cada
  uma vira ~10x7 pixels e o centro de uma regiao nao localiza nada; a
  `search_height` (0,60 m) o quadro cobre 0,64 m e a caixa vira ~20x14
  pixels. As faixas transversais distam `sweep_spacing_m` (menor que o
  quadro) e sao percorridas em serpentina (`plan_visits`); em cada ponta o
  veiculo para por `dwell_s` lendo `/perception/hot_boxes`. Exatamente uma
  regiao quente fresca por `STREAK_REQUIRED` amostras seguidas (em transito
  ou parado) leva a `centre`; sem calor no circulo inteiro, desiste.
- `centre`: servo visual em malha fechada pela camera termica inferior.
  `ground_offset` converte o erro em pixels do centro da regiao para um
  deslocamento no chao (metros, eixos do corpo) usando a altura do
  rangefinder e a focal da camera (mesma `thermal_scene.intrinsics` que gera
  a imagem); um P com `centre_gain` fecha o erro. Fica aqui ate a guarda
  soltar o cone (`/autonomy/hotbox/status` dizer `RELEASED`) ou perder a
  regiao por `lost_timeout`, quando volta a `search`.

A convencao pixel -> corpo (ver `ground_offset`) vem da montagem da camera
(`thermal_scene.CAMERA_RPY_MODEL`, roll -pi, yaw -pi/2 em torno do corpo) e
esta confirmada por uma cena sintetica em
`tests/unit/test_hotbox_seek_policy.py` (nao por leitura do codigo do
simulador apenas): um alvo deslocado no chao produz o mesmo sinal na
proposta de velocidade do eixo correspondente do corpo.
"""
import json
import math
import time

from ..precision.handover import window2_handover_complete

STAGES = ('waiting', 'search', 'centre', 'done')

#: Amostras seguidas de "exatamente uma regiao quente fresca" para sair de
#: `search`. Fixo: o numero descreve quanto ruido de deteccao isolado o
#: comportamento tolera, nao algo que varie por cenario ou hardware
#: (invariante 5 do AGENTS.md) — tres quadros a 20 Hz sao 0.15 s, a mesma
#: ordem de grandeza usada para persistencia curta em `bar_under_policy.py`
#: (`FLOOR_DWELL_S`, 0.25 s).
STREAK_REQUIRED = 3

#: Ganho do P vertical que mantem `search_height` em `search` e `centre`.
#: Constante interna pela mesma razao: a forma do controlador nao precisa
#: variar, so o alvo (`search_height`) e o teto de velocidade (parametros
#: publicos) precisam.
VERTICAL_GAIN = 0.6

#: P sobre o erro de posicao (odom) ate cada posicao de caixa. Mesma
#: natureza que o vertical: a forma nao varia, so o teto (`visit_speed`).
VISIT_GAIN = 0.8


def clamp(value, limit):
    return max(-limit, min(limit, value))


def ground_offset(centre_px, width, height_px, focal_px, height_m):
    """Erro em pixels do centro da regiao -> deslocamento no chao (m, corpo).

    Convencao derivada, nao suposta: a camera termica esta montada com
    `thermal_scene.CAMERA_RPY_MODEL = (-pi, 0, -pi/2)` (roll, pitch, yaw) em
    relacao ao corpo. Compondo essa rotacao (`rpy_matrix` em
    `thermal_scene.py`) da a matriz que leva o frame optico (x direita, y
    baixo, z a frente/para baixo) ao corpo (x frente, y esquerda, z cima):

        corpo_x = -optico_y
        corpo_y = -optico_x
        corpo_z = -optico_z

    Como o pinhole da `x_c = (u-cx)*Z/f` e `y_c = (v-cy)*Z/f`, um alvo mais
    abaixo no quadro (v > cy, optico_y > 0) fica **atras** do corpo
    (corpo_x < 0) e um alvo mais a direita no quadro (u > cx, optico_x > 0)
    fica a **direita** do corpo (corpo_y < 0, pois y-esquerda e positivo).
    Erro = alvo - centro, entao o sinal e invertido duas vezes e sobra:

        erro_x_corpo = -(v-cy) * altura / focal   (frente positivo)
        erro_y_corpo = -(u-cx) * altura / focal   (esquerda positivo)

    Confirmado, nao só derivado: `test_hotbox_seek_policy.py` renderiza uma
    caixa sintetica deslocada +0.3 m em cada eixo do corpo com
    `thermal_scene.render` e verifica que este calculo devolve o mesmo
    sinal.
    """
    u, v = centre_px
    cx, cy = (width-1)/2.0, (height_px-1)/2.0
    x_body = -(v-cy)*height_m/focal_px
    y_body = -(u-cx)*height_m/focal_px
    return x_body, y_body


class HotboxSeekPolicy:
    """Everything about *when to do what*; nothing about how it gets there."""

    def __init__(self, settings, stop_stage, require_baton=True, handover=False):
        if stop_stage not in STAGES:
            raise ValueError('stop_stage desconhecido: '+str(stop_stage))
        self.settings = settings
        self.stop_stage = stop_stage
        #: Bastao da janela 2 exigido para sair de `waiting` (padrao). False
        #: so serve ao ensaio isolado da Missao 3 (perfil `sim_m3_seek`): o
        #: veiculo nasce depois da janela e `search` comeca assim que
        #: habilitado, sem a Missao 1 ter fechado o circuito.
        self.require_baton = require_baton
        #: Com sucessor (`precision_land`), `done` cala em vez de propor zero:
        #: os dois publicam na mesma fonte e zeros daqui segurariam o veiculo.
        self.handover = handover
        self.stage = 'waiting'
        self.entered = time.monotonic()
        self.enabled = False
        self.abort = None
        self.completed = []
        self.stable_since = None
        self.ap = None
        self.ap_at = self.odom_at = self.height_at = self.hot_at = -math.inf
        self.baton_at = -math.inf
        self.hot_stamp = -math.inf
        self.odom = None
        self.height = None
        self.image_size = None
        self.focal = None
        self.candidates = []
        self.streak = 0
        self.stage_origin = None
        self.lost_since = None
        #: Visita as caixas: alvos no frame da origem de `search` (a pose do
        #: bastao), indice do alvo atual, alvos ja visitados e inicio do dwell.
        self.targets = []
        self.visiting = None
        self.visited = []
        self.dwell_since = None
        self.release_state = None
        self.centre_error_px = None
        self.ground_error_m = None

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

    def on_window(self, msg):
        """O bastao: a segunda travessia da janela fechou o circuito."""
        try:
            data = json.loads(msg.data)
        except ValueError:
            return
        if window2_handover_complete(data):
            self.baton_at = time.monotonic()

    def on_hotbox(self, msg):
        """`/perception/hot_boxes`: guarda os candidatos e conta a sequencia
        de "exatamente uma regiao quente fresca" que libera `search`."""
        try:
            data = json.loads(msg.data)
            stamp = float(data['stamp'])
            candidates = list(data['candidates'])
        except (ValueError, KeyError, TypeError):
            return
        self.hot_stamp = stamp
        self.hot_at = time.monotonic()
        self.candidates = candidates
        if self.fresh_single():
            self.streak += 1
        else:
            self.streak = 0

    def on_release(self, msg):
        """`/autonomy/hotbox/status`: so leitura, quem solta e a guarda."""
        try:
            state = json.loads(msg.data).get('state')
        except ValueError:
            return
        if state:
            self.release_state = state

    def fresh_single(self):
        return (len(self.candidates) == 1
                and -0.05 <= self.now()-self.hot_stamp < self.settings['max_age'])

    def height_fresh(self):
        return self.height is not None and time.monotonic()-self.height_at < .5

    def baton(self):
        return time.monotonic()-self.baton_at < self.settings['baton_timeout']

    # ---- estado ---------------------------------------------------------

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

    def travelled(self):
        if self.stage_origin is None:
            return 0.0
        (x0, y0), (cos, sin) = self.stage_origin
        p = self.odom.pose.pose.position
        return (p.x-x0)*cos+(p.y-y0)*sin

    def vertical(self, cap):
        """P para `search_height`, valido em `search` e `centre` — o alvo de
        altura da busca e o mesmo de onde a centralizacao acontece."""
        if not self.height_fresh():
            return 0.0
        error = self.settings['search_height']-self.height
        return clamp(VERTICAL_GAIN*error, cap)

    def give_up(self, reason):
        self.abort = reason
        self.stable_since = None
        return (0.0, 0.0, 0.0, 0.0), reason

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
        if self.stage == 'done' and self.handover:
            return None, 'ENTREGUE'
        if self.stage == 'done' or STAGES.index(self.stage) > stop:
            # Sem sucessor: `done` propoe zero, nunca cala. Nao ha proximo
            # comportamento de movimento nesta cadeia para assumir o silencio.
            return (0.0, 0.0, 0.0, 0.0), 'PARADO'
        if self.stage == 'waiting':
            if STAGES.index('search') > stop:
                return None, 'AGUARDANDO_JANELA_2'
            if self.require_baton and not self.baton():
                return None, 'AGUARDANDO_JANELA_2'
            self.advance('search')
        if time.monotonic()-self.entered > self.settings['stage_timeout']:
            return self.give_up(f'ESTOURO_{self.stage.upper()}')
        return getattr(self, self.stage)()

    def plan_visits(self):
        """Alvos (a frente, a esquerda) no frame da origem de `search`: as
        pontas das faixas de uma varredura do circulo virtual das caixas.

        O circulo (raio `circle_radius_m`) fica `circle_ahead_m` a frente e
        `circle_lateral_m` a esquerda da pose do bastao (a janela 2 azul
        esta em y=-0,35 e o circulo centrado em y=0 do mundo). As caixas sao
        colocadas ao acaso dentro dele no dia, entao nao ha posicao esperada:
        as faixas transversais distam `sweep_spacing_m` (menor que a largura
        do quadro termico no chao a `search_height`) e cada faixa termina
        `sweep_edge_margin_m` ANTES da borda do circulo: a caixa tem de caber
        inteira nele e o quadro ja enxerga alem da ponta da faixa, entao sair
        do circulo so levava o veiculo para os lados sem necessidade. Comeca pela primeira faixa
        A FRENTE do veiculo e so avanca: **nenhuma faixa atras da pose do
        bastao e planejada**. O circulo encosta no plano da janela 2 e o
        bastao chega ~0,4 m depois dele; a faixa "de tras" ficava a
        0,05-0,15 m do painel e o veiculo bateu na janela que acabara de
        atravessar (run 20260919T201405, x = 7,24-7,33 com o plano em 7,20;
        pedido do dono do projeto, 19/set/2026). O quadro termico na altura de
        busca ja cobre meio quadro para tras da primeira faixa. As pontas
        alternam de lado (serpentina) e o streak em transito vale, entao a
        caixa e adquirida no caminho, nao nas pontas.
        """
        ahead = self.settings['circle_ahead_m']
        left = self.settings['circle_lateral_m']
        radius = self.settings['circle_radius_m']
        spacing = self.settings['sweep_spacing_m']
        lanes = []
        for k in range(int(math.ceil(2*radius/spacing))):
            offset = -radius+spacing/2.0+k*spacing
            if offset >= radius:
                break
            half = max(0.0, math.sqrt(max(radius*radius-offset*offset, 0.0))
                       - self.settings['sweep_edge_margin_m'])
            lanes.append((ahead+offset, half))
        here = self.local_position()
        forward = [lane for lane in lanes if lane[0] >= here[0]]
        # A primeira faixa e onde o veiculo esta: sem recuar, e o mais para
        # tras que o quadro termico alcanca (meio quadro atras dela).
        if not forward or forward[0][0]-here[0] > spacing/2.0:
            offset = here[0]-ahead
            half = max(0.0, math.sqrt(max(radius*radius-offset*offset, 0.0))
                       - self.settings['sweep_edge_margin_m'])
            forward.insert(0, (here[0], half))
        side = 1.0 if here[1] >= left else -1.0
        targets = []
        for x, half in forward:
            targets.append((x, left+side*half))
            targets.append((x, left-side*half))
            side = -side
        self.targets = targets
        self.visiting = 0
        self.visited = []
        self.dwell_since = None

    def retarget(self, target):
        """Alvo reexpresso relativo a posicao atual (guinada mantida)."""
        here = self.local_position()
        return (target[0]-here[0], target[1]-here[1])

    def local_position(self):
        """Posicao atual (a frente, a esquerda) no frame da origem de `search`."""
        if self.stage_origin is None or self.odom is None:
            return (0.0, 0.0)
        (x0, y0), (cos, sin) = self.stage_origin
        p = self.odom.pose.pose.position
        dx, dy = p.x-x0, p.y-y0
        return (dx*cos+dy*sin, -dx*sin+dy*cos)

    def search(self):
        if self.streak >= STREAK_REQUIRED:
            self.streak = 0
            self.advance('centre')
            return (0.0, 0.0, 0.0, 0.0), 'CAIXA_QUENTE_ADQUIRIDA'
        if not self.targets:
            self.plan_visits()
        if self.visiting >= len(self.targets):
            return self.give_up('CAIXA_QUENTE_NAO_ENCONTRADA')
        ahead, left = self.targets[self.visiting]
        here = self.local_position()
        ex, ey = ahead-here[0], left-here[1]
        cap = self.settings['visit_speed']
        vz = self.vertical(cap)
        if math.hypot(ex, ey) > self.settings['arrive_tolerance']:
            self.dwell_since = None
            return (clamp(VISIT_GAIN*ex, cap), clamp(VISIT_GAIN*ey, cap), vz, 0.0), 'VARRENDO'
        # Na ponta da faixa: parado, lendo o detector por `dwell_s`. Sem
        # calor, a proxima. O streak em transito tambem vale (o `if` acima).
        self.dwell_since = self.dwell_since or time.monotonic()
        if time.monotonic()-self.dwell_since >= self.settings['dwell_s']:
            self.visited.append(self.visiting)
            self.visiting += 1
            self.dwell_since = None
            return (0.0, 0.0, vz, 0.0), 'PONTA_FRIA'
        return (0.0, 0.0, vz, 0.0), 'LENDO_PONTA'

    def centre(self):
        if self.release_state == 'RELEASED':
            self.advance('done')
            return (0.0, 0.0, 0.0, 0.0), 'CONE_SOLTO'
        if not self.fresh_single():
            self.lost_since = self.lost_since or time.monotonic()
            if time.monotonic()-self.lost_since >= self.settings['lost_timeout']:
                self.lost_since = None
                self.streak = 0
                # Volta a `search` sem replanejar: a caixa atual continua a
                # ser a suspeita; `advance` reposiciona a origem, entao os
                # alvos sao reexpressos nela antes.
                self.targets = [self.retarget(t) for t in self.targets]
                self.advance('search')
                return (0.0, 0.0, 0.0, 0.0), 'PERDIDA'
            vz = self.vertical(self.settings['max_centre_speed'])
            return (0.0, 0.0, vz, 0.0), 'AGUARDANDO_DETECCAO'
        self.lost_since = None
        if self.image_size is None or self.focal is None:
            return (0.0, 0.0, 0.0, 0.0), 'SEM_CAMERA_INFO'
        if not self.height_fresh():
            return (0.0, 0.0, 0.0, 0.0), 'SEM_RANGEFINDER'
        width, height_px = self.image_size
        candidate = self.candidates[0]
        self.centre_error_px = list(candidate['centre_px'])
        # Mesmo alvo da guarda: o pixel onde o cone cai, nao o centro do
        # quadro (o cone fica 13 cm a direita da camera; run 20260914T163949
        # soltou 14 cm ao lado da caixa centralizando a camera).
        x_body, y_body = ground_offset(
            candidate['centre_px'], width, height_px, self.focal, self.height)
        x_body += self.settings['drop_back_m']
        y_body += self.settings['drop_right_m']
        self.ground_error_m = (x_body, y_body)
        gain, cap = self.settings['centre_gain'], self.settings['max_centre_speed']
        vx = clamp(gain*x_body, cap)
        vy = clamp(gain*y_body, cap)
        vz = self.vertical(cap)
        return (vx, vy, vz, 0.0), 'CENTRALIZANDO'


def _stamp_seconds(stamp):
    return stamp.sec + stamp.nanosec / 1e9
