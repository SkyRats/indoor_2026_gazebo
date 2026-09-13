"""Pure decision policy for the window-crossing behaviour. No rclpy/msgs here.

`window_traverse.py` is the ROS node: it declares parameters, wires
publishers/subscriptions, deserialises messages and calls into
`WindowTraversePolicy` for every decision. This module never imports `rclpy`
or any message package, so its tests run without ROS installed (see
`tests/unit/test_window_traverse_policy.py`).

The node mixes this class in
(`class WindowTraverse(Base, WindowTraversePolicy)`), so the methods below run
with the *same* `self` as the node: `self.settings`, `self.stage`,
`self.passage`, `self.odom`, etc. are the very attributes the node's
callbacks (`on_window_track`, `on_odom`, ...) set on the shared instance.
`self.now()`/`self.healthy()` resolve to the node's ROS-clock/health-supervisor
implementations through MRO in production, and to the trivial defaults defined
here when the policy is exercised on its own in tests.
"""
import collections
import json
import math
import time

#: Ordem dos estagios. Parar antes do fim e o caso normal em bancada.
STAGES = ('hover', 'align', 'approach', 'traverse', 'done')


def _stamp_seconds(stamp):
    return stamp.sec + stamp.nanosec / 1e9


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


class WindowTraversePolicy:
    """Everything about *when to do what*; nothing about how it gets there."""

    def __init__(self, settings, stop_stage, handover):
        if stop_stage not in STAGES:
            raise ValueError('stop_stage desconhecido: '+str(stop_stage))
        self.settings = settings
        self.stop_stage = stop_stage
        self.handover = handover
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
        self.measurement_stamp = -math.inf
        self.tracking_state = 'SEARCH_PANEL'
        self.measurement_source = 'NONE'
        self.target_id = None
        self.track_uncertainty = math.inf
        self.committed = False
        self.plane_center = self.plane_normal = None
        self.stable_since = None
        self.segment_start = self.segment_direction = None
        self.segment_length = None
        self.completed = []
        self.candidates = 0
        self.rejected = collections.Counter()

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
            response.success, response.message = False, 'exige GUIDED em voo, saude e odometria recentes'
            return response
        self.enabled = request.data
        response.success, response.message = True, 'habilitado' if request.data else 'desabilitado'
        return response

    def on_window_track(self, msg):
        """Consume the perception lock; target_id can never change afterward."""
        try:
            data = json.loads(msg.data)
            stamp = float(data['stamp'])
            if (data['frame_id'] != 'odom' or data['schema_version'] != 1
                    or not self.passage_stamp < stamp <= self.now()+.05
                    or self.now()-stamp >= self.settings['detection_timeout']):
                self.rejected['carimbo'] += 1
                return
            state = data['tracking_state']
            source = data.get('measurement_source', 'NONE')
            target_id = data.get('target_id')
            if target_id is None:
                self.rejected['sem_lock'] += 1
                self.passage_stamp = stamp
                return
            if self.target_id is None:
                if state != 'GEOMETRY_LOCKED' or source != 'GEOMETRY':
                    self.rejected['aquisicao_sem_geometria'] += 1
                    self.passage_stamp = stamp
                    return
            elif target_id != self.target_id:
                self.rejected['troca_de_target_id'] += 1
                self.passage_stamp = stamp
                return
            center, camera, normal = data['center'], data['center_camera'], data['normal']
            if not (len(center) == len(camera) == len(normal) == 3
                    and all(math.isfinite(float(v)) for v in [*center, *camera, *normal])):
                self.rejected['numerico'] += 1
                return
            distance = float(data.get('distance_m', math.dist((0, 0, 0), camera)))
            if self.target_id is None and not 0 < distance <= self.settings['acquisition_range']:
                self.rejected['fora_de_alcance'] += 1
                return
            measurement_stamp = data.get('measurement_stamp')
            if measurement_stamp is not None:
                measurement_stamp = float(measurement_stamp)
                if not self.measurement_stamp <= measurement_stamp <= stamp:
                    self.rejected['carimbo_medicao'] += 1
                    return
        except (ValueError, KeyError, TypeError):
            self.rejected['malformada'] += 1
            return
        self.target_id = int(target_id) if self.target_id is None else self.target_id
        if self.target is None:
            self.target = list(center)
            self.plane_center = list(center)
            self.plane_normal = list(normal)
        self.passage = data
        self.passage['distance_m'] = distance
        self.tracking_state = state
        self.measurement_source = source
        self.track_uncertainty = float(data.get('center_uncertainty_m', math.inf))
        self.passage_at = time.monotonic()
        self.passage_stamp = stamp
        if measurement_stamp is not None:
            self.measurement_stamp = measurement_stamp

    # Compatibility for pure callers during migration; the ROS subscription is
    # exclusively /perception/window_track.
    on_passages = on_window_track

    def fresh(self):
        return (self.passage is not None
                and self.tracking_state in ('GEOMETRY_LOCKED', 'FRAME_TRACKED')
                and self.measurement_source in ('GEOMETRY', 'FRAME')
                and time.monotonic()-self.passage_at < self.settings['detection_timeout']
                and -.05 <= self.now()-self.measurement_stamp
                < self.settings['detection_timeout'])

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
                return -x, -y, z, self.measurement_source
        measurement_gap = self.now()-self.measurement_stamp
        uncertainty_limit = max(self.settings['lateral_tolerance'],
                                self.settings['vertical_tolerance'])
        if (self.passage is not None and self.tracking_state == 'ODOM_COAST'
                and 0 <= measurement_gap <= self.settings['coast_timeout']
                and self.track_uncertainty <= uncertainty_limit):
            x, y, z = self.passage['center_camera']
            if z > .05:
                return -x, -y, z, 'ODOM'
        if (self.target is None or self.odom is None
                or time.monotonic()-self.odom_at > .5
                or not 0 <= measurement_gap <= self.settings['coast_timeout']
                or self.track_uncertainty > uncertainty_limit):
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

    # ---- laco -----------------------------------------------------------

    def step(self):
        """Gate + decision for one control tick. I/O (publish) is the node's job."""
        now = time.monotonic()
        elapsed = 0.0 if self.last_tick is None else now-self.last_tick
        self.last_tick = now
        # Invariante 3: condicao desconhecida e insegura. Sem supervisor
        # recente e NOMINAL o no nao propoe nada, e o arbitro cai no envelope.
        if not self.enabled or not self.flight_ready():
            self.stable_since = None
            return None, 'HOLD'
        return self.behave(elapsed)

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
            if held and source in ('GEOMETRY', 'FRAME'):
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
            visual = source in ('GEOMETRY', 'FRAME')
            return (vx, vy, vz, 0.0), note if visual else note+'_ODOM'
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
        center = self.plane_center or self.passage['center']
        normal = list(self.plane_normal or [center[0]-self.segment_start[0],
                                            center[1]-self.segment_start[1], 0.0])
        length = math.hypot(normal[0], normal[1])
        if length < 1e-6:
            delta = [center[0]-self.segment_start[0],
                     center[1]-self.segment_start[1]]
            length = math.hypot(*delta)
            normal = [delta[0], delta[1], 0.0]
        direction = [normal[0]/length, normal[1]/length, 0.0]
        delta_to_plane = [center[0]-self.segment_start[0],
                          center[1]-self.segment_start[1]]
        if delta_to_plane[0]*direction[0]+delta_to_plane[1]*direction[1] < 0:
            direction = [-direction[0], -direction[1], 0.0]
        distance = (delta_to_plane[0]*direction[0]
                    + delta_to_plane[1]*direction[1])
        self.segment_direction = tuple(direction)
        self.segment_length = distance+self.settings['blind_distance']
        self.blind_from = distance
        self.committed = True
