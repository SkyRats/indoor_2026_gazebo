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

from .handover import room_crossing_requested, tubes_handover_complete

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
        self.crossings = 0
        #: Histerese do veto vertical (ver `behave`): entra ao passar de
        #: `vertical_tolerance`, so sai abaixo da metade. Sem isto o veto
        #: batia na borda da tolerancia e ALTURA_FORA saiu em 98 de ~430
        #: ticks (run 20260914T025237) — o avanco parava e andava.
        self.vertical_blocked = False
        self.rearmed = False
        #: A sala escura (Missao 2) pede mais uma travessia; uma vez so.
        self.room_rearmed = False
        #: Cota em odom da ultima travessia: a janela seguinte e igual a esta
        #: (rulebook V4), e e dela que a busca rearmada parte. Sobrevive ao rearme.
        self.crossing_altitude = None

    def rearm(self):
        """Volta a `hover` para a janela seguinte; o alvo anterior deixa de existir.

        O lock e por janela, nao por voo: `target_id` nunca muda enquanto uma
        travessia esta em curso, mas a segunda janela e outro alvo, com outro
        id vindo do tracker (que e liberado pelo mesmo bastao, em
        `window_rgbd`). Tudo o que descrevia a janela anterior volta ao estado
        inicial; `crossings` e o unico historico que sobrevive.
        """
        self.stage = 'hover'
        self.entered = time.monotonic()
        self.passage = None
        self.passage_at = -math.inf
        self.blind_from = None
        self.travelled = 0.0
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
        self.rearmed = True
        #: De onde a busca rearmada comecou a recuar (ver `behave`, hover).
        self.search_origin = None

    def on_tubes(self, msg):
        """O bastao de volta: a passagem pelos tubos entregou, ha outra janela a frente."""
        try:
            data = json.loads(msg.data)
        except ValueError:
            return
        if not self.rearmed and self.stage == 'done' and tubes_handover_complete(data):
            self.rearm()

    def on_room(self, msg):
        """O pedido da sala escura: mais uma janela azul a frente, atravessada
        como as do percurso. Se este no ainda nao atravessou nada (voo so da
        Missao 2) nao ha o que rearmar: a primeira travessia ja e esta."""
        try:
            data = json.loads(msg.data)
        except ValueError:
            return
        if not self.room_rearmed and room_crossing_requested(data):
            self.room_rearmed = True
            if self.stage == 'done':
                self.rearm()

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
            self.candidates = int(data.get('candidates', 0))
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
                self.rejected['aquisicao_sem_geometria'] += 1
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
        # A mesma correcao lateral da camera (`lateral_bias_m`, ver `offset`)
        # vale para o centro em odom: sem ela o alvo em odom ficava 7 cm a
        # direita do alvo da camera, e a linha do trecho cego (do ponto de
        # commit, ja corrigido, ao centro em odom, nao corrigido) saia em
        # diagonal — no run 20260914T165649 o veiculo cruzou o plano da
        # janela 1 a y=-0.65 com vy saturado para a direita.
        center = self.biased(center)
        if self.target is None:
            self.target = list(center)
            self.plane_center = list(center)
            self.plane_normal = list(normal)
        elif state == 'GEOMETRY_LOCKED' and source == 'GEOMETRY':
            # A referencia e a posicao do vao em odom; a camera, enquanto mede
            # geometria de verdade, so a refina. Filtro curto: uma medida nao
            # arrasta o alvo, dez convergem.
            self.target = [.7*t+.3*float(c) for t, c in zip(self.target, center)]
            self.plane_center = list(self.target)
            self.plane_normal = [.7*n+.3*float(v) for n, v in zip(self.plane_normal, normal)]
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

    def biased(self, center):
        """Centro em odom deslocado `lateral_bias_m` para a esquerda do corpo."""
        bias = self.settings['lateral_bias_m']
        if not bias or self.odom is None:
            return [float(c) for c in center]
        q = self.odom.pose.pose.orientation
        yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        cx, cy, cz = (float(c) for c in center)
        return [cx-bias*math.sin(yaw), cy+bias*math.cos(yaw), cz]

    def offset(self):
        """Alvo em metros no corpo: (lateral, vertical, frente) e a origem.

        A referencia e uma **posicao**: o centro do vao em `odom`, travado na
        aquisicao e refinado pela camera enquanto ela mede geometria. Com
        deteccao fresca o erro vem da camera (mais preciso de perto); sem
        ela, da odometria contra o mesmo alvo — sem prazo. A janela e um
        marco estatico: uma piscada nao apaga onde ela esta, e um silencio
        longo tambem nao. Antes o silencio expirava em `coast_timeout` e o
        veiculo parava "para nao adivinhar"; com o alvo medido nao ha o que
        adivinhar, e ficar sem referencia custou 24 cm de deriva no plano do
        vao (run 20260913T053754). O que continua exigindo camera e
        *fechar* um estagio (ver `behave`), nunca o rumo.
        """
        if self.fresh():
            x, y, z = self.passage['center_camera']
            # Comprometido e a menos de `standoff` do plano, a camera ve so
            # um pedaco da moldura: no run 20260913T060824 ela "reachou" a
            # janela a 0.23 m com 34 graus de rumo e o comportamento empurrou
            # o veiculo de lado contra a borda. Dali em diante a referencia e
            # a posicao em odom, que nao muda com o que entra no quadro.
            near_plane = self.committed and z <= self.settings['standoff']
            if z > 0.05 and not near_plane:
                # `center_camera` e no frame optico da camera, nao do corpo,
                # e o comportamento centraliza a CAMERA no vao. A camera esta
                # 0.032 m a esquerda do base_link (TF) e a medida ainda traz
                # um residuo: com o detector dizendo "centrado" (|lat| < 1 cm)
                # a verdade do Gazebo deu o corpo 6-9 cm a direita do centro
                # do vao no fim de cada aproximacao (runs 20260914T035040,
                # 161805 e 164726, nas duas janelas). No run 164726 esses 9 cm
                # mais a deriva cega fecharam o corredor no plano da janela 2
                # e o veiculo bateu na moldura. `lateral_bias_m` e a correcao
                # medida, a esquerda; a parte alem dos 0.032 da TF nao tem
                # causa provada (hipotese: borda direita do vao engordada pelo
                # SGBM), e a fonte disso segue em aberto.
                return (-x+self.settings['lateral_bias_m'], -y+self.settings['vertical_bias_m'],
                        z, self.measurement_source)
        if (self.target is None or self.odom is None
                or time.monotonic()-self.odom_at > .5):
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
        return (lateral, self.target[2]-pose.position.z+self.settings['vertical_bias_m'],
                forward, 'ODOM')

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
        self.search_origin = None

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
            elif self.rearmed and self.crossing_altitude is not None and self.odom is not None:
                # Rearmada, a busca parte da cota da travessia anterior: a
                # janela seguinte e igual a ela. Run 20260913T192629: o desvio
                # dos tubos entregou a 1.0 m e a 0.95 m do painel; dali a
                # camera via a abertura (1.35-1.85 m) cortada pela borda de
                # cima do quadro, e 160 s de PAIRANDO nao acharam painel.
                error = self.crossing_altitude-self.position()[2]
                if abs(error) > self.settings['vertical_tolerance']:
                    vz = max(-self.settings['max_vertical_speed'],
                             min(self.settings['max_vertical_speed'],
                                 self.settings['align_gain']*error))
                    return (0.0, 0.0, vz, 0.0), 'SUBINDO_PARA_BUSCA'
                # Na cota e sem deteccao: recua devagar, por odom, ate
                # `search_retreat_m`. Arena cotada (ADR 0022): os tubos
                # entregam a ~0.65 m do painel da janela 2 e dali a camera ve
                # so a moldura (no_front_panel_candidate, run 20260914T234621,
                # 60 s pairando); a ~1.0 m o painel volta ao quadro.
                here = self.position()
                origin = getattr(self, 'search_origin', None)
                if origin is None:
                    self.search_origin = origin = here
                retreated = math.hypot(here[0]-origin[0], here[1]-origin[1])
                if retreated < self.settings['search_retreat_m']:
                    return (-0.5*self.settings['approach_speed'], 0.0, 0.0, 0.0), 'RECUANDO_PARA_VER'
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
                self.crossings += 1
                self.crossing_altitude = position[2]
                self.advance('done')
                return (0.0, 0.0, 0.0, 0.0), 'ATRAVESSOU_ODOM'
            # No time integration: a veto by the shield cannot look like progress.
            if not self.fresh():
                # Cego, mas nao a deriva: segura a lateral pela odometria, na
                # linha do inicio do segmento ao centro do vao. Medido no run
                # 20260913T053754: 70 s parado no plano da janela, com o erro
                # lateral indo de 7 para 24 cm enquanto o escudo vetava o
                # avanco contra a moldura — e nada corrigia de lado.
                return (self.settings['crossing_speed'], self.blind_lateral(), 0.0, 0.0), 'CEGO_ODOM'
        target = self.offset()
        if target is None:
            # Silencio longo demais para extrapolar: parar, nao adivinhar.
            self.stable_since = None
            return (0.0, 0.0, 0.0, 0.0), 'JANELA_PERDIDA'
        lateral, vertical, distance, source = target
        limit = self.settings['max_lateral_speed']
        gain = self.settings['align_gain']
        damping = self.settings['lateral_damping']
        # Velocidade medida do corpo (odom, eixos base_link: x frente, y
        # esquerda, z cima). Sem odometria recente nao ha o que amortecer;
        # o termo cai para zero e a formula volta ao P puro de antes.
        vy_medido = vz_medido = 0.0
        if self.odom is not None:
            twist = getattr(self.odom, 'twist', None)
            if twist is not None:
                linear = twist.twist.linear
                vy_medido, vz_medido = linear.y, linear.z
        # P puro em posicao sobre uma malha de velocidade do autopiloto que
        # atrasa cacava o alvo: erro lateral com desvio-padrao 26 mm, faixa
        # -74..+31 mm e 8 cruzamentos de zero em 495 amostras (run
        # 20260914T025237). O termo em velocidade medida freia a chegada
        # antes que ela ultrapasse — mais firme, ainda que mais devagar.
        #
        # Ganho sobre deslocamento em metros, nao sobre angulo: o mesmo erro
        # lateral vira um angulo maior conforme a janela se aproxima, entao
        # ganho angular cresce como 1/distancia justo no trecho sem margem.
        vy = max(-limit, min(limit, gain*lateral - damping*vy_medido))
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
        #
        # Mesmo amortecimento do lateral (nao ha `lateral_damping` e um
        # `vertical_damping` separados): a mesma malha de velocidade atrasada
        # que faz o lateral cacar o alvo faz o vertical tambem, e o sinal do
        # termo e o mesmo — subtrai a velocidade medida no eixo, freando a
        # chegada em vez de deixar o erro passar por zero e voltar.
        rise = self.settings['max_vertical_speed']
        vz = max(-rise, min(rise, gain*vertical - damping*vz_medido))
        # Tolerancia em metros, comparavel aos 133 mm de folga do vao. O teto
        # angular anterior, 0.02 rad, valia 30 mm a 1.5 m — mais apertado que
        # o ruido medido de 3.12 graus, entao o portao de avanco quase nunca
        # abria e o veiculo andava aos passinhos.
        aligned = abs(lateral) <= self.settings['lateral_tolerance']
        # Histerese no veto vertical: entra ao passar de `vertical_tolerance`,
        # so sai abaixo da metade dela. Sem isto o veto instantaneo na borda
        # da tolerancia (8 cm) fez ALTURA_FORA aparecer em 98 de ~430 ticks
        # do run 20260914T025237 — o avanco parava e andava a cada oscilacao
        # em torno da fronteira.
        if self.vertical_blocked:
            self.vertical_blocked = abs(vertical) > self.settings['vertical_tolerance']*0.5
        else:
            self.vertical_blocked = abs(vertical) > self.settings['vertical_tolerance']
        vertical_ok = not self.vertical_blocked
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
            # Longe, andar; perto, aproximar devagar. O mesmo ganho satura em
            # `cruise_speed` ate `slow_distance` do alvo e em `approach_speed`
            # dentro dela; o escudo continua freando pelo corredor.
            limit = (self.settings['cruise_speed'] if distance_error > self.settings['slow_distance']
                     else self.settings['approach_speed'])
            vx = max(-self.settings['approach_speed'], min(limit, .5*distance_error))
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
        # O mesmo veto, no eixo lateral. O escudo aceita ou recusa a proposta
        # inteira: com a borda do painel dentro do corredor, o avanco e
        # recusado e leva junto a correcao lateral que abriria o corredor —
        # medido no run 20260913T050058, 80 s parado a 0.67 m do vao, com
        # 21 cm de erro lateral. Corrigir primeiro, so de lado, passa pelo
        # escudo (o corredor lateral esta livre) e devolve o avanco.
        if not aligned:
            self.stable_since = None
            return (0.0, vy, 0.0, 0.0), 'RECENTRANDO'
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

    def blind_lateral(self):
        """Correcao lateral (corpo, esquerda +) para voltar a linha do segmento."""
        if self.segment_start is None or self.segment_direction is None:
            return 0.0
        px, py, _ = self.position()
        sx, sy, _ = self.segment_start
        dx, dy, _ = self.segment_direction
        # Deslocamento a esquerda da linha; o rumo do corpo e o do segmento.
        left = dx*(py-sy)-dy*(px-sx)
        limit = self.settings['max_lateral_speed']
        return max(-limit, min(limit, -self.settings['align_gain']*left))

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
