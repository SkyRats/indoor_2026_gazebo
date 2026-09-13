"""Pure decision policy for the bar-crossing behaviour. No rclpy/msgs here.

`bar_cross.py` is the ROS node: it declares parameters, wires
publishers/subscriptions, deserialises messages and calls into
`BarCrossPolicy` for every decision. This module never imports `rclpy` or any
message package, so its tests run without ROS installed (see
`tests/unit/test_bar_cross_policy.py`).

The node mixes this class in (`class BarCross(Base, BarCrossPolicy)`), so the
methods below run with the *same* `self` as the node: `self.settings`,
`self.stage`, `self.bar`, `self.odom`, etc. are the very attributes the node's
callbacks (`on_bars`, `on_odom`, `on_scan`, ...) set on the shared instance.
`self.now()`/`self.healthy()` resolve to the node's ROS-clock/health-supervisor
implementations through MRO in production, and to the trivial defaults defined
here when the policy is exercised on its own in tests.
"""
import json
import math
import time

from ..safety.corridor import scan_corridor
from ..perception.bar_geometry import BAR_PARALLAX_MAX_SIGMA_H_M
from ..perception.window_geometry import window_handover_complete

#: Ordem dos estagios. Parar antes do fim e o caso normal em bancada, igual
#: ao `window_traverse`: cada etapa produz o numero que a seguinte precisa.
STAGES = ('waiting', 'approach', 'climb', 'over', 'descend', 'done')


def _stamp_seconds(stamp):
    return stamp.sec + stamp.nanosec / 1e9


def clamp(value, limit):
    return max(-limit, min(limit, value))


def clearance_consensus(visual, lidar, odom):
    """Two-of-three clearance, with any fresh contradiction blocking release."""
    evidence = {'visual': visual, 'lidar': lidar, 'odom': odom}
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

    def __init__(self, settings, stop_stage):
        if stop_stage not in STAGES:
            raise ValueError('stop_stage desconhecido: '+str(stop_stage))
        self.settings = settings
        self.stop_stage = stop_stage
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
        self.bar_stamp = -math.inf
        self.bar_top_z = None
        self.bar_top_source = None
        self.bar_top_uncertainty_m = None
        self.bar_tracking_state = 'UNSEEN'
        self.visual_clear_stamp = None
        self.last_clearance_reason = 'nao_avaliado'
        self.last_clearance_evidence = {}
        self.blocked_at = None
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
        """A barra mais alta publicada, com a altura do topo quando medida."""
        try:
            data = json.loads(msg.data)
            stamp = float(data['stamp'])
            if (data['frame_id'] != 'odom' or data['schema_version'] != 1
                    or not self.bar_stamp < stamp <= self.now()+.05):
                return
            found = data['bars']
            tracking = data.get('tracker', {})
            tracking_state = data.get('tracking_state',
                                      tracking.get('tracking_state', 'UNSEEN'))
        except (ValueError, KeyError, TypeError):
            return
        self.bar_at = time.monotonic()
        self.bar_stamp = stamp
        self.bar_tracking_state = tracking_state
        clear_stamp = tracking.get('clearance_stamp')
        self.visual_clear_stamp = (None if clear_stamp is None else float(clear_stamp))
        remembered = tracking.get('last_top_point')
        if remembered and all(math.isfinite(float(v)) for v in remembered):
            self.bar_top_z = float(remembered[2])
            self.bar_top_source = tracking.get('last_top_source')
            self.bar_top_uncertainty_m = tracking.get('last_top_uncertainty_m')
        if not found:
            return
        # A lista ja vem com a faixa mais alta primeiro (ADR 0016): subir
        # acima da coisa mais alta do caminho livra tambem o que esta abaixo.
        self.bar = found[0]
        point = self.bar.get('top_point')
        if point and all(math.isfinite(v) for v in point):
            self.bar_top_z = float(point[2])
            # 'depth'|'climb_parallax'|None (legado, sem o campo). So a
            # depth media diretamente; paralaxe carrega incerteza (ADR 0018).
            self.bar_top_source = self.bar.get('range_source')
            self.bar_top_uncertainty_m = self.bar.get('top_height_uncertainty_m')

    # ---- estado ---------------------------------------------------------

    def baton(self):
        return time.monotonic()-self.baton_at < self.settings['baton_timeout']

    def fresh_bar(self):
        return (self.bar is not None
                and time.monotonic()-self.bar_at < self.settings['detection_timeout'])

    def visual_clearance(self):
        """True/False/None: cleared, contradicted by a track, or unavailable."""
        if not self.fresh_bar():
            return None
        if (self.bar_tracking_state == 'CLEARED_VISUAL'
                and self.visual_clear_stamp is not None
                and 0 <= self.now()-self.visual_clear_stamp
                < self.settings['detection_timeout']):
            return True
        if self.bar_tracking_state in ('TRACKED', 'EXITING_BOTTOM'):
            return False
        return None

    def odom_clearance(self):
        """True/None: corpo passou do topo em odom com folga, ou sem topo.

        Sem topo medido isto e `None` — indisponivel, como sempre foi (o
        LiDAR decide sozinho, ADR 0016). Com topo por paralaxe de subida
        (`bar_top_source == 'climb_parallax'`), a folga cresce por `2*sigma_H`
        (ADR 0018): a incerteza da triangulacao entra no mesmo orcamento que a
        folga vertical do perfil, em vez de ser ignorada. Uma incerteza maior
        que o teto que a propria triangulacao aceita para publicar (nao devia
        acontecer, mas o campo e de outro no) tambem devolve indisponivel —
        nao uma contradicao: uma medida ruim nao deve vetar as outras duas.
        """
        if self.bar_top_z is None:
            return None
        margin = self.settings['vertical_clearance']
        if self.bar_top_source == 'climb_parallax':
            sigma_h = self.bar_top_uncertainty_m
            if (sigma_h is None or not math.isfinite(sigma_h)
                    or sigma_h > BAR_PARALLAX_MAX_SIGMA_H_M):
                return None
            margin = margin+2*sigma_h
        return self.altitude() >= self.bar_top_z+margin

    def corridor(self):
        """Metros livres no caminho a frente, ou None se a varredura nao serve.

        Sempre na direcao de viagem, e nao na comandada: durante a subida o
        comando e vertical e o minimo global devolveria o painel que ficou
        para tras.
        """
        if (self.scan is None
                or time.monotonic()-self.scan_at >= self.settings['lidar_max_age']
                or not 0 <= self.now()-self.scan_stamp < self.settings['lidar_max_age']):
            return None
        return scan_corridor(self.scan, 1.0, 0.0, self.settings['corridor_radius'],
                             start=self.settings['corridor_radius'])

    def altitude(self):
        return self.odom.pose.pose.position.z

    def travelled(self):
        """Avanco desde o inicio do estagio, projetado no rumo daquele instante."""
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
        """Dwell sobre uma condicao; devolve se ela se manteve tempo bastante."""
        self.stable_since = (self.stable_since or time.monotonic()) if good else None
        return (self.stable_since is not None
                and time.monotonic()-self.stable_since >= self.settings['clear_dwell'])

    # ---- laco -----------------------------------------------------------

    def step(self):
        """Gate + decision for one control tick. I/O (publish) is the node's job."""
        if not self.enabled or not self.flight_ready():
            self.stable_since = None
            return None, 'HOLD'
        return self.behave()

    def behave(self):
        if self.abort is not None:
            return (0.0, 0.0, 0.0, 0.0), self.abort
        stop = STAGES.index(self.stop_stage)
        if self.stage == 'done' or STAGES.index(self.stage) > stop:
            return (0.0, 0.0, 0.0, 0.0), 'PARADO'
        if self.stage == 'waiting':
            # Propor zero aqui disputaria a autoridade com a janela, que ainda
            # esta atravessando. Nao propor e o unico jeito de esperar.
            if not self.baton() or STAGES.index('approach') > stop:
                return None, 'AGUARDANDO_JANELA'
            self.advance('approach')
        # Daqui para baixo o veiculo ja e nosso, e zero significa pare.
        if time.monotonic()-self.entered > self.settings['stage_timeout']:
            return self.give_up(f'ESTOURO_{self.stage.upper()}')
        ahead = self.corridor()
        if ahead is None and self.stage != 'climb':
            self.stable_since = None
            return (0.0, 0.0, 0.0, 0.0), 'LIDAR_VELHO'
        return getattr(self, self.stage)(ahead)

    def give_up(self, reason):
        self.abort = reason
        self.stable_since = None
        return (0.0, 0.0, 0.0, 0.0), reason

    def blocking_class(self, ahead):
        """A cor do que esta **fechando o corredor**, ou None se nao se sabe.

        Perguntar 'ha algo azul na cena?' e a pergunta errada, e custou um
        aborto: a travessa de cima da janela azul e uma barra azul legitima
        aos olhos do detector, e ela fica no portao que este comportamento
        precisa atravessar antes de chegar na barra. O que decide a manobra e
        a cor **do obstaculo que esta no caminho**, e obstaculo no caminho tem
        distancia: a do corredor.
        """
        if not self.fresh_bar() or self.bar.get('range_m') is None:
            return None
        if abs(self.bar['range_m']-ahead) > self.settings['bar_range_match']:
            return None
        return self.bar.get('class')

    def approach(self, ahead):
        """Avanca devagar ate a barra estar a `standoff` do corpo."""
        if self.blocking_class(ahead) == 'blue':
            # Barra azul pede o contrario desta manobra. Recusar e melhor que
            # supor: a missao pontua por passar do lado certo.
            return self.give_up('BARRA_AZUL')
        if ahead > self.settings['detection_range']:
            if self.travelled() > self.settings['search_distance']:
                return self.give_up('BARRA_NAO_ENCONTRADA')
            return (self.settings['approach_speed'], 0.0, 0.0, 0.0), 'PROCURANDO'
        self.blocked_at = ahead
        error = ahead-self.settings['standoff']
        if self.hold(abs(error) <= self.settings['distance_tolerance']):
            self.entry_altitude = self.altitude()
            self.advance('climb')
            return (0.0, 0.0, 0.0, 0.0), 'PRONTO_PARA_SUBIR'
        return ((clamp(.6*error, self.settings['approach_speed']), 0.0, 0.0, 0.0),
                'APROXIMANDO')

    def climb(self, ahead):
        """Sobe ate duas de tres evidencias recentes concordarem, sem contradicao."""
        ceiling = self.settings['max_altitude']-self.settings['ceiling_margin']
        # `blocked_at` e a distancia em que a barra foi vista fechando o
        # caminho. Sem essa referencia, "aberto" nao significa nada: um
        # corredor que nunca esteve fechado ja estava aberto.
        lidar_cleared = (None if ahead is None or self.blocked_at is None else
                         ahead >= self.blocked_at+self.settings['clear_margin'])
        odom_cleared = self.odom_clearance()
        visual_cleared = self.visual_clearance()
        allowed, reason, positives, contradictions = clearance_consensus(
            visual_cleared, lidar_cleared, odom_cleared)
        self.last_clearance_reason = reason
        self.last_clearance_evidence = {
            'visual_cleared': visual_cleared,
            'lidar_cleared': lidar_cleared,
            'odom_cleared': odom_cleared,
            'positive': positives,
            'contradictory': contradictions,
        }
        if self.hold(allowed):
            self.advance('over')
            return (0.0, 0.0, 0.0, 0.0), 'CONSENSO_2_DE_3'
        if self.altitude() >= ceiling:
            if allowed:
                return (0.0, 0.0, 0.0, 0.0), 'SEGURANDO_CONSENSO_NO_TETO'
            return self.give_up('TETO_SEM_LIBERAR')
        note = ('SUBINDO_CONTRADICAO' if contradictions else
                'SUBINDO_AGUARDANDO_CONSENSO')
        return (0.0, 0.0, self.settings['climb_speed'], 0.0), note

    def over(self, ahead):
        """Avanca por cima. Se o caminho fechar de novo, volta a subir."""
        if (self.blocked_at is not None
                and ahead < self.blocked_at+self.settings['clear_margin']):
            # Altura perdida no meio da passagem: subir de novo e a resposta,
            # e ela precisa vir antes de continuar avancando.
            self.advance('climb')
            return (0.0, 0.0, 0.0, 0.0), 'CAMINHO_FECHOU'
        if self.travelled() >= self.settings['over_distance']:
            self.advance('descend')
            return (0.0, 0.0, 0.0, 0.0), 'PASSOU'
        return (self.settings['crossing_speed'], 0.0, 0.0, 0.0), 'PASSANDO'

    def descend(self, ahead):
        """Volta a altura de entrada. Quem protege a descida e o rangefinder."""
        if self.entry_altitude is None:
            self.advance('done')
            return (0.0, 0.0, 0.0, 0.0), 'SEM_ALTURA_DE_ENTRADA'
        error = self.entry_altitude-self.altitude()
        if abs(error) <= self.settings['altitude_tolerance']:
            self.advance('done')
            return (0.0, 0.0, 0.0, 0.0), 'NA_ALTURA'
        return ((0.0, 0.0, clamp(.6*error, self.settings['descend_speed']), 0.0),
                'DESCENDO')
