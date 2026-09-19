"""Politica pura da entrada no percurso. Sem rclpy, sem I/O.

No Rulebook V5 a decolagem fica na passagem lateral esquerda: o eixo do
percurso esta 2,3 m a direita da plataforma e o painel de janelas 1 so 0,5 m
a frente dela (docs/rulebook_v5_arena.md). Antes de a janela poder ser
alinhada o veiculo precisa chegar diante dela, e um pouco para tras, para o
painel caber no quadro da camera frontal.

Este comportamento faz so isso, por odometria, e nada mais:

* `waiting` - habilitado e em voo, marca a pose atual como origem.
* `transit` - vai ate o ponto `right_m` a direita e `back_m` atras da origem,
  no frame da origem (a guinada da decolagem), segurando essa guinada; chega
  quando o erro fica dentro de `arrive_tolerance` por `settle_s` seguidos.
* `done` - **cala**. Quem assume e o `window_traverse`, que publica na mesma
  fonte (`precision`): zeros daqui disputariam o veiculo com ele.

Propoe, nunca comanda; a altura nao e tocada (vz = 0 deixa o autopiloto
segurar a da decolagem).
"""
import math
import time

STAGES = ('waiting', 'transit', 'done')

#: P sobre o erro de posicao (odom). A forma nao varia; o teto (`speed`) sim.
POSITION_GAIN = 0.8
#: P sobre o erro de guinada, com teto fixo: e so para nao derivar durante o
#: deslocamento lateral, nao uma manobra.
YAW_GAIN = 0.8
YAW_RATE_CAP = 0.3


def clamp(value, limit):
    return max(-limit, min(limit, value))


def yaw_of(orientation):
    q = orientation
    return math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


class CourseEntryPolicy:
    """Everything about *when to do what*; nothing about how it gets there."""

    def __init__(self, settings):
        self.settings = settings
        self.stage = 'waiting'
        self.entered = time.monotonic()
        self.enabled = False
        self.abort = None
        self.completed = []
        self.stable_since = None
        self.ap = None
        self.ap_at = self.odom_at = -math.inf
        self.odom = None
        self.origin = None
        self.target = None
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

    # ---- estado -----------------------------------------------------------

    def advance(self, stage):
        if self.stage not in self.completed and self.stage != 'waiting':
            self.completed.append(self.stage)
        self.stage = stage
        self.entered = time.monotonic()
        self.stable_since = None

    def mark_origin(self):
        """Origem e alvo no frame `odom`: `right_m` a direita e `back_m` atras
        da pose de agora, medidos na guinada de agora."""
        p = self.odom.pose.pose.position
        yaw = yaw_of(self.odom.pose.pose.orientation)
        cos, sin = math.cos(yaw), math.sin(yaw)
        ahead, left = -self.settings['back_m'], -self.settings['right_m']
        self.origin = (p.x, p.y, yaw)
        self.target = (p.x+ahead*cos-left*sin, p.y+ahead*sin+left*cos)

    def give_up(self, reason):
        self.abort = reason
        self.stable_since = None
        return (0.0, 0.0, 0.0, 0.0), reason

    # ---- laco -------------------------------------------------------------

    def step(self):
        if not self.enabled or not self.flight_ready():
            self.stable_since = None
            return None, 'HOLD'
        return self.behave()

    def behave(self):
        if self.abort is not None:
            return (0.0, 0.0, 0.0, 0.0), self.abort
        if self.stage == 'done':
            return None, 'ENTREGUE'
        if self.stage == 'waiting':
            self.mark_origin()
            self.advance('transit')
        if time.monotonic()-self.entered > self.settings['stage_timeout']:
            return self.give_up('ESTOURO_TRANSIT')
        return self.transit()

    def transit(self):
        p = self.odom.pose.pose.position
        yaw = yaw_of(self.odom.pose.pose.orientation)
        ex, ey = self.target[0]-p.x, self.target[1]-p.y
        cos, sin = math.cos(yaw), math.sin(yaw)
        ahead, left = ex*cos+ey*sin, -ex*sin+ey*cos
        self.error_m = (ahead, left)
        yaw_rate = clamp(YAW_GAIN*wrap(self.origin[2]-yaw), YAW_RATE_CAP)
        if math.hypot(ahead, left) <= self.settings['arrive_tolerance']:
            self.stable_since = self.stable_since or time.monotonic()
            if time.monotonic()-self.stable_since >= self.settings['settle_s']:
                self.advance('done')
                return (0.0, 0.0, 0.0, 0.0), 'DIANTE_DA_JANELA'
            return (0.0, 0.0, 0.0, yaw_rate), 'ASSENTANDO'
        self.stable_since = None
        cap = self.settings['speed']
        return (clamp(POSITION_GAIN*ahead, cap), clamp(POSITION_GAIN*left, cap),
                0.0, yaw_rate), 'INDO_PARA_O_PERCURSO'


def _stamp_seconds(stamp):
    return stamp.sec + stamp.nanosec / 1e9
