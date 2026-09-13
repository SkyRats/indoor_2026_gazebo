"""Verifica a pilha de simulacao e responde funcionou / nao funcionou.

Cada item vira uma linha do relatorio com o motivo. Um item que nao pode ser
executado no ambiente atual sai como "skipped", nunca como "pass": o teste
inteiro entao termina INCOMPLETE (codigo 2), porque afirmar integracao sem
evidencia e pior do que dizer que faltou evidencia.

Codigos de saida: 0 tudo passou, 1 alguma checagem falhou, 2 incompleto.
"""
import argparse
import os
import json
import math
import sys
import time
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from gazebo_msgs.msg import ModelStates
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Image, LaserScan, Range
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener
from tf2_msgs.msg import TFMessage
from ardupilot_msgs.msg import Status

PASS, FAIL, SKIP = 'pass', 'fail', 'skipped'

#: O gazebo_ros publica /clock em ClockQoS: best effort, profundidade 1. Um
#: subscriber reliable nao casa com ele e recebe zero mensagem em silencio.
CLOCK_QOS = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)

#: Topicos /ap/* que este repositorio publica. Nao servem de prova de que a
#: sessao XRCE subiu — sao nossos.
OWN_AP_TOPICS = {'/ap/tf', '/ap/cmd_vel'}

#: Ordem do relatorio. O nome e o que aparece em docs/runbook.md.
CHECKS = ('clock', 'gazebo', 'sitl', 'dds_session', 'ap_status', 'cameras',
          'lidar', 'rangefinder', 'odometry', 'single_odom_publisher',
          'tracking', 'odom_continuity', 'tf', 'single_odom_tf_publisher',
          'supervisor_state', 'single_cmd_publisher', 'no_duplicate_nodes',
          'external_nav_bridge', 'no_rtabmap_odom_dependency')


class SmokeCheck(Node):
    def __init__(self, skip, freshness=1.0):
        super().__init__('smoke_check')
        self.skip = set(skip)
        self.freshness = freshness
        self.received = {}
        self.stamps = {}
        self.token = os.environ.get('IMAV_RUN_TOKEN')
        self.proc_checked = 0.0
        self.process_names = set()
        self.seen = {}
        self.clock_values = []
        self.latest_clock = 0.0
        self.images = {}
        self.scan = None
        self.range = None
        self.odom = None
        self.odom_history = []
        self.localization_status = None
        self.tf_odom_base_publishers = set()
        self.state = None
        self.health = None
        self.status = None
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)

        self.create_subscription(TFMessage,'/ap/tf',self.on_vision,10)
        self.create_subscription(TFMessage, '/tf', self.on_tf, 10)
        self.create_subscription(Clock, '/clock', self.on_clock, CLOCK_QOS)
        self.create_subscription(ModelStates, '/model_states', self.mark('/model_states'), 10)
        self.create_subscription(Status, '/ap/status', self.on_status, qos_profile_sensor_data)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Range, '/range/down', self.on_range, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/localization/odom', self.on_odom, qos_profile_sensor_data)
        self.create_subscription(String, '/localization/status', self.on_localization_status, 10)
        self.create_subscription(String, '/autonomy/state', self.on_state, 10)
        self.create_subscription(String, '/autonomy/health', self.on_health, 10)
        self.create_subscription(TwistStamped, '/ap/cmd_vel', self.mark('/ap/cmd_vel'), qos_profile_sensor_data)
        for topic in ('/zed_mini/left/image_raw', '/zed_mini/right/image_raw',
                      '/down_cam/image_raw'):
            self.create_subscription(Image, topic, self.on_image(topic), qos_profile_sensor_data)

    def mark(self, topic):
        def handler(msg):
            self.seen[topic] = self.seen.get(topic, 0) + 1
            if hasattr(msg,'header'):
                stamp = msg.header.stamp.sec+msg.header.stamp.nanosec/1e9
                if stamp <= self.stamps.get(topic,-math.inf) or not -0.05 <= self.latest_clock-stamp < self.freshness:
                    return
                self.stamps[topic] = stamp
            self.received[topic] = time.monotonic()
        return handler

    def on_clock(self, msg):
        self.mark('/clock')(msg)
        stamp = msg.clock.sec + msg.clock.nanosec / 1e9
        if stamp <= self.latest_clock:
            self.received.pop('/clock',None)
        self.latest_clock = stamp
        if len(self.clock_values) < 4:
            self.clock_values.append(self.latest_clock)

    def on_status(self, msg):
        self.mark('/ap/status')(msg)
        self.status = msg

    def on_scan(self, msg):
        self.mark('/scan')(msg)
        self.scan = msg

    def on_range(self, msg):
        self.mark('/range/down')(msg)
        self.range = msg

    def on_odom(self, msg):
        self.mark('/localization/odom')(msg)
        self.odom = msg
        self.odom_history.append((
            msg.header.stamp.sec+msg.header.stamp.nanosec/1e9,
            msg.pose.pose.position.x, msg.pose.pose.position.y,
            msg.pose.pose.position.z, msg.pose.pose.orientation))
        self.odom_history = self.odom_history[-100:]

    def on_localization_status(self, msg):
        try:
            self.localization_status = json.loads(msg.data)
            self.received['/localization/status'] = time.monotonic()
        except (ValueError, TypeError):
            self.localization_status = None

    def on_tf(self, msg, info=None):
        if any(t.header.frame_id == 'odom' and t.child_frame_id == 'base_link'
               for t in msg.transforms):
            gid = getattr(info, 'publisher_gid', None)
            self.tf_odom_base_publishers.add(bytes(gid) if gid is not None else b'unknown')

    def on_state(self, msg):
        self.mark('/autonomy/state')(msg)
        self.state = msg.data

    def on_health(self, msg):
        self.health = msg.data

    def on_image(self, topic):
        def handler(msg):
            self.mark(topic)(msg)
            self.images[topic] = (msg.width, msg.height)
        return handler

    def on_vision(self,msg):
        if msg.transforms:
            self.mark('/ap/tf')(msg.transforms[0])

    def fresh(self,topic):
        return time.monotonic()-self.received.get(topic,-math.inf) < self.freshness

    def processes(self):
        if time.monotonic()-self.proc_checked < 0.5:
            return self.process_names
        self.process_names = set()
        if self.token:
            marker = ('IMAV_RUN_TOKEN='+self.token).encode()
            for path in Path('/proc').glob('[0-9]*'):
                try:
                    if marker in (path/'environ').read_bytes().split(b'\0'):
                        self.process_names.add((path/'comm').read_text().strip())
                except OSError:
                    continue
        self.proc_checked = time.monotonic()
        return self.process_names

    def check_external_nav_bridge(self):
        nodes = [name for name, _ in self.get_node_names_and_namespaces()
                 if name == 'external_nav_bridge']
        valid = self.fresh('/ap/tf') and self.count_publishers('/ap/tf') == 1
        return ((PASS, 'uma ponte e um publisher recente em /ap/tf') if
                valid and len(nodes) == 1 else
                (FAIL, f'{len(nodes)} bridges; {self.count_publishers("/ap/tf")} publishers em /ap/tf'))

    # --- checagens -------------------------------------------------------
    def check_clock(self):
        if len(self.clock_values) < 2:
            return FAIL, f'somente {len(self.clock_values)} mensagens em /clock'
        if self.clock_values[-1] <= self.clock_values[0]:
            return FAIL, 'o tempo de simulacao nao avanca'
        return PASS, (f'/clock avancou de {self.clock_values[0]:.2f}s para '
                      f'{self.latest_clock:.2f}s')

    def check_gazebo(self):
        # /model_states so existe se o mundo carregou com o plugin de estado:
        # e evidencia mais forte que "o processo esta vivo".
        if not self.seen.get('/model_states') or 'gzserver' not in self.processes():
            return FAIL, '/model_states ausente; o mundo nao carregou'
        return PASS, f'{self.seen["/model_states"]} mensagens de /model_states'

    def check_sitl(self):
        if self.status is None or 'arducopter' not in self.processes():
            return FAIL, 'sem /ap/status; o SITL nao chegou a publicar'
        return PASS, (f'veiculo tipo {self.status.vehicle_type}, '
                      f'armado={self.status.armed}, modo={self.status.mode}')

    def check_dds_session(self):
        if 'MicroXRCEAgent' not in self.processes() or not self.fresh('/ap/status'):
            return FAIL, 'agente deste run ou mensagens DDS recentes ausentes'
        return PASS, 'agente do run vivo e /ap/status recebido recentemente'

    def check_ap_status(self):
        count = self.seen.get('/ap/status', 0)
        if count < 2:
            return FAIL, f'{count} mensagens em /ap/status'
        return PASS, f'{count} mensagens em /ap/status'

    def check_cameras(self):
        missing = [t for t in ('/zed_mini/left/image_raw', '/zed_mini/right/image_raw',
                               '/down_cam/image_raw') if t not in self.images]
        if missing:
            return FAIL, 'sem imagem em ' + ', '.join(missing)
        sizes = ', '.join(f'{t.split("/")[-2]}={w}x{h}' for t, (w, h) in self.images.items())
        return PASS, sizes

    def check_lidar(self):
        if self.scan is None:
            return FAIL, 'nenhuma mensagem em /scan'
        values = list(self.scan.ranges)
        if not values:
            return FAIL, '/scan sem raios'
        if any(math.isnan(v) for v in values):
            return FAIL, '/scan com NaN'
        if self.scan.header.frame_id != 'lidar_link':
            return FAIL, f'/scan no frame {self.scan.header.frame_id}'
        finite = [v for v in values if math.isfinite(v)]
        return PASS, (f'{len(values)} raios, {len(finite)} com retorno, '
                      f'minimo {min(finite, default=float("inf")):.3f} m')

    def check_rangefinder(self):
        if self.range is None:
            return FAIL, 'nenhuma mensagem em /range/down'
        if not math.isfinite(self.range.range):
            return FAIL, '/range/down nao finito'
        if not self.range.min_range <= self.range.range <= self.range.max_range:
            return FAIL, (f'/range/down fora da faixa: {self.range.range:.3f} '
                          f'nao esta em [{self.range.min_range}, {self.range.max_range}]')
        return PASS, f'{self.range.range:.3f} m no frame {self.range.header.frame_id}'

    def check_odometry(self):
        if self.odom is None:
            return FAIL, 'nenhuma mensagem em /localization/odom'
        p = self.odom.pose.pose.position
        q = self.odom.pose.pose.orientation
        if not all(math.isfinite(v) for v in (p.x, p.y, p.z, q.x, q.y, q.z, q.w)):
            return FAIL, 'pose nao finita'
        norm = math.sqrt(q.x ** 2 + q.y ** 2 + q.z ** 2 + q.w ** 2)
        if abs(norm - 1) > 0.02:
            return FAIL, f'quaternion com norma {norm:.3f}'
        # So a diagonal precisa ser nao-negativa; fora dela sao covariancias
        # cruzadas, e correlacao negativa e valida (mesmo criterio de
        # odometry_adapter.py e external_nav_bridge.py).
        diagonal = [self.odom.pose.covariance[i] for i in (0, 7, 14, 21, 28, 35)]
        if not all(math.isfinite(v) for v in self.odom.pose.covariance):
            return FAIL, 'covariancia invalida'
        if not all(v >= 0 for v in diagonal):
            return FAIL, 'covariancia invalida'
        age = self.latest_clock-(self.odom.header.stamp.sec+self.odom.header.stamp.nanosec/1e9)
        if not -0.05 <= age < self.freshness:
            return FAIL, f'odometria com idade {age:.3f}s'
        return PASS, (f'{self.seen["/localization/odom"]} mensagens, idade={age:.3f}s, '
                      f'covariancia xx={self.odom.pose.covariance[0]:.2e}')

    def check_single_odom_publisher(self):
        count = self.count_publishers('/localization/odom')
        return ((PASS, 'exatamente 1 publisher em /localization/odom') if count == 1
                else (FAIL, f'{count} publishers em /localization/odom'))

    def check_tracking(self):
        status = self.localization_status
        if not status or not self.fresh('/localization/status'):
            return FAIL, '/localization/status ausente ou invalido'
        if not status.get('valid') or status.get('tracking_state') != 'TRACKING':
            return FAIL, f'tracking={status.get("tracking_state")}; motivo={status.get("reason")}'
        frequency = float(status.get('frequency_hz', 0.0))
        if frequency < 10.0:
            return FAIL, f'frequencia {frequency:.2f}Hz abaixo de 10Hz'
        latency = status.get('latency_ms')
        if latency is None or not math.isfinite(float(latency)):
            return FAIL, 'latencia de odometria ausente'
        return PASS, (f'provider={status.get("provider")}, {frequency:.2f}Hz, '
                      f'latencia={float(latency):.1f}ms')

    def check_odom_continuity(self):
        if len(self.odom_history) < 3:
            return FAIL, 'amostras insuficientes para continuidade'
        stamps = [sample[0] for sample in self.odom_history]
        if any(b <= a for a, b in zip(stamps, stamps[1:])):
            return FAIL, 'timestamp repetido ou regressivo'
        jumps = [math.sqrt((b[1]-a[1])**2+(b[2]-a[2])**2+(b[3]-a[3])**2)
                 for a, b in zip(self.odom_history, self.odom_history[1:])]
        if max(jumps, default=0.0) > 0.5:
            return FAIL, f'salto translacional maximo {max(jumps):.3f}m'
        return PASS, f'{len(stamps)} amostras continuas; salto max={max(jumps):.3f}m'

    def check_tf(self):
        if not self.buffer.can_transform('odom', 'base_link', rclpy.time.Time()):
            return FAIL, 'odom->base_link indisponivel'
        tf = self.buffer.lookup_transform('odom','base_link',rclpy.time.Time())
        age = self.latest_clock-(tf.header.stamp.sec+tf.header.stamp.nanosec/1e9)
        if not -0.05 <= age < self.freshness:
            return FAIL, 'TF vencida'
        return PASS, 'odom->base_link recente'

    def check_single_odom_tf_publisher(self):
        count = len(self.tf_odom_base_publishers)
        return ((PASS, 'uma autoridade observada para odom -> base_link') if count == 1
                else (FAIL, f'{count} autoridades observadas para odom -> base_link'))

    def check_supervisor_state(self):
        if self.state is None:
            return FAIL, 'sem /autonomy/state'
        if self.state != 'NOMINAL':
            # O relatorio de saude diz POR QUE; sem ele "HOLD" nao ajuda nada.
            return FAIL, f'supervisor em {self.state}; saude={self.health}'
        return PASS, 'supervisor em NOMINAL'

    def check_single_cmd_publisher(self):
        count = self.count_publishers('/ap/cmd_vel')
        if count != 1:
            return FAIL, f'{count} publishers em /ap/cmd_vel (esperado exatamente 1)'
        return PASS, 'exatamente 1 publisher em /ap/cmd_vel'

    def check_no_duplicate_nodes(self):
        names = ['/'.join(filter(None, [ns, name]))
                 for name, ns in self.get_node_names_and_namespaces()]
        duplicates = sorted({n for n in names if names.count(n) > 1})
        if duplicates:
            return FAIL, 'nos duplicados: ' + ', '.join(duplicates)
        return PASS, f'{len(names)} nos, nenhum nome repetido'

    def check_no_rtabmap_odom_dependency(self):
        count = self.count_publishers('/rtabmap/odom')
        return ((PASS, '/rtabmap/odom nao participa do fluxo') if count == 0
                else (FAIL, f'{count} publishers operacionais em /rtabmap/odom'))

    def run(self):
        results = {}
        required = {'clock':['/clock'],'gazebo':['/model_states'],'sitl':['/ap/status'],
            'ap_status':['/ap/status'],'cameras':['/zed_mini/left/image_raw','/zed_mini/right/image_raw','/down_cam/image_raw'],
            'lidar':['/scan'],'rangefinder':['/range/down'],'odometry':['/localization/odom'],
            'single_odom_publisher':['/localization/odom'],
            'tracking':['/localization/status'],
            'supervisor_state':['/autonomy/state'],'single_cmd_publisher':['/ap/cmd_vel']}
        for name in CHECKS:
            if name in self.skip:
                results[name] = {'result': SKIP, 'detail': 'pulado por pedido explicito'}
                continue
            try:
                result, detail = getattr(self, f'check_{name}')()
                stale = [t for t in required.get(name,[]) if not self.fresh(t)]
                if stale:
                    result,detail = FAIL,'dados ausentes/vencidos: '+', '.join(stale)
            except Exception as error:                       # noqa: BLE001
                result, detail = FAIL, f'excecao na checagem: {error!r}'
            results[name] = {'result': result, 'detail': detail}
        return results


def main(args=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--timeout', type=float, default=180.0)
    parser.add_argument('--settle', type=float, default=5.0,
                        help='segundos de observacao apos as condicoes aparecerem')
    parser.add_argument('--report', help='caminho do relatorio JSON')
    parser.add_argument('--skip', nargs='*', default=[], choices=CHECKS)
    known, remaining = parser.parse_known_args(args if args is not None else sys.argv[1:])

    rclpy.init(args=remaining)
    node = SmokeCheck(known.skip)
    deadline = time.monotonic() + known.timeout
    results = {}
    settled = None
    completed = False
    interrupted = False
    try:
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.2)
            results = node.run()
            failing = [n for n, r in results.items() if r['result'] == FAIL]
            if not failing:
                # Passou uma vez: continua observando por `settle` segundos
                # para nao aprovar um estado que existiu por um instante.
                settled = settled or time.monotonic()
                if time.monotonic() - settled >= known.settle:
                    completed = True
                    break
            else:
                settled = None
    except KeyboardInterrupt:
        interrupted = True
    finally:
        results = results or node.run()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

    failed = [n for n, r in results.items() if r['result'] == FAIL]
    if not completed:
        failed.append('interrupted' if interrupted else 'continuous_health_window')
    skipped = [n for n, r in results.items() if r['result'] == SKIP]
    verdict = 'FAIL' if failed else ('INCOMPLETE' if skipped else 'PASS')
    report = {'verdict': verdict, 'failed': failed, 'skipped': skipped,
              'checks': results, 'wall_time': time.time()}
    if known.report:
        Path(known.report).parent.mkdir(parents=True, exist_ok=True)
        Path(known.report).write_text(json.dumps(report, indent=2, sort_keys=True))
    for name in CHECKS:
        entry = results.get(name, {'result': SKIP, 'detail': 'nao executada'})
        print(f'{entry["result"].upper():8} {name:22} {entry["detail"]}')
    print(f'veredito: {verdict}')
    return 0 if verdict == 'PASS' else (1 if failed else 2)


if __name__ == '__main__':
    raise SystemExit(main())
