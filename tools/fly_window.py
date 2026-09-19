#!/usr/bin/env python3
"""Teste de voo estagiado da travessia. Decola, deixa o comportamento agir, mede.

Este script **nao pilota**. Ele arma, decola e observa; quem propoe movimento e
o no `window_traverse`, e quem comanda e o `vehicle_command_bridge`. O estagio
em que o voo para vem do perfil (`window_traverse.stop_stage`), nao daqui, para
que a configuracao do que o drone fez fique no `profile_resolved.yaml` do run.

Ground truth do Gazebo e entrada exclusiva do avaliador, nunca do controle.
"""
import argparse
import json
import math
import statistics
import time
import os
from pathlib import Path

import numpy as np
import yaml
import rclpy
from ardupilot_msgs.srv import ArmMotors, ModeSwitch, Takeoff
from ardupilot_msgs.msg import Status
from gazebo_msgs.msg import LinkStates
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Image, LaserScan
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.serialization import deserialize_message
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger

GUIDED, LAND = 4, 9             # COPTER_MODE_GUIDED / COPTER_MODE_LAND
#: Floats do Python, e nao np.array: comparar com np.float64 devolve
#: np.bool_, que o json recusa. Uma travessia completa foi perdida assim —
#: o voo funcionou e o relatorio morreu ao ser escrito.
WINDOW = (1.48, -0.35, 1.60)
#: A camera fica a frente do base_link; a distancia medida pela percepcao e
#: dela, e a verdade da simulacao e do corpo.
CAMERA_FORWARD = .0703


def budget(profile):
    """Folga lateral por lado, em metros.

    O envelope e a margem vivem em `vehicle`, nao em `perception`: le-los do
    lugar errado levantava KeyError, que o `except` do ensaio engolia como
    'erro' — e todo estagio alem do pairado reprovava sem dizer por que.
    """
    vehicle = profile['vehicle']
    return ((profile['perception']['blue_aperture_width']-vehicle['envelope_width'])/2
            - vehicle['clearance_margin'])


def stage_intervals(trace):
    """Janelas de tempo de cada estagio, na ordem em que aconteceram."""
    intervals, current, start = [], None, None
    for row in trace:
        if row.get('stage') != current:
            if current is not None:
                intervals.append((current, start, row['wall']))
            current, start = row.get('stage'), row['wall']
    if current is not None and trace:
        intervals.append((current, start, trace[-1]['wall']))
    return intervals


def oscillation(errors, axis, dead_band=0.005):
    """Quantos cruzamentos de zero e qual o desvio de uma serie de erro.

    Cruzamento so conta fora da banda morta: ruido de milimetros em torno do
    zero nao e oscilacao, e contaria dezenas de vezes num alinhamento otimo.
    """
    signs = [1 if e > dead_band else -1 if e < -dead_band else 0 for e in errors]
    signs = [s for s in signs if s]
    crossings = sum(1 for a, b in zip(signs, signs[1:]) if a != b)
    return {f'{axis}_zero_crossings': crossings,
            f'{axis}_std_m': statistics.pstdev(errors) if len(errors) > 1 else 0.0}


def alignment_ok(lateral, vertical, width_budget, attempt_all):
    """Folga do trecho observado: lateral so quando ele e um estagio parado.

    Na tentativa unica (--attempt-all) o trecho observado comeca no instante
    em que o comportamento foi habilitado, ainda com o desvio inicial da
    decolagem (0.30 m no run 20260914T035040, janela a y=-0.35 e decolagem em
    y=0): o maximo sobre tudo reprovaria todo alinhamento que partiu de fora
    da folga, que e o que o estagio existe para corrigir. Nesse modo a folga
    lateral e julgada por estagio (settled em align/approach, maximo em
    traverse), em `stages_outside_budget`.
    """
    if not lateral or not vertical:
        return False
    if max(vertical) >= .12:
        return False
    return bool(attempt_all) or max(lateral) < width_budget


def stage_measurements(truth, trace, targets):
    """Mede cada estagio pela verdade da simulacao, no intervalo dele.

    Uma tentativa unica atravessa align, approach e traverse sem parar. Sem
    isto o relatorio guarda so o ultimo trecho observado, e os numeros que a
    escada de estagios existe para produzir — folga lateral e deriva de cada
    etapa — se perdem justamente na execucao que os produziu.
    """
    result = {}
    for stage, start, end in stage_intervals(trace):
        rows = [s for s in truth if start <= s[0] <= end]
        if stage in (None, 'hover', 'done') or len(rows) < 5:
            continue
        # Dois numeros por estagio, porque medem coisas diferentes. O maximo
        # ao longo de align inclui o desalinhamento inicial, que e exatamente
        # o que o estagio existe para remover; julgar por ele reprovaria um
        # alinhamento perfeito. O assentado e o estado em que o estagio
        # terminou. Na travessia o maximo e que importa: o veiculo esta dentro
        # do vao o tempo todo.
        settled = [s for s in rows if s[0] >= end-1.0] or rows[-5:]
        entry = {'samples': len(rows), 'duration_s': end-start,
                 'lateral_max_m': max(abs(s[2]-WINDOW[1]) for s in rows),
                 'vertical_max_m': max(abs(s[3]-WINDOW[2]) for s in rows),
                 'lateral_settled_m': max(abs(s[2]-WINDOW[1]) for s in settled),
                 'vertical_settled_m': max(abs(s[3]-WINDOW[2]) for s in settled)}
        # Maximo e assentado nao enxergam oscilacao: um alinhamento que caca o
        # alvo pode terminar dentro da folga e ainda assim ter cruzado o zero
        # varias vezes — medido no run 20260914T025237, 8 cruzamentos em 495
        # amostras com desvio de 26 mm. E o que se soma a imprecisao do drone
        # real, e sem numero nao da para saber se um ganho novo ajudou.
        entry.update(oscillation([s[2]-WINDOW[1] for s in rows], 'lateral'))
        entry.update(oscillation([s[3]-WINDOW[2] for s in rows], 'vertical'))
        if stage in targets:
            entry['distance_error_max_m'] = max(
                abs(WINDOW[0]-s[1]-CAMERA_FORWARD-targets[stage]) for s in rows)
        result.setdefault(stage, entry)
    return result


def plain(value):
    """Converte escalar de numpy para tipo nativo, para o json aceitar."""
    return value.item() if isinstance(value, np.generic) else value


class Flight(Node):
    def __init__(self):
        super().__init__('fly_window')
        self.truth = []
        self.status = []
        self.commands = 0
        self.armed_at = None
        self.ap_status = None
        self.ap_received = -math.inf
        self.health = None
        self.health_report = None
        self.health_received = -math.inf
        self.trace = []
        self.localization_trace = []
        self.perception_trace = []
        self.started = time.monotonic()
        self.last_beat = -math.inf
        self.last_key = None
        self.create_subscription(Odometry, '/localization/backend/odom', self.on_backend,
                                 qos_profile_sensor_data)
        self.create_subscription(Status, '/ap/status', self.on_ap_status,
                                 qos_profile_sensor_data, raw=True)
        self.create_subscription(String, '/autonomy/state', self.on_health, 10)
        self.create_subscription(String, '/autonomy/health', self.on_health_report, 10)
        self.create_subscription(LinkStates, '/link_states', self.on_links, 10)
        self.create_subscription(String, '/autonomy/precision/status', self.on_precision, 10)
        self.create_subscription(String, '/perception/status', self.on_perception, 10)
        self.create_subscription(String, '/autonomy/cmd_selected',
                                 self.on_command, 10)
        # Elo a elo da cadeia de comando, com o relogio da simulacao no
        # instante da recepcao: e o que separa 'o comportamento pediu' de
        # 'o autopiloto recebeu'. Medido no run 20260913T071711, o AP nunca
        # viu mais de 0.31 m/s de um pedido constante de 0.4 — sem este rastro
        # nao havia como dizer qual elo engolia o comando.
        self.chain_io = []
        self.sim_clock = None
        self.create_subscription(Clock, '/clock', self.on_clock, qos_profile_sensor_data)
        self.create_subscription(String, '/autonomy/proposals/precision',
                                 lambda m: self.on_link('proposta', m), 10)
        self.create_subscription(String, '/autonomy/cmd_safe',
                                 lambda m: self.on_link('seguro', m), 10)
        self.create_subscription(String, '/autonomy/shield/status', self.on_shield, 10)
        self.create_subscription(TwistStamped, '/ap/cmd_vel', self.on_ap_command,
                                 qos_profile_sensor_data)
        self.create_subscription(LaserScan, '/scan', self.on_scan_stamp,
                                 qos_profile_sensor_data)
        # Um quadro de depuracao da percepcao a cada 2 s, guardado em JPEG
        # com o mesmo relogio (`wall`) do rastro: quando o comportamento
        # segue uma barra que nao existe, o rastro diz "0.155 m" e so a
        # imagem diz o que era. Limite de 240 quadros (~8 min, ~10 MB).
        self.frames = []
        self.last_frame = -math.inf
        self.create_subscription(Image, '/perception/debug/image', self.on_debug_image,
                                 qos_profile_sensor_data)
        self.endpoints = {name: self.create_client(kind, topic) for name, kind, topic in (
            ('mode', ModeSwitch, '/ap/mode_switch'), ('arm', ArmMotors, '/ap/arm_motors'),
            ('takeoff', Takeoff, '/ap/experimental/takeoff'),
            ('enable', SetBool, '/autonomy/precision/enable'),
            ('prearm', Trigger, '/ap/prearm_check'))}

    #: O SDF inclui o iris como submodelo, entao o link do veiculo aparece
    #: com o namespace duplo. Errar o nome nao levanta excecao: so devolve
    #: zero amostra, e o relatorio fica sem o numero que motivou o voo.
    LINK = 'iris_imav::iris::base_link'

    def on_links(self, msg):
        if self.LINK not in msg.name:
            return
        pose = msg.pose[msg.name.index(self.LINK)].position
        self.truth.append((time.monotonic(), pose.x, pose.y, pose.z))

    def on_command(self, msg):
        self.on_link('selecionado', msg)
        try:
            if any(json.loads(msg.data)['velocity']):
                self.commands += 1
        except (ValueError, KeyError, TypeError):
            pass

    def on_clock(self, msg):
        self.sim_clock = msg.clock.sec+msg.clock.nanosec*1e-9

    def on_link(self, kind, msg):
        """Uma linha por mensagem: [parede, sim, elo, carimbo, fonte, vx, vy, vz]."""
        try:
            data = json.loads(msg.data)
            vx, vy, vz, _ = data['velocity']
            self.chain_io.append([time.monotonic(), self.sim_clock, kind,
                                  float(data['stamp']), data['source'], vx, vy, vz])
        except (ValueError, KeyError, TypeError):
            pass

    def on_shield(self, msg):
        """Motivo do escudo a cada tick: [parede, sim, 'escudo', carimbo, motivo, dist, stop, idade]."""
        try:
            data = json.loads(msg.data)
            self.chain_io.append([time.monotonic(), self.sim_clock, 'escudo', float(data['stamp']),
                                  data['reason'], data.get('distance_m'), data.get('stop_m'),
                                  data.get('scan_age_s')])
        except (ValueError, KeyError, TypeError):
            pass

    def on_ap_command(self, msg):
        stamp = msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
        self.chain_io.append([time.monotonic(), self.sim_clock, 'ap', stamp, None,
                              msg.twist.linear.x, msg.twist.linear.y, msg.twist.linear.z])

    def on_debug_image(self, msg):
        now = time.monotonic()
        if now-self.last_frame < 2.0 or len(self.frames) >= 240:
            return
        try:
            import cv2
            array = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, -1)
            if msg.encoding == 'rgb8':
                array = array[..., ::-1]
            ok, encoded = cv2.imencode('.jpg', np.ascontiguousarray(array),
                                       [cv2.IMWRITE_JPEG_QUALITY, 80])
        except (ImportError, ValueError, cv2.error):
            return
        if ok:
            self.frames.append((now, encoded.tobytes()))
            self.last_frame = now

    def save_frames(self, folder):
        """Grava os quadros como <wall>.jpg; o nome casa com `wall` do rastro."""
        if not self.frames:
            return 0
        folder.mkdir(exist_ok=True)
        for wall, data in self.frames:
            (folder/f'{wall:.1f}.jpg').write_bytes(data)
        return len(self.frames)

    def on_scan_stamp(self, msg):
        stamp = msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
        self.chain_io.append([time.monotonic(), self.sim_clock, 'scan', stamp, None,
                              None, None, None])

    def chain_delivery(self):
        """Quanto do pedido chegou ao AP e com que atraso, por elo.

        'emergencia' e a parte das mensagens do elo que era o envelope de
        parada; 'idade_sim' e a idade do carimbo no relogio da simulacao
        quando o avaliador a recebeu (mediana e p95).
        """
        out = {}
        vetoes = [r for r in self.chain_io if r[2] == 'escudo' and r[4] != 'ok']
        if any(r[2] == 'escudo' for r in self.chain_io):
            counts = {}
            for r in vetoes:
                counts[r[4]] = counts.get(r[4], 0)+1
            out['escudo'] = {'motivos_de_veto': counts}
        for kind in ('proposta', 'selecionado', 'seguro', 'ap', 'scan'):
            rows = [r for r in self.chain_io if r[2] == kind and r[1] is not None]
            if not rows:
                continue
            ages = sorted(r[1]-r[3] for r in rows)
            moving = [r for r in rows if r[5] is not None and math.hypot(r[5], r[6]) > 0.05]
            out[kind] = {
                'mensagens': len(rows),
                'emergencia': sum(r[4] == 'emergency' for r in rows)/len(rows)
                if kind in ('selecionado', 'seguro') else None,
                'em_movimento': len(moving)/len(rows) if kind != 'scan' else None,
                'idade_sim_mediana_s': ages[len(ages)//2],
                'idade_sim_p95_s': ages[int(0.95*(len(ages)-1))],
            }
        return out

    def on_precision(self, msg):
        data = json.loads(msg.data)
        self.status.append(data)
        self.trace.append({'wall': time.monotonic(), **data})

    def on_perception(self, msg):
        """Estado do detector, para separar 'nao publicou' de 'foi recusado'."""
        try:
            self.perception_trace.append({'wall': time.monotonic(), **json.loads(msg.data)})
        except ValueError:
            return

    def on_backend(self, msg):
        self.localization_trace.append({'wall': time.monotonic(),
            'covariance_diagonal': [v if math.isfinite(v) else None
                                    for v in msg.pose.covariance[::7]]})

    def on_ap_status(self, raw):
        try:
            self.ap_status = deserialize_message(raw, Status)
            self.ap_received = time.monotonic()
        except Exception:
            # AP_DDS can send malformed dynamic arrays; never refresh on those.
            return

    def on_health(self, msg):
        self.health = msg.data
        self.health_received = time.monotonic()

    def on_health_report(self, msg):
        try:
            self.health_report = json.loads(msg.data)
        except ValueError:
            return

    def blockers(self):
        """Condicoes de partida ainda nao satisfeitas, uma a uma.

        Antes isto era um `and` de quatro termos com uma mensagem so, e um
        ensaio perdido dizia apenas 'timeout aguardando saude, estado AP e
        verdade da simulacao' — sem apontar qual dos quatro.
        """
        now = time.monotonic()
        return [name for name, ok in (
            ('/ap/status ausente ou velho', self.ap_fresh()),
            ('supervisor nao NOMINAL', self.health == 'NOMINAL'
             and now-self.health_received < .5),
            ('verdade da simulacao ausente ou velha',
             len(self.truth) >= 10 and now-self.truth[-1][0] < .5),
        ) if not ok]

    def ambiguity(self):
        """Segunda pilha no mesmo dominio, que e causa e nao sintoma.

        Duas simulacoes no mesmo ROS_DOMAIN_ID duplicam todo no, o supervisor
        vai para HOLD por carimbo repetido na odometria, e o ensaio morre
        esperando saude. Reportar a espera esconde o motivo.
        """
        report = self.health_report
        if report is None:
            return None
        publishers = report.get('command_publishers')
        duplicates = report.get('duplicates') or []
        if duplicates or (publishers is not None and publishers != 1):
            return (f'dominio DDS compartilhado: {len(duplicates)} nos duplicados, '
                    f'{publishers} publishers de /ap/cmd_vel. '
                    'Encerre a outra pilha ou use outro ROS_DOMAIN_ID')
        return None

    def settle_discovery(self, gps_reference, timeout=20.):
        """Espera a descoberta do DDS estabilizar antes de julgar o dominio.

        `count_publishers` conta o que ja foi descoberto, nao o que existe. A
        checagem instantanea rodava dois segundos depois da pilha subir e
        acusava 'dominio ambiguo' com a pilha correta, enquanto o supervisor
        no mesmo instante reportava um publisher e zero duplicados.

        Excesso continua sendo erro na hora: dois AP no ar nao viram um.
        """
        end = time.monotonic()+timeout
        while rclpy.ok():
            self.beat()
            status = self.count_publishers('/ap/status')
            command = self.count_publishers('/ap/cmd_vel')
            nav = self.count_publishers('/ap/tf')
            if status > 1 or command > 1 or (gps_reference and nav > 0):
                raise RuntimeError(
                    f'dominio DDS compartilhado: {status} publishers de /ap/status, '
                    f'{command} de /ap/cmd_vel, {nav} de /ap/tf. '
                    'Encerre a outra pilha ou use outro ROS_DOMAIN_ID')
            if status == 1 and command == 1:
                return
            if time.monotonic() >= end:
                raise RuntimeError(
                    f'descoberta incompleta apos {timeout:.0f} s: {status} publishers de '
                    f'/ap/status e {command} de /ap/cmd_vel; a pilha subiu inteira?')
            rclpy.spin_once(self, timeout_sec=.1)

    def wait_armable(self, timeout=90.):
        """Espera o proprio autopiloto declarar que aceita armar.

        No perfil GPS a origem do EKF vem do fix, e o fix leva dezenas de
        segundos para convergir. Tentar armar antes disso devolve recusa seca,
        e o relatorio culpava o `set_ekf_origin` — que nesse perfil nem deve
        ser executado. Sincroniza por condicao observavel, nao por relogio.
        """
        end = time.monotonic()+timeout
        message = 'sem resposta do prearm'
        while rclpy.ok() and time.monotonic() < end:
            self.beat()
            try:
                answer = self.call('prearm', Trigger.Request(), timeout=5.)
            except RuntimeError as error:
                message = str(error)
                continue
            if answer.success:
                return answer.message
            message = answer.message
            self.spin(2.)
        raise RuntimeError(f'veiculo nao ficou armavel em {timeout:.0f} s: {message}')

    def wait_ready(self, timeout):
        end = time.monotonic()+timeout
        while rclpy.ok() and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=.05)
            self.beat()
            ambiguous = self.ambiguity()
            if ambiguous:
                raise RuntimeError(ambiguous)
            if not self.blockers():
                return
        detail = ''
        if self.health_report is not None:
            detail = (f" | supervisor: faltando={self.health_report.get('missing')},"
                      f" localizacao={self.health_report.get('localization', {}).get('reason')}")
        raise RuntimeError('nao ficou pronto para armar: '
                           + '; '.join(self.blockers() or ['condicao desconhecida'])+detail)

    def ap_fresh(self):
        return self.ap_status is not None and time.monotonic()-self.ap_received < 1.0

    def wait_for(self, condition, timeout, description):
        end = time.monotonic()+timeout
        while rclpy.ok() and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=.05)
            self.beat()
            if condition():
                return
        raise RuntimeError(f'timeout aguardando {description}')

    def beat(self):
        """Uma linha por segundo dizendo em que parte da missao o voo esta.

        Um ensaio de travessia leva minutos, e ate aqui o terminal ficava mudo
        do inicio ao relatorio: nao havia como distinguir 'alinhando devagar'
        de 'parado esperando uma janela que nunca aparece'. Muda de estagio
        imprime na hora; o resto e limitado a 1 Hz para nao virar enxurrada
        sobre um status de 20 Hz.
        """
        now = time.monotonic()
        latest = self.status[-1] if self.status else None
        key = ((latest or {}).get('stage'), (latest or {}).get('note'))
        if key == self.last_key and now-self.last_beat < 1.0:
            return
        self.last_beat, self.last_key = now, key
        elapsed = now-self.started
        if latest is None:
            print(f'[{elapsed:6.1f}s] aguardando o comportamento publicar estado', flush=True)
            return
        distance, bearing = latest.get('distance_m'), latest.get('bearing_deg')
        print(f"[{elapsed:6.1f}s] {latest.get('stage')}/{latest.get('note')}"
              f" janela={'sim' if latest.get('window') else 'nao'}"
              f" d={'--' if distance is None else format(distance, '.2f')}m"
              f" rumo={'--' if not bearing else '%+.1f,%+.1f' % tuple(bearing)}deg"
              f" z={format(self.truth[-1][3], '.2f') if self.truth else '--'}m"
              f" feito={','.join(latest.get('completed_stages') or []) or '-'}",
              flush=True)

    def spin(self, seconds):
        end = time.monotonic()+seconds
        while time.monotonic() < end and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=.05)
            self.beat()

    def call(self, name, request, timeout=20.):
        client = self.endpoints[name]
        if not client.wait_for_service(timeout_sec=timeout):
            raise RuntimeError(f'servico ausente: {name}')
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout)
        if future.result() is None:
            raise RuntimeError(f'{name} nao respondeu')
        return future.result()


def excursion(samples, since):
    """Maior afastamento lateral em relacao ao ponto inicial da janela medida."""
    rows = [s for s in samples if s[0] >= since]
    if len(rows) < 10:
        return None
    origin = np.array(rows[0][1:3])
    return max(float(np.linalg.norm(np.array(r[1:3])-origin)) for r in rows)


def hover_passes(heights, ground_height, target_rise):
    """Evidence of sustained flight, not merely the presence of samples.

    This evaluator accepts a 20% takeoff-height tolerance. It does not certify
    the much tighter lateral clearance needed for a window traversal.
    """
    return (len(heights) >= 10 and math.isfinite(ground_height)
            and math.isfinite(target_rise) and target_rise > 0
            and all(math.isfinite(h) and abs(h-ground_height-target_rise)
                    <= .2*target_rise for h in heights))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run-dir', type=Path, required=True)
    parser.add_argument('--altitude', type=float, default=1.6)
    parser.add_argument('--settle', type=float, default=8.0)
    parser.add_argument('--observe', type=float, default=30.0)
    parser.add_argument('--land', type=float, default=45.0)
    parser.add_argument('--experiment-timeout', type=float, default=90.0)
    parser.add_argument('--previous-report', type=Path)
    parser.add_argument('--attempt-all', action='store_true',
                        help='tenta a sequencia completa sem exigir relatorios anteriores')
    args = parser.parse_args()
    if not (args.run_dir/'profile_resolved.yaml').is_file():
        parser.error('run-dir precisa conter o perfil registrado')
    profile = yaml.safe_load((args.run_dir/'profile_resolved.yaml').read_text())
    metadata = json.loads((args.run_dir/'metadata.json').read_text())
    if metadata.get('kind') != 'sim' or metadata.get('ros_domain_id') != os.environ.get('ROS_DOMAIN_ID'):
        parser.error('ensaio exclusivo da simulacao registrada no ROS_DOMAIN_ID atual')
    stop_stage = profile['window_traverse']['stop_stage']
    if stop_stage not in ('hover', 'align', 'approach', 'traverse'):
        parser.error('estagio de ensaio invalido')
    if args.attempt_all and stop_stage != 'traverse':
        parser.error('--attempt-all exige perfil com stop_stage=traverse')
    if args.attempt_all and profile['launch']['localization_provider'] != 'sitl_gps':
        parser.error('--attempt-all exige a referencia GPS isolada no SITL')
    if stop_stage != 'hover' and not args.attempt_all:
        if args.previous_report is None:
            parser.error('este estagio exige --previous-report aprovado')
        previous = json.loads(args.previous_report.read_text())
        expected = {'align': 'hover', 'approach': 'align', 'traverse': 'approach'}[stop_stage]
        if previous.get('verdict') != 'PASS' or previous.get('stop_stage', 'hover') != expected:
            parser.error('relatorio anterior nao aprova o estagio imediatamente precedente')
        if previous.get('localization_provider') != profile['launch']['localization_provider']:
            parser.error('referencia mudou; repetir o estagio anterior com o mesmo provider')
    if any(not math.isfinite(v) or v <= 0 for v in
           (args.altitude, args.settle, args.observe, args.land, args.experiment_timeout)):
        parser.error('altitude e tempos precisam ser positivos e finitos')
    output = args.run_dir/'flight'
    if (output/'report.json').exists():
        parser.error('ensaio ja registrado; use uma nova execucao para preservar a evidencia')
    output.mkdir(exist_ok=True)

    rclpy.init()
    node = Flight()
    report = {'verdict': 'FAIL', 'scope': 'staged_flight', 'stop_stage': stop_stage,
              'takeoff_requested_m': args.altitude,
              'localization_provider': profile['launch']['localization_provider'],
              'ros_domain_id': metadata['ros_domain_id'],
              'attempt_all': bool(args.attempt_all),
              'previous_report': str(args.previous_report) if args.previous_report else None}
    try:
        node.wait_ready(30.)
        if node.ap_status.armed or node.ap_status.flying:
            raise RuntimeError('teste exige veiculo inicialmente desarmado no solo')
        node.settle_discovery(profile['launch']['localization_provider'] == 'sitl_gps')
        ground_height = statistics.mean(s[3] for s in node.truth[-10:])
        report['ground_height_m'] = ground_height
        mode = node.call('mode', ModeSwitch.Request(mode=GUIDED))
        report['mode_switch'] = {'status': bool(mode.status), 'current': int(mode.curr_mode)}
        if not mode.status:
            raise RuntimeError(f'GUIDED recusado, modo atual {mode.curr_mode}')
        report['prearm'] = node.wait_armable()
        armed = node.call('arm', ArmMotors.Request(arm=True))
        report['armed'] = bool(armed.result)
        if not armed.result:
            raise RuntimeError('armar recusado; o EKF tem origem? veja set_ekf_origin')
        node.armed_at = time.monotonic()
        takeoff = node.call('takeoff', Takeoff.Request(alt=float(args.altitude)))
        report['takeoff'] = bool(takeoff.status)
        if not takeoff.status:
            raise RuntimeError('takeoff recusado')
        node.wait_for(lambda: node.ap_fresh() and node.ap_status.flying,
                      30., 'AP confirmar flying=true')
        report['flying_confirmed'] = True
        node.spin(args.settle)
        hover_from = time.monotonic()
        if stop_stage != 'hover':
            # The evaluator verifies takeoff before handing movement to the node.
            recent = [s[3] for s in node.truth if s[0] >= hover_from-1.0]
            if not hover_passes(recent, ground_height, args.altitude):
                raise RuntimeError('altura de decolagem nao confirmada; comportamento continua desabilitado')
            node.wait_for(lambda: node.status and node.status[-1].get('flight_ready', False),
                          30., 'comportamento pronto em voo')
            enabled = node.call('enable', SetBool.Request(data=True))
            if not enabled.success:
                raise RuntimeError(enabled.message)
            node.wait_for(lambda: node.status and stop_stage in node.status[-1].get('completed_stages', []),
                          args.experiment_timeout, f'estagio {stop_stage} estabilizado')
            hover_from = time.monotonic()
        node.spin(args.observe)

        heights = [s[3] for s in node.truth if s[0] >= hover_from]
        report.update({
            'samples': len(node.truth),
            'stages_seen': sorted({s['stage'] for s in node.status}),
            'notes_seen': sorted({s['note'] for s in node.status}),
            'window_seen_ratio': (sum(bool(s['window']) for s in node.status)/len(node.status)
                                  if node.status else None),
            'nonzero_commands': node.commands,
            'lateral_excursion_m': excursion(node.truth, hover_from),
            'altitude_mean_m': statistics.mean(heights) if heights else None,
            'altitude_spread_m': (max(heights)-min(heights)) if heights else None,
        })
        # O estagio 1 mede uma coisa so: quanto o veiculo passeia parado.
        # Sem esse numero nao ha como orcar os 133 mm de folga do vao.
        report['altitude_rise_m'] = (statistics.mean(heights)-ground_height
                                    if heights else None)
        report['verdict'] = 'PASS' if hover_passes(heights, ground_height,
                                                   args.altitude) else 'FAIL'
        if report['verdict'] != 'PASS':
            report['error'] = 'altitude medida nao comprova voo sustentado na altura solicitada'
        report['per_stage'] = stage_measurements(
            node.truth, node.trace,
            {'align': profile['window_traverse']['align_distance'],
             'approach': profile['window_traverse']['standoff']})
        if stop_stage != 'hover':
            rows = [s for s in node.truth if s[0] >= hover_from]
            lateral = [abs(s[2]-WINDOW[1]) for s in rows]
            vertical = [abs(s[3]-WINDOW[2]) for s in rows]
            report['alignment_lateral_max_m'] = max(lateral) if lateral else None
            report['alignment_vertical_max_m'] = max(vertical) if vertical else None
            width_budget = budget(profile)
            report['lateral_budget_m'] = width_budget
            good = alignment_ok(lateral, vertical, width_budget, args.attempt_all)
            if stop_stage in ('align', 'approach'):
                target_distance = profile['window_traverse']['align_distance' if stop_stage == 'align' else 'standoff']
                distance_errors = [abs(WINDOW[0]-s[1]-CAMERA_FORWARD-target_distance) for s in rows]
                report['distance_error_max_m'] = max(distance_errors) if rows else None
                good = good and max(distance_errors) < .15
            else:
                report['whole_vehicle_beyond_plane'] = bool(rows) and min(s[1] for s in rows) > WINDOW[0]+.3
                good = good and report['whole_vehicle_beyond_plane']
            if args.attempt_all:
                # Uma tentativa unica precisa deixar a mesma evidencia que a
                # escada deixaria: cada etapa medida, e nao so a ultima.
                required = ('align', 'approach', 'traverse')
                measured = report['per_stage']
                report['stages_without_measurement'] = [
                    stage for stage in required if stage not in measured]
                report['stages_outside_budget'] = sorted(
                    stage for stage in required if stage in measured
                    and (measured[stage]['lateral_max_m'] if stage == 'traverse'
                         else measured[stage]['lateral_settled_m']) >= width_budget)
                good = (good and not report['stages_without_measurement']
                        and not report['stages_outside_budget'])
            report['verdict'] = 'PASS' if good and report['verdict'] == 'PASS' else 'FAIL'
            if report['verdict'] != 'PASS':
                report.setdefault('error',
                                  'medidas nao satisfazem a folga ou a distancia do estagio')
    except (RuntimeError, KeyError) as error:
        report['error'] = str(error)
    finally:
        report.setdefault('samples', len(node.truth))
        report['last_truth_before_landing'] = node.truth[-1] if node.truth else None
        report['completed_stages'] = node.status[-1].get('completed_stages', []) if node.status else []
        report['last_precision_status'] = node.status[-1] if node.status else None
        report['passage_rejections'] = (node.status[-1].get('rejected')
                                        if node.status else None)
        detections = [r.get('detections') for r in node.perception_trace
                      if r.get('state') == 'OK']
        report['perception'] = {
            'status_samples': len(node.perception_trace),
            'ok_samples': len(detections),
            'frames_with_detection': sum(1 for d in detections if d),
        } if node.perception_trace else None
        report['chain_delivery'] = node.chain_delivery()
        if node.armed_at is not None and stop_stage != 'hover':
            try:
                node.call('enable', SetBool.Request(data=False), timeout=5.)
            except RuntimeError as error:
                report['disable_error'] = str(error)
        # Pousar antes de desarmar. Desarmar no ar corta os motores, e o que
        # se mede depois disso e a queda, nao o voo.
        if node.armed_at is not None:
            try:
                landed = node.call('mode', ModeSwitch.Request(mode=LAND), timeout=10.)
                if not landed.status:
                    raise RuntimeError('LAND recusado')
                node.wait_for(lambda: node.ap_fresh() and not node.ap_status.flying
                              and not node.ap_status.armed,
                              args.land, 'pouso e desarme automatico confirmados pelo AP')
                report['landing_confirmed'] = True
            except RuntimeError as error:
                # Never cut motors on a timer. Leave LAND engaged on timeout.
                report['landing_error'] = str(error)
                report['verdict'] = 'FAIL'
        (output/'report.json').write_text(
            json.dumps(report, indent=2, allow_nan=False, default=plain)+'\n')
        (output/'trace.json').write_text(json.dumps(
            {'truth': node.truth, 'precision': node.trace,
             'localization': node.localization_trace,
             'perception': node.perception_trace, 'chain_io': node.chain_io},
            allow_nan=False, default=plain)+'\n')
        node.save_frames(output/'debug')
        node.destroy_node()
        rclpy.shutdown()
    print(json.dumps(report, indent=2))
    print('report:', output/'report.json')
    return 0 if report['verdict'] == 'PASS' else 1


if __name__ == '__main__':
    raise SystemExit(main())
