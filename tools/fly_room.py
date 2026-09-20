#!/usr/bin/env python3
"""Ensaio isolado da Missao 2 (ADR 0027): entrar na sala escura, contar os
bonecos e sair — sem voar as Missoes 1 e 3 antes.

Perfil `sim_m2_room`: o veiculo decola da plataforma (passagem lateral
esquerda), o `room_inspect` leva-o pela passagem ate diante do vao azul da sala,
entra, acende os LEDs, conta e sai.

Este script **nao pilota**. Arma, decola, habilita `room_inspect` e espera; quem
propoe movimento e o proprio no, e quem comanda e o `vehicle_command_bridge`.
Reusa o `Flight` de `fly_window.py`.

Mede, pela verdade do Gazebo (entrada exclusiva do avaliador, nunca do
controle): o numero contado contra o de bonecos gerados para ESTE run, a folga
do corpo no vao nas duas travessias, a distancia as paredes la dentro, e se os
LEDs estiveram acesos so dentro da sala. Contar A MAIS e FAIL (o rulebook zera);
contar a menos e FAIL com a fracao registrada.
"""
import argparse
import json
import math
import os
import statistics
import sys
import time
from pathlib import Path

import rclpy
import yaml
from ardupilot_msgs.srv import ArmMotors, ModeSwitch, Takeoff
from std_msgs.msg import String
from std_srvs.srv import SetBool

sys.path.insert(0, str(Path(__file__).resolve().parent))
from fly_window import GUIDED, LAND, Flight, hover_passes, plain  # noqa: E402


#: Fundo da caixa de colisao do imav_iris_small abaixo do base_link (model.sdf:
#: caixa de 0.20 m centrada em -0.126). O corpo NAO e simetrico em torno dele.
BODY_BELOW_BASE_M = 0.226


def load_room(run_dir):
    """Sala, vaos e bonecos do run, pela mesma construcao que desenha o SDF."""
    from imav_sim import arena_builder
    model = run_dir/'models'/'imav2026_arena'
    layout = json.loads((model/'babies.json').read_text())
    share = Path(arena_builder.__file__).resolve().parent.parent
    candidates = [share/'config'/'imav2026_arena.yaml']
    try:
        from ament_index_python.packages import get_package_share_directory
        candidates.insert(0, Path(get_package_share_directory('imav_sim'))/'config'/'imav2026_arena.yaml')
    except Exception:
        pass
    config = arena_builder.load_config(next(path for path in candidates if path.is_file()))
    truth = arena_builder.ground_truth(config, None, layout)['dark_room']
    truth['count'] = int(layout['count'])
    return truth


def window_clearance(samples, window, vehicle):
    """Menor folga do CORPO ate a borda do vao, entre as amostras que cruzam o
    plano da parede (+-0.15 m): (lateral, vertical, n)."""
    below, above = BODY_BELOW_BASE_M, vehicle['envelope_height']-BODY_BELOW_BASE_M
    lateral = vertical = math.inf
    count = 0
    for _, x, y, z in samples:
        if abs(x-window['plane_x']) > 0.15:
            continue
        count += 1
        lateral = min(lateral, window['width']/2-abs(y-window['y'])-vehicle['envelope_width']/2)
        vertical = min(vertical,
                       (window['z']+window['height']/2)-(z+above),
                       (z-below)-(window['z']-window['height']/2))
    return (None, None, 0) if not count else (lateral, vertical, count)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run-dir', type=Path, required=True)
    parser.add_argument('--altitude', type=float, default=1.5,
                        help='altura de decolagem; o vao azul esta centrado em 1.5 m')
    parser.add_argument('--settle', type=float, default=12.0)
    parser.add_argument('--mission-timeout', type=float, default=300.0)
    parser.add_argument('--land', type=float, default=45.0)
    parser.add_argument('--require-count', action='store_true',
                        help='o veredito exige tambem a contagem igual a real; sem isto, so '
                             'entrar e sair (a contagem fica registrada, sem decidir)')
    args = parser.parse_args()
    if not (args.run_dir/'profile_resolved.yaml').is_file():
        parser.error('run-dir precisa conter o perfil registrado')
    profile = yaml.safe_load((args.run_dir/'profile_resolved.yaml').read_text())
    metadata = json.loads((args.run_dir/'metadata.json').read_text())
    if metadata.get('kind') != 'sim' or metadata.get('ros_domain_id') != os.environ.get('ROS_DOMAIN_ID'):
        parser.error('ensaio exclusivo da simulacao registrada no ROS_DOMAIN_ID atual')
    launch = profile['launch']
    if not launch.get('room_inspect'):
        parser.error('perfil sem room_inspect: use sim_m2_room')
    room = load_room(args.run_dir)
    window = dict(room['windows']['blue'], plane_x=room['windows']['plane_x'])
    output = args.run_dir/'flight'
    if (output/'report.json').exists():
        parser.error('ensaio ja registrado; use uma nova execucao para preservar a evidencia')
    output.mkdir(exist_ok=True)

    rclpy.init()
    node = Flight()
    node.chain = {'room_inspect': [], 'babies': [], 'light': [], 'count': []}
    for key, topic in (('room_inspect', '/autonomy/room_inspect/status'),
                       ('babies', '/perception/babies/status'),
                       ('light', '/room_light/status'), ('count', '/mission2/baby_count')):
        node.create_subscription(
            String, topic,
            lambda m, key=key: node.chain[key].append(dict(json.loads(m.data), wall=time.monotonic())), 10)
    node.chain['passages'] = []

    def on_passages(msg, node=node):
        data = json.loads(msg.data)
        node.chain['passages'].append({'wall': time.monotonic(), 'passages': [
            {k: p.get(k) for k in ('class', 'measured_width_m', 'measured_height_m', 'center',
                                   'normal', 'distance_m')} for p in data.get('passages', [])]})
    node.create_subscription(String, '/perception/passages', on_passages, 10)
    node.endpoints['room_inspect_enable'] = node.create_client(
        SetBool, '/autonomy/room_inspect/enable')
    # O vao da sala e atravessado pelo window_traverse, como as janelas do
    # percurso. Num voo so da Missao 2 ele nao voou nada antes: e habilitado
    # quando o room_inspect, diante da parede, pede a travessia.
    node.endpoints['window_enable'] = node.create_client(SetBool, '/autonomy/precision/enable')
    node.chain['window'] = []
    node.chain['perception'] = []
    node.create_subscription(
        String, '/autonomy/precision/status',
        lambda m: node.chain['window'].append(dict(json.loads(m.data), wall=time.monotonic())), 10)

    def on_perception_status(msg, node=node):
        data = json.loads(msg.data)
        node.chain['perception'].append({'wall': time.monotonic(), **{
            k: data.get(k) for k in ('state', 'detections', 'depth_openings', 'unpainted_openings',
                                     'window_tracking_state', 'window_last_rejection',
                                     'window_measured_size_m', 'opening_rejections')}})
    node.create_subscription(String, '/perception/status', on_perception_status, 10)
    # O que o detector de bonecos viu, um quadro por ponto de vista, para conferir
    # depois a deteccao e a projecao no piso.
    from sensor_msgs.msg import Image
    from rclpy.qos import qos_profile_sensor_data
    node.baby_frames = {}

    def on_baby_debug(msg, node=node):
        status = node.chain['room_inspect'][-1] if node.chain['room_inspect'] else {}
        if status.get('note') == 'CONTANDO':
            node.baby_frames[status.get('viewpoints_left')] = (
                bytes(msg.data), msg.height, msg.width,
                [s for s in node.truth[-1:]], status.get('tracks'))
    node.create_subscription(Image, '/perception/babies/debug', on_baby_debug, qos_profile_sensor_data)

    report = {'verdict': 'FAIL', 'scope': 'mission2_room',
              'takeoff_requested_m': args.altitude,
              'localization_provider': launch['localization_provider'],
              'ros_domain_id': metadata['ros_domain_id'],
              'truth': {'babies': room['count'], 'window': window,
                        'room': {k: room[k] for k in ('xmin', 'xmax', 'ymin', 'ymax')},
                        'baby_positions': room['babies']}}
    marks = {}

    def last(key):
        return node.chain[key][-1] if node.chain[key] else {}

    try:
        node.wait_ready(30.)
        if node.ap_status.armed or node.ap_status.flying:
            raise RuntimeError('teste exige veiculo inicialmente desarmado no solo')
        node.settle_discovery(True)
        ground_height = statistics.mean(s[3] for s in node.truth[-10:])
        report['ground_height_m'] = ground_height
        mode = node.call('mode', ModeSwitch.Request(mode=GUIDED))
        if not mode.status:
            raise RuntimeError(f'GUIDED recusado, modo atual {mode.curr_mode}')
        report['prearm'] = node.wait_armable()
        armed = node.call('arm', ArmMotors.Request(arm=True))
        if not armed.result:
            raise RuntimeError('armar recusado; o EKF tem origem?')
        node.armed_at = time.monotonic()
        takeoff = node.call('takeoff', Takeoff.Request(alt=float(args.altitude)))
        if not takeoff.status:
            raise RuntimeError('takeoff recusado')
        node.wait_for(lambda: node.ap_fresh() and node.ap_status.flying, 30., 'AP confirmar flying=true')
        node.spin(args.settle)
        recent = [s[3] for s in node.truth if s[0] >= time.monotonic()-1.0]
        if not hover_passes(recent, ground_height, args.altitude):
            raise RuntimeError('altura de decolagem nao confirmada')

        node.wait_for(lambda: last('room_inspect').get('flight_ready', False),
                      30., 'room_inspect pronto em voo')
        enabled = node.call('room_inspect_enable', SetBool.Request(data=True))
        if not enabled.success:
            raise RuntimeError(f'room_inspect recusou habilitar: {enabled.message}')
        marks['enabled'] = time.monotonic()
        node.wait_for(lambda: (last('room_inspect').get('stage') == 'enter'
                               or last('room_inspect').get('abort')),
                      120., 'room_inspect chegar diante da parede da sala')
        marks['at_the_wall'] = time.monotonic()
        if not last('room_inspect').get('abort'):
            crossing = node.call('window_enable', SetBool.Request(data=True))
            if not crossing.success:
                raise RuntimeError(f'window_traverse recusou habilitar: {crossing.message}')
        node.wait_for(lambda: (last('room_inspect').get('stage') == 'done'
                               or last('room_inspect').get('abort')),
                      args.mission_timeout, 'room_inspect sair da sala ou abortar')
        marks['done'] = time.monotonic()
        node.spin(1.5)      # o LED apaga em `done`; o status dele chega a 5 Hz
        if last('room_inspect').get('abort'):
            raise RuntimeError(f"room_inspect abortou: {last('room_inspect')['abort']}")

        # --- medidas na verdade do Gazebo ----------------------------------
        def stage_window(stage):
            rows = [r['wall'] for r in node.chain['room_inspect'] if r.get('stage') == stage]
            return (min(rows), max(rows)) if rows else (math.inf, -math.inf)

        def during(stage):
            start, end = stage_window(stage)
            return [s for s in node.truth if start <= s[0] <= end]

        vehicle = profile['vehicle']
        clear_in = window_clearance(during('enter'), window, vehicle)
        report['last_window_status'] = {k: last('window').get(k) for k in
                                        ('stage', 'note', 'crossings', 'abort', 'tracking_state', 'rejected')}
        clear_out = window_clearance(during('exit'), window, vehicle)
        inside = [s for s in node.truth
                  if room['xmin'] < s[1] < room['xmax'] and room['ymin'] < s[2] < room['ymax']]
        # La dentro, fora das travessias: distancia a parede mais proxima.
        manoeuvres = [s for stage in ('survey', 'turn', 'realign') for s in during(stage)]
        wall_gap = min((min(s[1]-room['xmin'], room['xmax']-s[1], s[2]-room['ymin'], room['ymax']-s[2])
                        for s in manoeuvres), default=None)
        counted = int(last('room_inspect').get('count', -1))
        final = last('count')
        light_rows = node.chain['light']
        lit_inside = [r for r in light_rows if r.get('on')]
        first_in, last_in = (inside[0][0], inside[-1][0]) if inside else (None, None)
        dark_inside = [r for r in light_rows
                       if first_in is not None and first_in+0.5 < r['wall'] < last_in-0.5 and not r.get('on')]
        report['count'] = {
            'counted': counted, 'actual': room['count'],
            'ba_fraction': (0.0 if counted > room['count'] or room['count'] == 0
                            else counted/room['count']),
            'published_final': bool(final.get('final')) and int(final.get('count', -1)) == counted,
            'tracks': last('room_inspect').get('tracks'),
            'frames': last('room_inspect').get('frames')}
        report['window'] = {
            'in': dict(zip(('lateral_m', 'vertical_m', 'samples'), clear_in)),
            'out': dict(zip(('lateral_m', 'vertical_m', 'samples'), clear_out))}
        report['inside'] = {'seconds': None if not inside else inside[-1][0]-inside[0][0],
                            'min_wall_gap_m': wall_gap,
                            'max_z_m': max((s[3] for s in inside), default=None)}
        report['light'] = {'on_samples': len(lit_inside), 'off_while_inside': len(dark_inside),
                           'off_at_the_end': not last('light').get('on', True)}
        report['timeline'] = [(r.get('stage'), r.get('note')) for i, r in enumerate(node.chain['room_inspect'])
                              if i == 0 or (r.get('stage'), r.get('note')) !=
                              (node.chain['room_inspect'][i-1].get('stage'), node.chain['room_inspect'][i-1].get('note'))]
        margins = [clear_in[0], clear_in[1], clear_out[0], clear_out[1],
                   None if wall_gap is None else wall_gap-vehicle['envelope_width']/2]
        in_and_out = (all(v is not None and v > 0 for v in margins)
                      and not dark_inside and report['light']['off_at_the_end'])
        counted_right = counted == room['count'] and report['count']['published_final']
        report['in_and_out'] = in_and_out
        report['counted_right'] = counted_right
        good = in_and_out and (counted_right or not args.require_count)
        report['verdict'] = 'PASS' if good else 'FAIL'
        if not good:
            report['error'] = ('folga no vao, parede ou LED fora do esperado; ver secoes'
                               if not in_and_out else
                               'contou A MAIS: o rulebook zera' if counted > room['count'] else
                               'contagem diferente da real')
    except (RuntimeError, KeyError, IndexError) as error:
        report['error'] = str(error)
    finally:
        report['marks'] = marks
        report['chain_delivery'] = node.chain_delivery()
        report['last_room_inspect_status'] = last('room_inspect') or None
        if node.armed_at is not None:
            try:
                node.call('room_inspect_enable', SetBool.Request(data=False), timeout=5.)
                node.call('window_enable', SetBool.Request(data=False), timeout=5.)
            except RuntimeError as error:
                report.setdefault('disable_errors', {})['room_inspect_enable'] = str(error)
            try:
                landed = node.call('mode', ModeSwitch.Request(mode=LAND), timeout=10.)
                if not landed.status:
                    raise RuntimeError('LAND recusado')
                node.wait_for(lambda: node.ap_fresh() and not node.ap_status.flying
                              and not node.ap_status.armed,
                              args.land, 'pouso e desarme confirmados pelo AP')
                report['landing_confirmed'] = True
            except RuntimeError as error:
                report['landing_error'] = str(error)
                report['verdict'] = 'FAIL'
        (output/'report.json').write_text(
            json.dumps(report, indent=2, allow_nan=False, default=plain)+'\n')
        (output/'trace.json').write_text(json.dumps(
            {'truth': node.truth, 'chain': node.chain, 'chain_io': node.chain_io},
            allow_nan=False, default=plain)+'\n')
        node.save_frames(output/'debug')
        try:
            import cv2
            import numpy as np
            for key, (data, height, width, truth, tracks) in node.baby_frames.items():
                image = np.frombuffer(data, np.uint8).reshape(height, width, 3)
                cv2.imwrite(str(output/f'babies_view_{key}.jpg'), image)
                (output/f'babies_view_{key}.json').write_text(json.dumps(
                    {'truth': truth, 'tracks': tracks}, default=plain))
        except Exception as error:                      # diagnostico nao derruba o relatorio
            report['baby_frames_error'] = str(error)
        node.destroy_node()
        rclpy.shutdown()
    print(json.dumps({k: report[k] for k in report if not k.startswith('last_') and k != 'truth'},
                     indent=2, default=plain))
    print('report:', output/'report.json')
    return 0 if report['verdict'] == 'PASS' else 1


if __name__ == '__main__':
    raise SystemExit(main())
