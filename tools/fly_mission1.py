#!/usr/bin/env python3
"""Ensaio do circuito da Missao 1: janela, barra por cima, barras por baixo,
tubos atravessados por dentro e segunda janela — em um voo, por bastoes (ADR 0019).

Este script **nao pilota**. Arma, decola, habilita os quatro comportamentos
e mede; quem propoe movimento sao os nos, quem comanda e o
`vehicle_command_bridge`. Reusa o `Flight` de `fly_window.py` e as medidas
no plano da barra de `fly_bar.py`, para que tres avaliadores nao divirjam
em silencio.

Ground truth do Gazebo e entrada exclusiva do avaliador, nunca do controle.
Cada obstaculo ganha uma secao no relatorio com a margem medida onde ela
decide se bateu ou passou.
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
from fly_bar import BAR, clearance_profile, crossing  # noqa: E402
from fly_window import GUIDED, LAND, Flight, hover_passes, plain  # noqa: E402

#: Barras azuis: cilindros r=0.025 em x=5.35 e 5.65, z=0.80 -> fundo em 0.775.
BLUE = {'x_first': 5.35, 'x_last': 5.65, 'bottom_z': 0.775}
#: Quadro de tubos (Fig. 13b do V4): tubos r=0.05; postes frontais em x=7.0,
#: y=+-0.5; travessa em z=0.461; diagonal do poste direito (y=-0.5, z=0.922)
#: ao alto do esquerdo (y=+0.5, z=1.922); poste de tras em x=8.0, y=0.
TUBES = {'front_x': 7.0, 'back_x': 8.0, 'half_width': 0.5, 'radius': 0.05,
         'bar_z': 0.461, 'diag': ((-0.5, 0.922), (0.5, 1.922))}
#: Segunda janela: copia do painel de x=2.5 em x=10.0; molduras em 9.98. A
#: abertura medida e a da cor que o perfil manda procurar depois dos tubos.
WINDOW2_BY_COLOUR = {'blue': {'plane_x': 9.98, 'y': -0.35, 'z': 1.60},
                     'red': {'plane_x': 9.98, 'y': 0.35, 'z': 1.60}}

CHAIN = (('bar', 'bar_cross', '/autonomy/bar/status', '/autonomy/bar/enable', 'descend'),
         ('under', 'bar_under', '/autonomy/under/status', '/autonomy/under/enable', 'climb'),
         ('tubes', 'tube_pass', '/autonomy/tubes/status', '/autonomy/tubes/enable', 'pass'))


def tube_margins(samples, half_width, half_height):
    """Menor folga do envelope a cada tubo do quadro, na verdade do Gazebo.

    Postes: distancia horizontal ao eixo menos raio menos meio envelope, nas
    amostras a menos de 0.2 m do plano do poste. Travessa: distancia vertical.
    Diagonal: distancia no plano y-z do centro do corpo a reta, menos o raio,
    menos o meio-diagonal do envelope (conservador). Sem amostra, None.
    """
    r = TUBES['radius']
    out = {}
    for name, x_plane, y_post in (('front_left', TUBES['front_x'], TUBES['half_width']),
                                  ('front_right', TUBES['front_x'], -TUBES['half_width']),
                                  ('back', TUBES['back_x'], 0.0)):
        rows = [s for s in samples if abs(s[1]-x_plane) <= .2]
        out[name] = None if not rows else min(abs(s[2]-y_post) for s in rows)-r-half_width
    rows = [s for s in samples if abs(s[1]-TUBES['front_x']) <= .2 and abs(s[2]) <= TUBES['half_width']]
    out['horizontal'] = None if not rows else min(abs(s[3]-TUBES['bar_z']) for s in rows)-r-half_height
    (y0, z0), (y1, z1) = TUBES['diag']
    length = math.hypot(y1-y0, z1-z0)
    body = math.hypot(half_width, half_height)

    def to_diag(y, z):
        t = max(0.0, min(1.0, ((y-y0)*(y1-y0)+(z-z0)*(z1-z0))/length**2))
        return math.hypot(y-(y0+t*(y1-y0)), z-(z0+t*(z1-z0)))
    out['diagonal'] = None if not rows else min(to_diag(s[2], s[3]) for s in rows)-r-body
    return out


def within(truth, x0, x1):
    return [s for s in truth if x0 <= s[1] <= x1]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run-dir', type=Path, required=True)
    parser.add_argument('--altitude', type=float, default=1.37)
    parser.add_argument('--settle', type=float, default=12.0)
    parser.add_argument('--observe', type=float, default=8.0)
    parser.add_argument('--land', type=float, default=45.0)
    parser.add_argument('--window-timeout', type=float, default=150.0)
    parser.add_argument('--stage-timeout', type=float, default=120.0,
                        help='por elo: barra, barras azuis, tubos, janela 2')
    args = parser.parse_args()
    if not (args.run_dir/'profile_resolved.yaml').is_file():
        parser.error('run-dir precisa conter o perfil registrado')
    profile = yaml.safe_load((args.run_dir/'profile_resolved.yaml').read_text())
    metadata = json.loads((args.run_dir/'metadata.json').read_text())
    if metadata.get('kind') != 'sim' or metadata.get('ros_domain_id') != os.environ.get('ROS_DOMAIN_ID'):
        parser.error('ensaio exclusivo da simulacao registrada no ROS_DOMAIN_ID atual')
    launch = profile['launch']
    for flag in ('window_traverse', 'bar_cross', 'bar_under', 'tube_pass'):
        if not launch.get(flag):
            parser.error(f'perfil sem {flag}: use sim_m1_gps_circuit')
    for section in ('window_traverse', 'bar_cross', 'bar_under', 'tube_pass'):
        if not profile[section].get('handover'):
            parser.error(f'{section}.handover precisa ser true: sem entregar, o proximo nao comanda')
    if profile['window_traverse']['stop_stage'] != 'traverse':
        parser.error('a janela precisa ir ate traverse para haver o que entregar')
    if launch['localization_provider'] != 'sitl_gps':
        parser.error('o circuito exige a referencia GPS isolada no SITL')
    output = args.run_dir/'flight'
    if (output/'report.json').exists():
        parser.error('ensaio ja registrado; use uma nova execucao para preservar a evidencia')
    output.mkdir(exist_ok=True)

    rclpy.init()
    node = Flight()
    node.chain = {key: [] for key, *_ in CHAIN}
    for key, _, topic, service, _ in CHAIN:
        node.create_subscription(String, topic,
                                 lambda m, k=key: node.chain[k].append(json.loads(m.data)), 10)
        node.endpoints[key+'_enable'] = node.create_client(SetBool, service)

    half_height = profile['vehicle']['envelope_height']/2
    half_width = profile['vehicle']['envelope_width']/2
    aperture_w = profile['perception']['blue_aperture_width']
    aperture_h = profile['perception']['blue_aperture_height']
    colour2 = profile['perception'].get('window_colour_after_release', 'blue')
    if colour2 not in WINDOW2_BY_COLOUR:
        parser.error('window_colour_after_release precisa ser blue ou red para o circuito')
    WINDOW2 = WINDOW2_BY_COLOUR[colour2]
    aperture2_w = profile['perception'][colour2+'_aperture_width']
    aperture2_h = profile['perception'][colour2+'_aperture_height']
    report = {'verdict': 'FAIL', 'scope': 'mission1_circuit',
              'takeoff_requested_m': args.altitude,
              'localization_provider': launch['localization_provider'],
              'ros_domain_id': metadata['ros_domain_id'],
              'truth': {'red_bar': dict(BAR), 'blue_bars': dict(BLUE),
                        'tubes': dict(TUBES), 'window_2': dict(WINDOW2)}}
    marks = {}

    def last(key):
        return node.chain[key][-1] if node.chain[key] else {}

    def enable(name, service):
        answer = node.call(service, SetBool.Request(data=True))
        if not answer.success:
            raise RuntimeError(f'{name} recusou habilitar: {answer.message}')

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

        # Habilitar todos cedo nao inicia nada: cada um espera o seu bastao.
        node.wait_for(lambda: node.status and node.status[-1].get('flight_ready', False),
                      30., 'window_traverse pronto em voo')
        enable('window_traverse', 'enable')
        for key, name, _, _, _ in CHAIN:
            node.wait_for(lambda k=key: last(k).get('flight_ready', False), 30., f'{name} pronto em voo')
            enable(name, key+'_enable')

        # --- janela 1 -------------------------------------------------------
        node.wait_for(lambda: node.status and node.status[-1].get('crossings', 0) >= 1,
                      args.window_timeout, 'travessia da janela 1 concluida')
        marks['window_1'] = time.monotonic()

        # --- barra vermelha, barras azuis, tubos ------------------------------
        for key, name, _, _, final in CHAIN:
            node.wait_for(lambda k=key, f=final: (f in last(k).get('completed_stages', [])
                                                  or last(k).get('abort')),
                          args.stage_timeout, f'{name} concluir ou abortar')
            marks[key] = time.monotonic()
            if last(key).get('abort'):
                raise RuntimeError(f'{name} abortou: {last(key)["abort"]}')

        # --- janela 2 -------------------------------------------------------
        node.wait_for(lambda: node.status and node.status[-1].get('rearmed', False),
                      15., 'janela rearmada pelo bastao do desvio')
        node.wait_for(lambda: node.status and node.status[-1].get('crossings', 0) >= 2,
                      args.window_timeout, 'travessia da janela 2 concluida')
        marks['window_2'] = time.monotonic()
        node.spin(args.observe)

        # --- medidas na verdade do Gazebo ----------------------------------------
        truth = node.truth
        after_w1 = [s for s in truth if s[0] >= marks['window_1']]
        red = crossing(after_w1, BAR['plane_x'])
        lowest = clearance_profile(after_w1, BAR['plane_x'], .3)
        report['red_bar'] = {
            'crossed': red is not None,
            'vertical_clearance_m': None if red is None else red['z']-half_height-BAR['top_z'],
            'lowest_clearance_m': None if lowest is None else lowest['z']-half_height-BAR['top_z'],
            'status': {k: last('bar').get(k) for k in ('completed_stages', 'abort', 'clearance_reason')}}

        under = within(after_w1, BLUE['x_first']-.3, BLUE['x_last']+.3)
        report['blue_bars'] = {
            'crossed': bool(under),
            'highest_z_m': max((s[3] for s in under), default=None),
            'clearance_below_bar_m': (None if not under else
                                      BLUE['bottom_z']-(max(s[3] for s in under)+half_height)),
            'lowest_body_above_ground_m': (None if not under else
                                           min(s[3] for s in under)-half_height-ground_height),
            'status': {k: last('under').get(k) for k in ('completed_stages', 'abort',
                                                         'clearance_reason', 'bar_bottom_z_m')}}

        inside = within(after_w1, TUBES['front_x']-.3, TUBES['back_x']+.3)
        margins = tube_margins(inside, half_width, half_height)
        report['tubes'] = {
            'crossed': (crossing(after_w1, TUBES['front_x']) is not None
                        and crossing(after_w1, TUBES['back_x']) is not None),
            'margins_m': margins,
            'lateral_margin_m': min((v for v in margins.values() if v is not None), default=None),
            'side': last('tubes').get('side'),
            'status': {k: last('tubes').get(k) for k in ('completed_stages', 'abort', 'lateral_m',
                                                         'frame_centre_m', 'back_post_seen')}}

        second = crossing([s for s in truth if s[0] >= marks['tubes']], WINDOW2['plane_x'])
        report['window_2'] = {
            'crossed': second is not None,
            'colour': colour2,
            'lateral_margin_m': (None if second is None else
                                 aperture2_w/2-abs(second['y']-WINDOW2['y'])-half_width),
            'vertical_margin_m': (None if second is None else
                                  aperture2_h/2-abs(second['z']-WINDOW2['z'])-half_height),
            'status': {k: node.status[-1].get(k) for k in ('crossings', 'rearmed', 'completed_stages')}}
        report['max_altitude_m'] = max(s[3] for s in after_w1)
        report['altitude_ceiling_m'] = profile['safety_shield']['max_altitude']

        margins = [report['red_bar']['vertical_clearance_m'], report['red_bar']['lowest_clearance_m'],
                   report['blue_bars']['clearance_below_bar_m'],
                   report['blue_bars']['lowest_body_above_ground_m'],
                   report['tubes']['lateral_margin_m'],
                   report['window_2']['lateral_margin_m'], report['window_2']['vertical_margin_m']]
        good = (all(m is not None and m > 0 for m in margins)
                and all(report[k]['crossed'] for k in ('red_bar', 'blue_bars', 'tubes', 'window_2'))
                and not any(last(key).get('abort') for key, *_ in CHAIN)
                and report['max_altitude_m'] <= report['altitude_ceiling_m'])
        report['verdict'] = 'PASS' if good else 'FAIL'
        if not good:
            report['error'] = 'alguma margem nao foi medida positiva; ver secoes por obstaculo'
    except (RuntimeError, KeyError, IndexError) as error:
        report['error'] = str(error)
    finally:
        report['marks'] = marks
        report['chain_delivery'] = node.chain_delivery()
        report['last_window_status'] = node.status[-1] if node.status else None
        for key, *_ in CHAIN:
            report[f'last_{key}_status'] = last(key) or None
        for name in ['enable']+[key+'_enable' for key, *_ in CHAIN]:
            if node.armed_at is not None:
                try:
                    node.call(name, SetBool.Request(data=False), timeout=5.)
                except RuntimeError as error:
                    report.setdefault('disable_errors', {})[name] = str(error)
        if node.armed_at is not None:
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
            {'truth': node.truth, 'precision': node.trace, 'chain': node.chain,
             'localization': node.localization_trace, 'perception': node.perception_trace,
             'chain_io': node.chain_io},
            allow_nan=False, default=plain)+'\n')
        node.save_frames(output/'debug')
        node.destroy_node()
        rclpy.shutdown()
    print(json.dumps({k: report[k] for k in report if not k.startswith('last_')}, indent=2, default=plain))
    print('report:', output/'report.json')
    return 0 if report['verdict'] == 'PASS' else 1


if __name__ == '__main__':
    raise SystemExit(main())
