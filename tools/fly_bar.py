#!/usr/bin/env python3
"""Ensaio de voo da sequencia: atravessa a janela, depois passa por cima da barra.

Este script **nao pilota**. Ele arma, decola, habilita um comportamento de cada
vez e mede. Quem propoe movimento sao os nos `window_traverse` e `bar_cross`;
quem comanda e o `vehicle_command_bridge`.

Reusa o `Flight` de `fly_window.py` inteiro em vez de recopia-lo: a partida,
a espera de prearm, o pouso e a verdade da simulacao ja estao medidos la, e
duas copias divergiriam em silencio.

**A medida principal e no plano da barra**, e nao no fim do trecho. A metrica
da janela mediu o fim do segmento e reprovou uma travessia que passara pelo
centro — 113 mm relatados contra 37.7 mm reais no cruzamento. Aqui a folga
vertical e interpolada exatamente onde `x` cruza `4.00`, que e o unico
instante em que ela decide se bateu ou passou.

Ground truth do Gazebo e entrada exclusiva do avaliador, nunca do controle.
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

#: Barra vermelha do asset: cilindro de r=0.03 em x=2.50, z=1.60, ao longo de
#: Y entre postes em y=+-0.75. O topo, que e o que precisa ser livrado, fica
#: em 1.63. Conferido em src/imav_sim/models/imav2026_arena/model.sdf.
BAR = {'plane_x': 2.50, 'top_z': 1.63, 'post_y': 0.75, 'post_r': 0.03}
#: Barras azuis: dois cilindros de r=0.025 em z=0.80, em x=3.5 e x=4.5 (quadros
#: proprios, 1 m um do outro), com
#: postes em y=+-0.75. Passa-se por **baixo**, entao o que conta e a base em
#: 0.775 m e o **topo** do veiculo. Conferido no mesmo asset.
BLUE = {'planes_x': (3.5, 4.5), 'bottom_z': 0.775,
        'post_y': 0.75, 'post_r': 0.03}


def crossing(truth, plane_x):
    """Estado interpolado no instante em que o corpo cruza o plano da barra.

    Amostra mais proxima nao serve: a 0.4 m/s com a verdade a 20 Hz, duas
    amostras vizinhas ficam a 20 mm uma da outra, e a folga vertical que se
    quer medir e da mesma ordem da margem.
    """
    for before, after in zip(truth, truth[1:]):
        if before[1] < plane_x <= after[1]:
            span = after[1]-before[1]
            ratio = 0.0 if span <= 0 else (plane_x-before[1])/span
            return {'wall': before[0]+ratio*(after[0]-before[0]),
                    'y': before[2]+ratio*(after[2]-before[2]),
                    'z': before[3]+ratio*(after[3]-before[3])}
    return None


def reached(status, stage):
    """O comportamento chegou no estagio pedido, ou desistiu?

    `completed_stages` registra o estagio que foi **deixado**, entao um
    estagio terminal nunca aparece nela: de `done` nao se sai, e em `waiting`
    nada acontece. Esperar por `stage in completed_stages` com um desses e
    esperar para sempre — custou um ensaio dado como timeout depois de o
    veiculo ter passado por cima da barra com 443 mm de folga e pousado.
    """
    if not status:
        return False
    last = status[-1]
    return bool(stage in last.get('completed_stages', [])
                or last.get('stage') == stage
                or last.get('abort'))


def clearance_profile(truth, plane_x, half_length):
    """Menor folga vertical sobre a barra, na faixa em que o corpo a cobre.

    Cruzar alto e descer cedo demais bate igual. O minimo dentro da faixa
    `plane_x +- half_length` e o numero honesto, e o do plano e so onde ele
    costuma acontecer.
    """
    window = [s for s in truth if abs(s[1]-plane_x) <= half_length]
    if not window:
        return None
    lowest = min(window, key=lambda s: s[3])
    return {'z': lowest[3], 'x': lowest[1], 'samples': len(window)}


def under_crossings(truth, planes, bottom_z, half_height, half_width, post_y, post_r):
    """Estado do veiculo em cada plano de barra azul, por interpolacao.

    Por baixo o que decide e o **topo** do veiculo contra a base da barra —
    espelho exato da passagem por cima, onde o que decidia era a base do
    veiculo contra o topo da barra.
    """
    resultado = []
    for plane_x in planes:
        ponto = crossing(truth, plane_x)
        if ponto is None:
            resultado.append({'plane_x': plane_x, 'crossed': False})
            continue
        resultado.append({
            'plane_x': plane_x, 'crossed': True,
            'z_m': ponto['z'], 'y_m': ponto['y'],
            'vertical_clearance_m': bottom_z-(ponto['z']+half_height),
            'lateral_margin_m': (post_y-post_r-half_width)-abs(ponto['y'])})
    return resultado


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run-dir', type=Path, required=True)
    parser.add_argument('--altitude', type=float, default=1.6)
    parser.add_argument('--settle', type=float, default=8.0)
    parser.add_argument('--observe', type=float, default=10.0)
    parser.add_argument('--land', type=float, default=45.0)
    parser.add_argument('--window-timeout', type=float, default=120.0)
    parser.add_argument('--bar-timeout', type=float, default=90.0)
    args = parser.parse_args()
    if not (args.run_dir/'profile_resolved.yaml').is_file():
        parser.error('run-dir precisa conter o perfil registrado')
    profile = yaml.safe_load((args.run_dir/'profile_resolved.yaml').read_text())
    metadata = json.loads((args.run_dir/'metadata.json').read_text())
    if metadata.get('kind') != 'sim' or metadata.get('ros_domain_id') != os.environ.get('ROS_DOMAIN_ID'):
        parser.error('ensaio exclusivo da simulacao registrada no ROS_DOMAIN_ID atual')
    if not profile['launch'].get('bar_cross'):
        parser.error('perfil sem bar_cross: use sim_m1_gps_bar')
    if not profile['window_traverse'].get('handover'):
        parser.error('sem handover a janela nunca cala e o bar_cross nao comanda')
    if profile['window_traverse']['stop_stage'] != 'traverse':
        parser.error('a janela precisa ir ate traverse para haver o que entregar')
    if profile['launch']['localization_provider'] != 'sitl_gps':
        parser.error('a sequencia exige a referencia GPS isolada no SITL')
    bar_stage = profile['bar_cross']['stop_stage']
    if bar_stage not in ('waiting', 'approach', 'climb', 'over', 'descend',
                         'approach_low', 'duck', 'under', 'recover', 'done'):
        parser.error('bar_cross.stop_stage invalido')
    output = args.run_dir/'flight'
    if (output/'report.json').exists():
        parser.error('ensaio ja registrado; use uma nova execucao para preservar a evidencia')
    output.mkdir(exist_ok=True)

    rclpy.init()
    node = Flight()
    # O `Flight` so conhece o status da janela. A barra entra aqui, sem
    # alterar o arquivo que o ensaio da janela ja usa.
    node.bar_status = []
    node.create_subscription(String, '/autonomy/bar/status',
                             lambda m: node.bar_status.append(json.loads(m.data)), 10)
    node.endpoints['bar_enable'] = node.create_client(SetBool, '/autonomy/bar/enable')

    half_height = profile['vehicle']['envelope_height']/2
    half_width = profile['vehicle']['envelope_width']/2
    report = {'verdict': 'FAIL', 'scope': 'window_then_bar',
              'window_stop_stage': profile['window_traverse']['stop_stage'],
              'bar_stop_stage': bar_stage,
              'takeoff_requested_m': args.altitude,
              'localization_provider': profile['launch']['localization_provider'],
              'ros_domain_id': metadata['ros_domain_id'],
              'bar_truth': dict(BAR)}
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
        report['armed'] = bool(armed.result)
        if not armed.result:
            raise RuntimeError('armar recusado; o EKF tem origem?')
        node.armed_at = time.monotonic()
        takeoff = node.call('takeoff', Takeoff.Request(alt=float(args.altitude)))
        if not takeoff.status:
            raise RuntimeError('takeoff recusado')
        node.wait_for(lambda: node.ap_fresh() and node.ap_status.flying,
                      30., 'AP confirmar flying=true')
        node.spin(args.settle)
        recent = [s[3] for s in node.truth if s[0] >= time.monotonic()-1.0]
        if not hover_passes(recent, ground_height, args.altitude):
            raise RuntimeError('altura de decolagem nao confirmada')

        # --- janela, exatamente como o ensaio que ja passa ----------------
        node.wait_for(lambda: node.status and node.status[-1].get('flight_ready', False),
                      30., 'window_traverse pronto em voo')
        enabled = node.call('enable', SetBool.Request(data=True))
        if not enabled.success:
            raise RuntimeError(enabled.message)
        node.wait_for(lambda: node.status and 'traverse' in node.status[-1].get('completed_stages', []),
                      args.window_timeout, 'travessia da janela concluida')
        window_done = time.monotonic()
        report['window_completed_stages'] = node.status[-1].get('completed_stages', [])

        # --- barra ---------------------------------------------------------
        # Habilitar cedo nao inicia nada: o `bar_cross` espera o bastao, que
        # so aparece quando a janela chega em `done` com traverse concluido.
        node.wait_for(lambda: node.bar_status and node.bar_status[-1].get('flight_ready', False),
                      30., 'bar_cross pronto em voo')
        bar_enabled = node.call('bar_enable', SetBool.Request(data=True))
        if not bar_enabled.success:
            raise RuntimeError('bar_cross recusou habilitar: '+bar_enabled.message)
        # `completed_stages` registra o estagio que foi **deixado**, entao um
        # estagio terminal nunca aparece nela: de `done` nao se sai, e em
        # `waiting` nada acontece. Esperar por `bar_stage in completed_stages`
        # com um desses e esperar para sempre — custou um ensaio dado como
        # timeout depois de o veiculo ter passado por cima da barra com 443 mm
        # de folga e pousado. Estar **no** estagio pedido tambem conta.
        node.wait_for(lambda: reached(node.bar_status, bar_stage), args.bar_timeout,
                      f'bar_cross chegar em {bar_stage} ou abortar')
        node.spin(args.observe)
        last = node.bar_status[-1]
        report['bar'] = {
            'completed_stages': last.get('completed_stages', []),
            'abort': last.get('abort'), 'note': last.get('note'),
            'stages_seen': sorted({s['stage'] for s in node.bar_status}),
            'notes_seen': sorted({s['note'] for s in node.bar_status}),
            'bar_seen_ratio': (sum(bool(s.get('bar_seen')) for s in node.bar_status)
                               / len(node.bar_status)),
            'bar_class_seen': sorted({s['bar_class'] for s in node.bar_status
                                      if s.get('bar_class')}),
            'bar_top_z_m': last.get('bar_top_z_m'),
            'blocked_at_m': last.get('blocked_at_m'),
            'entry_altitude_m': last.get('entry_altitude_m')}

        after = [s for s in node.truth if s[0] >= window_done]
        report['bar']['truth_samples'] = len(after)
        report['max_altitude_m'] = max((s[3] for s in after), default=None)
        report['altitude_ceiling_m'] = profile['safety_shield']['max_altitude']
        point = crossing(after, BAR['plane_x'])
        report['crossing'] = None if point is None else {
            'z_m': point['z'], 'y_m': point['y'],
            'vertical_clearance_m': point['z']-half_height-BAR['top_z'],
            'lateral_margin_m': (BAR['post_y']-BAR['post_r']-half_width)-abs(point['y'])}
        report['lowest_over_bar'] = clearance_profile(after, BAR['plane_x'], .3)
        report['under_crossings'] = under_crossings(
            after, BLUE['planes_x'], BLUE['bottom_z'], half_height, half_width,
            BLUE['post_y'], BLUE['post_r'])
        # O pior caso e o ponto **mais alto** enquanto o corpo cobre as barras:
        # passar baixo e subir cedo demais raspa igual.
        faixa = [s for s in after
                 if BLUE['planes_x'][0]-.3 <= s[1] <= BLUE['planes_x'][1]+.3]
        report['highest_under_blue'] = None if not faixa else {
            'z': max(s[3] for s in faixa), 'samples': len(faixa),
            'vertical_clearance_m': BLUE['bottom_z']-(max(s[3] for s in faixa)+half_height)}
        if report['lowest_over_bar'] is not None:
            report['lowest_over_bar']['vertical_clearance_m'] = (
                report['lowest_over_bar']['z']-half_height-BAR['top_z'])

        # `reached` e nao `in completed_stages`: a mesma razao da espera, e
        # o mesmo erro cometido duas vezes. Um estagio terminal nunca entra na
        # lista, entao pedir `done` ali reprovava um voo que atravessou a
        # janela, passou por cima da barra com 461 mm de folga e pousou.
        good = (point is not None and last.get('abort') is None
                and reached(node.bar_status, bar_stage)
                and report['crossing']['vertical_clearance_m'] > 0
                and report['crossing']['lateral_margin_m'] > 0
                and report['lowest_over_bar']['vertical_clearance_m'] > 0
                and report['max_altitude_m'] <= report['altitude_ceiling_m'])
        # A passagem por baixo so e cobrada quando o ensaio foi ate la.
        if good and bar_stage in ('under', 'recover', 'done'):
            azuis = report['under_crossings']
            good = (all(c['crossed'] for c in azuis)
                    and all(c['vertical_clearance_m'] > 0 for c in azuis)
                    and all(c['lateral_margin_m'] > 0 for c in azuis)
                    and report['highest_under_blue'] is not None
                    and report['highest_under_blue']['vertical_clearance_m'] > 0)
        if good and bar_stage in ('descend', 'done'):
            # A volta a altura de entrada se mede **no fim do recover**, e nao
            # na ultima amostra da verdade: essa e de depois do pouso. Medido,
            # uma missao que passou por cima da barra vermelha com 524 mm e por
            # baixo das duas azuis com 30 e 86 mm foi reprovada porque a
            # comparacao usava o veiculo ja no chao.
            entry = last.get('entry_altitude_m')
            subiu = [s for s in after if s[1] > BLUE['planes_x'][1]]
            topo = max((s[3] for s in subiu), default=None)
            back = abs(topo-entry) if (entry is not None and topo is not None) else None
            report['returned_to_entry_m'] = back
            good = back is not None and back <= profile['bar_cross']['altitude_tolerance']*4
        report['verdict'] = 'PASS' if good else 'FAIL'
        if not good:
            report['error'] = ('a barra nao foi cruzada com folga medida'
                               if point is not None else
                               'o veiculo nunca cruzou o plano da barra')
    except (RuntimeError, KeyError, IndexError) as error:
        report['error'] = str(error)
    finally:
        report['last_window_status'] = node.status[-1] if node.status else None
        report['last_bar_status'] = node.bar_status[-1] if node.bar_status else None
        for name in ('enable', 'bar_enable'):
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
            {'truth': node.truth, 'precision': node.trace, 'bar': node.bar_status,
             'localization': node.localization_trace,
             'perception': node.perception_trace},
            allow_nan=False, default=plain)+'\n')
        node.destroy_node()
        rclpy.shutdown()
    print(json.dumps(report, indent=2))
    print('report:', output/'report.json')
    return 0 if report['verdict'] == 'PASS' else 1


if __name__ == '__main__':
    raise SystemExit(main())
