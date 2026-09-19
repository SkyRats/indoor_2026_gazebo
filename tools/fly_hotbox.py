#!/usr/bin/env python3
"""Ensaio isolado da Missao 3 (ADR 0021): busca e centralizacao sobre a caixa
quente, soltura do cone e medida de onde ele caiu — sem voar a Missao 1 antes.

Perfil `sim_m3_seek` + mundo `imav2026_hotbox.world` (ver
`docs/mission3_hotbox.md`): o veiculo nasce 0,42 m depois do plano da janela 2,
ja olhando +X, e `hotbox_seek.require_baton: false` deixa `search` comecar
assim que o comportamento e habilitado, sem depender do bastao da janela 2 que
so a Missao 1 entrega.

Este script **nao pilota**. Arma, decola, habilita `hotbox_seek` e espera; quem
propoe movimento e o proprio no, e quem comanda e o `vehicle_command_bridge`.
Reusa o `Flight` de `fly_window.py` e as constantes `HOTBOX`/`CONE_LINK` de
`fly_mission1.py`, para que os dois ensaios nao divirjam em silencio sobre onde
a caixa e o cone estao.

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
from gazebo_msgs.msg import LinkStates
from std_msgs.msg import String
from std_srvs.srv import SetBool

sys.path.insert(0, str(Path(__file__).resolve().parent))
from fly_mission1 import CONE_LINK, HOTBOX, load_truth  # noqa: E402
from fly_window import GUIDED, LAND, Flight, hover_passes, plain  # noqa: E402

#: A posicao esperada da caixa quente vem de `fly_mission1.HOTBOX`, lida do
#: SDF da arena (caixa marcada `_hot`): as tres caixas ficam espalhadas num
#: circulo (ADR 0022), nao numa fileira com y por indice. A coerencia entre
#: `--hot-box` e a marca `_hot` e validada em `main`.

#: Notas de `hotbox_seek_policy.search` que so aparecem se a busca por odom
#: foi de fato exercida (e nao pulada por a termica ja ver a caixa ao sair da
#: janela, como nos runs do circuito citados em docs/mission3_hotbox.md).
SEARCH_NOTES = ('VARRENDO', 'LENDO_PONTA', 'PONTA_FRIA')


def actual_hot_index(arena_sdf):
    """Indice (1-3) da caixa marcada `_hot` na arena, pela mesma leitura do
    simulador (`imav_sim.thermal_scene.load_hotboxes`) — nao um numero fixo
    aqui, para nao divergir da arena se ela mudar."""
    from imav_sim.thermal_scene import load_hotboxes
    boxes = load_hotboxes(arena_sdf)
    hot = [box for box in boxes if box.hot]
    if len(hot) != 1:
        raise RuntimeError('arena sem exatamente uma hotbox marcada _hot')
    return int(hot[0].name.rsplit('_', 1)[-1])


def seek_timeline(chain):
    """Transicoes (stage, note) distintas do rastro de `hotbox_seek`, com o
    que cada uma tinha de estado de busca e altura."""
    timeline, last_key = [], None
    for row in chain:
        key = (row.get('stage'), row.get('note'))
        if key == last_key:
            continue
        last_key = key
        timeline.append({
            'stage': row.get('stage'), 'note': row.get('note'),
            'visiting': row.get('visiting'), 'visited': row.get('visited'),
            'targets_m': row.get('targets_m'), 'height_m': row.get('height_m')})
    return timeline


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run-dir', type=Path, required=True)
    parser.add_argument('--altitude', type=float, default=0.8,
                        help='a 0.8 m a termica (FOV 0.977 rad) cobre ~0.43 m a '
                             'frente; a fileira a 0.8 m fica fora do quadro, entao '
                             'a varredura por odom de hotbox_seek e exercida de verdade')
    parser.add_argument('--settle', type=float, default=12.0)
    parser.add_argument('--stage-timeout', type=float, default=120.0)
    parser.add_argument('--cone-settle', type=float, default=5.0,
                        help='tempo parado apos a soltura antes de medir onde o cone parou')
    parser.add_argument('--land', type=float, default=45.0)
    parser.add_argument('--hot-box', type=int, choices=(1, 2, 3), default=None,
                        help='indice da fileira esperado como quente; so muda o y '
                             'esperado (-0.45/0/+0.45) — a marca _hot no SDF tem de bater')
    args = parser.parse_args()
    if not (args.run_dir/'profile_resolved.yaml').is_file():
        parser.error('run-dir precisa conter o perfil registrado')
    profile = yaml.safe_load((args.run_dir/'profile_resolved.yaml').read_text())
    metadata = json.loads((args.run_dir/'metadata.json').read_text())
    if metadata.get('kind') != 'sim' or metadata.get('ros_domain_id') != os.environ.get('ROS_DOMAIN_ID'):
        parser.error('ensaio exclusivo da simulacao registrada no ROS_DOMAIN_ID atual')
    launch = profile['launch']
    for flag in ('thermal_detection', 'hotbox_release', 'hotbox_seek'):
        if not launch.get(flag):
            parser.error(f'perfil sem {flag}: use sim_m3_seek')
    if profile['hotbox_seek'].get('require_baton', True):
        parser.error('hotbox_seek.require_baton precisa ser false: use sim_m3_seek')
    # Arena gerada (ADR 0023): as caixas sao sorteadas por execucao; o indice
    # da quente e o do SDF gerado para ESTE run, e a posicao vem de load_truth.
    load_truth(args.run_dir)
    arena_sdf = args.run_dir/'models'/'imav2026_arena'/'model.sdf'
    hot_index = actual_hot_index(arena_sdf)
    args.hot_box = hot_index if args.hot_box is None else args.hot_box
    if hot_index != args.hot_box:
        parser.error(f'--hot-box {args.hot_box} nao bate com a marca _hot da arena '
                     f'(caixa {hot_index}); a simulacao so aquece a caixa {hot_index}')
    output = args.run_dir/'flight'
    if (output/'report.json').exists():
        parser.error('ensaio ja registrado; use uma nova execucao para preservar a evidencia')
    output.mkdir(exist_ok=True)

    rclpy.init()
    node = Flight()
    node.chain = {'hotbox_seek': [], 'hotbox_release': []}
    node.create_subscription(String, '/autonomy/hotbox_seek/status',
                             lambda m: node.chain['hotbox_seek'].append(json.loads(m.data)), 10)
    node.create_subscription(String, '/autonomy/hotbox/status',
                             lambda m: node.chain['hotbox_release'].append(json.loads(m.data)), 10)
    node.endpoints['hotbox_seek_enable'] = node.create_client(
        SetBool, '/autonomy/hotbox_seek/enable')
    node.cone_truth = []

    def on_cone_links(msg, node=node):
        if CONE_LINK not in msg.name:
            return
        pose = msg.pose[msg.name.index(CONE_LINK)].position
        node.cone_truth.append((time.monotonic(), pose.x, pose.y, pose.z))
    node.create_subscription(LinkStates, '/link_states', on_cone_links, 10)

    hotbox_y = HOTBOX['y']
    report = {'verdict': 'FAIL', 'scope': 'mission3_seek',
              'takeoff_requested_m': args.altitude,
              'localization_provider': launch['localization_provider'],
              'ros_domain_id': metadata['ros_domain_id'],
              'hot_box': {'index': args.hot_box, 'expected_xy_m': [HOTBOX['x'], hotbox_y]},
              'truth': {'hotbox': dict(HOTBOX)}}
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

        node.wait_for(lambda: last('hotbox_seek').get('flight_ready', False),
                      30., 'hotbox_seek pronto em voo')
        enabled = node.call('hotbox_seek_enable', SetBool.Request(data=True))
        if not enabled.success:
            raise RuntimeError(f'hotbox_seek recusou habilitar: {enabled.message}')
        marks['enabled'] = time.monotonic()

        node.wait_for(
            lambda: (last('hotbox_seek').get('stage') == 'done'
                     or last('hotbox_seek').get('abort')
                     or last('hotbox_release').get('state') == 'RELEASED'),
            args.stage_timeout, 'hotbox_seek concluir ou a guarda soltar o cone')
        marks['hotbox'] = time.monotonic()
        if last('hotbox_seek').get('abort'):
            raise RuntimeError(f"hotbox_seek abortou: {last('hotbox_seek')['abort']}")
        # A queda e fisica, nao instantanea: espera o cone assentar antes de
        # ler onde ele parou.
        node.spin(args.cone_settle)

        # --- medidas na verdade do Gazebo ----------------------------------
        cone_final = node.cone_truth[-1] if node.cone_truth else None
        cone_xy = None if cone_final is None else [cone_final[1], cone_final[2]]
        cone_z = None if cone_final is None else cone_final[3]
        cone_offset = (None if cone_xy is None else
                      [cone_xy[0]-HOTBOX['x'], cone_xy[1]-hotbox_y])
        hotbox_pass = (cone_offset is not None
                       and abs(cone_offset[0]) <= HOTBOX['half_width']
                       and abs(cone_offset[1]) <= HOTBOX['half_depth']
                       and cone_z < HOTBOX['ceiling_z'])
        report['hotbox'] = {
            'seeked': last('hotbox_seek').get('stage') == 'done',
            'released': last('hotbox_release').get('state') == 'RELEASED',
            'cone_seen': cone_final is not None,
            'cone_xy': cone_xy, 'cone_z_m': cone_z, 'cone_offset_m': cone_offset,
            'pass': hotbox_pass,
            'status': {k: last('hotbox_seek').get(k) for k in
                      ('completed_stages', 'abort', 'ground_error_m', 'release_state')}}
        report['seek_timeline'] = seek_timeline(node.chain['hotbox_seek'])
        report['search_exercised'] = any(
            row.get('note') in SEARCH_NOTES for row in node.chain['hotbox_seek'])
        report['max_altitude_m'] = max((s[3] for s in node.truth), default=None)
        report['altitude_ceiling_m'] = profile['safety_shield']['max_altitude']

        good = (hotbox_pass and not last('hotbox_seek').get('abort')
                and report['max_altitude_m'] is not None
                and report['max_altitude_m'] <= report['altitude_ceiling_m'])
        report['verdict'] = 'PASS' if good else 'FAIL'
        if not good:
            report['error'] = 'hotbox.pass nao confirmado, abort ocorreu ou altura estourou o teto'
    except (RuntimeError, KeyError, IndexError) as error:
        report['error'] = str(error)
    finally:
        report['marks'] = marks
        report['chain_delivery'] = node.chain_delivery()
        report['last_hotbox_seek_status'] = last('hotbox_seek') or None
        report['last_hotbox_release_status'] = last('hotbox_release') or None
        if node.armed_at is not None:
            try:
                node.call('hotbox_seek_enable', SetBool.Request(data=False), timeout=5.)
            except RuntimeError as error:
                report.setdefault('disable_errors', {})['hotbox_seek_enable'] = str(error)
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
            {'truth': node.truth, 'chain': node.chain, 'chain_io': node.chain_io},
            allow_nan=False, default=plain)+'\n')
        node.save_frames(output/'debug')
        node.destroy_node()
        rclpy.shutdown()
    print(json.dumps({k: report[k] for k in report if not k.startswith('last_')}, indent=2, default=plain))
    print('report:', output/'report.json')
    return 0 if report['verdict'] == 'PASS' else 1


if __name__ == '__main__':
    raise SystemExit(main())
