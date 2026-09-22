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

Com `--hotbox` (Missao 3, ADR 0021, perfil `sim_m3_circuit`): depois da
janela 2, espera `hotbox_seek` concluir ou a guarda `hotbox_release` soltar o
cone, deixa o cone assentar e mede onde ele parou pela verdade do Gazebo
(`/link_states`, link `payload_cone_link`). Sem a flag nada muda.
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
from pymavlink import mavutil
from imav_sim.thermal_scene import load_hotboxes
from std_msgs.msg import String
from std_srvs.srv import SetBool

sys.path.insert(0, str(Path(__file__).resolve().parent))
from fly_bar import BAR, clearance_profile, crossing  # noqa: E402
from fly_window import GUIDED, LAND, Flight, hover_passes, plain  # noqa: E402

#: Barras azuis: cilindros r=0.025 em x=3.5 e 4.5 (1 m entre elas, quadros
#: proprios), z=0.80 -> fundo em 0.775.
BLUE = {'x_first': 3.5, 'x_last': 4.5, 'bottom_z': 0.775}
#: Quadro de tubos (Fig. 13b do V4, postes a 0.75 m pelo desenho da arena de
#: 14/set/2026): tubos r=0.05; postes frontais em x=6.2, y=+-0.375; travessa em
#: z=0.461; diagonal a 45 graus do poste direito (y=-0.375, z=0.922) ao esquerdo
#: (y=+0.375, z=1.672); poste de tras em x=7.2, y=0.
TUBES = {'front_x': 6.2, 'back_x': 7.2, 'half_width': 0.375, 'radius': 0.05,
         'bar_z': 0.461, 'diag': ((-0.375, 0.922), (0.375, 1.672))}
#: Segunda janela: copia do painel de x=1.5 em x=8.2; molduras em 8.18. A
#: abertura medida e a da cor que o perfil manda procurar depois dos tubos.
WINDOW2_BY_COLOUR = {'blue': {'plane_x': 8.18, 'y': -0.35, 'z': 1.60},
                     'red': {'plane_x': 8.18, 'y': 0.35, 'z': 1.60}}
#: Caixa quente (Missao 3, ADR 0021/0022): a posicao vem do proprio SDF da
#: arena (a caixa marcada `_hot`), porque as tres ficam espalhadas num circulo
#: e mudar o SDF nao pode deixar a verdade do teste mentindo. 0.396x0.278x0.132,
#: topo em 0.132. Tolerancia de PASS = meio-lado da caixa (0.198, 0.139); teto
#: de 0.30 m separa "o cone caiu perto da caixa" de "ainda preso ou no ar".
ARENA_SDF = (Path(__file__).resolve().parent.parent / 'src' / 'imav_sim'
             / 'models' / 'imav2026_arena' / 'model.sdf')
_HOT = next(box for box in load_hotboxes(ARENA_SDF) if box.hot)
HOTBOX = {'x': float(_HOT.centre[0]), 'y': float(_HOT.centre[1]),
          'half_width': 0.198, 'half_depth': 0.139, 'ceiling_z': 0.30}
#: O cone e um link direto do modelo iris_imav (nao aninhado sob o submodelo
#: iris, ao contrario do base_link) — ver payload_cone_link no
#: iris_imav.sdf.in e o plugin PayloadReleasePlugin.
CONE_LINK = 'iris_imav::payload_cone_link'
#: ArUcos do fim das passagens (pouso de precisao, ADR 0024): preenchido por
#: `load_truth`. PASS = centro do veiculo a no maximo isto do centro do marcador.
SIDE_MARKERS = {}
PRECISION_LAND_TOLERANCE_M = 0.20
#: Plataforma movel (ADR 0025): o prato tem 0.80 m; o centro do veiculo tem de
#: ficar a no maximo isto do centro do PRATO no instante medido, e em cima dele.
PLATFORM_LAND_TOLERANCE_M = 0.25
PLATE_LINK = 'landing_platform::plate'
#: Quanto tempo o veiculo tem de continuar em cima do prato depois do corte.
PLATE_SETTLE_S = 10.0

CHAIN = (('bar', 'bar_cross', '/autonomy/bar/status', '/autonomy/bar/enable', 'descend'),
         ('under', 'bar_under', '/autonomy/under/status', '/autonomy/under/enable', 'climb'),
         ('tubes', 'tube_pass', '/autonomy/tubes/status', '/autonomy/tubes/enable', 'pass'))


def load_truth(run_dir):
    """Verdade da arena GERADA para este run (ADR 0023).

    As tabelas acima sao as do desenho cotado com o drone nascendo no corredor
    (ADR 0022). Na arena do Rulebook V5 o percurso fica 2.3 m a direita da
    decolagem e as caixas sao sorteadas por execucao: aqui tudo e relido de
    `imav_sim.arena_builder.ground_truth` e do `hotboxes.json` do run.
    """
    import fly_window
    from ament_index_python.packages import get_package_share_directory
    from imav_sim import arena_builder
    config = arena_builder.load_config(
        Path(get_package_share_directory('imav_sim'))/'config'/'imav2026_arena.yaml')
    record = json.loads((run_dir/'models'/'imav2026_arena'/'hotboxes.json').read_text())
    truth = arena_builder.ground_truth(config, record['boxes'])
    BAR.update({k: truth['red_bar'][k] for k in ('plane_x', 'top_z', 'post_y', 'post_r')})
    BLUE.update(truth['blue_bars'])
    TUBES.update(truth['tubes'])
    for colour in ('blue', 'red'):
        WINDOW2_BY_COLOUR[colour] = dict(truth['window_2'][colour],
                                         plane_x=truth['window_2']['plane_x'])
    HOTBOX.update({k: truth['hotbox'][k] for k in ('x', 'y', 'half_width', 'half_depth')},
                  seed=record['seed'])
    fly_window.WINDOW = (truth['window_1']['plane_x'], truth['window_1']['blue']['y'],
                         truth['window_1']['blue']['z'])
    SIDE_MARKERS.update(truth['side_markers'])
    return truth


def tube_margins(samples, half_width, half_height):
    """Menor folga do envelope a cada tubo do quadro, na verdade do Gazebo.

    Postes: distancia horizontal ao eixo menos raio menos meio envelope, nas
    amostras a menos de 0.2 m do plano do poste. Travessa: distancia vertical.
    Diagonal: distancia no plano y-z do centro do corpo a reta, menos o raio,
    menos o meio-diagonal do envelope (conservador). Sem amostra, None.
    """
    r = TUBES['radius']
    y0 = TUBES.get('y', 0.0)
    out = {}
    for name, x_plane, y_post in (('front_left', TUBES['front_x'], TUBES['half_width']),
                                  ('front_right', TUBES['front_x'], -TUBES['half_width']),
                                  ('back', TUBES['back_x'], 0.0)):
        rows = [s for s in samples if abs(s[1]-x_plane) <= .2]
        out[name] = None if not rows else min(abs(s[2]-y0-y_post) for s in rows)-r-half_width
    rows = [s for s in samples if abs(s[1]-TUBES['front_x']) <= .2 and abs(s[2]-y0) <= TUBES['half_width']]
    out['horizontal'] = None if not rows else min(abs(s[3]-TUBES['bar_z']) for s in rows)-r-half_height
    # Pontas da diagonal em (y relativo ao eixo do percurso, z). Nomes proprios:
    # reusar `y0` aqui trocava o eixo do percurso pelo pe da diagonal e a folga
    # saia medida contra o y errado (sempre ~1 m, nunca reprovava).
    (ya, za), (yb, zb) = TUBES['diag']
    length = math.hypot(yb-ya, zb-za)
    body = math.hypot(half_width, half_height)

    def to_diag(y, z):
        t = max(0.0, min(1.0, ((y-ya)*(yb-ya)+(z-za)*(zb-za))/length**2))
        return math.hypot(y-(ya+t*(yb-ya)), z-(za+t*(zb-za)))
    out['diagonal'] = None if not rows else min(to_diag(s[2]-y0, s[3]) for s in rows)-r-body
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
    parser.add_argument('--hotbox', action='store_true',
                        help='Missao 3: depois da janela 2, busca e centraliza sobre a '
                             'caixa quente e mede onde o cone caiu, pela verdade do Gazebo')
    parser.add_argument('--cone-settle', type=float, default=5.0,
                        help='tempo parado apos a soltura antes de medir onde o cone parou')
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
    if launch['localization_provider'] not in ('sitl_gps', 'cuvslam'):
        # sitl_gps: voo isolado da VIO (ADR 0013). cuvslam: a mesma malha do
        # drone real, posicao so pela ponte ExternalNav (sim_m1_vio_circuit,
        # sim_m3_vio_circuit); exige set_ekf_origin antes de armar.
        parser.error('o circuito exige sitl_gps (referencia isolada) ou cuvslam (ExternalNav)')
    if args.hotbox:
        for flag in ('thermal_detection', 'hotbox_release', 'hotbox_seek'):
            if not launch.get(flag):
                parser.error(f'--hotbox exige {flag}: use sim_m3_circuit')
    load_truth(args.run_dir)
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
    entry = bool(launch.get('course_entry'))
    if entry:
        node.chain['entry'] = []
        node.create_subscription(String, '/autonomy/entry/status',
                                 lambda m: node.chain['entry'].append(json.loads(m.data)), 10)
        node.endpoints['entry_enable'] = node.create_client(SetBool, '/autonomy/entry/enable')
    precision = bool(launch.get('precision_land'))
    if precision:
        if not args.hotbox:
            parser.error('perfil com precision_land exige --hotbox: o bastao dele e o cone solto')
        node.chain['precision_land'] = []
        node.create_subscription(String, '/autonomy/precision_land/status',
                                 lambda m: node.chain['precision_land'].append(json.loads(m.data)), 10)
        node.endpoints['precision_land_enable'] = node.create_client(
            SetBool, '/autonomy/precision_land/enable')
        node.plate_truth = []
        node.touch_truth = []
        node.kill_link = None
        if profile['precision_land']['target'] == 'platform':
            # Conexao aberta ANTES do voo: no instante do corte nao ha tempo para
            # esperar heartbeat. SITL: MAVLink em TCP 5762 + 10 x instancia.
            node.kill_link = mavutil.mavlink_connection(
                f"tcp:127.0.0.1:{5762+10*int(launch['instance'])}")
            if node.kill_link.wait_heartbeat(timeout=15) is None:
                parser.error('sem heartbeat MAVLink do SITL: o corte de motores nao funcionaria')

        def on_plate(msg, node=node):
            if PLATE_LINK in msg.name:
                pose = msg.pose[msg.name.index(PLATE_LINK)].position
                node.plate_truth.append((time.monotonic(), pose.x, pose.y, pose.z))
                del node.plate_truth[:-400]
                # Toque no prato: pose completa do prato e de cada elo do
                # veiculo, para ver quem empurra quem.
                node.touch_truth.append([time.monotonic()]+[
                    [name, p.position.x, p.position.y, p.position.z,
                     p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w]
                    for name, p in zip(msg.name, msg.pose)
                    if name == PLATE_LINK or name.endswith('::base_link')])
                del node.touch_truth[:-6000]
        node.create_subscription(LinkStates, '/link_states', on_plate, 10)
    if args.hotbox:
        node.chain['hotbox_seek'] = []
        node.chain['hotbox_release'] = []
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
        # So o perfil GPS exige zero produtores de /ap/tf; com cuvslam a ponte
        # ExternalNav e o unico e esperado.
        node.settle_discovery(launch['localization_provider'] == 'sitl_gps')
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

        # --- entrada no percurso (Rulebook V5, ADR 0023) -------------------------
        # A decolagem fica na passagem lateral: course_entry leva o veiculo ate
        # diante da janela 1. So ele e habilitado antes; o window_traverse
        # publica na mesma fonte e comeca a agir assim que habilitado.
        if entry:
            node.wait_for(lambda: last('entry').get('flight_ready', False),
                          30., 'course_entry pronto em voo')
            enable('course_entry', 'entry_enable')
            node.wait_for(lambda: last('entry').get('stage') == 'done' or last('entry').get('abort'),
                          args.stage_timeout, 'course_entry chegar diante da janela 1')
            marks['entry'] = time.monotonic()
            if last('entry').get('abort'):
                raise RuntimeError(f"course_entry abortou: {last('entry')['abort']}")
            report['entry'] = {'truth_xy': list(node.truth[-1][1:3]),
                               'status': {k: last('entry').get(k) for k in ('completed_stages', 'error_m')}}

        # Habilitar todos cedo nao inicia nada: cada um espera o seu bastao.
        node.wait_for(lambda: node.status and node.status[-1].get('flight_ready', False),
                      30., 'window_traverse pronto em voo')
        enable('window_traverse', 'enable')
        for key, name, _, _, _ in CHAIN:
            node.wait_for(lambda k=key: last(k).get('flight_ready', False), 30., f'{name} pronto em voo')
            enable(name, key+'_enable')
        if args.hotbox:
            # hotbox_seek fica em `waiting` ate o bastao da janela 2; habilitar
            # cedo nao inicia nada, como os demais (ADR 0011).
            node.wait_for(lambda: last('hotbox_seek').get('flight_ready', False),
                          30., 'hotbox_seek pronto em voo')
            enable('hotbox_seek', 'hotbox_seek_enable')
        if precision:
            node.wait_for(lambda: last('precision_land').get('flight_ready', False),
                          30., 'precision_land pronto em voo')
            enable('precision_land', 'precision_land_enable')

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

        # --- Missao 3: busca, centralizacao e soltura do cone -----------------
        if args.hotbox:
            node.wait_for(
                lambda: (last('hotbox_seek').get('stage') == 'done'
                         or last('hotbox_seek').get('abort')
                         or last('hotbox_release').get('state') == 'RELEASED'),
                args.stage_timeout, 'hotbox_seek concluir ou a guarda soltar o cone')
            marks['hotbox'] = time.monotonic()
            if last('hotbox_seek').get('abort'):
                raise RuntimeError(f"hotbox_seek abortou: {last('hotbox_seek')['abort']}")
            # A queda e fisica, nao instantanea: espera o cone assentar antes
            # de ler onde ele parou.
            node.spin(args.cone_settle)

        # --- pouso de precisao sobre um ArUco (ADR 0024) --------------------------
        if precision:
            node.wait_for(lambda: (last('precision_land').get('stage') == 'done'
                                   or last('precision_land').get('abort')),
                          args.stage_timeout+60., 'precision_land chegar sobre o marcador ou abortar')
            marks['precision_land'] = time.monotonic()
            if last('precision_land').get('abort'):
                raise RuntimeError(f"precision_land abortou: {last('precision_land')['abort']}")
            if last('precision_land').get('target_kind') == 'platform':
                # Plataforma movel. O escudo nao deixa a cadeia descer abaixo de
                # ~0.3 m do que esta embaixo; o comportamento acompanha o prato
                # ate land_height e ali, AINDA acompanhando (por isso o corte vem
                # antes de desabilitar qualquer coisa), os motores sao cortados:
                # ~0.14 m de queda com velocidade relativa nula. LAND nao serve:
                # segura posicao enquanto o prato anda — ficou 2.5 s parado a
                # 0.39 m do prato e custou 12.5 cm (run 20260920T070259) — e,
                # pousado, inclina com os motores ligados e se joga para fora (run
                # 20260920T063828: 2.4 m/s, 2.1 m do prato). O desarme normal a FC
                # recusa em voo (run 20260920T064510); o corte e o desarme
                # FORCADO da MAVLink (param2 = 21196). O rulebook pede isso
                # mesmo: parado, motor desligado, no alvo.
                link = node.kill_link
                link.mav.command_long_send(
                    link.target_system, link.target_component,
                    mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0, 0, 21196, 0, 0, 0, 0, 0)
                report['motor_cut'] = {'height_m': last('precision_land').get('height_m')}
                node.wait_for(lambda: node.ap_fresh() and not node.ap_status.armed,
                              5., 'motores cortados sobre o prato')
                report['motor_cut']['confirmed'] = True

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

        # So ate o bar_under entregar: com o pouso na plataforma (ADR 0025) o
        # veiculo VOLTA por esse mesmo x, a 2 m de altura e a 2 m das barras,
        # pela passagem lateral, e essas amostras nao sao a passagem por baixo.
        until_under = [s for s in after_w1 if s[0] <= marks['under']]
        under = within(until_under, BLUE['x_first']-.3, BLUE['x_last']+.3)
        report['blue_bars'] = {
            'crossed': bool(under),
            'highest_z_m': max((s[3] for s in under), default=None),
            'clearance_below_bar_m': (None if not under else
                                      BLUE['bottom_z']-(max(s[3] for s in under)+half_height)),
            'lowest_body_above_ground_m': (None if not under else
                                           min(s[3] for s in under)-half_height-ground_height),
            'status': {k: last('under').get(k) for k in ('completed_stages', 'abort',
                                                         'clearance_reason', 'bar_bottom_z_m')}}

        until_tubes = [s for s in after_w1 if s[0] <= marks['tubes']]
        inside = within(until_tubes, TUBES['front_x']-.3, TUBES['back_x']+.3)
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

        if args.hotbox:
            # Ground truth do Gazebo, nunca do controle (ver docstring do
            # modulo): onde o cone realmente parou, depois de assentar.
            cone_final = node.cone_truth[-1] if node.cone_truth else None
            cone_xy = None if cone_final is None else [cone_final[1], cone_final[2]]
            cone_z = None if cone_final is None else cone_final[3]
            cone_offset = (None if cone_xy is None else
                          [cone_xy[0]-HOTBOX['x'], cone_xy[1]-HOTBOX['y']])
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

        margins = [report['red_bar']['vertical_clearance_m'], report['red_bar']['lowest_clearance_m'],
                   report['blue_bars']['clearance_below_bar_m'],
                   report['blue_bars']['lowest_body_above_ground_m'],
                   report['tubes']['lateral_margin_m'],
                   report['window_2']['lateral_margin_m'], report['window_2']['vertical_margin_m']]
        good = (all(m is not None and m > 0 for m in margins)
                and all(report[k]['crossed'] for k in ('red_bar', 'blue_bars', 'tubes', 'window_2'))
                and not any(last(key).get('abort') for key, *_ in CHAIN)
                and report['max_altitude_m'] <= report['altitude_ceiling_m']
                and (not args.hotbox or report['hotbox']['pass']))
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
        if args.hotbox:
            report['last_hotbox_seek_status'] = last('hotbox_seek') or None
            report['last_hotbox_release_status'] = last('hotbox_release') or None
        if precision:
            report['last_precision_land_status'] = last('precision_land') or None
        if entry:
            report['last_entry_status'] = last('entry') or None
        for name in (['enable']+[key+'_enable' for key, *_ in CHAIN]
                     +(['entry_enable'] if entry else [])
                     +(['hotbox_seek_enable'] if args.hotbox else [])
                     +(['precision_land_enable'] if precision else [])):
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
                if precision:
                    # Verdade do Gazebo, depois do toque: onde o veiculo parou
                    # contra o centro do marcador escolhido.
                    target = last('precision_land').get('target') or [None, None, None]
                    kind = last('precision_land').get('target_kind', 'side_markers')
                    # O prato continua andando (e, no modo 2, arfando): mede 1 s
                    # depois do corte e de novo apos PLATE_SETTLE_S, mais que um
                    # ciclo inteiro de pitch. Pousar e escorregar para fora nao vale.
                    node.spin(1.0)
                    first = node.truth[-1]
                    first_plate = node.plate_truth[-1] if node.plate_truth else None
                    if kind == 'platform':
                        node.spin(PLATE_SETTLE_S-1.0)
                    touch = node.truth[-1]
                    if kind == 'platform':
                        plate = node.plate_truth[-1] if node.plate_truth else None
                        marker = None if plate is None else {'x': plate[1], 'y': plate[2]}
                        tolerance = PLATFORM_LAND_TOLERANCE_M
                        on_top = plate is not None and touch[3] > plate[3]-0.05
                    else:
                        marker = SIDE_MARKERS.get(int(target[2])) if target[2] is not None else None
                        tolerance, on_top = PRECISION_LAND_TOLERANCE_M, True
                    error = (None if marker is None else
                             [touch[1]-marker['x'], touch[2]-marker['y']])
                    landed = (error is not None and on_top
                              and math.hypot(*error) <= tolerance)
                    report['precision_land'] = {
                        'marker_id': target[2], 'marker_xy': None if marker is None else [marker['x'], marker['y']],
                        'touchdown_xy': [touch[1], touch[2]], 'error_m': error,
                        'error_norm_m': None if error is None else math.hypot(*error),
                        'tolerance_m': tolerance, 'pass': landed, 'target_kind': kind,
                        'on_top_of_target': on_top, 'touchdown_z_m': touch[3],
                        'settle_s': PLATE_SETTLE_S if kind == 'platform' else 1.0,
                        'error_after_1s_m': (None if kind != 'platform' or first_plate is None else
                                             [first[1]-first_plate[1], first[2]-first_plate[2]]),
                        'status': {k: last('precision_land').get(k) for k in
                                   ('completed_stages', 'abort', 'error_m', 'locked')}}
                    if not landed:
                        report['verdict'] = 'FAIL'
                        report.setdefault('error', 'pouso fora da tolerancia do marcador')
            except RuntimeError as error:
                report['landing_error'] = str(error)
                report['verdict'] = 'FAIL'
        (output/'report.json').write_text(
            json.dumps(report, indent=2, allow_nan=False, default=plain)+'\n')
        (output/'trace.json').write_text(json.dumps(
            {'truth': node.truth, 'precision': node.trace, 'chain': node.chain,
             'touch_truth': getattr(node, 'touch_truth', []),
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
