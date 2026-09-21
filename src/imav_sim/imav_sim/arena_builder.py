"""Gera o SDF estatico da arena IMAV 2026 (Rulebook V5) a partir do config.

Toda dimensao publica vive em ``config/imav2026_arena.yaml`` (milimetros, no
frame da figura do rulebook); este modulo so converte e desenha. As funcoes
de geometria pura (cadeia de modulos, amostragem das hotboxes) nao dependem
de ROS nem de arquivo em disco, e por isso sao testaveis isoladamente.

``build(config, out_dir, seed)`` escreve ``<out_dir>/imav2026_arena/`` com
``model.sdf``, ``model.config``, uma copia de ``materials/`` (o modelo gerado
sombreia ``model://imav2026_arena`` no GAZEBO_MODEL_PATH, entao os URIs de
material do SDF gerado tem de continuar resolvendo) e ``hotboxes.json`` --
evidencia de com que semente e em que posicoes as caixas do hot spot saíram.

O ``model.sdf`` commitado em ``src/imav_sim/models/imav2026_arena/`` E a
saida deste gerador para o config e a semente padrao (``hotspot.seed``); ver
``tests/unit/test_arena_builder.py::test_committed_model_matches_generator_defaults``.
"""
import argparse
import json
import math
import random
import re
import shutil
from pathlib import Path

import yaml

MODEL_NAME = 'imav2026_arena'

# --- constantes estruturais internas: nao variam por hardware/cenario, so
#     a forma como a construcao de hoje foi feita (regra 5 do AGENTS.md). ---
POST_RADIUS_M = 0.03
RED_BAR_RADIUS_M = 0.03
RED_POST_MARGIN_M = 0.4          # poste = altura da barra + esta folga
BLUE_BAR_RADIUS_M = 0.025
BLUE_POST_MARGIN_M = 0.7
WINDOW_POST_RADIUS_M = 0.03
WINDOW_POST_LENGTH_M = 2.2          # poste do painel de janelas (como hoje)


def load_config(path):
    return yaml.safe_load(Path(path).read_text())


# ---------------------------------------------------------------------
# geometria pura: figura (mm) -> mundo (m)
# ---------------------------------------------------------------------

def world_x(yf_mm, cfg):
    """Distancia ao longo do percurso, a partir da plataforma de decolagem."""
    return (yf_mm - cfg['takeoff']['yf_mm']) / 1000.0


def world_y(xf_mm, cfg):
    """Distancia lateral (esquerda positiva), a partir da plataforma de decolagem."""
    return (cfg['takeoff']['xf_mm'] - xf_mm) / 1000.0


def module_chain_yf(cfg):
    """Posicao Yf (mm) de cada modulo ao longo do percurso, pela cadeia do config.

    Pura funcao de soma acumulada; testada isoladamente em
    ``test_module_positions_follow_the_configured_chain``.
    """
    chain = cfg['course']['chain_mm']
    yf = {'window1': chain['window1']}
    yf['redbar'] = yf['window1'] + chain['window1_to_redbar']
    yf['bluebar1'] = yf['redbar'] + chain['redbar_to_bluebar1']
    yf['bluebar2'] = yf['bluebar1'] + chain['bluebar1_to_bluebar2']
    yf['tube_front'] = yf['bluebar2'] + chain['bluebar2_to_tube_front']
    yf['tube_back'] = yf['tube_front'] + chain['tube_depth']
    yf['window2'] = yf['tube_back'] + chain['tube_back_to_window2']
    yf['hotspot'] = yf['window2'] + chain['window2_to_hotspot']
    return yf


def module_world_positions(cfg):
    """Todas as posicoes de mundo (m) usadas pelo desenho, num dict plano."""
    yf = module_chain_yf(cfg)
    course_y = world_y(cfg['course']['centre_xf_mm'], cfg)
    positions = {'course_y': course_y}
    for name, value in yf.items():
        positions[name + '_x'] = world_x(value, cfg)

    positions['takeoff_x'] = world_x(cfg['takeoff']['yf_mm'], cfg)
    positions['takeoff_y'] = world_y(cfg['takeoff']['xf_mm'], cfg)
    positions['landing_x'] = world_x(cfg['landing_platform']['yf_mm'], cfg)
    positions['landing_y'] = world_y(cfg['landing_platform']['xf_mm'], cfg)

    frame = cfg['frame']
    positions['arena_xmin'] = world_x(0, cfg)
    positions['arena_xmax'] = world_x(frame['floor_yf_mm'], cfg)
    positions['arena_ymin'] = world_y(frame['floor_xf_mm'], cfg)
    positions['arena_ymax'] = world_y(0, cfg)

    room = cfg['dark_room']
    rx0, rx1 = room['xf_range_mm']
    ry0, ry1 = room['yf_range_mm']
    positions['room_xmin'] = world_x(ry0, cfg)
    positions['room_xmax'] = world_x(ry1, cfg)
    positions['room_ymin'] = world_y(rx1, cfg)
    positions['room_ymax'] = world_y(rx0, cfg)

    # Cadeia da Fig. 7 (borda direita da sala escura -> +700 -> +900 -> +300):
    # usada como um unico ponto acumulado (point_c) para ancorar o conjunto
    # da turbina lateralmente; o rulebook nao nomeia o que cada ponto
    # intermediario marca, entao nenhum deles vira coordenada isolada aqui
    # (ver docs/rulebook_v5_arena.md).
    m4 = cfg['mission4']
    room_right_xf = room['xf_range_mm'][1]
    point_c_xf = room_right_xf + m4['point_a_mm'] + m4['point_b_mm'] + m4['point_c_mm']
    turbine_yf = frame['floor_yf_mm'] - m4['depth_from_top_mm']
    positions['turbine_x'] = world_x(turbine_yf, cfg)
    positions['turbine_y'] = world_y(point_c_xf, cfg)
    ring_xf = frame['floor_xf_mm'] - m4['upper_right_from_right_mm']
    ring_yf = frame['floor_yf_mm'] - m4['upper_right_below_top_mm']
    positions['ring_x'] = world_x(ring_yf, cfg)
    positions['ring_y'] = world_y(ring_xf, cfg)
    return positions


def ground_truth(cfg, boxes=None, babies=None):
    """Verdade da arena em coordenadas de mundo, para os AVALIADORES de voo.

    E entrada exclusiva de quem mede (tools/fly_*.py), nunca do controle: a
    autonomia nao importa este modulo (invariante 9). Os deslocamentos das
    janelas e os raios vem da mesma construcao que ``render_sdf`` desenha.
    ``boxes`` e a lista de ``sample_hotboxes`` ou a de ``hotboxes.json``.
    """
    p = module_world_positions(cfg)
    y0 = p['course_y']
    hotspot = cfg['hotspot']
    tube = cfg['tube']
    half = tube['width_mm'] / 2000.0
    low = tube['crossbar_height_mm'] / 1000.0
    high = _diagonal_high_sign(tube)

    blue = _blue_side_sign(cfg['window_panel'])

    def window(x):
        # molduras 0.02 m antes do painel; vao azul 0.35 m para o lado
        # window_panel.blue_side do eixo e vermelho 0.35 m para o outro,
        # ambos centrados em z = 1.60
        return {'plane_x': x - 0.02,
                'blue': {'y': y0 + blue * 0.35, 'z': 1.60},
                'red': {'y': y0 - blue * 0.35, 'z': 1.60}}

    truth = {
        'course_y': y0,
        'window_1': window(p['window1_x']),
        'window_2': window(p['window2_x']),
        'red_bar': {'plane_x': p['redbar_x'], 'y': y0,
                    'top_z': cfg['red_bar']['height_mm'] / 1000.0 + RED_BAR_RADIUS_M,
                    'post_y': cfg['red_bar']['width_mm'] / 2000.0, 'post_r': POST_RADIUS_M},
        'blue_bars': {'x_first': p['bluebar1_x'], 'x_last': p['bluebar2_x'],
                      'bottom_z': cfg['blue_bars']['height_mm'] / 1000.0 - BLUE_BAR_RADIUS_M},
        'tubes': {'front_x': p['tube_front_x'], 'back_x': p['tube_back_x'], 'y': y0,
                  'half_width': half, 'radius': tube['diameter_mm'] / 2000.0, 'bar_z': low,
                  # (y relativo ao eixo, z) do pe e do alto da diagonal
                  'diag': [[-high * half, 2 * low], [high * half, 2 * low + 2 * half]]},
        'hotspot': {'x': p['hotspot_x'], 'y': y0, 'radius': hotspot['diameter_mm'] / 2000.0},
    }
    platform = cfg['landing_platform']
    truth['landing_platform'] = {
        'x': p['landing_x'], 'y': p['landing_y'],
        'stroke_m': platform['stroke_mm'] / 1000.0, 'speed_mps': platform['speed_mps'],
        'size_m': platform['marker_size_mm'] / 1000.0}
    markers = cfg['side_markers']
    marker_x = (world_x(cfg['floor']['strip_length_yf_range_mm'][1], cfg)
                + markers['marker_size_mm'] / 2000.0)
    truth['side_markers'] = {
        int(markers['left_id']): {'x': marker_x, 'y': p['takeoff_y']},
        int(markers['right_id']): {'x': marker_x, 'y': p['landing_y']},
        'size_m': markers['marker_size_mm'] / 1000.0}
    if boxes is not None:
        hot = next(box for box in boxes if box['hot'])
        truth['hotbox'] = {'x': hot['x'], 'y': hot['y'],
                           'half_width': hotspot['box_top_mm'][0] / 2000.0,
                           'half_depth': hotspot['box_top_mm'][1] / 2000.0,
                           'top_z': hotspot['box_height_mm'] / 1000.0}
    xmin, xmax, ymin, ymax = room_bounds(cfg)
    truth['dark_room'] = {'xmin': xmin, 'xmax': xmax, 'ymin': ymin, 'ymax': ymax,
                          'windows': room_windows(cfg)}
    if babies is not None:
        truth['dark_room']['babies'] = [{k: b[k] for k in ('x', 'y', 'z', 'posture', 'on_bed')}
                                        for b in babies['babies']]
        truth['dark_room']['beds'] = list(babies['beds'])
    return truth


# ---------------------------------------------------------------------
# amostragem das hotboxes
# ---------------------------------------------------------------------

def sample_hotboxes(centre, radius_m, box_size_m, min_gap_m, count, seed,
                     min_x=None, max_attempts=50000):
    """``count`` caixas axis-aligned (yaw 0), todas com os 4 cantos dentro do
    circulo (centre, radius_m), sem se sobrepor (folga >= ``min_gap_m``), e
    exatamente uma marcada quente -- tudo pelo mesmo ``random.Random(seed)``.

    ``min_x``: nenhuma borda de caixa fica antes desse x de mundo (faixa livre
    depois do painel 2, ``hotspot.window2_keepout_mm``). ``None`` nao restringe.

    Pura (sem I/O); determinada inteiramente por ``seed``. Levanta
    ``RuntimeError`` se ``max_attempts`` esgotar sem posicionar todas -- sinal
    de que o circulo e pequeno demais para a caixa e a folga pedidas.
    """
    rng = random.Random(seed)
    cx0, cy0 = centre
    half_l, half_w = box_size_m[0] / 2.0, box_size_m[1] / 2.0
    boxes = []
    attempts = 0
    while len(boxes) < count:
        attempts += 1
        if attempts > max_attempts:
            raise RuntimeError(
                'nao foi possivel posicionar as hotboxes sem sobreposicao '
                f'({count} caixas, circulo de raio {radius_m} m, '
                f'{max_attempts} tentativas)')
        r = radius_m * math.sqrt(rng.random())
        theta = rng.random() * 2.0 * math.pi
        cx = cx0 + r * math.cos(theta)
        cy = cy0 + r * math.sin(theta)
        corners = [(cx + sx * half_l, cy + sy * half_w)
                   for sx in (-1.0, 1.0) for sy in (-1.0, 1.0)]
        if any(math.hypot(px - cx0, py - cy0) > radius_m for px, py in corners):
            continue
        if min_x is not None and cx - half_l < min_x:
            continue
        if any(abs(cx - bx) < 2 * half_l + min_gap_m
               and abs(cy - by) < 2 * half_w + min_gap_m
               for bx, by in boxes):
            continue
        boxes.append((cx, cy))
    hot_index = rng.randrange(count)
    return [{'x': x, 'y': y, 'hot': i == hot_index}
            for i, (x, y) in enumerate(boxes)]


# ---------------------------------------------------------------------
# bebes da sala escura (Missao 2)
# ---------------------------------------------------------------------

def room_bounds(cfg):
    """(xmin, xmax, ymin, ymax) internos da sala escura, em mundo."""
    p = module_world_positions(cfg)
    return p['room_xmin'], p['room_xmax'], p['room_ymin'], p['room_ymax']


def room_windows(cfg):
    """Vaos da parede da frente da sala, como `_dark_room` os constroi:
    azul 0.60 x 0.50 m e vermelho 0.40 x 0.40 m, centrados em z = 1.50 — as
    mesmas medidas das janelas do percurso, que a percepcao ja conhece
    (`perception.blue_aperture_width/height`)."""
    xmin, _, ymin, _ = room_bounds(cfg)
    return {'plane_x': xmin,
            'blue': {'y': ymin + 1.75, 'z': 1.50, 'width': 0.60, 'height': 0.50},
            'red': {'y': ymin + 0.75, 'z': 1.50, 'width': 0.40, 'height': 0.40}}


def sample_babies(cfg, seed, max_attempts=20000):
    """Camas e bebes da sala escura: {'beds': [...], 'babies': [...]}.

    Rulebook V5 4.4.3: os bonecos ficam em camas ou no chao, sentados ou
    deitados, e a organizacao escolhe quantos. Aqui: `bed_count` camas
    encostadas nas paredes, e um numero sorteado em `count_range` de bebes, cada
    um numa cama (enquanto houver vaga) ou no chao, com postura e guinada
    sorteadas. Fluxo de numeros proprio (`babies-<seed>`): nao mexe no sorteio
    das hotboxes da mesma semente. Pura e determinada por `seed`.
    """
    spec = cfg['dark_room']['babies']
    rng = random.Random(f'babies-{seed}')
    xmin, xmax, ymin, ymax = room_bounds(cfg)
    margin = spec['wall_margin_mm'] / 1000.0
    bed_l, bed_w, bed_h = (v / 1000.0 for v in spec['bed_size_mm'])
    gap = spec['min_gap_mm'] / 1000.0
    length = spec['baby_length_mm'] / 1000.0

    beds = []
    attempts = 0
    while len(beds) < spec['bed_count']:
        attempts += 1
        if attempts > max_attempts:
            raise RuntimeError('nao coube o numero de camas pedido na sala escura')
        along_x = rng.random() < 0.5
        sx, sy = (bed_l, bed_w) if along_x else (bed_w, bed_l)
        wall = rng.choice(('back', 'left', 'right'))
        if wall == 'back':
            x, y = xmax - 0.06 - sx / 2, rng.uniform(ymin + 0.06 + sy / 2, ymax - 0.06 - sy / 2)
        else:
            x = rng.uniform(xmin + 0.8 + sx / 2, xmax - 0.06 - sx / 2)
            y = (ymax - 0.06 - sy / 2) if wall == 'left' else (ymin + 0.06 + sy / 2)
        if any(abs(x - b['x']) < (sx + b['sx']) / 2 + 0.15 and abs(y - b['y']) < (sy + b['sy']) / 2 + 0.15
               for b in beds):
            continue
        beds.append({'x': x, 'y': y, 'sx': sx, 'sy': sy, 'height': bed_h})

    count = rng.randint(*spec['count_range'])
    babies = []
    attempts = 0
    while len(babies) < count:
        attempts += 1
        if attempts > max_attempts:
            raise RuntimeError('nao coube o numero de bebes pedido na sala escura')
        on_bed = bool(beds) and rng.random() < spec['on_bed_ratio']
        if on_bed:
            bed = rng.choice(beds)
            reach_x, reach_y = max(0.0, bed['sx'] / 2 - length / 2), max(0.0, bed['sy'] / 2 - 0.15)
            x = bed['x'] + rng.uniform(-reach_x, reach_x)
            y = bed['y'] + rng.uniform(-reach_y, reach_y)
            yaw = 0.0 if bed['sx'] >= bed['sy'] else math.pi / 2
            yaw += math.pi * rng.randrange(2)
            z = bed['height']
        else:
            x = rng.uniform(xmin + margin + length / 2, xmax - margin - length / 2)
            y = rng.uniform(ymin + margin + length / 2, ymax - margin - length / 2)
            yaw, z = rng.uniform(-math.pi, math.pi), 0.035
            if any(abs(x - b['x']) < b['sx'] / 2 + length / 2 + 0.05
                   and abs(y - b['y']) < b['sy'] / 2 + length / 2 + 0.05 for b in beds):
                continue
        if any(math.hypot(x - b['x'], y - b['y']) < length + gap for b in babies):
            continue
        babies.append({'x': x, 'y': y, 'z': z, 'yaw': yaw, 'on_bed': on_bed,
                       'posture': rng.choice(('lying', 'sitting')),
                       'outfit': rng.choice(BABY_OUTFITS), 'hair': rng.choice(BABY_HAIR)})
    return {'beds': beds, 'babies': babies}


# ---------------------------------------------------------------------
# desenho SDF
# ---------------------------------------------------------------------

def _f(value):
    return f'{value:.6g}'


def _pose(x, y, z, roll=0.0, pitch=0.0, yaw=0.0):
    return ' '.join(_f(v) for v in (x, y, z, roll, pitch, yaw))


def _box(sx, sy, sz):
    return f'<geometry><box><size>{_f(sx)} {_f(sy)} {_f(sz)}</size></box></geometry>'


def _cylinder(radius, length):
    return (f'<geometry><cylinder><radius>{_f(radius)}</radius>'
            f'<length>{_f(length)}</length></cylinder></geometry>')


def _material(name, textured=False):
    if textured:
        return (f'<material><script>'
                f'<uri>model://{MODEL_NAME}/materials/scripts</uri>'
                f'<uri>model://{MODEL_NAME}/materials/textures</uri>'
                f'<name>{name}</name></script></material>')
    return (f'<material><script>'
            f'<uri>model://{MODEL_NAME}/materials/scripts</uri>'
            f'<name>{name}</name></script></material>')


def _visual(name, pose, geometry, material=None, textured=False):
    mat = _material(material, textured) if material else ''
    return f'<visual name="{name}"><pose>{pose}</pose>{geometry}{mat}</visual>'


def _collision(name, pose, geometry):
    return f'<collision name="{name}"><pose>{pose}</pose>{geometry}</collision>'


def _post(name, x, y, z, radius, length, material):
    pose = _pose(x, y, z)
    geometry = _cylinder(radius, length)
    return [_visual(name, pose, geometry, material),
            _collision(f'{name}_col', pose, geometry)]


def _box_element(name, x, y, z, sx, sy, sz, material, collide=True,
                 roll=0.0, pitch=0.0, yaw=0.0, textured=False):
    pose = _pose(x, y, z, roll, pitch, yaw)
    geometry = _box(sx, sy, sz)
    out = [_visual(name, pose, geometry, material, textured=textured)]
    if collide:
        out.append(_collision(f'{name}_col', pose, geometry))
    return out


def _floor(cfg, positions):
    elements = []
    fsx, fsy = (v / 1000.0 for v in cfg['floor']['size_mm'])
    centre_x = (positions['arena_xmin'] + positions['arena_xmax']) / 2.0
    centre_y = (positions['arena_ymin'] + positions['arena_ymax']) / 2.0
    elements += _box_element('grey_floor', centre_x, centre_y, 0.005,
                             fsx, fsy, 0.01, 'IMAV/GreyFloor', collide=False)

    strip_x0, strip_x1 = (world_x(v, cfg) for v in cfg['floor']['strip_length_yf_range_mm'])
    strip_len = strip_x1 - strip_x0
    strip_cx = (strip_x0 + strip_x1) / 2.0
    strip_centre_w = cfg['floor']['strip_centre_width_mm'] / 1000.0
    strip_side_w = cfg['floor']['strip_side_width_mm'] / 1000.0
    strips = [
        ('flower_strip_takeoff', positions['takeoff_y'], strip_side_w),
        ('flower_strip_course', positions['course_y'], strip_centre_w),
        ('flower_strip_landing', positions['landing_y'], strip_side_w),
    ]
    for name, y, width in strips:
        elements += _box_element(name, strip_cx, y, 0.015, strip_len, width, 0.01,
                                 'IMAV/FlowerFloor', collide=False)
    return elements


def _cage_posts(cfg, positions):
    elements = []
    height = cfg['frame']['cage_height_mm'] / 1000.0
    xmin, xmax = positions['arena_xmin'], positions['arena_xmax']
    ymin, ymax = positions['arena_ymin'], positions['arena_ymax']
    ymid = (ymin + ymax) / 2.0
    columns = [xmin + i * (xmax - xmin) / 4.0 for i in range(5)]
    labels = 'abcde'
    for label, x in zip(labels, columns):
        rows = [ymin, ymid, ymax] if label in ('a', 'e') else [ymin, ymax]
        for i, y in enumerate(rows, start=1):
            elements += _post(f'post_{label}{i}', x, y, height / 2.0,
                              0.04, height, 'IMAV/NetPost')
    return elements


def _back_net(cfg, positions):
    """Rede atras da decolagem: parede fina de lado a lado, da cor dos postes."""
    height = cfg['frame']['cage_height_mm'] / 1000.0
    x = positions['takeoff_x'] - cfg['takeoff']['back_net_from_centre_mm'] / 1000.0
    ymin, ymax = positions['arena_ymin'], positions['arena_ymax']
    return _box_element('back_net', x, (ymin + ymax) / 2.0, height / 2.0,
                        0.02, ymax - ymin, height, 'IMAV/NetPost')


def _takeoff_marker(cfg, positions):
    size = cfg['takeoff']['marker_size_mm'] / 1000.0
    return _box_element('takeoff_marker', positions['takeoff_x'], positions['takeoff_y'],
                        0.023, size, size, 0.006, 'IMAV/Aruco0', collide=False)


def _side_markers(cfg, positions):
    """ArUcos fixos no fim das passagens laterais (sem cota nem id no rulebook)."""
    markers = cfg['side_markers']
    size = markers['marker_size_mm'] / 1000.0
    strip_end = world_x(cfg['floor']['strip_length_yf_range_mm'][1], cfg)
    x = strip_end + size / 2.0
    elements = []
    for name, y, marker_id in (
            ('side_marker_left', positions['takeoff_y'], markers['left_id']),
            ('side_marker_right', positions['landing_y'], markers['right_id'])):
        elements += _box_element(name, x, y, 0.023, size, size, 0.006,
                                 f'IMAV/Aruco{int(marker_id)}', collide=False)
    return elements


def _blue_side_sign(window_panel):
    """+1 com o vao azul a esquerda do eixo (+y), -1 a direita (a figura)."""
    side = window_panel['blue_side']
    if side not in ('left', 'right'):
        raise ValueError('window_panel.blue_side deve ser left ou right: ' + str(side))
    return 1.0 if side == 'left' else -1.0


def _window_module(prefix, frame_prefix, x, y0, blue_side=-1.0):
    """Painel de janelas: construcao mantida identica a de hoje, so
    reposicionada. Os deslocamentos relativos (y, z) sao os mesmos que o
    ``test_window_perception.py`` mede desde a V3/V4; so ``x`` e ``y0``
    (centro do modulo) mudam com a arena. A tabela abaixo e a da figura (azul
    a direita, y negativo); ``blue_side`` = +1 espelha o painel inteiro em
    torno do eixo. Os nomes nao mudam: ``_l``/``_r`` sao os da tabela."""
    mirror = -blue_side
    elements = []
    elements += _post(f'{prefix}post_l', x, y0 - 0.75, 1.1, WINDOW_POST_RADIUS_M, WINDOW_POST_LENGTH_M, 'IMAV/PostYellow')
    elements += _post(f'{prefix}post_r', x, y0 + 0.75, 1.1, WINDOW_POST_RADIUS_M, WINDOW_POST_LENGTH_M, 'IMAV/PostYellow')

    panel = [
        ('panel_bottom', 0.0, 1.275, 0.03, 1.5, 0.15),
        ('panel_top', 0.0, 1.975, 0.03, 1.5, 0.25),
        ('panel_edge_l', -0.70, 1.6, 0.03, 0.10, 0.5),
        ('panel_mid', 0.05, 1.6, 0.03, 0.20, 0.5),
        ('panel_edge_r', 0.65, 1.6, 0.03, 0.20, 0.5),
        ('panel_above_red', 0.35, 1.825, 0.03, 0.40, 0.05),
        ('panel_below_red', 0.35, 1.375, 0.03, 0.40, 0.05),
    ]
    for suffix, dy, z, sx, sy, sz in panel:
        elements += _box_element(f'{prefix}{suffix}', x, y0 + mirror * dy, z, sx, sy, sz, 'IMAV/OSB')

    frame = [
        ('blue_b', -0.35, 1.35, 0.02, 0.66, 0.03, 'IMAV/WindowFrameBlue'),
        ('blue_t', -0.35, 1.85, 0.02, 0.66, 0.03, 'IMAV/WindowFrameBlue'),
        ('blue_l', -0.65, 1.60, 0.02, 0.03, 0.53, 'IMAV/WindowFrameBlue'),
        ('blue_r', -0.05, 1.60, 0.02, 0.03, 0.53, 'IMAV/WindowFrameBlue'),
        ('red_b', 0.35, 1.40, 0.02, 0.46, 0.03, 'IMAV/WindowFrameRed'),
        ('red_t', 0.35, 1.80, 0.02, 0.46, 0.03, 'IMAV/WindowFrameRed'),
        ('red_l', 0.15, 1.60, 0.02, 0.03, 0.43, 'IMAV/WindowFrameRed'),
        ('red_r', 0.55, 1.60, 0.02, 0.03, 0.43, 'IMAV/WindowFrameRed'),
    ]
    for suffix, dy, z, sx, sy, sz, material in frame:
        elements += _box_element(f'{frame_prefix}{suffix}', x - 0.02, y0 + mirror * dy, z,
                                 sx, sy, sz, material, collide=False)
    return elements


def _bar_module(name_prefix, x, y0, width_m, height_m, bar_radius, post_margin, material):
    elements = []
    post_length = height_m + post_margin
    # Postes amarelos na arena montada (fotos de 21/set/2026); vermelha e so a barra.
    elements += _post(f'{name_prefix}_post_l', x, y0 - width_m / 2.0, post_length / 2.0,
                      POST_RADIUS_M, post_length, 'IMAV/PostYellow')
    elements += _post(f'{name_prefix}_post_r', x, y0 + width_m / 2.0, post_length / 2.0,
                      POST_RADIUS_M, post_length, 'IMAV/PostYellow')
    bar_pose = _pose(x, y0, height_m, math.pi / 2.0, 0.0, 0.0)
    bar_geom = _cylinder(bar_radius, width_m)
    elements.append(_visual(name_prefix, bar_pose, bar_geom, material))
    elements.append(_collision(f'{name_prefix}_col', bar_pose, bar_geom))
    return elements


def _diagonal_high_sign(tube):
    """+1 se a diagonal termina no alto do poste esquerdo (+y), -1 no direito."""
    side = tube['diagonal_high_side']
    if side not in ('left', 'right'):
        raise ValueError('tube.diagonal_high_side deve ser left ou right: ' + str(side))
    return 1.0 if side == 'left' else -1.0


def _tube_obstacle(cfg, x, y0):
    tube = cfg['tube']
    diam = tube['diameter_mm'] / 1000.0
    radius = diam / 2.0
    width = tube['width_mm'] / 1000.0
    depth = tube['depth_mm'] / 1000.0
    height = tube['height_mm'] / 1000.0
    crossbar_z = tube['crossbar_height_mm'] / 1000.0
    diag_bottom = 2.0 * crossbar_z
    diag_top = diag_bottom + width
    diag_centre = (diag_bottom + diag_top) / 2.0
    diag_length = width * math.sqrt(2.0)
    # roll negativo leva o alto do cilindro para +y (esquerda); o sinal segue
    # o poste em que a diagonal termina.
    diag_roll = -_diagonal_high_sign(tube) * math.radians(tube['diagonal_deg'])

    elements = []
    elements += _post('tube_front_l', x, y0 + width / 2.0, height / 2.0, radius, height, 'IMAV/ObstacleRed')
    elements += _post('tube_front_r', x, y0 - width / 2.0, height / 2.0, radius, height, 'IMAV/ObstacleRed')
    low_pose = _pose(x, y0, crossbar_z, math.pi / 2.0, 0.0, 0.0)
    low_geom = _cylinder(radius, width)
    elements.append(_visual('tube_h_low', low_pose, low_geom, 'IMAV/ObstacleRed'))
    elements.append(_collision('tube_h_low_col', low_pose, low_geom))
    diag_pose = _pose(x, y0, diag_centre, diag_roll, 0.0, 0.0)
    diag_geom = _cylinder(radius, diag_length)
    elements.append(_visual('tube_diag', diag_pose, diag_geom, 'IMAV/ObstacleRed'))
    elements.append(_collision('tube_diag_col', diag_pose, diag_geom))
    elements += _post('tube_back', x + depth, y0, height / 2.0, radius, height, 'IMAV/ObstacleRed')
    return elements


def _hotboxes(cfg, boxes):
    elements = []
    sx, sy = (v / 1000.0 for v in cfg['hotspot']['box_top_mm'])
    sz = cfg['hotspot']['box_height_mm'] / 1000.0
    for i, box in enumerate(boxes, start=1):
        base = f'hotbox_{i}'
        name = base + ('_hot' if box['hot'] else '')
        pose = _pose(box['x'], box['y'], sz / 2.0)
        geometry = _box(sx, sy, sz)
        elements.append(_visual(name, pose, geometry, 'IMAV/Cardboard'))
        elements.append(_collision(f'{base}_col', pose, geometry))
    return elements


#: Ancora da sala escura de hoje (x0=parede frontal, y0=lado perto do
#: percurso), para transcrever a construcao de hoje por TRADUCAO exata (dx,
#: dy), nao por proporcao: os testes de percepcao medem a janela da sala
#: pelas mesmas constantes cfg['perception']['blue_frame_inner_*'] da janela
#: principal, e so a translacao preserva essas medidas exatamente.
#: Roupas e cabelos dos bonecos (Fig. 16 do rulebook: rosa, branco, vermelho;
#: carecas, loiros e ruivos). "Their outfits may change."
BABY_OUTFITS = ('IMAV/BabyPink', 'IMAV/BabyWhite', 'IMAV/BabyRed')
BABY_HAIR = (None, None, 'IMAV/BabyHairBlond', 'IMAV/BabyHairBrown')


def _sphere(radius):
    return f'<geometry><sphere><radius>{_f(radius)}</radius></sphere></geometry>'


def _baby(index, baby):
    """Boneco de ~0.45 m em primitivas, so visual: cabeca e membros cor de
    pele, tronco com a roupa. Deitado de barriga para cima, ou sentado com o
    tronco em pe e as pernas estendidas."""
    cos, sin = math.cos(baby['yaw']), math.sin(baby['yaw'])
    x0, y0, z0 = baby['x'], baby['y'], baby['z']

    def at(forward, left, up):
        return x0 + forward * cos - left * sin, y0 + forward * sin + left * cos, z0 + up

    name = f'baby_{index}'
    parts = []
    if baby['posture'] == 'lying':
        head, torso = at(0.17, 0.0, 0.065), at(0.0, 0.0, 0.05)
        parts.append(_visual(name + '_torso', _pose(*torso, 0, 0, baby['yaw']),
                             _box(0.20, 0.15, 0.10), baby['outfit']))
        limbs = [(at(-0.18, 0.045, 0.03), 0.16), (at(-0.18, -0.045, 0.03), 0.16)]
        arms = [(at(0.04, 0.12, 0.03), 0.12), (at(0.04, -0.12, 0.03), 0.12)]
        for k, (centre, size) in enumerate(limbs):
            parts.append(_visual(f'{name}_leg{k}', _pose(*centre, 0, math.pi / 2, baby['yaw']),
                                 _cylinder(0.027, size), 'IMAV/BabySkin'))
        for k, (centre, size) in enumerate(arms):
            parts.append(_visual(f'{name}_arm{k}', _pose(*centre, math.pi / 2, 0, baby['yaw']),
                                 _cylinder(0.022, size), 'IMAV/BabySkin'))
    else:
        head, torso = at(0.0, 0.0, 0.29), at(0.0, 0.0, 0.11)
        parts.append(_visual(name + '_torso', _pose(*torso, 0, 0, baby['yaw']),
                             _box(0.13, 0.16, 0.22), baby['outfit']))
        for k, left in enumerate((0.05, -0.05)):
            parts.append(_visual(f'{name}_leg{k}', _pose(*at(0.15, left, 0.03), 0, math.pi / 2, baby['yaw']),
                                 _cylinder(0.027, 0.18), 'IMAV/BabySkin'))
        for k, left in enumerate((0.105, -0.105)):
            parts.append(_visual(f'{name}_arm{k}', _pose(*at(0.03, left, 0.13), 0, 0, baby['yaw']),
                                 _cylinder(0.022, 0.13), 'IMAV/BabySkin'))
    parts.append(_visual(name + '_head', _pose(*head), _sphere(0.065), 'IMAV/BabySkin'))
    if baby['hair']:
        # calota atras/acima da cabeca: de cima, num boneco sentado, e o que aparece
        back = at(-0.02, 0.0, 0.0)
        parts.append(_visual(name + '_hair', _pose(back[0] + head[0] - x0, back[1] + head[1] - y0,
                                                    head[2] + 0.015), _sphere(0.062), baby['hair']))
    return parts


def _babies(layout):
    elements = []
    for i, bed in enumerate(layout['beds']):
        elements += _box_element(f'bed_{i+1}_frame', bed['x'], bed['y'], (bed['height'] - 0.08) / 2,
                                 bed['sx'], bed['sy'], bed['height'] - 0.08, 'IMAV/BedFrame')
        elements += _box_element(f'bed_{i+1}_mattress', bed['x'], bed['y'], bed['height'] - 0.04,
                                 bed['sx'] - 0.04, bed['sy'] - 0.04, 0.08, 'IMAV/BedSheet')
    for i, baby in enumerate(layout['babies']):
        elements += _baby(i + 1, baby)
    return elements


_ROOM_OLD_X0 = 10.0
_ROOM_OLD_Y0 = 1.0


def _dark_room(positions):
    """Sala escura: mesma construcao de hoje (parede frontal com as duas
    janelas no lado de x baixo, forro interno escuro), so traduzida para o
    novo canto (room_xmin, room_ymin)."""
    dx = positions['room_xmin'] - _ROOM_OLD_X0
    dy = positions['room_ymin'] - _ROOM_OLD_Y0

    def t(x, y):
        return x + dx, y + dy

    elements = []
    x, y = t(12.5, 2.25)
    elements += _box_element('room_back', x, y, 1.25, 0.05, 2.5, 2.5, 'IMAV/OSB')
    x, y = t(11.25, 3.5)
    elements += _box_element('room_side_l', x, y, 1.25, 2.5, 0.05, 2.5, 'IMAV/OSB')
    x, y = t(11.25, 1.0)
    elements += _box_element('room_side_r', x, y, 1.25, 2.5, 0.05, 2.5, 'IMAV/OSB')
    x, y = t(11.25, 2.25)
    elements += _box_element('room_roof', x, y, 2.5, 2.5, 2.5, 0.05, 'IMAV/OSB')

    # forro interno escuro (so visual; ver nota no model.sdf commitado)
    x, y = t(12.465, 2.25)
    elements.append(_visual('room_liner_back', _pose(x, y, 1.25),
                            _box(0.01, 2.45, 2.45), 'IMAV/DarkInterior'))
    x, y = t(11.25, 3.465)
    elements.append(_visual('room_liner_side_pos', _pose(x, y, 1.25),
                            _box(2.45, 0.01, 2.45), 'IMAV/DarkInterior'))
    x, y = t(11.25, 1.035)
    elements.append(_visual('room_liner_side_neg', _pose(x, y, 1.25),
                            _box(2.45, 0.01, 2.45), 'IMAV/DarkInterior'))
    x, y = t(11.25, 2.25)
    elements.append(_visual('room_liner_roof', _pose(x, y, 2.465),
                            _box(2.45, 2.45, 0.01), 'IMAV/DarkInterior'))
    x, y = t(10.035, 2.25)
    elements.append(_visual('room_liner_front_bottom', _pose(x, y, 0.625),
                            _box(0.01, 2.45, 1.24), 'IMAV/DarkInterior'))
    elements.append(_visual('room_liner_front_top', _pose(x, y, 2.125),
                            _box(0.01, 2.45, 0.74), 'IMAV/DarkInterior'))
    x, y = t(11.25, 2.25)
    elements.append(_visual('room_floor_dark', _pose(x, y, 0.025),
                            _box(2.4, 2.4, 0.02), 'IMAV/DarkInterior'))

    # parede frontal (x = room_xmin) com as duas janelas, mesma construcao de hoje
    x, y = t(10.0, 2.25)
    elements += _box_element('room_front_bottom', x, y, 0.625, 0.05, 2.5, 1.25, 'IMAV/OSB')
    elements += _box_element('room_front_top', x, y, 2.125, 0.05, 2.5, 0.75, 'IMAV/OSB')
    x, y = t(10.0, 3.275)
    elements += _box_element('room_front_edge_l', x, y, 1.5, 0.05, 0.45, 0.5, 'IMAV/OSB')
    x, y = t(10.0, 2.2)
    elements += _box_element('room_front_mid', x, y, 1.5, 0.05, 0.5, 0.5, 'IMAV/OSB')
    x, y = t(10.0, 1.275)
    elements += _box_element('room_front_edge_r', x, y, 1.5, 0.05, 0.55, 0.5, 'IMAV/OSB')
    x, y = t(10.0, 1.75)
    elements += _box_element('room_front_above_red', x, y, 1.725, 0.05, 0.4, 0.05, 'IMAV/OSB')
    elements += _box_element('room_front_below_red', x, y, 1.275, 0.05, 0.4, 0.05, 'IMAV/OSB')

    x, y = t(9.97, 2.75)
    elements += _box_element('room_frame_blue_b', x, y, 1.25, 0.02, 0.66, 0.03, 'IMAV/WindowFrameBlue', collide=False)
    elements += _box_element('room_frame_blue_t', x, y, 1.75, 0.02, 0.66, 0.03, 'IMAV/WindowFrameBlue', collide=False)
    x, y = t(9.97, 3.05)
    elements += _box_element('room_frame_blue_l', x, y, 1.5, 0.02, 0.03, 0.53, 'IMAV/WindowFrameBlue', collide=False)
    x, y = t(9.97, 2.45)
    elements += _box_element('room_frame_blue_r', x, y, 1.5, 0.02, 0.03, 0.53, 'IMAV/WindowFrameBlue', collide=False)
    x, y = t(9.97, 1.75)
    elements += _box_element('room_frame_red_b', x, y, 1.3, 0.02, 0.46, 0.03, 'IMAV/WindowFrameRed', collide=False)
    elements += _box_element('room_frame_red_t', x, y, 1.7, 0.02, 0.46, 0.03, 'IMAV/WindowFrameRed', collide=False)
    x, y = t(9.97, 1.95)
    elements += _box_element('room_frame_red_l', x, y, 1.5, 0.02, 0.03, 0.43, 'IMAV/WindowFrameRed', collide=False)
    x, y = t(9.97, 1.55)
    elements += _box_element('room_frame_red_r', x, y, 1.5, 0.02, 0.03, 0.43, 'IMAV/WindowFrameRed', collide=False)
    return elements


def _mission4(positions):
    """Turbina eolica + suporte do anel: mesma geometria de hoje (painel,
    pa, alvos de cobre, anel com 3 ArUco), reposicionada nos pontos da
    cadeia da Fig. 7 (ver mission4 no config)."""
    tx, ty = positions['turbine_x'], positions['turbine_y']
    rx, ry = positions['ring_x'], positions['ring_y']
    elements = []
    elements += _box_element('turbine_panel', tx, ty, 1.25, 0.05, 1.7, 2.5, 'IMAV/TurbineBlue')
    elements += _box_element('turbine_blade', tx - 0.06, ty, 1.5, 0.06, 0.16, 0.9, 'IMAV/BladeWhite',
                             roll=-math.pi / 4.0)
    # Alvos de cobre em diagonal ao redor da pa -- deslocamentos de hoje,
    # so reposicionados junto com o conjunto (tx, ty).
    elements.append(_visual('copper_target_1', _pose(tx - 0.10, ty, 1.5, 0.0, math.pi / 2.0, 0.0),
                            _cylinder(0.04, 0.01), 'IMAV/Copper'))
    elements.append(_visual('copper_target_2', _pose(tx - 0.10, ty - 0.247, 1.747, 0.0, math.pi / 2.0, 0.0),
                            _cylinder(0.04, 0.01), 'IMAV/Copper'))
    elements.append(_visual('copper_target_3', _pose(tx - 0.10, ty + 0.247, 1.253, 0.0, math.pi / 2.0, 0.0),
                            _cylinder(0.04, 0.01), 'IMAV/Copper'))

    elements += _post('ring_post', rx, ry, 0.25, 0.04, 0.5, 'IMAV/OSB')
    elements.append(_visual('copper_ring', _pose(rx, ry, 0.52, 0.0, math.pi / 2.0, 0.0),
                            _cylinder(0.04, 0.012), 'IMAV/Copper'))
    elements += _box_element('ring_plate', rx + 0.01, ry, 0.9, 0.02, 0.2, 0.6, 'IMAV/OSB')
    for name, z in (('ring_aruco4', 0.7), ('ring_aruco5', 0.9), ('ring_aruco6', 1.1)):
        elements.append(_visual(name, _pose(rx - 0.004, ry, z), _box(0.006, 0.1, 0.1),
                                f'IMAV/{name.split("_")[1].capitalize()}', textured=True))
    elements += _box_element('ring_brace', rx + 0.4, ry, 0.35, 0.05, 0.05, 0.8, 'IMAV/OSB', collide=False,
                             roll=-math.pi / 4.0)
    return elements


def render_sdf(cfg, positions, boxes, babies=None):
    p = positions
    body = []
    body += _floor(cfg, p)
    body += _cage_posts(cfg, p)
    body += _back_net(cfg, p)
    body += _takeoff_marker(cfg, p)
    body += _side_markers(cfg, p)
    blue_side = _blue_side_sign(cfg['window_panel'])
    body += _window_module('win_', 'frame_', p['window1_x'], p['course_y'], blue_side)

    red_width = cfg['red_bar']['width_mm'] / 1000.0
    red_height = cfg['red_bar']['height_mm'] / 1000.0
    body += _bar_module('redbar', p['redbar_x'], p['course_y'], red_width, red_height,
                        RED_BAR_RADIUS_M, RED_POST_MARGIN_M, 'IMAV/ObstacleRed')

    blue_width = cfg['blue_bars']['width_mm'] / 1000.0
    blue_height = cfg['blue_bars']['height_mm'] / 1000.0
    body += _bar_module('bluebar1', p['bluebar1_x'], p['course_y'], blue_width, blue_height,
                        BLUE_BAR_RADIUS_M, BLUE_POST_MARGIN_M, 'IMAV/ObstacleBlue')
    body += _bar_module('bluebar2', p['bluebar2_x'], p['course_y'], blue_width, blue_height,
                        BLUE_BAR_RADIUS_M, BLUE_POST_MARGIN_M, 'IMAV/ObstacleBlue')

    body += _tube_obstacle(cfg, p['tube_front_x'], p['course_y'])
    body += _window_module('win2_', 'frame2_', p['window2_x'], p['course_y'], blue_side)
    body += _hotboxes(cfg, boxes)
    body += _dark_room(p)
    if babies is not None:
        body += _babies(babies)
    body += _mission4(p)

    inner = '\n      '.join(body)
    return (
        '<?xml version="1.0"?>\n'
        '<!--\n'
        f'  Arena indoor IMAV 2026, reproduzida do Rulebook V5 (docs/Rulebook_IMAV2026_v5.pdf,\n'
        '  Fig. 7 p.14, Fig. 13/14 p.19-20, Fig. 17 p.24).\n'
        '\n'
        '  GERADO POR imav_sim.arena_builder; NAO EDITAR.\n'
        '  Fonte: src/imav_sim/config/imav2026_arena.yaml + imav_sim/arena_builder.py.\n'
        '  Para mudar a arena, edite o config (posicoes/dimensoes) ou o gerador\n'
        '  (construcao), nunca este arquivo: ele e sobrescrito a cada geracao.\n'
        '\n'
        '  SISTEMA DE COORDENADAS\n'
        '    origem (0,0,0) = plataforma de decolagem (ArUco 5x5 id 0)\n'
        '    +X = sentido do percurso (= +Yf da figura do rulebook)\n'
        '    +Y = esquerda (= -Xf da figura do rulebook)\n'
        '    +Z = altura (teto da gaiola a 4 m)\n'
        '\n'
        '  docs/rulebook_v5_arena.md documenta o mapeamento de coordenadas, a\n'
        '  cadeia de distancias e a lista de valores nao cotados pelo rulebook.\n'
        '-->\n'
        '<sdf version="1.6">\n'
        f'  <model name="{MODEL_NAME}">\n'
        '    <static>true</static>\n'
        '    <link name="arena">\n'
        f'      {inner}\n'
        '    </link>\n'
        '  </model>\n'
        '</sdf>\n'
    )


MODEL_CONFIG = (
    '<?xml version="1.0"?>\n<model>\n'
    f'  <name>{MODEL_NAME}</name>\n  <version>1.0</version>\n'
    '  <sdf version="1.6">model.sdf</sdf>\n'
    '  <description>Gerado por imav_sim.arena_builder; nao editar.</description>\n'
    '</model>\n'
)


def build(config, out_dir, seed, share=None):
    """Escreve ``<out_dir>/imav2026_arena/{model.sdf,model.config,materials/,
    hotboxes.json}`` e devolve o diretorio do modelo.

    ``config`` e o dict ja carregado de ``imav2026_arena.yaml``. ``seed`` e
    um inteiro concreto: decidir "0 sorteia uma semente nova" e
    responsabilidade de quem chama (``sim.launch.py``), nao deste modulo --
    a amostragem em si so sabe reproduzir a semente que recebeu.
    """
    positions = module_world_positions(config)
    hotspot = config['hotspot']
    centre = (positions['hotspot_x'], positions['course_y'])
    radius_m = hotspot['diameter_mm'] / 2000.0
    box_size_m = (hotspot['box_top_mm'][0] / 1000.0, hotspot['box_top_mm'][1] / 1000.0)
    min_gap_m = hotspot['min_gap_mm'] / 1000.0
    min_x = positions['window2_x'] + hotspot['window2_keepout_mm'] / 1000.0
    boxes = sample_hotboxes(centre, radius_m, box_size_m, min_gap_m,
                            hotspot['box_count'], seed, min_x=min_x)

    babies = sample_babies(config, seed)

    model_dir = Path(out_dir) / MODEL_NAME
    model_dir.mkdir(parents=True, exist_ok=True)
    (model_dir / 'model.sdf').write_text(render_sdf(config, positions, boxes, babies))
    (model_dir / 'babies.json').write_text(json.dumps(
        {'seed': seed, 'count': len(babies['babies']),
         'room': dict(zip(('xmin', 'xmax', 'ymin', 'ymax'), room_bounds(config))), **babies},
        indent=2, sort_keys=True))
    (model_dir / 'model.config').write_text(MODEL_CONFIG)

    if share is None:
        from ament_index_python.packages import get_package_share_directory
        share = get_package_share_directory('imav_sim')
    materials_src = Path(share) / 'models' / MODEL_NAME / 'materials'
    materials_dst = model_dir / 'materials'
    # Regerar o modelo commitado escreve em cima da propria fonte dos
    # materiais: apagar o destino ali apagaria a origem (aconteceu em
    # 19/set/2026). So copia quando sao diretorios diferentes.
    if materials_dst.resolve() != materials_src.resolve():
        if materials_dst.exists():
            shutil.rmtree(materials_dst)
        shutil.copytree(materials_src, materials_dst)

    (model_dir / 'hotboxes.json').write_text(json.dumps({
        'seed': seed,
        'boxes': [{'name': f'hotbox_{i+1}', 'x': b['x'], 'y': b['y'], 'hot': b['hot']}
                  for i, b in enumerate(boxes)],
    }, indent=2, sort_keys=True))
    return model_dir


PLATFORM_MODEL = 'landing_platform'


def build_landing_platform(out_dir, mode, share=None):
    """Copia `models/landing_platform` para `<out_dir>` com o `<mode>` pedido.

    O modo (0 parada, 1 transladando, 2 transladando com pitch) e o que decide
    quanto vale o pouso no rulebook, e o SDF nao le perfil: como o drone e a
    arena, o modelo e gerado por execucao e sombreia o do pacote no
    GAZEBO_MODEL_PATH. Os materiais vem de `model://imav2026_arena`, que ja
    esta no mesmo diretorio.
    """
    mode = int(mode)
    if mode not in (0, 1, 2):
        raise ValueError(f'modo da plataforma invalido: {mode}')
    if share is None:
        from ament_index_python.packages import get_package_share_directory
        share = get_package_share_directory('imav_sim')
    source = Path(share) / 'models' / PLATFORM_MODEL
    target = Path(out_dir) / PLATFORM_MODEL
    target.mkdir(parents=True, exist_ok=True)
    sdf = (source / 'model.sdf').read_text()
    # So o elemento do plugin (`<mode>N</mode>`): o comentario do cabecalho do
    # modelo tambem cita "<mode>".
    found = re.findall(r'<mode>\s*\d+\s*</mode>', sdf)
    if len(found) != 1:
        raise ValueError('landing_platform/model.sdf precisa ter exatamente um <mode>N</mode>')
    (target / 'model.sdf').write_text(sdf.replace(found[0], f'<mode>{mode}</mode>'))
    shutil.copy2(source / 'model.config', target / 'model.config')
    return target


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', required=True, help='imav2026_arena.yaml')
    parser.add_argument('--out', required=True, help='diretorio de saida')
    parser.add_argument('--seed', type=int, default=None,
                        help='semente das hotboxes (default: hotspot.seed do config)')
    parser.add_argument('--share', default=None,
                        help='diretorio share do pacote imav_sim (default: instalado)')
    args = parser.parse_args()
    config = load_config(args.config)
    seed = args.seed if args.seed is not None else config['hotspot']['seed']
    model_dir = build(config, args.out, seed, share=args.share)
    print(json.dumps({'model_dir': str(model_dir), 'seed': seed}))


if __name__ == '__main__':
    main()
