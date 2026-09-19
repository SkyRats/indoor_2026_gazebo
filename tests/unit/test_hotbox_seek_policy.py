"""Politica pura do hotbox_seek (Missao 3): sem ROS, sem voo."""
import json
import math
import time
from types import SimpleNamespace as NS

import numpy as np
import pytest

from conftest import CONFIG, ROOT
from imav_autonomy.mission.hotbox_seek_policy import (
    HotboxSeekPolicy, STAGES, STREAK_REQUIRED, ground_offset)
from imav_autonomy.perception.thermal_detector import detect_hot_regions
from imav_bringup import profiles
from imav_sim.thermal_scene import intrinsics, load_hotboxes, render

PROFILE = profiles.load('sim_m3_circuit', CONFIG)
SETTINGS = dict(PROFILE['hotbox_seek'])
ARENA = ROOT / 'src' / 'imav_sim' / 'models' / 'imav2026_arena' / 'model.sdf'
FOV = PROFILE['thermal_camera_sim']['thermal_camera_fov']
SIZE = (PROFILE['thermal_camera_sim']['thermal_camera_width'],
        PROFILE['thermal_camera_sim']['thermal_camera_height'])


def odom_at(x=0., y=0., z=.6, yaw=0.):
    return NS(pose=NS(pose=NS(position=NS(x=x, y=y, z=z),
                              orientation=NS(x=0., y=0., z=math.sin(yaw/2), w=math.cos(yaw/2)))))


def policy(stage='search', require_baton=True, **overrides):
    p = HotboxSeekPolicy(dict(SETTINGS, **overrides), 'done', require_baton)
    p.enabled = True
    p.odom = odom_at()
    p.stage = stage
    p.mark_origin()
    p.height, p.height_at = SETTINGS['search_height'], time.monotonic()
    return p


def hot(p, count=1):
    """Alimenta o detector com `count` regioes frescas, uma amostra."""
    p.on_hotbox(NS(data=json.dumps({'stamp': p.now(), 'hot': count > 0,
                                    'candidates': [{'centre_px': [15.5, 15.5]}]*count})))


def test_waiting_only_leaves_on_the_second_window_crossing():
    p = policy('waiting')
    assert p.behave() == (None, 'AGUARDANDO_JANELA_2')
    p.on_window(NS(data=json.dumps({'stage': 'done', 'abort': None, 'crossings': 1})))
    assert p.behave() == (None, 'AGUARDANDO_JANELA_2')
    p.on_window(NS(data=json.dumps({'stage': 'done', 'abort': None, 'crossings': 2})))
    _, note = p.behave()
    assert p.stage == 'search' and note == 'VARRENDO'


def test_require_baton_false_skips_the_window_handover():
    """Ensaio isolado da Missao 3 (sim_m3_seek): sem bastao, busca comeca."""
    p = policy('waiting', require_baton=False)
    _, note = p.behave()
    assert p.stage == 'search' and note == 'VARRENDO'


def test_require_baton_true_keeps_waiting_without_the_baton():
    """Padrao (circuito completo): sem o bastao, continua esperando."""
    p = policy('waiting', require_baton=True)
    assert p.behave() == (None, 'AGUARDANDO_JANELA_2')


def lane_segments(p):
    """Pares de pontas consecutivas da mesma faixa (mesmo `ahead`)."""
    return [(p.targets[i], p.targets[i+1]) for i in range(0, len(p.targets), 2)]


def distance_to_segment(point, a, b):
    ax, ay = a
    bx, by = b
    px, py = point
    dx, dy = bx-ax, by-ay
    t = 0. if dx == dy == 0 else max(0., min(1., ((px-ax)*dx+(py-ay)*dy)/(dx*dx+dy*dy)))
    return math.hypot(px-(ax+t*dx), py-(ay+t*dy))


def test_sweep_covers_the_whole_circle_with_the_thermal_footprint():
    """Qualquer centro de caixa dentro do circulo, do alcance do quadro para
    tras da pose do bastao em diante, passa a menos de meio quadro termico de
    alguma faixa — a cobertura e da geometria, nao da sorte. O que fica mais
    atras que isso e a faixa colada no painel da janela 2, que a varredura nao
    visita de proposito (so para a frente, run 20260919T201405)."""
    p = policy()
    p.plan_visits()
    footprint = 2*SETTINGS['search_height']*math.tan(FOV/2)
    cx, cy, r = SETTINGS['circle_ahead_m'], SETTINGS['circle_lateral_m'], SETTINGS['circle_radius_m']
    segments = lane_segments(p)
    worst = 0.
    for gx in np.arange(-r, r+1e-9, .05):
        for gy in np.arange(-r, r+1e-9, .05):
            if math.hypot(gx, gy) > r-.14:      # caixa inteira dentro do circulo
                continue
            if cx+gx < -footprint/2:            # atras do alcance sem recuar
                continue
            worst = max(worst, min(distance_to_segment((cx+gx, cy+gy), a, b) for a, b in segments))
    assert worst <= footprint/2, f'buraco de {worst:.2f} m na varredura'
    assert SETTINGS['sweep_spacing_m'] < footprint


def test_the_sweep_never_plans_a_lane_behind_the_baton_pose():
    """Run 20260919T201405: a faixa de tras ficava colada no painel da janela 2
    e o veiculo bateu na janela que acabara de atravessar. So para a frente."""
    for spacing in (0.5, SETTINGS['sweep_spacing_m']):
        p = policy(sweep_spacing_m=spacing)
        p.plan_visits()
        lanes = [a[0] for a, _ in lane_segments(p)]
        assert lanes and lanes == sorted(lanes)
        assert min(lanes) >= 0.0, 'nenhuma faixa atras da pose do bastao'
        assert all(target[0] >= 0.0 for target in p.targets)
    p = policy()
    p.plan_visits()
    sides = [math.copysign(1, a[1]-SETTINGS['circle_lateral_m']) for a, _ in lane_segments(p)]
    assert all(sides[i] != sides[i+1] for i in range(len(sides)-1))
    # cada faixa e a corda do circulo MENOS a margem: a varredura nunca sai do
    # circulo (pedido do dono, 19/set/2026: estava indo muito para os lados)
    r = SETTINGS['circle_radius_m']
    for a, b in lane_segments(p):
        assert a[0] == b[0]
        half = abs(a[1]-SETTINGS['circle_lateral_m'])
        chord = math.sqrt(max(r*r-(a[0]-SETTINGS['circle_ahead_m'])**2, 0.))
        assert half == pytest.approx(max(0., chord-SETTINGS['sweep_edge_margin_m']))
        assert half <= r-SETTINGS['sweep_edge_margin_m']+1e-9
    widest = max(abs(a[1]-b[1]) for a, b in lane_segments(p))
    assert widest <= 3.0, 'a varredura inteira cabe nos ~3 m do circulo'


def test_a_cold_lane_end_is_left_after_the_dwell_and_the_last_one_gives_up():
    p = policy(dwell_s=0.)
    p.plan_visits()
    for i, (ahead, left) in enumerate(p.targets):
        assert p.behave()[1] == 'VARRENDO'
        p.odom = odom_at(ahead, left)
        # dwell_s=0: o primeiro tick sobre a ponta ja fecha a leitura.
        assert p.behave()[1] == 'PONTA_FRIA'
        assert p.visited == list(range(i+1))
    assert p.behave()[1] == 'CAIXA_QUENTE_NAO_ENCONTRADA' and p.abort


def test_a_hot_streak_moves_to_centre_even_in_transit():
    p = policy()
    p.plan_visits()
    for _ in range(STREAK_REQUIRED):
        hot(p)
    _, note = p.behave()
    assert note == 'CAIXA_QUENTE_ADQUIRIDA' and p.stage == 'centre'


def test_two_hot_regions_do_not_count():
    p = policy()
    for _ in range(STREAK_REQUIRED):
        hot(p, count=2)
    assert p.streak == 0


def synthetic(dx, dy):
    """Regiao quente vista com o veiculo deslocado (dx, dy) da caixa quente."""
    boxes = load_hotboxes(ARENA)
    box = next(b for b in boxes if b.hot)
    identity = ((0., 0., 0.), (0., 0., 0., 1.))
    vehicle = ((box.centre[0]-dx, box.centre[1]-dy, SETTINGS['search_height']), (0., 0., 0., 1.))
    image, visible = render(boxes, vehicle, identity, *SIZE, FOV, np.random.default_rng(1))
    regions, _, _ = detect_hot_regions(image, 50., 15., PROFILE['thermal_detection']['min_area_px'])
    assert visible >= 1 and len(regions) == 1, 'na altura de busca a caixa quente e uma regiao so'
    return regions[0].centre_px


# Lateral a 0.25: o cone cai 0.13 m a direita da camera, e a 1.20 m de busca
# (caixas do V5, ADR 0023) um pixel vale ~3.5 cm — com 0.15 o sinal ficava na
# margem da quantizacao.
@pytest.mark.parametrize('dx,dy,axis', [(.15, 0., 0), (-.15, 0., 0), (0., .25, 1), (0., -.25, 1)])
def test_centre_pushes_the_body_towards_the_hot_box(dx, dy, axis):
    """Convencao u/v -> corpo provada pela cena do simulador, nao pelo texto:
    caixa `dx` a frente (dy a esquerda) do corpo tem de dar vx (vy) do mesmo
    sinal."""
    p = policy('centre')
    p.image_size = SIZE
    p.focal = float(intrinsics(*SIZE, FOV)[0, 0])
    centre_px = synthetic(dx, dy)
    for _ in range(STREAK_REQUIRED):
        p.on_hotbox(NS(data=json.dumps({'stamp': p.now(), 'hot': True,
                                        'candidates': [{'centre_px': list(centre_px)}]})))
    velocity, note = p.behave()
    assert note == 'CENTRALIZANDO'
    expected = (dx, dy)[axis]
    assert math.copysign(1, velocity[axis]) == math.copysign(1, expected)
    # No outro eixo sobra so a montagem da camera (0.055 m a esquerda do
    # corpo, `thermal_scene.CAMERA_TRANSLATION_MODEL`) e a quantizacao de
    # 2 cm/px: centralizar o pixel e centralizar a CAMERA sobre a caixa, que
    # e o que a guarda mede.
    assert abs(velocity[1-axis]) < SETTINGS['centre_gain']*.12


def test_ground_offset_scales_with_height_and_focal():
    x, y = ground_offset((15.5, 15.5), 32, 32, 30., .6)
    assert (x, y) == (0., 0.)
    x, y = ground_offset((20.5, 15.5), 32, 32, 30., .6)
    assert x == 0. and y == pytest.approx(-5*.6/30.)


def test_losing_the_region_returns_to_search_on_the_same_box():
    p = policy('centre', lost_timeout=0.)
    p.plan_visits()
    p.visiting = 1
    _, note = p.behave()
    assert note == 'PERDIDA' and p.stage == 'search' and p.visiting == 1


def test_release_finishes_and_done_keeps_proposing_zero():
    p = policy('centre')
    p.on_release(NS(data=json.dumps({'state': 'RELEASED'})))
    assert p.behave() == ((0., 0., 0., 0.), 'CONE_SOLTO') and p.stage == 'done'
    assert p.behave() == ((0., 0., 0., 0.), 'PARADO')


def test_search_height_stays_inside_the_release_envelope():
    guard = PROFILE['hotbox_release']
    assert guard['min_release_height'] <= SETTINGS['search_height'] <= guard['max_release_height']


def test_stages_and_profile_wiring():
    assert STAGES == ('waiting', 'search', 'centre', 'done')
    assert PROFILE['launch']['hotbox_seek'] and PROFILE['launch']['hotbox_release']
    assert PROFILE['launch']['thermal_detection']
    assert SIZE == (32, 32)
