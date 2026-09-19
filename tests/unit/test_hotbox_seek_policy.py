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
    p.height, p.height_at = .6, time.monotonic()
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
    assert p.stage == 'search' and note == 'INDO_PARA_CAIXA'


def test_require_baton_false_skips_the_window_handover():
    """Ensaio isolado da Missao 3 (sim_m3_seek): sem bastao, busca comeca."""
    p = policy('waiting', require_baton=False)
    _, note = p.behave()
    assert p.stage == 'search' and note == 'INDO_PARA_CAIXA'


def test_require_baton_true_keeps_waiting_without_the_baton():
    """Padrao (circuito completo): sem o bastao, continua esperando."""
    p = policy('waiting', require_baton=True)
    assert p.behave() == (None, 'AGUARDANDO_JANELA_2')


def test_visits_are_ordered_by_distance_and_cover_every_box():
    p = policy()
    p.plan_visits()
    assert len(p.targets) == SETTINGS['boxes']
    distances = [math.hypot(*t) for t in p.targets]
    assert distances == sorted(distances)
    lefts = sorted(t[1] for t in p.targets)
    assert lefts == pytest.approx([SETTINGS['row_lateral_m']+(i-1)*SETTINGS['box_spacing_m']
                                   for i in range(3)])


def test_a_cold_box_is_left_after_the_dwell_and_the_last_one_gives_up():
    p = policy(dwell_s=0.)
    p.plan_visits()
    for i in range(3):
        ahead, left = p.targets[i]
        assert p.behave()[1] == 'INDO_PARA_CAIXA'
        p.odom = odom_at(ahead, left)
        # dwell_s=0: o primeiro tick sobre a posicao ja fecha a leitura.
        assert p.behave()[1] == 'CAIXA_FRIA'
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
    vehicle = ((box.centre[0]-dx, box.centre[1]-dy, .6), (0., 0., 0., 1.))
    image, visible = render(boxes, vehicle, identity, *SIZE, FOV, np.random.default_rng(1))
    regions, _, _ = detect_hot_regions(image, 50., 15., PROFILE['thermal_detection']['min_area_px'])
    assert visible >= 1 and len(regions) == 1, 'a 0.6 m so a caixa visitada cabe no quadro'
    return regions[0].centre_px


@pytest.mark.xfail(strict=True, reason=(
    'PENDENCIA V5 (etapa de voo): a caixa do V5 (550x360x150) a 0.60 m de altura enche o quadro '
    '32x32 da termica, o fundo vira quente e detect_hot_regions nao acha regiao. '
    'hotbox_seek.search_height precisa subir; resolver no comportamento, nao na arena.'))
@pytest.mark.parametrize('dx,dy,axis', [(.15, 0., 0), (-.15, 0., 0), (0., .15, 1), (0., -.15, 1)])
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
    assert abs(velocity[1-axis]) < SETTINGS['centre_gain']*.08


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
    footprint = 2*SETTINGS['search_height']*math.tan(FOV/2)
    assert footprint < SETTINGS['box_spacing_m']+.28, 'quadro nao pode pegar a caixa vizinha'


def test_stages_and_profile_wiring():
    assert STAGES == ('waiting', 'search', 'centre', 'done')
    assert PROFILE['launch']['hotbox_seek'] and PROFILE['launch']['hotbox_release']
    assert PROFILE['launch']['thermal_detection']
    assert SIZE == (32, 32)
