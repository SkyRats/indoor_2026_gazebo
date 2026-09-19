"""Politica pura do hotbox_seek (Missao 3): sem ROS, sem voo."""
import json
import math
import time
from types import SimpleNamespace as NS

import numpy as np
import pytest

from conftest import CONFIG, ROOT
from imav_autonomy.mission.hotbox_seek_policy import (
    HotboxSeekPolicy, STAGES, STREAK_REQUIRED, ground_offset, lawnmower)
from imav_autonomy.perception.thermal_detector import detect_hot_regions
from imav_bringup import profiles
from imav_sim.thermal_scene import intrinsics, load_hotboxes, render

PROFILE = profiles.load('sim_m3_circuit', CONFIG)
SETTINGS = dict(PROFILE['hotbox_seek'])
ARENA = ROOT / 'src' / 'imav_sim' / 'models' / 'imav2026_arena' / 'model.sdf'
FOV = PROFILE['thermal_camera_sim']['thermal_camera_fov']
SIZE = (PROFILE['thermal_camera_sim']['thermal_camera_width'],
        PROFILE['thermal_camera_sim']['thermal_camera_height'])


HEIGHT = SETTINGS['search_height']


def odom_at(x=0., y=0., z=HEIGHT, yaw=0.):
    return NS(pose=NS(pose=NS(position=NS(x=x, y=y, z=z),
                              orientation=NS(x=0., y=0., z=math.sin(yaw/2), w=math.cos(yaw/2)))))


def policy(stage='search', require_baton=True, **overrides):
    p = HotboxSeekPolicy(dict(SETTINGS, **overrides), 'done', require_baton)
    p.enabled = True
    p.odom = odom_at()
    p.stage = stage
    p.mark_origin()
    p.height, p.height_at = HEIGHT, time.monotonic()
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


def circle():
    return ((SETTINGS['circle_ahead_m'], SETTINGS['circle_left_m']), SETTINGS['circle_radius_m'])


def test_the_sweep_leaves_no_point_of_the_circle_further_than_half_a_lane_from_a_pass():
    """Cobertura: qualquer centro de caixa possivel fica a no maximo meia
    faixa (em x) de uma passada, e a passada cobre a corda naquele x menos a
    margem (em y) — ADR 0022."""
    (ahead0, left0), radius = circle()
    points = lawnmower((ahead0, left0), radius, SETTINGS['lane_spacing_m'], SETTINGS['edge_margin_m'])
    lanes = [(points[i], points[i+1]) for i in range(0, len(points), 2)]
    assert all(a[0] == b[0] for a, b in lanes), 'cada faixa e transversal ao percurso'
    xs = [a[0] for a, _ in lanes]
    assert xs == sorted(xs), 'avanca para a frente: a faixa mais proxima da janela 2 primeiro'
    gaps = [b-a for a, b in zip(xs, xs[1:])]
    assert max(gaps) <= SETTINGS['lane_spacing_m']+1e-9
    assert xs[0]-(ahead0-radius) <= SETTINGS['lane_spacing_m']/2+1e-9
    assert (ahead0+radius)-xs[-1] <= SETTINGS['lane_spacing_m']/2+1e-9
    for (x, y0), (_, y1) in lanes:
        chord = math.sqrt(radius**2-(x-ahead0)**2)
        assert min(y0, y1) == pytest.approx(left0-max(0., chord-SETTINGS['edge_margin_m']))
        assert max(y0, y1) == pytest.approx(left0+max(0., chord-SETTINGS['edge_margin_m']))
        assert all(math.hypot(x-ahead0, y-left0) <= radius for y in (y0, y1))


def test_the_sweep_alternates_direction_and_starts_at_the_nearest_end():
    (centre, radius) = circle()
    points = lawnmower(centre, radius, SETTINGS['lane_spacing_m'], SETTINGS['edge_margin_m'], start=(0., 0.))
    assert abs(points[0][1]) <= abs(points[1][1]), 'comeca pela ponta mais proxima do veiculo'
    for i in range(1, len(points)-1, 2):
        assert points[i][1] == pytest.approx(points[i+1][1]) or \
            abs(points[i][1]-points[i+1][1]) < abs(points[i+1][1]-points[i+2][1]), \
            'a passagem de uma faixa a outra nao cruza o circulo de volta'


def test_every_box_the_arena_can_draw_is_seen_from_the_sweep():
    """Fecha o laco com o sorteio real do simulador: para muitas sementes, o
    centro de cada caixa fica dentro do meio quadro da termica, na altura de
    busca, de algum ponto da varredura."""
    from imav_sim import arena_builder
    cfg = arena_builder.load_config(ROOT/'src/imav_sim/config/imav2026_arena.yaml')
    positions = arena_builder.module_world_positions(cfg)
    world_centre = (positions['hotspot_x'], positions['course_y'])
    size = tuple(v/1000. for v in cfg['hotspot']['box_top_mm'])
    (centre, radius) = circle()
    points = lawnmower(centre, radius, SETTINGS['lane_spacing_m'], SETTINGS['edge_margin_m'])
    top = cfg['hotspot']['box_height_mm']/1000.
    half_view = (HEIGHT-top)*math.tan(FOV/2)

    def distance_to_path(x, y):
        best = math.inf
        for (ax, ay), (bx, by) in zip(points, points[1:]):
            length2 = (bx-ax)**2+(by-ay)**2
            t = 0. if length2 == 0 else max(0., min(1., ((x-ax)*(bx-ax)+(y-ay)*(by-ay))/length2))
            best = min(best, math.hypot(x-(ax+t*(bx-ax)), y-(ay+t*(by-ay))))
        return best

    min_x = positions['window2_x']+cfg['hotspot']['window2_keepout_mm']/1000.
    for seed in range(300):
        for box in arena_builder.sample_hotboxes(
                world_centre, radius, size, cfg['hotspot']['min_gap_mm']/1000.,
                cfg['hotspot']['box_count'], seed=seed, min_x=min_x):
            local = (box['x']-world_centre[0]+centre[0], box['y']-world_centre[1]+centre[1])
            assert distance_to_path(*local) < half_view, (seed, box)


def test_the_sweep_gives_up_only_after_the_last_lane():
    p = policy()
    p.plan_visits()
    total = len(p.targets)
    for i in range(total):
        assert p.behave()[1] == 'VARRENDO'
        p.odom = odom_at(*p.targets[i])
        assert p.behave()[1] == 'FAIXA_VARRIDA'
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
    vehicle = ((box.centre[0]-dx, box.centre[1]-dy, HEIGHT), (0., 0., 0., 1.))
    image, visible = render(boxes, vehicle, identity, *SIZE, FOV, np.random.default_rng(1))
    regions, _, _ = detect_hot_regions(image, 50., 15., PROFILE['thermal_detection']['min_area_px'])
    assert visible >= 1 and len(regions) == 1, 'na altura de busca a caixa quente e uma regiao so'
    return regions[0].centre_px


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
    # Sobre a caixa o rangefinder le a altura menos o topo dela (0.15 m): e
    # essa a leitura que a guarda compara com o envelope.
    assert guard['min_release_height'] <= SETTINGS['search_height']-.15
    footprint = 2*(SETTINGS['search_height']-.15)*math.tan(FOV/2)
    assert footprint > SETTINGS['lane_spacing_m'], 'faixas vizinhas tem de se sobrepor no quadro'
    assert .36*.55 < .25*footprint**2, 'a caixa nao pode encher o quadro: o detector precisa do fundo'


def test_stages_and_profile_wiring():
    assert STAGES == ('waiting', 'search', 'centre', 'done')
    assert PROFILE['launch']['hotbox_seek'] and PROFILE['launch']['hotbox_release']
    assert PROFILE['launch']['thermal_detection']
    assert SIZE == (32, 32)
