"""Casos de referencia para o ray-casting da bancada de calibracao do /scan.

`arena_raycast.py` e o "esperado" contra o qual `tools/calibrate_scan.py`
compara o /scan medido (estereo, ADR 0020). Os casos de geometria pura (raio
x segmento, raio x circulo, quadrado) usam numeros escolhidos a mao, sem
depender da arena — se a arena mudar, esses continuam valendo. Os casos que
usam o SDF real verificam que o parser leu a barra vermelha e as barras azuis
onde o model.sdf realmente as poe.
"""
import math

import pytest

from conftest import ROOT
from imav_autonomy.perception.arena_raycast import (
    expected_scan, load_arena, load_world, primitives_in_band, ray_circle,
    ray_segment, slice_at)

ARENA = ROOT/'src/imav_sim/models/imav2026_arena/model.sdf'
#: O mundo real do perfil sim_m1_perception (que a bancada de calibracao usa)
#: e este, NAO precision.world: sim_m1_perception extends sim_cuvslam, que
#: sobrescreve launch.world para imav2026_indoor.world (arena + indoor_hall).
#: precision.world e o mundo de bancada do sim_precision/sim_smoke, um
#: cenario proprio sem arena nem hall — carrega-lo aqui daria zero
#: primitivas de qualquer um dos dois modelos.
WORLD = ROOT/'src/imav_sim/worlds/imav2026_indoor.world'


# --- ray_segment ---

def test_ray_hits_a_perpendicular_segment_at_its_distance():
    t = ray_segment((0., 0.), (1., 0.), (2., -1.), (2., 1.))
    assert t == pytest.approx(2.0)


def test_ray_misses_a_segment_behind_the_origin():
    t = ray_segment((0., 0.), (1., 0.), (-2., -1.), (-2., 1.))
    assert t == math.inf


def test_ray_parallel_to_a_segment_never_hits():
    # Colinear: mesma reta y=0, mas paralelo conta como sem interseccao util
    # (nao ha "quase-toque" nesta ferramenta).
    t = ray_segment((0., 0.), (1., 0.), (1., 0.), (3., 0.))
    assert t == math.inf


# --- ray_circle ---

def test_ray_hits_a_circle_dead_ahead_at_surface_distance():
    # Centro a 1.0 m, raio 0.03 m: a superficie mais proxima fica a 0.97 m.
    t = ray_circle((0., 0.), (1., 0.), (1., 0.), 0.03)
    assert t == pytest.approx(0.97)


def test_ray_tangent_to_a_circle_is_a_hit_or_a_miss_but_never_nan():
    # Tangente exata: o raio y=0.03 toca o circulo de raio 0.03 centrado em
    # (1, 0) num unico ponto. O discriminante pode cair para qualquer lado
    # de zero por ponto flutuante; o contrato e so "nunca NaN".
    t = ray_circle((0., 0.03), (1., 0.), (1., 0.), 0.03)
    assert not math.isnan(t)
    assert t == math.inf or t > 0


# --- expected_scan sobre geometria sintetica (nao a arena) ---

def _square(half_side):
    """4 segmentos de um quadrado centrado na origem, lado 2*half_side."""
    c = [(-half_side, -half_side), (half_side, -half_side),
         (half_side, half_side), (-half_side, half_side)]
    return [{'kind': 'segment', 'a': c[i], 'b': c[(i+1) % 4]} for i in range(4)]


def test_expected_scan_from_the_centre_of_a_square_hits_every_wall_at_the_same_range():
    shapes = _square(2.0)
    angles = [0., math.pi/2, math.pi, -math.pi/2]
    for angle in angles:
        ranges = expected_scan(shapes, 0., 0., 0., angle, 1.0, 1, 0.1, 10.0)
        assert ranges[0] == pytest.approx(2.0, abs=1e-9), angle


def test_expected_scan_below_range_min_is_skipped_for_the_next_return():
    """Um obstaculo a 0.10 m com range_min=0.30 nao conta: o raio devolve o
    obstaculo seguinte, a 1.0 m, exatamente como a estereo real (min_depth)."""
    near = {'kind': 'segment', 'a': (0.10, -1.), 'b': (0.10, 1.)}
    far = {'kind': 'segment', 'a': (1.00, -1.), 'b': (1.00, 1.)}
    ranges = expected_scan([near, far], 0., 0., 0., 0.0, 1.0, 1, 0.30, 10.0)
    assert ranges[0] == pytest.approx(1.0)


def test_expected_scan_is_inf_when_nothing_is_within_range_max():
    far = {'kind': 'circle', 'cx': 5.0, 'cy': 0.0, 'r': 0.05}
    ranges = expected_scan([far], 0., 0., 0., 0.0, 1.0, 1, 0.3, 4.0)
    assert ranges[0] == math.inf


# --- load_arena / slice_at sobre o SDF real ---

def test_load_arena_parses_the_real_sdf_into_many_primitives():
    primitives = load_arena(ARENA)
    # O SDF tem 104 <visual> com box/cylinder; 6 sao piso e ficam de fora
    # (medido diretamente: red_carpet, 3 faixas de flor, takeoff_marker,
    # room_floor_dark). Sobram 98 — o teste fica com uma margem abaixo
    # disso para nao quebrar por um ajuste de cenario que adicione/remova
    # um objeto pequeno.
    assert len(primitives) > 90


def test_load_arena_finds_the_red_bar_and_its_two_side_posts():
    primitives = load_arena(ARENA)
    bars = [p for p in primitives if p['kind'] == 'bar'
            and abs(p['x']-RED_X) < 0.01 and abs(p['z']-1.6) < 0.01]
    assert len(bars) == 1, 'barra vermelha (redbar) nao encontrada em x=1.5025 z=1.6'
    posts = [p for p in primitives if p['kind'] == 'post'
             and abs(p['x']-RED_X) < 0.01 and abs(abs(p['y']-COURSE_Y)-0.75) < 0.01]
    assert len(posts) == 2, 'postes redbar_post_l/r nao encontrados em (1.5025, -2.3+-0.75)'


#: Arena V5 (docs/rulebook_v5_arena.md): percurso em y=-2.3; barra vermelha
#: e os dois modulos azuis a 1 m um do outro.
COURSE_Y = -2.3
RED_X = 1.5025
BLUE_X = (2.5025, 3.5025)


def _covers_point(shapes, x, y, tol=0.05):
    for shape in shapes:
        if shape['kind'] == 'circle':
            if math.hypot(shape['cx']-x, shape['cy']-y) < tol:
                return True
        else:
            for px, py in (shape['a'], shape['b']):
                if math.hypot(px-x, py-y) < tol:
                    return True
    return False


def test_slice_at_the_red_bar_height_excludes_the_blue_bars():
    primitives = load_arena(ARENA)
    red_band = slice_at(primitives, 1.55, 1.70)
    # Um canto do retangulo da redbar (x +/-0.03, y = percurso +-0.75) deve aparecer.
    assert _covers_point(red_band, RED_X, COURSE_Y+0.75) or _covers_point(red_band, RED_X, COURSE_Y-0.75)
    # As barras azuis (z=0.8) nao cruzam esta faixa.
    for blue_x in BLUE_X:
        assert not _covers_point(red_band, blue_x, COURSE_Y, tol=0.2)


def test_slice_at_the_blue_bar_height_excludes_the_red_bar():
    primitives = load_arena(ARENA)
    blue_band = slice_at(primitives, 0.70, 0.90)
    for blue_x in BLUE_X:
        assert (_covers_point(blue_band, blue_x, COURSE_Y+0.75)
                or _covers_point(blue_band, blue_x, COURSE_Y-0.75))
    assert not _covers_point(blue_band, RED_X, COURSE_Y, tol=0.2)


# --- load_world sobre o mundo real: arena sozinha nao e a cena inteira ---
# (20260914: o /scan enxerga as paredes do indoor_hall; load_arena nao as
# conhecia e cada eco de parede virava "eco falso" na bancada.)

def test_load_world_returns_primitives_from_both_arena_and_hall():
    primitives = load_world(WORLD)
    models = {p['model'] for p in primitives}
    assert 'imav2026_arena' in models
    assert 'indoor_hall' in models
    # A arena sozinha nao muda so por ganhar o hall ao lado.
    arena_only = [p for p in primitives if p['model'] == 'imav2026_arena']
    assert len(arena_only) == len(load_arena(ARENA))


def test_load_world_excludes_the_vehicle_and_the_moving_landing_platform():
    primitives = load_world(WORLD)
    models = {p['model'] for p in primitives}
    # iris_imav: sem model.sdf fixo (gerado por run) e nao e obstaculo do
    # proprio scan. landing_platform: tem model.sdf mas nao e <static> (a
    # calha anda) — sem uma pose unica, nao da para comparar contra um /scan
    # parado.
    assert 'iris_imav' not in models
    assert 'landing_platform' not in models


def test_load_world_finds_a_hall_wall_far_from_the_arena_centre():
    """As paredes do hall ficam ~5 m alem da gaiola por design (o proprio
    model.sdf do indoor_hall documenta essa folga); e a geometria que faltava
    quando cada eco de parede virava 'eco falso' na bancada."""
    primitives = load_world(WORLD)
    hall = [p for p in primitives if p['model'] == 'indoor_hall']
    assert hall, 'nenhuma primitiva do indoor_hall'
    far_walls = [p for p in hall if math.hypot(p['x'], p['y']) >= 5.0]
    assert far_walls, 'nenhuma parede do hall a >= 5 m do centro da arena'


def test_load_world_floor_filter_does_not_discard_the_hall_ceiling():
    """O teto do indoor_hall so tem <collision> (documentado no proprio
    model.sdf: sem visual, de proposito, para nao tampar a vista de cima do
    Gazebo) — e fino (0.15 m) mas a 5.575 m de altura, bem longe do filtro de
    piso (z_center <= 0.05 m). Sem ler <collision> ele nunca apareceria; com
    o filtro de piso mal calibrado ele tambem sumiria por engano."""
    primitives = load_world(WORLD)
    ceiling = [p for p in primitives if p['model'] == 'indoor_hall'
              and p['kind'] == 'box' and abs(p['z']-5.575) < 0.01]
    assert len(ceiling) == 1
    assert ceiling[0]['sz'] == pytest.approx(0.15)


def test_primitives_in_band_counts_without_inflating_by_segment_count():
    """Uma caixa vira 4 segmentos em `slice_at`; `primitives_in_band` conta a
    primitiva uma vez so, o que e o numero que a bancada reporta por pose."""
    primitives = load_world(WORLD)
    z_low, z_high = 1.55, 1.70
    in_band = primitives_in_band(primitives, z_low, z_high)
    shapes = slice_at(primitives, z_low, z_high)
    assert 0 < len(in_band) < len(shapes)
    assert any(p['model'] == 'imav2026_arena' for p in in_band)
