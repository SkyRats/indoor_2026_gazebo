"""A varredura derivada da profundidade estereo (ADR 0020).

O LiDAR 2D queimou; o /scan que supervisor, escudo e comportamentos leem sai
de uma faixa horizontal da imagem de profundidade. Estes testes fixam o que
essa varredura promete — e o que ela deliberadamente nao promete.
"""
import math
from types import SimpleNamespace as NS

import numpy as np
import pytest

from imav_autonomy.perception.depth_scan import (ANGLE_STEP, FRAME, pixel_rays,
                                                 scan_from_depth, sector)
from imav_autonomy.safety.corridor import clearance, scan_points, scan_readable

WIDTH, HEIGHT = 640, 480
FX = FY = 320.0
MATRIX = np.array([[FX, 0., WIDTH/2], [0., FY, HEIGHT/2], [0., 0., 1.]])
#: Optico (z a frente, x a direita, y para baixo) -> corpo (x a frente, y a
#: esquerda, z para cima), sem deslocamento: a mesma rotacao de frames.launch.py.
ROTATION = np.array([[0., 0., 1.], [-1., 0., 0.], [0., -1., 0.]])
TRANSLATION = np.array([0.0703, 0., 0.00942])
RAYS = pixel_rays(MATRIX, HEIGHT, WIDTH)
HALF = 0.08


def depth_of(points_body):
    """Imagem de profundidade com os pontos dados (x, y, z no corpo), NaN no resto."""
    depth = np.full((HEIGHT, WIDTH), np.nan, np.float32)
    for point in points_body:
        optical = ROTATION.T @ (np.asarray(point, float)-TRANSLATION)
        u = int(round(FX*optical[0]/optical[2]+WIDTH/2))
        v = int(round(FY*optical[1]/optical[2]+HEIGHT/2))
        if 0 <= u < WIDTH and 0 <= v < HEIGHT:
            depth[v, u] = optical[2]
    return depth


def wall(x, y_span=(-1.5, 1.5), z_span=(-0.5, 0.5), step=0.01):
    return [(x, y, z) for y in np.arange(*y_span, step) for z in np.arange(*z_span, step)]


def scan(depth):
    angle_min, ranges = scan_from_depth(depth, RAYS, MATRIX, ROTATION, TRANSLATION,
                                        HALF, 0.3, 12.0)
    return NS(ranges=list(ranges), angle_min=angle_min, angle_increment=ANGLE_STEP,
              range_min=0.3, range_max=12.0, header=NS(frame_id=FRAME))


def test_a_wall_ahead_reads_its_distance_across_the_sector():
    msg = scan(depth_of(wall(2.0)))
    assert scan_readable(msg)
    points = scan_points(msg)
    assert len(points) > 100
    assert points[:, 0].min() == pytest.approx(2.0, abs=0.02)
    assert clearance(points, 1., 0., .23) == pytest.approx(2.0, abs=0.02)


def test_the_sector_is_the_camera_field_of_view_not_a_full_turn():
    """Fora do campo de visao nao ha raio: lateral e re ficam sem varredura."""
    angle_min, angle_max = sector(MATRIX, WIDTH, ROTATION)
    assert math.degrees(angle_max-angle_min) == pytest.approx(90.0, abs=0.5)
    msg = scan(depth_of(wall(2.0)))
    assert math.degrees(msg.angle_min) == pytest.approx(-45.0, abs=0.5)
    assert clearance(scan_points(msg), 0., 1., .23) == math.inf   # lateral: nada a ver


def test_only_the_vehicle_envelope_band_counts():
    """Uma barra 0.25 m abaixo do centro nao esta no envelope e nao veta."""
    above = scan(depth_of(wall(1.5, z_span=(0.20, 0.40))))
    assert not np.isfinite(above.ranges).any()
    inside = scan(depth_of(wall(1.5, z_span=(-0.05, 0.05))))
    assert np.isfinite(inside.ranges).any()


def test_the_nearest_return_per_sector_wins():
    msg = scan(depth_of(wall(3.0)+wall(1.2, y_span=(-0.05, 0.05))))
    points = scan_points(msg)
    assert clearance(points, 1., 0., .23) == pytest.approx(1.2, abs=0.02)
    assert points[:, 0].max() == pytest.approx(3.0, abs=0.05)


def test_a_thin_post_survives_as_a_compact_cluster():
    """Poste de 50 mm a 1 m: o que o tube_pass procura."""
    from imav_autonomy.precision.tube_pass_policy import clusters
    post = [(1.0, y, z) for y in np.arange(-0.025, 0.025, 0.002) for z in np.arange(-0.3, 0.3, 0.01)]
    msg = scan(depth_of(post))
    found = clusters([tuple(p) for p in scan_points(msg)])
    assert len(found) == 1
    assert found[0][0] == pytest.approx(1.0, abs=0.02)
    assert abs(found[0][1]) < 0.02


def test_no_depth_is_no_return_and_too_close_is_a_return_at_the_minimum():
    """NaN (sem textura) vira inf: livre, e o ADR 0020 diz por que isso e um
    risco. -inf (perto demais, convencao da ZED) vira eco no minimo: veto."""
    nothing = scan(np.full((HEIGHT, WIDTH), np.nan, np.float32))
    assert scan_readable(nothing)
    assert not np.isfinite(nothing.ranges).any()
    assert clearance(scan_points(nothing), 1., 0., .23) == math.inf
    close = np.full((HEIGHT, WIDTH), np.nan, np.float32)
    close[HEIGHT//2-2:HEIGHT//2+2, WIDTH//2-2:WIDTH//2+2] = -np.inf
    msg = scan(close)
    assert 0.3 < min(msg.ranges) < 0.45


def test_never_a_nan_in_the_published_ranges():
    """NaN e o que faz o escudo e o smoke recusarem a varredura inteira."""
    depth = np.full((HEIGHT, WIDTH), np.nan, np.float32)
    depth[::7, ::5] = np.inf
    depth[::11, ::3] = 0.0
    msg = scan(depth)
    assert not any(math.isnan(r) for r in msg.ranges)
