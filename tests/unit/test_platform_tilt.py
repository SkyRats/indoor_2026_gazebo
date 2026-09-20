"""Fase do pitch da plataforma de pouso pela camera (ADR 0025, modo 2)."""
import math

import cv2
import numpy as np
import pytest

from conftest import ROOT
from imav_autonomy.mission.platform_tilt import TiltPhase, tilt_sines
from imav_autonomy.mission.precision_land_policy import height_from_marker
from imav_autonomy.perception.aruco_detection import detect_markers

FOCAL, SIZE, PLATE_M = 320.0, (640, 480), 0.80
TEXTURE = ROOT/'src/imav_sim/models/imav2026_arena/materials/textures/aruco_5x5_id1.png'


def view_of_the_plate(tilt_deg, height_m, about='x'):
    """O prato de 0,80 m inclinado, visto por uma camera pinhole a `height_m`
    do centro, olhando para baixo."""
    texture = cv2.imread(str(TEXTURE), cv2.IMREAD_GRAYSCALE)
    side = texture.shape[0]
    half, t = PLATE_M/2, math.radians(tilt_deg)
    image_corners = []
    for x, y in ((-half, -half), (half, -half), (half, half), (-half, half)):
        if about == 'x':
            px, py, pz = x, y*math.cos(t), y*math.sin(t)
        else:
            px, py, pz = x*math.cos(t), y, -x*math.sin(t)
        depth = height_m-pz
        image_corners.append([SIZE[0]/2+FOCAL*px/depth, SIZE[1]/2+FOCAL*py/depth])
    warp = cv2.getPerspectiveTransform(
        np.float32([[0, 0], [side, 0], [side, side], [0, side]]), np.float32(image_corners))
    return cv2.warpPerspective(texture, warp, SIZE, borderValue=120)


def measured_sines(tilt_deg, height_m, about='x'):
    found = detect_markers(view_of_the_plate(tilt_deg, height_m, about))
    assert [m['id'] for m in found] == [1]
    # A textura tem margem branca: o quadrado detectado e menor que o prato, e a
    # altura sai pelo mesmo tamanho nominal que a politica usa. A razao h/s nao
    # depende do tamanho.
    height = height_from_marker(found[0]['side_px'], FOCAL, PLATE_M)
    return tilt_sines(found[0]['corners_px'], height, PLATE_M)


@pytest.mark.parametrize('height_m', (1.7, 1.3, 0.95))
def test_the_raised_edge_looks_longer_and_that_gives_the_signed_tilt(height_m):
    level = measured_sines(0.0, height_m)
    assert max(abs(v) for v in level) < math.sin(math.radians(1.5))
    up, down = measured_sines(15.0, height_m), measured_sines(-15.0, height_m)
    axis = max((0, 1), key=lambda i: abs(up[i]))
    assert abs(up[axis]) == pytest.approx(math.sin(math.radians(15)), abs=0.04)
    assert up[axis]*down[axis] < 0, 'o sinal acompanha o lado que subiu'
    assert abs(up[1-axis]) < 0.04, 'o outro par de bordas nao ve este pitch'
    other = measured_sines(15.0, height_m, about='y')
    assert abs(other[1-axis]) == pytest.approx(math.sin(math.radians(15)), abs=0.04)


def test_bad_geometry_gives_no_measurement():
    assert tilt_sines(None, 1.0, 0.8) is None
    assert tilt_sines([[0, 0], [1, 0], [1, 1]], 1.0, 0.8) is None
    assert tilt_sines([[0, 0], [1, 0], [1, 1], [0, 1]], 0.0, 0.8) is None


def feed(phase, seconds, amplitude_deg=15.0, period=8.0, rate=15.0, start=100.0, noise=0.0, seed=1):
    rng = np.random.default_rng(seed)
    for k in range(int(seconds*rate)):
        t = start+k/rate
        value = math.sin(math.radians(amplitude_deg))*math.sin(2*math.pi*t/period)
        phase.add(t, (value+rng.normal(0, noise), rng.normal(0, noise)))
    return start+seconds


def test_a_plate_that_does_not_pitch_is_told_apart_after_watching_long_enough():
    phase = TiltPhase()
    assert phase.tilting(3.0, 6.0) is None
    feed(phase, 2.0, amplitude_deg=0.0, noise=0.01)
    assert phase.tilting(3.0, 6.0) is None, 'ainda nao observou o bastante'
    feed(phase, 2.0, amplitude_deg=0.0, noise=0.01, start=102.0)
    assert phase.tilting(3.0, 6.0) is False
    assert phase.next_level(200.0) is None


def test_the_level_instants_are_predicted_from_the_measured_half_period():
    phase = TiltPhase()
    end = feed(phase, 7.0, noise=0.01)             # periodo 8 s: niveis em 104, 108, 112...
    assert phase.tilting(3.0, 6.0) is True
    assert phase.half_period() == pytest.approx(4.0, abs=0.25)
    assert phase.next_level(end) == pytest.approx(108.0, abs=0.35)
    assert phase.next_level(109.0) == pytest.approx(112.0, abs=0.5)


def test_one_crossing_is_not_enough_to_predict():
    phase = TiltPhase()
    feed(phase, 3.0, start=102.5)                  # so o nivel de 104 s
    assert phase.tilting(3.0, 6.0) is True
    assert len(phase.crossings()) == 1 and phase.next_level(106.0) is None
