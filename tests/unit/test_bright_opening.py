"""A janela da sala escura vista de dentro (ADR 0027)."""
import cv2
import numpy as np
import pytest

from conftest import CONFIG
from imav_autonomy.perception.bright_opening import find_bright_openings, lateral_offset
from imav_bringup import profiles

SETTINGS = dict(profiles.load('sim_m2_room', CONFIG)['bright_opening_detector'])
FOCAL, SIZE = 320.0, (640, 480)


def inside_view(distance, lateral, red=True):
    """Parede preta a `distance`, com o vao azul (0.60 x 0.50) `lateral` m a
    esquerda do eixo da camera e o vermelho (0.40 x 0.40) 1 m a ESQUERDA dele
    (visto de dentro os lados trocam), mostrando o hall claro."""
    image = np.full((SIZE[1], SIZE[0], 3), 8, np.uint8)
    for offset, width, height in ((lateral, 0.60, 0.50),)+(((lateral+1.0, 0.40, 0.40),) if red else ()):
        u = (SIZE[0]-1)/2-offset*FOCAL/distance
        w, h = width*FOCAL/distance, height*FOCAL/distance
        cv2.rectangle(image, (int(u-w/2), int(239.5-h/2)), (int(u+w/2), int(239.5+h/2)),
                      (150, 170, 190), cv2.FILLED)
    return image


@pytest.mark.parametrize('distance, lateral', [(0.9, 0.0), (0.9, 0.12), (1.4, -0.2), (2.0, 0.3)])
def test_the_lit_window_gives_the_sideways_error_and_the_distance(distance, lateral):
    found = find_bright_openings(inside_view(distance, lateral), SETTINGS)
    assert found, 'o maior retangulo claro e o vao azul'
    measured, range_m = lateral_offset(found[0], SIZE[0], FOCAL, 0.60)
    assert measured == pytest.approx(lateral, abs=0.02)
    assert range_m == pytest.approx(distance, rel=0.05)


def test_a_window_cut_by_the_image_border_is_not_trusted():
    assert find_bright_openings(inside_view(0.9, 0.85, red=False), SETTINGS) == []


def test_darkness_lamps_and_slivers_are_not_windows():
    dark = np.full((SIZE[1], SIZE[0], 3), 8, np.uint8)
    assert find_bright_openings(dark, SETTINGS) == []
    cv2.circle(dark, (100, 100), 12, (255, 255, 255), cv2.FILLED)          # reflexo pequeno
    cv2.line(dark, (300, 50), (300, 430), (200, 200, 200), 3)              # fresta
    assert find_bright_openings(dark, SETTINGS) == []
