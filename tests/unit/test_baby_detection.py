"""Detector classico de bonecos (Missao 2): mascara de pele em YCrCb sobre
cenas sinteticas vistas de cima, no mesmo layout de `_baby` em arena_builder."""
import math

import cv2
import numpy as np
import pytest

from conftest import CONFIG
from imav_autonomy.perception.baby_detection import detect_babies
from imav_bringup import profiles

SETTINGS = profiles.load('sim_m2_room', CONFIG)['baby_detector']
PX_PER_M = 320 / 1.7

SKIN = (138, 168, 230)
DARK_BG = (12, 12, 12)
PINK = (200, 150, 255)
WHITE = (255, 255, 255)
RED = (30, 30, 200)
BEDSHEET = (214, 189, 168)


def _canvas(width_m, height_m, bg=DARK_BG):
    width = int(round(width_m * PX_PER_M))
    height = int(round(height_m * PX_PER_M))
    image = np.empty((height, width, 3), np.uint8)
    image[:] = bg
    return image


def _rect(img, centre_m, forward_m, left_m, len_forward_m, len_left_m, colour):
    cx = (centre_m[0] + forward_m) * PX_PER_M
    cy = (centre_m[1] + left_m) * PX_PER_M
    half_u = len_forward_m / 2.0 * PX_PER_M
    half_v = len_left_m / 2.0 * PX_PER_M
    cv2.rectangle(img, (int(round(cx - half_u)), int(round(cy - half_v))),
                 (int(round(cx + half_u)), int(round(cy + half_v))), colour, -1)


def draw_lying_doll(img, centre_m, outfit):
    """Deitado de barriga para cima, como `_baby` em arena_builder: cabeca
    (esfera -> circulo de cima) + tronco vestido + duas pernas + dois bracos."""
    _rect(img, centre_m, 0.0, 0.0, 0.20, 0.15, outfit)          # tronco
    for left in (0.045, -0.045):
        _rect(img, centre_m, -0.18, left, 0.16, 0.054, SKIN)    # pernas
    for left in (0.12, -0.12):
        _rect(img, centre_m, 0.04, left, 0.044, 0.12, SKIN)     # bracos
    hx = (centre_m[0] + 0.17) * PX_PER_M
    hy = centre_m[1] * PX_PER_M
    cv2.circle(img, (int(round(hx)), int(round(hy))),
              int(round(0.065 * PX_PER_M)), SKIN, -1)           # cabeca
    return img


def draw_sitting_doll(img, centre_m, outfit):
    """Sentado, como `_baby`: cabeca sobre o tronco em pe, pernas para a frente."""
    _rect(img, centre_m, 0.0, 0.0, 0.16, 0.16, outfit)           # tronco
    for left in (0.05, -0.05):
        _rect(img, centre_m, 0.15, left, 0.18, 0.054, SKIN)      # pernas
    hx = centre_m[0] * PX_PER_M
    hy = centre_m[1] * PX_PER_M
    cv2.circle(img, (int(round(hx)), int(round(hy))),
              int(round(0.065 * PX_PER_M)), SKIN, -1)            # cabeca
    return img


def test_one_lying_doll_gives_exactly_one_detection_near_its_centre():
    centre = (0.6, 0.6)
    img = draw_lying_doll(_canvas(1.2, 1.2), centre, PINK)
    found = detect_babies(img, PX_PER_M, SETTINGS)
    assert len(found) == 1
    u, v = found[0]['centre_px']
    offset = math.hypot(u / PX_PER_M - centre[0], v / PX_PER_M - centre[1])
    assert offset <= 0.08


def test_three_dolls_0_7m_apart_give_three_detections():
    """Duas deitadas e uma sentada, para exercitar as duas posturas de `_baby`."""
    img = _canvas(2.4, 1.0)
    draw_lying_doll(img, (0.5, 0.5), RED)
    draw_sitting_doll(img, (1.2, 0.5), PINK)
    draw_lying_doll(img, (1.9, 0.5), RED)
    found = detect_babies(img, PX_PER_M, SETTINGS)
    assert len(found) == 3


def test_a_white_outfit_on_a_light_blue_bed_sheet_gives_one_detection():
    img = draw_lying_doll(_canvas(1.2, 1.2, bg=BEDSHEET), (0.6, 0.6), WHITE)
    found = detect_babies(img, PX_PER_M, SETTINGS)
    assert len(found) == 1


def test_a_thin_skin_coloured_line_is_rejected_as_a_bed_frame_rim():
    """Friso de madeira do mesmo tom: 0.02 m de largura, 1 m de comprimento --
    fino demais para ser membro (thin_m)."""
    img = _canvas(1.4, 0.4)
    _rect(img, (0.7, 0.2), 0.0, 0.0, 1.0, 0.02, SKIN)
    found = detect_babies(img, PX_PER_M, SETTINGS)
    assert found == []


def test_a_large_skin_coloured_panel_is_rejected_as_a_wood_panel():
    """Painel de OSB: 1.0 x 0.6 m, area muito acima de max_skin_m2."""
    img = _canvas(1.4, 1.0)
    _rect(img, (0.7, 0.5), 0.0, 0.0, 1.0, 0.6, SKIN)
    found = detect_babies(img, PX_PER_M, SETTINGS)
    assert found == []


def test_an_all_dark_image_has_no_detections():
    img = _canvas(1.0, 1.0)
    found = detect_babies(img, PX_PER_M, SETTINGS)
    assert found == []


def test_the_same_doll_at_half_brightness_is_still_detected():
    img = draw_lying_doll(_canvas(1.2, 1.2), (0.6, 0.6), PINK)
    dim = (img.astype(np.float32) * 0.5).astype(np.uint8)
    found = detect_babies(dim, PX_PER_M, SETTINGS)
    assert len(found) == 1


def test_non_positive_px_per_m_returns_nothing():
    img = draw_lying_doll(_canvas(1.2, 1.2), (0.6, 0.6), PINK)
    assert detect_babies(img, 0.0, SETTINGS) == []
    assert detect_babies(img, -5.0, SETTINGS) == []
