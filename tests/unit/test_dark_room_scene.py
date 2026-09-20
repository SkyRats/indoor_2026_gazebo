"""Escuridao da sala escura e o LED simulado: modulo puro, sem ROS (Missao 2)."""
import json
import math

import numpy as np
import pytest

from imav_sim import dark_room_scene

FOCAL_PX = 200.0


def _settings(**overrides):
    base = dict(dark_gain=0.03, led_gain=1.0, reference_height=1.5,
               beam_half_angle_deg=50.0, noise_sigma=2.0)
    base.update(overrides)
    return base


def test_relight_outside_the_room_passes_the_image_through():
    image = np.random.default_rng(2).integers(0, 255, (10, 10, 3)).astype(np.uint8)
    out = dark_room_scene.relight(image, False, True, FOCAL_PX, 1.5,
                                  _settings(), np.random.default_rng(3))
    assert np.array_equal(out, image)


def test_relight_inside_with_the_led_off_is_nearly_black():
    image = np.full((40, 40, 3), 255, np.uint8)
    lit = dark_room_scene.relight(image, True, False, FOCAL_PX, 1.5,
                                  _settings(), np.random.default_rng(1))
    assert lit.mean() < 15


def test_relight_inside_with_the_led_on_matches_the_clipped_gain_at_the_centre_and_darkens_the_corners():
    settings = _settings(noise_sigma=0.0)
    h, w = 49, 65
    image = np.full((h, w, 3), 255, np.uint8)
    lit = dark_room_scene.relight(image, True, True, FOCAL_PX, settings['reference_height'],
                                  settings, np.random.default_rng(0))
    centre = int(lit[h // 2, w // 2, 0])
    corner = int(lit[0, 0, 0])
    expected_centre = min(255, 255 * (settings['dark_gain'] + settings['led_gain']))
    assert centre == pytest.approx(expected_centre, abs=1)
    assert corner < centre


def test_beam_on_axis_term_falls_with_the_inverse_square_of_height():
    """O termo do LED no eixo (cosine=1) vale (reference_height/height_m)^2;
    dobrar a altura divide esse termo por ~4."""
    ref = 1.5
    h, w = 49, 65
    near = dark_room_scene.beam(w, h, FOCAL_PX, ref, ref, 50.0)
    far = dark_room_scene.beam(w, h, FOCAL_PX, 2 * ref, ref, 50.0)
    centre_near = near[h // 2, w // 2]
    centre_far = far[h // 2, w // 2]
    assert centre_near == pytest.approx(1.0)
    assert centre_near / centre_far == pytest.approx(4.0, rel=0.02)


def test_beam_exponent_makes_the_half_angle_give_half_the_on_axis_intensity():
    n = dark_room_scene.beam_exponent(50.0)
    assert math.cos(math.radians(50.0)) ** n == pytest.approx(0.5)


def test_inside_checks_the_room_bounds():
    room = (0.0, 1.0, 0.0, 1.0)
    assert dark_room_scene.inside(room, 0.5, 0.5)
    assert not dark_room_scene.inside(room, 1.5, 0.5)
    assert not dark_room_scene.inside(None, 0.5, 0.5)


def test_load_room_reads_babies_json_next_to_the_model_path(tmp_path):
    model = tmp_path / 'model.sdf'
    model.write_text('<sdf/>')
    (tmp_path / 'babies.json').write_text(json.dumps(
        {'room': {'xmin': 10.5, 'xmax': 13.0, 'ymin': -1.3, 'ymax': 1.2}}))
    assert dark_room_scene.load_room(model) == (10.5, 13.0, -1.3, 1.2)


def test_load_room_is_none_without_a_babies_json(tmp_path):
    model = tmp_path / 'model.sdf'
    model.write_text('<sdf/>')
    assert dark_room_scene.load_room(model) is None
