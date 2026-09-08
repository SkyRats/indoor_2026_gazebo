"""Modelo de frenagem e folga geometrica.

d_stop = v*latencia + v^2/(2*a) + margem   [m; v em m/s, a em m/s^2]
folga  = abertura - envelope - 2*margem     [m]
"""
import math

import pytest

from imav_autonomy.safety.braking_model import clearance, stopping_distance


def test_formula_matches_the_documented_expression():
    assert stopping_distance(0.35, 0.2, 0.5, 0.1) == pytest.approx(
        0.35 * 0.2 + 0.35 ** 2 / (2 * 0.5) + 0.1)


def test_stopped_vehicle_still_keeps_the_margin():
    assert stopping_distance(0.0, 0.2, 0.5, 0.1) == pytest.approx(0.1)


def test_distance_grows_with_speed():
    slow = stopping_distance(0.2, 0.2, 0.5, 0.1)
    fast = stopping_distance(0.6, 0.2, 0.5, 0.1)
    assert fast > slow


@pytest.mark.parametrize('args', [
    (-0.1, 0.2, 0.5, 0.1),          # velocidade negativa
    (0.3, -0.1, 0.5, 0.1),          # latencia negativa
    (0.3, 0.2, 0.0, 0.1),           # desaceleracao nula dividiria por zero
    (0.3, 0.2, 0.5, -0.1),          # margem negativa
    (math.nan, 0.2, 0.5, 0.1),
])
def test_invalid_input_raises_instead_of_returning_a_number(args):
    with pytest.raises(ValueError):
        stopping_distance(*args)


def test_gate_600_is_passable_and_gate_400_is_not():
    """Os dois cenarios de mundo existem por causa deste calculo."""
    envelope, margin = 0.333, 0.05
    assert clearance(0.60, envelope, margin) > 0
    assert clearance(0.40, envelope, margin) < 0


def test_centre_fitting_is_not_enough():
    """Meio metro cabe o centro do drone e nao cabe o drone."""
    assert clearance(0.30, 0.333, 0.0) < 0
