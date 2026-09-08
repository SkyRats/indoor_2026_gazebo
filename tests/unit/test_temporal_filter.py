"""Persistencia temporal: um quadro sem eco nao apaga um poste fino."""
import math

import pytest

from imav_autonomy.safety.temporal_obstacle_filter import TemporalObstacleFilter


def test_detection_survives_a_single_empty_scan():
    filtro = TemporalObstacleFilter(persistence=0.5)
    filtro.update(1.2, now=0.0)
    assert filtro.update(math.inf, now=0.1) == pytest.approx(1.2)


def test_detection_expires_after_the_persistence_window():
    filtro = TemporalObstacleFilter(persistence=0.5)
    filtro.update(1.2, now=0.0)
    assert filtro.update(math.inf, now=0.6) == math.inf


def test_filter_keeps_the_nearest_recent_reading():
    filtro = TemporalObstacleFilter(persistence=1.0)
    filtro.update(2.0, now=0.0)
    filtro.update(0.8, now=0.1)
    assert filtro.update(2.0, now=0.2) == pytest.approx(0.8)


def test_clock_going_backwards_resets_instead_of_lying():
    """Reiniciar a simulacao volta o relogio; a memoria antiga nao vale mais."""
    filtro = TemporalObstacleFilter(persistence=1.0)
    filtro.update(0.5, now=10.0)
    assert filtro.update(math.inf, now=0.0) == math.inf


def test_persistence_must_be_positive():
    with pytest.raises(ValueError):
        TemporalObstacleFilter(persistence=0.0)
