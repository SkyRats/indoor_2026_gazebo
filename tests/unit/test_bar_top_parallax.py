"""Triangulacao do topo da barra por paralaxe vertical da subida (ADR 0018).

Sem depth (baseline horizontal contra estrutura horizontal, ADR 0016), o topo
da barra so pode vir de uma segunda baseline: a da propria subida. Cada teste
aqui constroi camera/raio sinteticos em `odom` e cobre um jeito de a
triangulacao falhar ou de acertar. Modulo puro, sem rclpy — roda em qualquer
ambiente.
"""
import math

import numpy as np
import pytest

from imav_autonomy.perception.bar_geometry import (
    BAR_PARALLAX_MAX_SIGMA_H_M, BAR_PARALLAX_MAX_SIGMA_D_M,
    triangulate_bar_top_by_odom_parallax)

FY = 600.0


def ray_to(camera, target):
    vec = np.asarray(target, dtype=np.float64)-np.asarray(camera, dtype=np.float64)
    return vec/np.linalg.norm(vec)


def climb_observations(h_true, d_true, z0=1.60, rise=0.30, n=12, noise_rad=0.0, seed=0):
    """N camaras subindo `rise` metros a distancia horizontal `d_true` de um
    topo em `(d_true, 0, h_true)`, com ruido angular opcional (1px/fy ~ rad)."""
    rng = np.random.default_rng(seed)
    observations = []
    for i in range(n):
        z = z0+rise*i/(n-1)
        camera = np.array([0.0, 0.0, z])
        ray = ray_to(camera, (d_true, 0.0, h_true))
        if noise_rad:
            # Perturba o angulo elevacao/azimute como ruido de pixel faria.
            theta = math.atan2(ray[2], math.hypot(ray[0], ray[1]))
            theta += rng.normal(0, noise_rad)
            azim = math.atan2(ray[1], ray[0])
            ray = np.array([math.cos(theta)*math.cos(azim),
                            math.cos(theta)*math.sin(azim), math.sin(theta)])
        observations.append((camera, ray))
    return observations


def roll(vector, degrees):
    a = math.radians(degrees)
    x, y, z = vector
    return np.array([x, y*math.cos(a)-z*math.sin(a), y*math.sin(a)+z*math.cos(a)])


# ---- caso principal -------------------------------------------------------

def test_climbing_0_3m_at_2m_with_pixel_noise_recovers_height_within_two_sigma():
    h_true, d_true = 1.75, 2.0
    observations = climb_observations(h_true, d_true, rise=0.30,
                                      noise_rad=1.0/FY, seed=1)
    result = triangulate_bar_top_by_odom_parallax(observations, FY)
    assert result is not None
    assert abs(result['top_height_m']-h_true) <= 2*result['top_height_uncertainty_m']
    assert abs(result['range_m']-d_true) <= 2*result['range_uncertainty_m']
    assert result['top_height_uncertainty_m'] <= BAR_PARALLAX_MAX_SIGMA_H_M
    assert result['range_uncertainty_m'] <= BAR_PARALLAX_MAX_SIGMA_D_M


def test_climbing_recovers_height_across_several_noise_draws():
    """Um unico sorteio poderia calhar de acertar por sorte; confere varios."""
    h_true, d_true = 1.75, 2.0
    hits = 0
    for seed in range(20):
        observations = climb_observations(h_true, d_true, rise=0.30,
                                          noise_rad=1.0/FY, seed=seed)
        result = triangulate_bar_top_by_odom_parallax(observations, FY)
        assert result is not None
        if abs(result['top_height_m']-h_true) <= 2*result['top_height_uncertainty_m']:
            hits += 1
    assert hits >= 18   # >=90%: 2 sigma deveria cobrir quase sempre


# ---- degenerado: sem subida -----------------------------------------------

def test_no_climb_at_all_returns_none():
    """Camera parada: zero baseline vertical, zero paralaxe."""
    observations = climb_observations(1.75, 2.0, rise=0.0, n=8)
    assert triangulate_bar_top_by_odom_parallax(observations, FY) is None


def test_looking_straight_up_has_no_horizontal_reference_and_returns_none():
    """Visada media vertical: nao ha eixo `h` para projetar o avanco (D
    efetivamente indefinido/infinito nessa direcao)."""
    observations = [(np.array([0.0, 0.0, z]), np.array([0.0, 0.0, 1.0]))
                    for z in np.linspace(1.6, 1.9, 8)]
    assert triangulate_bar_top_by_odom_parallax(observations, FY) is None


# ---- roll nao quebra a triangulacao ----------------------------------------

def test_a_bit_of_roll_still_triangulates_correctly():
    h_true, d_true = 1.75, 2.0
    observations = climb_observations(h_true, d_true, rise=0.30, n=12)
    rolled = [(camera, roll(ray, 10.0 if i % 2 == 0 else -10.0))
             for i, (camera, ray) in enumerate(observations)]
    result = triangulate_bar_top_by_odom_parallax(rolled, FY)
    assert result is not None
    assert result['top_height_m'] == pytest.approx(h_true, abs=1e-2)


# ---- geometria inconsistente: D negativo -----------------------------------

def test_geometry_implying_a_negative_range_returns_none():
    """tan(theta) crescendo junto com z (em vez de encolher, como um topo
    fixo real exigiria) so e consistente com D negativo."""
    observations = []
    for i in range(8):
        z = 1.6+0.05*i
        tan_theta = 0.5+0.05*i
        theta = math.atan(tan_theta)
        camera = np.array([0.0, 0.0, z])
        ray = np.array([math.cos(theta), 0.0, math.sin(theta)])
        observations.append((camera, ray))
    assert triangulate_bar_top_by_odom_parallax(observations, FY) is None


def test_a_range_beyond_the_perception_gate_returns_none():
    h_true, d_true = 1.75, 3.0
    observations = climb_observations(h_true, d_true, rise=0.30, n=12)
    assert triangulate_bar_top_by_odom_parallax(
        observations, FY, max_range_m=2.0) is None
    assert triangulate_bar_top_by_odom_parallax(
        observations, FY, max_range_m=5.0) is not None


def test_too_few_observations_returns_none():
    observations = climb_observations(1.75, 2.0, rise=0.30, n=2)
    assert triangulate_bar_top_by_odom_parallax(observations, FY) is None
