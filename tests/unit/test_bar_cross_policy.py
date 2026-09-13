"""Pure tests for `BarCrossPolicy`: no rclpy, no message types, no skip.

`tests/unit/test_bar_cross.py` exercises the same behaviour through the ROS
node (`BarCross`), bound onto a fake namespace, and is skipped whenever
`rclpy` is not installed. This file exercises the policy directly by
constructing real `BarCrossPolicy` instances, so it always runs — including
on this Windows checkout with no ROS at all.
"""
import time
from types import SimpleNamespace as NS

import pytest
import yaml

from conftest import ROOT
from imav_autonomy.perception.bar_geometry import BAR_PARALLAX_MAX_SIGMA_H_M
from imav_autonomy.precision.bar_cross_policy import BarCrossPolicy, clearance_consensus

PROFILE = yaml.safe_load((ROOT/'src/imav_bringup/config/profiles/base.yaml').read_text())['bar_cross']


def odom_at(z):
    return NS(pose=NS(pose=NS(position=NS(x=0., y=0., z=z),
                              orientation=NS(x=0., y=0., z=0., w=1.))))


def policy(stage='climb', stop='done', **overrides):
    p = BarCrossPolicy(dict(PROFILE), stop)
    p.stage = stage
    p.enabled = True
    p.odom = odom_at(1.6)
    for key, value in overrides.items():
        setattr(p, key, value)
    return p


def settled(p):
    """Coloca o dwell como ja cumprido, sem esperar tempo de relogio."""
    p.stable_since = time.monotonic()-p.settings['clear_dwell']-.1
    return p


def visual_clear(p, stamp=None):
    p.bar = {'class': 'red', 'range_m': None}
    p.bar_at = time.monotonic()
    p.bar_tracking_state = 'CLEARED_VISUAL'
    p.visual_clear_stamp = stamp if stamp is not None else p.now()-.1
    return p


# ---- consenso 2-de-3 ------------------------------------------------------

def test_a_lone_visual_absence_does_not_release_over():
    """Sem faixa visual (nem confirma nem contradiz), so uma evidencia
    positiva (lidar) nao basta: o consenso exige duas."""
    p = policy(blocked_at=.8)
    velocity, note = p.climb(.8+p.settings['clear_margin']+.1)
    assert p.stage == 'climb' and note == 'SUBINDO_AGUARDANDO_CONSENSO'
    assert p.last_clearance_evidence['positive'] == ['lidar']


def test_visual_and_lidar_release_over():
    p = settled(visual_clear(policy(blocked_at=.8)))
    velocity, note = p.climb(.8+p.settings['clear_margin']+.1)
    assert p.stage == 'over' and note == 'CONSENSO_2_DE_3'
    assert sorted(p.last_clearance_evidence['positive']) == ['lidar', 'visual']


def test_lidar_and_odometry_release_over():
    p = settled(policy(blocked_at=.8, bar_top_z=1.5))
    p.odom = odom_at(1.5+p.settings['vertical_clearance']+.1)
    velocity, note = p.climb(.8+p.settings['clear_margin']+.1)
    assert p.stage == 'over' and note == 'CONSENSO_2_DE_3'
    assert sorted(p.last_clearance_evidence['positive']) == ['lidar', 'odom']


def test_visual_and_odometry_release_over_without_lidar():
    p = settled(visual_clear(policy(blocked_at=.8, bar_top_z=1.5)))
    p.odom = odom_at(1.5+p.settings['vertical_clearance']+.1)
    velocity, note = p.climb(None)
    assert p.stage == 'over' and note == 'CONSENSO_2_DE_3'
    assert sorted(p.last_clearance_evidence['positive']) == ['odom', 'visual']


def test_a_contradiction_blocks_release_even_with_two_agreeing_sensors():
    p = settled(policy(blocked_at=.8, bar_top_z=1.5,
                       bar={'class': 'red', 'range_m': None},
                       bar_at=time.monotonic(), bar_tracking_state='TRACKED'))
    p.odom = odom_at(2.0)
    velocity, note = p.climb(5.0)
    assert p.stage == 'climb' and note == 'SUBINDO_CONTRADICAO'
    assert p.last_clearance_evidence['contradictory'] == ['visual']


def test_a_stale_visual_track_does_not_count_towards_consensus():
    """Uma marca CLEARED_VISUAL antiga (fora de `detection_timeout`) nao vale
    como evidencia: `fresh_bar` a descarta antes de perguntar o estado."""
    p = settled(visual_clear(policy(blocked_at=.8, bar_top_z=1.5)))
    p.bar_at = time.monotonic()-p.settings['detection_timeout']-.1
    p.odom = odom_at(1.5+p.settings['vertical_clearance']+.1)
    velocity, note = p.climb(.8+p.settings['clear_margin']+.1)
    assert p.visual_clearance() is None
    assert p.stage == 'over' and note == 'CONSENSO_2_DE_3'
    assert 'visual' not in p.last_clearance_evidence['positive']
    assert sorted(p.last_clearance_evidence['positive']) == ['lidar', 'odom']


def test_the_ceiling_without_two_pieces_of_evidence_aborts_with_a_reason():
    cfg = PROFILE
    p = policy(blocked_at=.8)
    p.odom = odom_at(cfg['max_altitude']-cfg['ceiling_margin'])
    velocity, note = p.climb(.8)
    assert note == 'TETO_SEM_LIBERAR' and velocity == (0.0, 0.0, 0.0, 0.0)
    assert p.abort == 'TETO_SEM_LIBERAR'


# ---- topo por paralaxe de subida (ADR 0018) -------------------------------

def test_odom_clearance_releases_with_a_parallax_top_within_its_uncertainty_budget():
    """Topo por paralaxe soma `2*sigma_H` a folga vertical do perfil: com uma
    incerteza pequena, visual+odom libera sem nenhuma medida de depth."""
    p = settled(visual_clear(policy(blocked_at=.8, bar_top_z=1.5,
                                    bar_top_source='climb_parallax',
                                    bar_top_uncertainty_m=0.02)))
    p.odom = odom_at(1.5+p.settings['vertical_clearance']+2*0.02+.01)
    velocity, note = p.climb(None)
    assert p.stage == 'over' and note == 'CONSENSO_2_DE_3'
    assert sorted(p.last_clearance_evidence['positive']) == ['odom', 'visual']


def test_odom_clearance_holds_out_for_the_wider_parallax_budget():
    """Acima da folga classica mas ainda dentro de `folga+2*sigma_H`: a
    paralaxe exige mais altitude do que a depth exigiria pelo mesmo topo."""
    p = policy(blocked_at=.8, bar_top_z=1.5, bar_top_source='climb_parallax',
              bar_top_uncertainty_m=0.02)
    p.odom = odom_at(1.5+p.settings['vertical_clearance']+.005)
    assert p.odom_clearance() is False


def test_a_large_parallax_uncertainty_makes_odom_evidence_unavailable_not_contradictory():
    """A propria triangulacao ja recusa publicar acima do seu teto de sigma,
    mas o `bar_cross` nao confia soh nisso: um campo grande de qualquer forma
    conta como indisponivel — nunca como contradicao, que vetaria visual e
    lidar mesmo eles concordando."""
    p = policy(blocked_at=.8, bar_top_z=1.5, bar_top_source='climb_parallax',
              bar_top_uncertainty_m=BAR_PARALLAX_MAX_SIGMA_H_M+.1)
    p.odom = odom_at(3.0)   # acima de qualquer folga razoavel, se contasse
    assert p.odom_clearance() is None
    velocity, note = p.climb(.8+p.settings['clear_margin']+.1)
    assert p.stage == 'climb'   # lidar sozinho nao basta: falta a segunda
    assert p.last_clearance_evidence['positive'] == ['lidar']
    assert not p.last_clearance_evidence['contradictory']


def test_clearance_consensus_is_a_pure_function_of_three_tri_state_inputs():
    allowed, reason, positive, contradictory = clearance_consensus(True, True, None)
    assert allowed and reason == 'consenso:visual+lidar'
    assert positive == ['visual', 'lidar'] and not contradictory
    allowed, reason, _, contradictory = clearance_consensus(None, None, None)
    assert not allowed and reason == 'evidencia_insuficiente:nenhuma'
