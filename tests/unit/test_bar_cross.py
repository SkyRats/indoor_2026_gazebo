"""O no `bar_cross` sobre um fake: o que e do adaptador ROS e das invariantes
de perfil. A maquina de estados em si esta em test_bar_cross_policy.py.
"""
import json
import math
import time
from types import SimpleNamespace as NS, MethodType

import pytest
import yaml

from conftest import ROOT
from imav_autonomy.safety.braking_model import stopping_distance

pytest.importorskip('rclpy')
from imav_autonomy.precision.bar_cross import BarCross, clearance_consensus

PROFILE = yaml.safe_load((ROOT/'src/imav_bringup/config/profiles/base.yaml').read_text())
METHODS = ('behave', 'approach', 'climb', 'over', 'descend', 'advance', 'hold',
           'blocking_class', 'visual_clearance', 'odom_clearance', 'scan_clearance', 'top',
           'measured', 'estimate', 'lateral', 'forward', 'remember_edge', 'plausible', 'floor_z', 'height_fresh', 'choose',
           'give_up', 'baton', 'fresh_bar', 'altitude', 'travelled',
           'mark_origin', 'on_bars', 'on_window', 'enable')


def node(stage='waiting', stop='done', ahead=math.inf, **changes):
    fake = NS(COLOUR='red', settings=dict(PROFILE['bar_cross']), stop_stage=stop, stage=stage,
              handover=False, entered=time.monotonic(), enabled=True, abort=None,
              completed=[], stable_since=None, blocked_at=None, entry_altitude=None,
              stage_origin=((0., 0.), (1., 0.)), bar=None, bar_at=-math.inf,
              bar_stamp=-math.inf, bar_top_z=None, bar_top_source=None,
              bar_top_uncertainty_m=None, bars_seen=[], baton_at=-math.inf, blocked_since=None, bar_centre=None, far_frames=0, visual_latched=False, height=1.6, height_at=time.monotonic(),
              scan=None, scan_at=-math.inf, scan_stamp=-math.inf,
              bar_tracking_state='UNSEEN', visual_clear_stamp=None,
              last_clearance_reason='nao_avaliado', last_clearance_evidence={},
              odom=NS(pose=NS(pose=NS(position=NS(x=0., y=0., z=1.6),
                                      orientation=NS(x=0., y=0., z=0., w=1.)))),
              now=lambda: 10., corridor=lambda: ahead,
              flight_ready=lambda: True, healthy=lambda: True)
    for name in METHODS:
        setattr(fake, name, MethodType(getattr(BarCross, name), fake))
    for key, value in changes.items():
        setattr(fake, key, value)
    return fake


def bar(distance=1.5, cls='red', centre_z=1.6, diameter=.06):
    return {'class': cls, 'range_geom_m': distance, 'bearing_rad': 0., 'elevation_rad': 0.,
            'centre_point_geom': [4., 0., centre_z], 'diameter_m': diameter}


# ---- o bastao -----------------------------------------------------------

def test_without_the_baton_it_proposes_nothing_instead_of_zero():
    """Propor zero disputaria o veiculo com a janela, que ainda atravessa: as
    duas sao fonte `precision` e o arbitro escolhe pelo carimbo mais novo."""
    velocity, note = node().behave()
    assert velocity is None and note == 'AGUARDANDO_JANELA'


def test_the_baton_only_counts_when_the_window_really_finished():
    fake = node()
    fake.on_window(NS(data=json.dumps({'stage': 'traverse',
                                       'completed_stages': ['align', 'approach'],
                                       'committed': True})))
    assert not fake.baton()
    fake.on_window(NS(data=json.dumps({'stage': 'done',
                                       'completed_stages': ['align', 'approach', 'traverse'],
                                       'committed': True})))
    assert fake.baton()


def test_with_the_baton_it_takes_over_and_starts_searching():
    fake = node(ahead=3.0, baton_at=time.monotonic())
    velocity, note = fake.behave()
    assert fake.stage == 'approach' and note == 'PROCURANDO_PARADO'
    assert velocity == (0., 0., 0., 0.), 'primeiro parado: a camera confirma a barra daqui'
    fake.entered = time.monotonic()-4.0
    velocity, note = fake.behave()
    assert note == 'PROCURANDO' and velocity[0] == pytest.approx(PROFILE['bar_cross']['approach_speed'])


def test_a_stuck_stage_gives_up_instead_of_pushing_against_a_veto():
    fake = node(stage='climb', baton_at=time.monotonic())
    fake.entered = time.monotonic()-PROFILE['bar_cross']['stage_timeout']-.1
    velocity, note = fake.behave()
    assert velocity == (0.0, 0.0, 0.0, 0.0) and fake.abort == 'ESTOURO_CLIMB'


# ---- o que a camera mede vira a referencia ------------------------------------

def test_on_bars_keeps_the_red_bar_and_remembers_its_top_from_geometry():
    fake = node(stage='approach')
    fake.on_bars(NS(data=json.dumps({
        'schema_version': 1, 'frame_id': 'odom', 'stamp': 9.99,
        'bars': [bar(cls='blue', distance=2.0, centre_z=.8, diameter=.05), bar(distance=.8)],
        'trackers': {'red': {'tracking_state': 'TRACKED', 'clearance_stamp': None}}})))
    assert fake.bar['class'] == 'red' and fake.bar_top_z == pytest.approx(1.63)
    assert fake.bar_tracking_state == 'TRACKED'


def test_a_bar_without_geometry_leaves_the_top_unknown():
    fake = node(stage='approach')
    fake.on_bars(NS(data=json.dumps({
        'schema_version': 1, 'frame_id': 'odom', 'stamp': 9.99,
        'bars': [{'class': 'red', 'range_geom_m': None, 'centre_point_geom': None, 'diameter_m': .06}]})))
    assert fake.bar_top_z is None and fake.measured() is None


def test_a_blue_bar_at_manoeuvre_range_is_refused_rather_than_flown_over():
    fake = node(stage='approach', bar=bar(cls='blue', distance=.9, centre_z=.8, diameter=.05),
                bar_at=time.monotonic())
    fake.bars_seen = [fake.bar]
    velocity, note = fake.approach(math.inf)
    assert note == 'BARRA_AZUL' and velocity == (0.0, 0.0, 0.0, 0.0)


def test_something_blue_far_away_does_not_abort_the_manoeuvre():
    """A travessa de cima da janela azul e uma barra azul legitima, e ela fica
    no portao que este comportamento acabou de atravessar."""
    fake = node(stage='approach', bar=bar(cls='blue', distance=2.4, centre_z=.8, diameter=.05),
                bar_at=time.monotonic())
    fake.bars_seen = [fake.bar]
    assert fake.blocking_class(0.9) is None
    fake.approach(math.inf)
    assert fake.abort is None


def test_reaching_the_standoff_records_the_entry_height_and_climbs():
    fake = node(stage='approach', bar=bar(distance=PROFILE['bar_cross']['standoff']),
                bar_at=time.monotonic())
    fake.stable_since = time.monotonic()-PROFILE['bar_cross']['clear_dwell']-.1
    velocity, note = fake.approach(math.inf)
    assert fake.stage == 'climb' and note == 'PRONTO_PARA_SUBIR'
    assert fake.entry_altitude == pytest.approx(1.6)


# ---- invariantes de perfil ------------------------------------------------------

def test_the_standoff_keeps_the_shield_out_of_the_manoeuvre():
    """Parado, o escudo veta quando o minimo global nao passa de
    parada(v)+raio. Se o standoff ficasse abaixo disso, a subida seria
    recusada junto."""
    shield = PROFILE['safety_shield']
    needed = stopping_distance(0.0, shield['latency'], shield['deceleration'],
                               shield['margin'])+shield['radius']
    assert PROFILE['bar_cross']['standoff'] > needed
    speed = PROFILE['bar_cross']['approach_speed']
    moving = stopping_distance(speed, shield['latency'], shield['deceleration'],
                               shield['margin'])+shield['radius']
    assert PROFILE['bar_cross']['standoff'] > moving


def test_the_climb_never_asks_for_more_than_the_shield_allows():
    assert PROFILE['bar_cross']['climb_speed'] <= PROFILE['safety_shield']['max_climb_rate']
    assert PROFILE['bar_cross']['descend_speed'] <= PROFILE['safety_shield']['max_climb_rate']


def test_the_over_distance_puts_the_whole_vehicle_past_the_bar():
    cfg = PROFILE['bar_cross']
    assert cfg['over_distance'] > cfg['standoff']+PROFILE['safety_shield']['radius']


def test_the_corridor_the_behaviour_reads_starts_at_the_vehicle_radius():
    """Zero metro nao e obstaculo: e um eco ao lado do veiculo (ADR 0014)."""
    import numpy as np
    from imav_autonomy.safety.corridor import clearance
    rente = np.array([[0.04, 0.23]])
    assert clearance(rente, 1.0, 0.0, 0.23) == pytest.approx(0.04)
    assert clearance(rente, 1.0, 0.0, 0.23, start=0.23) == math.inf
    fonte = (ROOT/'src/imav_autonomy/imav_autonomy/precision/bar_cross_policy.py').read_text()
    assert "start=self.settings['corridor_radius']" in fonte


def test_the_corridor_the_behaviour_reads_is_never_narrower_than_the_shield():
    assert PROFILE['bar_cross']['corridor_radius'] >= PROFILE['safety_shield']['radius']


def test_the_lidar_is_a_veto_not_a_detector():
    """Um plano de 2 cm nao procura um cilindro horizontal de 5 cm cuja altura
    em odom deriva (runs 20260913T051448/055453). O comportamento nao le o
    corredor para encontrar a barra, so para parar diante do que esta mais
    perto que ela."""
    fonte = (ROOT/'src/imav_autonomy/imav_autonomy/precision/bar_cross_policy.py').read_text()
    for banned in ('scan_altitude', 'lidar_height', 'lidar_was_blocked', 'centring'):
        assert banned not in fonte, banned


def test_the_detector_only_wakes_up_after_the_gate_in_the_sequence_profile():
    profile = yaml.safe_load((ROOT/'src/imav_bringup/config/profiles/sim_m1_gps_bar.yaml').read_text())
    assert profile['perception']['bars_after_gate'] is True


def test_clearance_consensus_exposes_its_reason():
    allowed, reason, positive, contradictory = clearance_consensus(True, None, True)
    assert allowed and reason == 'consenso:visual+odom'
