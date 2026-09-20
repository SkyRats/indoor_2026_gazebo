"""Os bastoes da Missao 1 e o rearme da janela para a segunda travessia."""
import json
import math
from types import SimpleNamespace as NS

import pytest
import yaml

from conftest import ROOT
from imav_autonomy.precision.handover import (bar_handover_complete, tubes_handover_complete,
                                              under_handover_complete)
from imav_autonomy.precision.window_traverse_policy import WindowTraversePolicy

BASE = yaml.safe_load((ROOT/'src/imav_bringup/config/profiles/base.yaml').read_text())


@pytest.mark.parametrize('predicate, last', [
    (bar_handover_complete, 'descend'),
    (under_handover_complete, 'climb'),
    (tubes_handover_complete, 'pass')])
def test_a_baton_needs_done_no_abort_and_the_last_working_stage(predicate, last):
    assert predicate({'stage': 'done', 'abort': None, 'completed_stages': ['approach', last]})
    assert not predicate({'stage': 'done', 'abort': 'ESTOURO', 'completed_stages': [last]})
    assert not predicate({'stage': last, 'abort': None, 'completed_stages': ['approach']})
    assert not predicate({'stage': 'done', 'abort': None, 'completed_stages': ['approach']})
    assert not predicate({})


def window(stage='done'):
    p = WindowTraversePolicy(dict(BASE['window_traverse']), 'traverse', True)
    p.stage = stage
    p.target_id = 3
    p.target = [2.48, -.35, 1.6]
    p.committed = True
    p.completed = ['align', 'approach', 'traverse']
    p.crossings = 1
    p.passage = {'distance_m': .4}
    return p


def tubes_done():
    return NS(data=json.dumps({'stage': 'done', 'abort': None,
                               'completed_stages': ['approach', 'pass']}))


def test_the_tubes_baton_rearms_the_window_for_the_second_crossing():
    p = window()
    assert p.behave(.05) == (None, 'ENTREGUE')
    p.on_tubes(tubes_done())
    assert p.rearmed and p.stage == 'hover'
    assert p.target_id is None and p.target is None and p.passage is None
    assert not p.committed and p.completed == [] and p.segment_start is None
    assert p.crossings == 1, 'o historico de travessias sobrevive ao rearme'
    assert p.tracking_state == 'SEARCH_PANEL' and p.measurement_stamp == -math.inf


def test_the_rearm_happens_once_and_only_after_the_first_crossing():
    early = window(stage='align')
    early.on_tubes(tubes_done())
    assert not early.rearmed and early.stage == 'align'
    p = window()
    p.on_tubes(tubes_done())
    p.stage, p.target_id = 'align', 7
    p.on_tubes(tubes_done())
    assert p.stage == 'align' and p.target_id == 7, 'o status done continua chegando a 20 Hz'


def test_the_tracker_release_forgets_the_target_but_not_the_next_id():
    from imav_autonomy.perception.window_geometry import WindowTargetTracker
    tracker = WindowTargetTracker(dict(BASE['perception']))
    tracker.target = {'center': [2.48, -.35, 1.6], 'class': 'blue'}
    tracker.target_id = 0
    tracker.next_id = 1
    tracker.state = tracker.FRAME_TRACKED
    assert tracker.locked
    tracker.release()
    assert not tracker.locked and tracker.state == tracker.SEARCH_PANEL
    assert tracker.next_id == 1 and tracker.target_id is None
    assert tracker.last_rejection == 'released_for_next_window'


def test_the_circuit_profile_chains_every_handover():
    from imav_bringup import profiles
    config = ROOT/'src/imav_bringup/config'
    profile = profiles.load('sim_m1_gps_circuit', config)
    assert profile['launch']['window_traverse'] and profile['launch']['bar_cross']
    assert profile['launch']['bar_under'] and profile['launch']['tube_pass']
    for section in ('window_traverse', 'bar_cross', 'bar_under', 'tube_pass'):
        assert profile[section]['handover'] is True, section
    assert profile['bar_under']['stop_stage'] == profile['tube_pass']['stop_stage'] == 'done'
    assert 'blue' in profile['perception']['bar_classes']
    assert profiles.validate(profile, profiles.load_schema(config)) == []


def test_a_behaviour_without_the_previous_handover_is_rejected():
    from imav_bringup import profiles
    config = ROOT/'src/imav_bringup/config'
    schema = profiles.load_schema(config)
    profile = profiles.load('sim_m1_gps_circuit', config)
    profile['bar_cross']['handover'] = False
    assert any('bar_under' in error for error in profiles.validate(profile, schema))
    profile = profiles.load('sim_m1_gps_circuit', config)
    profile['launch']['bar_under'] = False
    assert any('tube_pass' in error for error in profiles.validate(profile, schema))


def test_the_tracker_wants_the_profile_colour_and_switches_to_the_second_one_on_release():
    """V4: a vermelha vale 1 pt e a azul 0.5; qual delas e do perfil. No
    circuito a janela 2 e a vermelha, em frente a onde o tube_pass entrega."""
    from imav_autonomy.perception.window_geometry import WindowTargetTracker
    cfg = dict(BASE['perception'], window_colour='blue', window_colour_after_release='red')
    tracker = WindowTargetTracker(cfg)
    assert tracker.wanted == 'blue'
    tracker.release()
    assert tracker.wanted == 'red'
    from imav_bringup import profiles
    from conftest import CONFIG
    circuit = profiles.load('sim_m1_gps_circuit', CONFIG)
    assert circuit['perception']['window_colour_after_release'] == 'red'
    assert circuit['window_traverse']['lateral_tolerance'] <= (
        circuit['perception']['red_aperture_width']-circuit['vehicle']['envelope_width'])/2


def test_the_perception_node_tracks_the_frame_with_the_mask_of_the_target_colour():
    """Run 20260913T212928: com a mascara azul fixa, a vermelha era adquirida e
    perdida no tick seguinte ('insufficient_nonparallel_edges')."""
    from pathlib import Path
    source = (ROOT/'src/imav_autonomy/imav_autonomy/perception/rgbd_nodes.py').read_text()
    phase2 = source[source.index('Phase 2: no global candidate search'):]
    call = phase2[:phase2.index('track_payload')]
    assert "masks['blue'], (rotation" not in call, 'a mascara do rastreio e a da cor do alvo'
    assert "masks.get(colour" in call and "window_tracker.wanted" in call


# --- Missao 2: a sala escura pede mais uma travessia (ADR 0027) ----------------

def test_the_dark_room_asks_for_one_more_window_and_gets_it_once():
    from imav_autonomy.precision.handover import room_crossing_requested
    asking = {'stage': 'enter', 'abort': None, 'enabled': True}
    assert room_crossing_requested(asking)
    assert not room_crossing_requested(dict(asking, stage='approach'))
    assert not room_crossing_requested(dict(asking, abort='ESTOURO_ENTER'))
    assert not room_crossing_requested(dict(asking, enabled=False))
    assert not room_crossing_requested({})

    p = WindowTraversePolicy(dict(BASE['window_traverse']), 'traverse', True)
    p.stage, p.crossings, p.target_id, p.committed = 'done', 2, 7, True     # depois do percurso
    p.on_room(NS(data=json.dumps(dict(asking, stage='approach'))))
    assert p.stage == 'done', 'ainda nao pediram'
    p.on_room(NS(data=json.dumps(asking)))
    assert p.stage == 'hover' and p.target_id is None and not p.committed
    assert p.crossings == 2, 'a contagem sobrevive: e por ela que a sala sabe que entrou'
    p.stage, p.crossings = 'done', 3
    p.on_room(NS(data=json.dumps(asking)))                                   # o pedido chega a 20 Hz
    assert p.stage == 'done', 'uma vez so: o status de quem pediu continua chegando'


def test_in_a_mission_2_only_flight_there_is_nothing_to_rearm():
    """Sem percurso antes, a travessia da sala e a PRIMEIRA: o no comeca do
    zero quando quem voa o habilita; o pedido nao pode reinicia-lo no meio."""
    p = WindowTraversePolicy(dict(BASE['window_traverse']), 'traverse', True)
    p.stage, p.target_id = 'approach', 3
    p.on_room(NS(data=json.dumps({'stage': 'enter', 'abort': None, 'enabled': True})))
    assert p.stage == 'approach' and p.target_id == 3


def test_for_the_dark_room_the_tracker_is_released_for_the_blue_opening_whatever_the_profile():
    """No circuito a janela 2 e a vermelha (`window_colour_after_release`); a da
    sala e sempre a azul, a maior (decisao da equipe)."""
    from imav_autonomy.perception.window_geometry import WindowTargetTracker
    tracker = WindowTargetTracker(dict(BASE['perception'], window_colour='blue',
                                       window_colour_after_release='red'))
    tracker.release()
    assert tracker.wanted == 'red'
    tracker.release('blue')
    assert tracker.wanted == 'blue'
