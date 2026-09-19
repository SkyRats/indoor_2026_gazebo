"""Politica pura do precision_land e detector de ArUco: sem ROS, sem voo."""
import json
import math
import time
from types import SimpleNamespace as NS

import cv2
import numpy as np
import pytest

from conftest import CONFIG, ROOT
from imav_autonomy.mission.precision_land_policy import (
    PrecisionLandPolicy, STAGES, STREAK_REQUIRED, ground_offset)
from imav_autonomy.perception.aruco_detection import detect_markers
from imav_autonomy.precision.handover import hotbox_handover_complete
from imav_bringup import profiles

PROFILE = profiles.load('sim_m3_circuit_land', CONFIG)
SETTINGS = dict(PROFILE['precision_land'])
SIZE, FOCAL = (640, 480), 320.0


def odom_at(x=0., y=0., yaw=0.):
    return NS(pose=NS(pose=NS(position=NS(x=x, y=y, z=1.5),
                              orientation=NS(x=0., y=0., z=math.sin(yaw/2), w=math.cos(yaw/2)))))


def policy(stage='waiting', x=8.7, y=-2.3, **overrides):
    p = PrecisionLandPolicy(dict(SETTINGS, **overrides))
    p.enabled = True
    p.odom = odom_at(x, y)
    p.origin = (0., 0., 0.)
    p.height, p.height_at = SETTINGS['transit_height'], time.monotonic()
    p.stage = stage
    return p


def see(p, marker_id, centre=(319.5, 239.5), n=STREAK_REQUIRED):
    for _ in range(n):
        p.on_aruco(NS(data=json.dumps({'stamp': p.now(), 'image_size': list(SIZE), 'focal_px': FOCAL,
                                       'markers': [{'id': marker_id, 'centre_px': list(centre), 'side_px': 170.}]})))


def test_the_baton_is_the_cone_released_not_just_the_search_ending():
    assert not hotbox_handover_complete({'stage': 'done', 'abort': None, 'release_state': 'ARMED'})
    assert not hotbox_handover_complete({'stage': 'centre', 'abort': None, 'release_state': 'RELEASED'})
    assert hotbox_handover_complete({'stage': 'done', 'abort': None, 'release_state': 'RELEASED'})
    p = policy()
    assert p.behave() == (None, 'AGUARDANDO_CONE')


def test_the_profile_wires_the_successor_and_silences_the_hotbox_seek():
    assert PROFILE['launch']['precision_land'] and PROFILE['hotbox_seek']['handover'] is True
    assert profiles.load('sim_m3_circuit', CONFIG)['launch']['precision_land'] is False
    assert STAGES == ('waiting', 'transit', 'acquire', 'centre', 'descend', 'done')


def test_the_markers_match_the_generated_arena():
    from imav_sim import arena_builder
    cfg = arena_builder.load_config(ROOT/'src/imav_sim/config/imav2026_arena.yaml')
    truth = arena_builder.ground_truth(cfg)['side_markers']
    p = policy()
    for x, y, marker_id in p.markers_in_odom():
        assert (x, y) == pytest.approx((truth[marker_id]['x'], truth[marker_id]['y']), abs=0.01)


@pytest.mark.parametrize('y,expected', [(-1.2, 2), (-3.6, 3)])
def test_it_goes_to_the_marker_nearest_to_where_the_cone_was_dropped(y, expected):
    p = policy(y=y)
    p.baton_at = time.monotonic()
    velocity, note = p.behave()
    assert p.stage == 'transit' and note == 'INDO_PARA_O_MARCADOR' and p.target[2] == expected
    assert math.copysign(1, velocity[1]) == (1 if expected == 2 else -1)


def test_only_the_chosen_marker_counts_and_seeing_it_in_transit_starts_centring():
    p = policy(y=-1.2)
    p.baton_at = time.monotonic()
    p.behave()
    see(p, 3)
    assert p.streak == 0 and p.behave()[1] == 'INDO_PARA_O_MARCADOR'
    see(p, 2)
    assert p.behave()[1] == 'MARCADOR_ADQUIRIDO' and p.stage == 'centre'


def test_pixel_to_ground_follows_the_down_camera_mounting():
    ahead, left = ground_offset((319.5, 139.5), SIZE, FOCAL, 1.5)     # acima do centro
    assert ahead == pytest.approx(100*1.5/FOCAL) and left == pytest.approx(0.)
    ahead, left = ground_offset((419.5, 239.5), SIZE, FOCAL, 1.5)     # a direita do centro
    assert ahead == pytest.approx(0.) and left == pytest.approx(-100*1.5/FOCAL)


def test_it_descends_only_inside_the_cone_and_corrects_towards_the_marker():
    p = policy('centre')
    p.target = (9.1, 0., 2)
    see(p, 2, centre=(319.5, 239.5))
    velocity, note = p.behave()
    assert note == 'DESCENDO_CENTRADO' and velocity[2] == -SETTINGS['descent_speed']
    see(p, 2, centre=(319.5+150, 239.5))          # 0.70 m a direita a 1.5 m: fora do cone
    velocity, note = p.behave()
    assert note == 'CENTRALIZANDO' and velocity[2] == 0. and velocity[1] < 0


def test_at_commit_height_the_marker_is_locked_in_odom_and_the_camera_is_no_longer_needed():
    p = policy('centre', x=9.0, y=0.05)
    p.target = (9.1, 0., 2)
    p.height = SETTINGS['commit_height']-.02
    see(p, 2)
    assert p.behave()[1] == 'POSICAO_TRAVADA' and p.stage == 'descend'
    assert p.locked == pytest.approx((9.0, 0.05), abs=0.01)
    p.marker_stamp = -math.inf                     # marcador fora do quadro
    p.odom = odom_at(8.9, 0.05)
    velocity, note = p.behave()
    assert note == 'DESCENDO_TRAVADO' and velocity[0] > 0 and velocity[2] < 0
    p.height = SETTINGS['land_height']-.01
    assert p.behave()[1] == 'NA_ALTURA_DE_POUSO' and p.stage == 'done'
    assert p.behave() == ((0., 0., 0., 0.), 'SOBRE_O_MARCADOR')


def test_losing_the_marker_goes_back_to_looking_for_it():
    p = policy('centre', lost_timeout=0.05)
    p.target = (9.1, 0., 2)
    assert p.behave()[1] == 'AGUARDANDO_DETECCAO'
    time.sleep(0.06)
    assert p.behave()[1] == 'MARCADOR_PERDIDO' and p.stage == 'acquire'


def test_the_detector_finds_the_arena_marker_textures():
    for marker_id in (2, 3):
        texture = cv2.imread(str(ROOT/'src/imav_sim/models/imav2026_arena/materials/textures'
                                 / f'aruco_5x5_id{marker_id}.png'), cv2.IMREAD_GRAYSCALE)
        frame = np.full((480, 640), 120, np.uint8)
        frame[150:350, 220:420] = cv2.resize(texture, (200, 200), interpolation=cv2.INTER_AREA)
        found = detect_markers(frame)
        assert [m['id'] for m in found] == [marker_id]
        assert found[0]['centre_px'] == pytest.approx([319.5, 249.5], abs=1.5)
    assert detect_markers(np.full((480, 640), 120, np.uint8)) == []
