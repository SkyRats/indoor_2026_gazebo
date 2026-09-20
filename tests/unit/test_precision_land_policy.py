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
    PrecisionLandPolicy, STAGES, STREAK_REQUIRED, bounce, ground_offset)
from imav_autonomy.perception.aruco_detection import detect_markers
from imav_autonomy.precision.handover import hotbox_handover_complete
from imav_bringup import profiles

PROFILE = profiles.load('sim_m3_circuit_land', CONFIG)
SETTINGS = dict(PROFILE['precision_land'])
SIZE, FOCAL = (640, 480), 320.0


def odom_at(x=0., y=0., yaw=0.):
    return NS(pose=NS(pose=NS(position=NS(x=x, y=y, z=1.5),
                              orientation=NS(x=0., y=0., z=math.sin(yaw/2), w=math.cos(yaw/2)))))


def policy(stage='waiting', x=8.7, y=-2.3, target='side_markers', **overrides):
    p = PrecisionLandPolicy(dict(SETTINGS, **overrides), target)
    p.enabled = True
    p.odom = odom_at(x, y)
    p.origin = (0., 0., 0.)
    p.height, p.height_at = SETTINGS['transit_height'], time.monotonic()
    p.stage = stage
    return p


def side_px(height_m, size_m=None):
    """Lado aparente do quadrado do marcador visto de `height_m` (pinhole)."""
    return FOCAL*(SETTINGS['marker_size_m'] if size_m is None else size_m)/height_m


def see(p, marker_id, centre=(319.5, 239.5), n=STREAK_REQUIRED, height=1.5, stamp=None):
    for i in range(n):
        p.on_aruco(NS(data=json.dumps({
            'stamp': (p.now() if stamp is None else stamp+i*1e-3), 'image_size': list(SIZE),
            'focal_px': FOCAL,
            'markers': [{'id': marker_id, 'centre_px': list(centre),
                         'side_px': side_px(height, p.settings['marker_size_m'])}]})))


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
    assert p.stage == 'transit' and note == 'INDO_PARA_A_FAIXA' and p.target[2] == expected
    assert math.copysign(1, velocity[1]) == (1 if expected == 2 else -1)
    assert velocity[0] == pytest.approx(0., abs=1e-6), 'primeiro so a lateral, ate a faixa do alvo'


def test_only_the_chosen_marker_counts_and_seeing_it_in_transit_starts_centring():
    p = policy(y=0.)                                # ja na faixa do marcador esquerdo
    p.baton_at = time.monotonic()
    assert p.behave()[1] == 'NA_FAIXA_DO_ALVO'      # a primeira perna tem comprimento zero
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
    see(p, 2, height=SETTINGS['commit_height']-.02)
    assert p.behave()[1] == 'POSICAO_TRAVADA' and p.stage == 'descend'
    assert p.locked == pytest.approx((9.0, 0.05), abs=0.01)
    p.marker_stamp = -math.inf                     # marcador fora do quadro
    p.marker_velocity = p.locked_velocity = (0., 0.)
    p.odom = odom_at(8.9, 0.05)
    velocity, note = p.behave()
    assert note == 'DESCENDO_TRAVADO' and velocity[0] > 0 and velocity[2] < 0
    p.height = SETTINGS['land_height']-.01
    assert p.behave()[1] == 'NA_ALTURA_DE_POUSO' and p.stage == 'done'
    velocity, note = p.behave()
    assert note == 'SOBRE_O_MARCADOR' and velocity == pytest.approx((0., 0., 0., 0.))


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


# --- plataforma movel do rulebook (ArUco id 1), ADR 0025 -----------------------

PLATFORM = dict(profiles.load('sim_m3_circuit_platform', CONFIG)['precision_land'])


def platform(stage='waiting', x=9.0, y=-2.5, **overrides):
    p = PrecisionLandPolicy(dict(PLATFORM, **overrides), 'platform')
    p.enabled = True
    p.odom = odom_at(x, y)
    p.origin = (0., 0., 0.)
    p.height, p.height_at = PLATFORM['platform_transit_height'], time.monotonic()
    p.stage = stage
    return p


def test_the_platform_profile_targets_marker_1_at_the_start_of_the_arena():
    profile = profiles.load('sim_m3_circuit_platform', CONFIG)
    assert profile['precision_land']['target'] == 'platform'
    assert profile['sim_arena']['landing_platform_mode'] == 1
    assert profiles.load('sim_m3_circuit_land', CONFIG)['precision_land']['target'] == 'side_markers'
    p = platform()
    assert p.marker_ids() == (1,)
    (x, y, marker_id), = p.markers_in_odom()
    assert (x, y) == pytest.approx((0., -4.5)) and marker_id == 1


def test_the_long_way_back_is_flown_facing_the_destination():
    """O escudo so enxerga para onde a ZED olha: 9 m de re seria voar as cegas."""
    p = platform(x=9.0, y=-2.5)
    p.baton_at = time.monotonic()
    velocity, note = p.behave()
    assert note == 'INDO_PARA_A_FAIXA' and velocity[1] < 0, 'primeiro a faixa da direita'
    p.odom = odom_at(9.0, -4.5)
    assert p.behave()[1] == 'NA_FAIXA_DO_ALVO'
    velocity, note = p.behave()                      # alvo 9 m ATRAS: vira, nao anda
    assert note == 'VIRANDO_PARA_O_DESTINO' and velocity[:2] == (0., 0.) and velocity[3] != 0.
    p.odom = odom_at(9.0, -4.5, yaw=math.pi)         # virado para o inicio da arena
    velocity, note = p.behave()
    assert note == 'INDO_PARA_O_MARCADOR' and velocity[0] > 0 and abs(velocity[1]) < 1e-6


def test_the_marker_height_comes_from_its_size_not_from_the_rangefinder():
    p = platform('centre', x=0., y=-4.5)
    p.target, p.nominal = (0., -4.5, 1), (0., -4.5)
    p.height = 2.0                                   # rangefinder vendo o CHAO
    see(p, 1, height=1.34)                           # prato 0.66 m acima do chao
    assert p.marker_height == pytest.approx(1.34, abs=0.01)


def test_a_moving_platform_is_tracked_with_velocity_feed_forward():
    p = platform('centre', x=0., y=-4.5)
    p.target, p.nominal = (0., -4.5, 1), (0., -4.5)
    # prato indo para a esquerda (+y) a 0.1 m/s: 1 px a 1.34 m = 4.2 mm
    for i in range(40):
        left_m = 0.1*0.1*i
        centre = (319.5-left_m*FOCAL/1.34, 239.5)
        see(p, 1, centre=centre, n=1, height=1.34, stamp=1000.+0.1*i)
    assert p.marker_velocity[1] == pytest.approx(0.1, abs=0.02)
    assert abs(p.marker_velocity[0]) < 0.02
    p.marker_stamp = p.now()
    velocity, _ = p.behave()
    lag_only = PLATFORM['centre_gain']*p.error_m[1]
    assert velocity[1] == pytest.approx(min(lag_only+0.1, PLATFORM['max_centre_speed']), abs=0.03)


def watch_plate(p, amplitude_deg, seconds=9.0, period=8.0, until=None):
    """Alimenta a fase do pitch como a camera faria, terminando em `until` (agora)."""
    until = p.now() if until is None else until
    for k in range(int(seconds*15)):
        t = until-seconds+k/15
        p.tilt.add(t, (math.sin(math.radians(amplitude_deg))*math.sin(2*math.pi*t/period), 0.))


def test_the_blind_descent_is_committed_only_away_from_the_end_of_the_stroke():
    p = platform('centre', x=0., y=-4.1)
    p.target, p.nominal = (0., -4.5, 1), (0., -4.5)
    see(p, 1, height=PLATFORM['commit_height']-.02)
    watch_plate(p, amplitude_deg=0.)                              # prato que nao arfa (modo 1)
    p.marker_odom, p.marker_velocity = (0., -4.1), (0., 0.1)      # a 0.10 m da ponta, indo para ela
    assert p.course_remaining() == pytest.approx(0.10)
    assert p.behave()[1] == 'AGUARDANDO_MEIO_DO_CURSO' and p.stage == 'centre'
    p.marker_velocity = (0., -0.1)                                # ja voltando: 0.90 m de curso
    assert p.course_remaining() == pytest.approx(0.90)
    assert p.behave()[1] == 'POSICAO_TRAVADA' and p.stage == 'descend'


def test_without_the_camera_the_descent_follows_the_predicted_platform():
    p = platform('descend', x=0., y=-4.5)
    p.target, p.nominal = (0., -4.5, 1), (0., -4.5)
    p.locked, p.locked_velocity, p.locked_at = (0., -4.5), (0., 0.1), p.now()-2.0
    p.height = 0.8
    velocity, note = p.behave()
    assert note == 'DESCENDO_TRAVADO' and velocity[2] < 0
    expected = 0.1*(2.0+PLATFORM['lead_time_s'])                  # onde o prato deve estar
    assert p.error_m[1] == pytest.approx(expected, abs=0.02)
    assert velocity[1] > 0.1, 'erro de posicao MAIS a velocidade do prato'


def test_the_prediction_turns_around_at_the_end_of_the_stroke_like_the_platform():
    assert bounce(0.3, 0.5) == pytest.approx(0.3)
    assert bounce(0.6, 0.5) == pytest.approx(0.4)
    assert bounce(-0.7, 0.5) == pytest.approx(-0.3)
    p = platform('descend', x=0., y=-4.1)
    p.target, p.nominal = (0., -4.5, 1), (0., -4.5)
    p.locked, p.locked_velocity, p.locked_at = (0., -4.1), (0., 0.1), p.now()
    target, velocity = p.predict(3.0)                 # 0.1 m ate a ponta, 0.2 m de volta
    assert target == pytest.approx((0., -4.2)) and velocity == pytest.approx((0., -0.1))
    target, velocity = p.predict(0.5)                 # ainda antes da ponta
    assert target == pytest.approx((0., -4.05)) and velocity == pytest.approx((0., 0.1))


def test_the_final_descent_slows_down_so_the_shield_never_vetoes_it():
    """Run 20260920T065348: a 0.3 m/s o escudo vetou a 0.42 m e, zerando o
    comando inteiro, fez o veiculo largar o prato. A descida pedida tem de caber
    em `altura > frenagem(vz) + raio` ate land_height."""
    from imav_autonomy.safety.braking_model import stopping_distance
    shield = profiles.load('sim_m3_circuit_platform', CONFIG)['safety_shield']
    settings = PLATFORM
    p = platform('descend', x=0., y=-4.5, **{k: settings[k] for k in ('land_height', 'descent_speed')})
    p.target, p.nominal = (0., -4.5, 1), (0., -4.5)
    p.locked, p.locked_velocity, p.locked_at = (0., -4.5), (0., 0.), p.now()
    height = 0.90
    while height > settings['land_height']+1e-3:
        p.height, p.height_at = height, time.monotonic()
        vz = -p.behave()[0][2]
        assert 0 < vz <= settings['descent_speed']
        stop = stopping_distance(vz, shield['latency'], shield['deceleration'], shield['margin'])
        assert height > stop+shield['radius'], (height, vz)
        height -= 0.01
    p.height = settings['land_height']
    assert p.behave()[1] == 'NA_ALTURA_DE_POUSO' and p.stage == 'done'


def test_the_blind_descent_waits_until_the_pitch_of_the_plate_is_known():
    p = platform('centre', x=0., y=-4.5)
    p.target, p.nominal = (0., -4.5, 1), (0., -4.5)
    see(p, 1, height=PLATFORM['commit_height']-.02)
    p.marker_odom, p.marker_velocity = (0., -4.5), (0., 0.1)
    assert p.behave()[1] == 'MEDINDO_PITCH_DO_PRATO' and p.stage == 'centre'
    watch_plate(p, amplitude_deg=15., seconds=2.5)               # arfa, mas sem dois niveis vistos
    assert p.plate_tilting() is True and p.tilt.half_period() is None
    assert p.behave()[1] == 'MEDINDO_PITCH_DO_PRATO'
    p.tilt.samples.clear()
    watch_plate(p, amplitude_deg=15.)
    assert p.behave()[1] == 'POSICAO_TRAVADA' and p.stage == 'descend'


def test_over_a_pitching_plate_the_touchdown_is_handed_over_when_it_passes_level():
    """Run 20260920T072246: 1 cm do centro, prato a -9 graus, capotou no toque."""
    clock = [1000.0]
    p = platform('descend', x=0., y=-4.5)
    p.now = lambda: clock[0]
    p.target, p.nominal = (0., -4.5, 1), (0., -4.5)
    p.locked, p.locked_velocity, p.locked_at = (0., -4.5), (0., 0.), clock[0]
    watch_plate(p, amplitude_deg=15., until=clock[0])            # niveis em 1000, 1004, ...
    handed = None
    while clock[0] < 1006.0 and handed is None:
        p.height, p.height_at = PLATFORM['land_height'], time.monotonic()
        velocity, note = p.behave()
        if p.stage == 'done':
            handed = clock[0]
        else:
            assert note == 'AGUARDANDO_PRATO_NIVELADO' and velocity[2] == 0.0
        clock[0] += 0.05
    assert handed == pytest.approx(1004.0-PLATFORM['touchdown_lead_s'], abs=0.25)


def test_a_plate_that_does_not_pitch_gets_the_touchdown_at_once():
    p = platform('descend', x=0., y=-4.5)
    p.target, p.nominal = (0., -4.5, 1), (0., -4.5)
    p.locked, p.locked_velocity, p.locked_at = (0., -4.5), (0., 0.), p.now()
    watch_plate(p, amplitude_deg=0.)
    p.height = PLATFORM['land_height']
    assert p.behave()[1] == 'NA_ALTURA_DE_POUSO' and p.stage == 'done'


def test_a_tilted_vehicle_does_not_make_a_still_marker_move():
    """Run 20260920T062505: o veiculo inclina para andar, a camera inclina junto
    e o marcador "anda" na imagem. Com a atitude da odometria o ponto em odom
    fica onde esta."""
    p = platform('centre', x=0., y=-4.5)
    p.target, p.nominal = (0., -4.5, 1), (0., -4.5)
    see(p, 1, height=1.34)
    level = p.marker_odom
    roll = math.radians(8.0)                          # rolando para a direita
    p.odom = NS(pose=NS(pose=NS(position=NS(x=0., y=-4.5, z=2.0),
                                orientation=NS(x=math.sin(roll/2), y=0., z=0., w=math.cos(roll/2)))))
    # Rolando para a direita a barriga aponta para a ESQUERDA: o marcador, parado
    # embaixo, aparece a DIREITA na imagem, e um pouco mais perto no eixo optico.
    shift_px = math.tan(roll)*FOCAL
    see(p, 1, centre=(319.5+shift_px, 239.5), height=1.34*math.cos(roll))
    assert p.marker_odom == pytest.approx(level, abs=0.03)


def test_the_platform_velocity_is_the_rulebook_one_never_the_raw_difference():
    p = platform('centre', x=0., y=-4.5)
    p.target, p.nominal = (0., -4.5, 1), (0., -4.5)
    p.raw_velocity = (0.08, -0.25)                    # o que o run 062505 mediu
    assert p.constrained_velocity() == pytest.approx((0., -0.10)), 'so no eixo do curso, a 0.1 m/s'
    p.raw_velocity = (0.20, 0.01)
    assert p.constrained_velocity() == (0., 0.), 'sem sentido claro, nao antecipa'
    q = policy('centre')
    q.raw_velocity = (0.2, 0.2)
    assert q.constrained_velocity() == (0., 0.), 'marcador fixo nao anda'
