"""Testes puros de `TubePassPolicy`: sem rclpy, sem tipos de mensagem.

O quadro de tubos do V4 (Fig. 13b) passa-se por cima da travessa, a esquerda,
ao lado do poste de tras: o LiDAR mede o quadro, o rangefinder a altura, a
cota da travessa vem do rulebook. Ver ADR 0019, revisao 4.
"""
import json
import math
import time
from types import SimpleNamespace as NS

import pytest
import yaml

from conftest import ROOT
from imav_autonomy.precision.tube_pass_policy import TubePassPolicy, STAGES, clusters, find_frame, find_inside

BASE = yaml.safe_load((ROOT/'src/imav_bringup/config/profiles/base.yaml').read_text())
PROFILE = dict(BASE['tube_pass'], corridor_radius=.17)
ENVELOPE = BASE['vehicle']
#: Fig. 13b: postes frontais em y=+-0.5 (raio 0.05), poste de tras 1.0 m atras no centro,
#: travessa a 0.461, diagonal do poste baixo (0.922) ao alto do outro.
POST_INNER, BACK_POST_EDGE, DEPTH, RADIUS = 0.45, 0.05, 1.0, 0.05
CROSSBAR_Z, DIAG_LOW_Z = 0.461, 0.922


def odom_at(x, y=0., z=.76, yaw=0.):
    return NS(pose=NS(pose=NS(position=NS(x=x, y=y, z=z),
                              orientation=NS(x=0., y=0., z=math.sin(yaw/2), w=math.cos(yaw/2)))),
              header=NS(stamp=NS(sec=0, nanosec=0)))


def scan_of(points, rays=720):
    """LaserScan sintetico: cada ponto (x, y) do corpo vira 3 raios vizinhos."""
    ranges = [math.inf]*rays
    inc = 2*math.pi/rays
    for x, y in points:
        angle = math.atan2(y, x)
        index = int(round((angle+math.pi)/inc)) % rays
        for k in (-1, 0, 1):
            ranges[(index+k) % rays] = min(ranges[(index+k) % rays], math.hypot(x, y))
    return NS(ranges=ranges, angle_min=-math.pi, angle_increment=inc,
              range_min=.1, range_max=12., header=NS(frame_id='lidar_link'))


def frame_points(x=1.5, centre=0., back=True):
    posts = [(x, centre+.5), (x, centre-.5)]
    if back:
        posts.append((x+1., centre))
    return posts


def policy(stage='approach', stop='done', x=1.5, centre=0., height=None, **overrides):
    p = TubePassPolicy(dict(PROFILE), stop, handover=True)
    p.stage = stage
    p.enabled = True
    p.odom = odom_at(5.5)
    p.mark_origin()
    p.height, p.height_at = PROFILE['pass_height'] if height is None else height, time.monotonic()
    p.scan, p.scan_at, p.scan_stamp = scan_of(frame_points(x, centre)), time.monotonic(), p.now()
    for key, value in overrides.items():
        setattr(p, key, value)
    return p


def settled(p):
    p.stable_since = time.monotonic()-p.settings['clear_dwell']-.1
    return p


def test_clusters_turn_neighbouring_echoes_into_one_post_each():
    points = [(1.5, .48), (1.5, .5), (1.5, .52), (1.5, -.5), (1.5, -.52), (2.5, 0.)]
    found = clusters(points)
    assert len(found) == 3
    assert found[0] == pytest.approx((1.5, .5), abs=.02)


def test_the_frame_is_two_posts_one_metre_apart_and_the_back_post_confirms_it():
    x, centre, back = find_frame(frame_points(1.5, .1), 1.0, 1.0, .15)
    assert x == pytest.approx(1.5) and centre == pytest.approx(.1) and back
    assert find_frame(frame_points(1.5, 0., back=False), 1.0, 1.0, .15)[2] is False
    assert find_frame([(1.5, .75), (1.5, -.75)], 1.0, 1.0, .15) is None, 'postes de janela a 1.5 m nao sao o quadro'
    assert find_frame([(1.5, .5)], 1.0, 1.0, .15) is None, 'um poste sozinho nao e quadro'


def test_the_passage_height_clears_the_crossbar_and_the_diagonal_on_its_worst_side():
    half = ENVELOPE['envelope_height']/2
    body_bottom = PROFILE['pass_height']-half
    body_top = PROFILE['pass_height']+half
    assert body_bottom-(CROSSBAR_Z+RADIUS) > .15
    # pior lado: a diagonal sobe para a direita; a esquerda (y=+exit) ela esta em 0.922 + (0.5 - exit)
    diag_at_exit = DIAG_LOW_Z+(.5-PROFILE['exit_offset'])
    assert diag_at_exit-RADIUS-body_top > .12


def test_the_diagonal_keeps_clear_of_each_post_where_the_post_is():
    half = ENVELOPE['envelope_width']/2
    assert POST_INNER-PROFILE['entry_offset']-half > .15, 'poste frontal, no plano frontal'
    assert PROFILE['exit_offset']-BACK_POST_EDGE-half > .09, 'poste de tras, no plano de tras'
    assert PROFILE['lateral_tolerance'] <= PROFILE['exit_offset']-BACK_POST_EDGE-half


def test_approach_aligns_on_the_entry_offset_left_of_the_frame_centre_at_the_passage_height():
    p = policy(x=1.5, centre=0.)
    velocity, note = p.approach(math.inf)
    assert p.side == 1 and note == 'APROXIMANDO'
    assert velocity[0] > 0 and velocity[1] > 0, 'para a frente e para a esquerda'
    q = policy(x=PROFILE['standoff'], centre=-PROFILE['entry_offset'])   # entrada bem a frente
    settled(q)
    velocity, note = q.approach(math.inf)
    assert note == 'ALINHADO_NA_ENTRADA' and q.stage == 'pass' and q.course is not None
    r = policy(x=PROFILE['standoff'], centre=-PROFILE['entry_offset'], height=1.0)
    settled(r)
    velocity, note = r.approach(math.inf)
    assert r.stage == 'approach' and velocity[2] < 0, 'acima da altura de passagem: desce antes de alinhar'


def test_approach_without_a_rangefinder_or_a_frame_does_not_advance_blindly():
    p = policy()
    p.height_at = -math.inf
    assert p.approach(math.inf)[1] == 'SEM_RANGEFINDER'
    q = policy()
    q.scan = scan_of([])
    velocity, note = q.approach(.5)
    assert note == 'PARADO_SEM_QUADRO' and velocity[0] == 0.0
    velocity, note = q.approach(3.0)
    assert note == 'PROCURANDO' and velocity[0] > 0


def test_pass_drifts_from_the_entry_to_the_exit_offset_around_the_front_plane_and_hands_over():
    p = policy('pass', x=PROFILE['standoff'], centre=-PROFILE['entry_offset'])   # postes a frente, ja na entrada
    p.side, p.course = 1, ((5.5, 0.), (1., 0.))
    velocity, note = p.pass_(3.0)
    assert note == 'ATRAVESSANDO_POSTES' and velocity[0] == PROFILE['crossing_speed']
    assert abs(velocity[1]) < 5e-3, 'a 0.6 m do plano a deriva ainda nao comecou'
    p.odom = odom_at(5.5+PROFILE['standoff'])                                  # no plano frontal
    p.scan = scan_of([(0.0, .5-PROFILE['entry_offset']), (0.0, -.5-PROFILE['entry_offset']), (1.0, -PROFILE['entry_offset'])])
    velocity, note = p.pass_(3.0)
    assert note == 'ATRAVESSANDO_POSTE_DE_TRAS' and velocity[1] > 0, 'meio caminho da deriva, pelo poste de tras'
    p.odom = odom_at(5.5+PROFILE['standoff']+.5)
    p.scan = scan_of([])
    velocity, note = p.pass_(3.0)
    assert note == 'ATRAVESSANDO_ODOM' and velocity[1] > 0
    p.odom.pose.pose.position.y = PROFILE['exit_offset']-PROFILE['entry_offset']
    velocity, note = p.pass_(3.0)
    assert abs(velocity[1]) < 1e-6, 'na lateral de saida a deriva para'
    p.odom = odom_at(5.5+PROFILE['pass_distance']+.01, y=.28)
    velocity, note = p.pass_(3.0)
    assert note == 'ATRAVESSOU' and p.stage == 'done'
    assert p.behave() == (None, 'ENTREGUE')


def test_pass_stops_for_something_in_the_path_and_gives_up_after_the_dwell():
    p = policy('pass')
    p.side, p.course = 1, ((5.5, 0.), (1., 0.))
    velocity, note = p.pass_(PROFILE['blocked_ahead']-.05)
    assert note == 'PARADO_NO_QUADRO' and velocity == (0., 0., 0., 0.)
    p.blocked_since = time.monotonic()-PROFILE['clear_dwell']-.1
    p.pass_(PROFILE['blocked_ahead']-.05)
    assert p.abort == 'CAMINHO_FECHOU'


def test_the_baton_is_the_blue_bars_finishing_without_abort():
    p = policy('waiting')
    p.on_bar_under(NS(data=json.dumps({'stage': 'done', 'abort': None,
                                       'completed_stages': ['approach', 'descend', 'under', 'climb']})))
    assert p.baton()
    assert STAGES == ('waiting', 'approach', 'pass', 'done')


def test_the_rangefinder_reading_the_crossbar_under_the_nose_freezes_the_altitude():
    """Run 20260913T203850: 0.26 m sobre a travessa a 0.78 m de altura."""
    p = policy('pass', height=PROFILE['pass_height']-.5)
    p.side, p.course = 1, ((5.5, 0.), (1., 0.))
    velocity, note = p.pass_(3.0)
    assert note.startswith('ATRAVESSANDO') and velocity[2] == 0.0
    q = policy('pass', height=PROFILE['pass_height']-.1)
    q.side, q.course = 1, ((5.5, 0.), (1., 0.))
    assert q.pass_(3.0)[0][2] > 0, 'um pouco baixo demais ainda e o chao: sobe'


def test_the_frame_is_recognised_with_the_vehicle_yawed_towards_it():
    """Run 20260913T205051: com uns 10 graus de guinada os postes diferem 0.17 m
    em x e o par era recusado; o veiculo entrou no quadro as cegas."""
    yaw = math.radians(15)
    def turned(x, y):
        return (x*math.cos(yaw)+y*math.sin(yaw), -x*math.sin(yaw)+y*math.cos(yaw))
    points = [turned(x, y) for x, y in frame_points(1.2, 0.)]
    x, centre, back = find_frame(points, 1.0, 1.0, .15)
    assert abs(x-1.2) < .1 and back
    assert find_frame([turned(1.2, .5), turned(2.2, -.5)], 1.0, 1.0, .15) is None, 'dois postes em diagonal nao sao o plano frontal'


def test_inside_the_frame_the_posts_beside_and_the_back_post_ahead_start_the_pass_with_the_progress_already_counted():
    """Run 20260913T205051: passou o plano frontal sem o reconhecer e ficou
    parado diante do poste central."""
    points = [(-.2, .5), (-.2, -.5), (.8, 0.)]            # postes frontais 0.2 m atras, central 0.8 a frente
    assert find_inside(points, 1.0, 1.0, .15) == pytest.approx((-.2, 0.))
    assert find_inside([(-.2, .5), (.8, 0.)], 1.0, 1.0, .15) is None, 'um poste ao lado nao basta'
    assert find_inside([(-.2, .5), (-.2, -.5)], 1.0, 1.0, .15) is None, 'sem o poste central nao e o quadro'
    p = policy()
    p.scan = scan_of(points)
    velocity, note = p.approach(.8)
    assert note == 'JA_DENTRO' and p.stage == 'pass' and p.course is not None
    assert p.progress_bias == pytest.approx(PROFILE['standoff']+.2, abs=.02)
    velocity, note = p.pass_(.8)
    assert note.startswith('ATRAVESSANDO') and velocity[1] > 0, 'ja passou o plano: a deriva esta em curso'
