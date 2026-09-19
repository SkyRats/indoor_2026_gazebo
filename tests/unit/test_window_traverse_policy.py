"""Pure tests for `WindowTraversePolicy`: no rclpy, no message types, no skip.

`tests/unit/test_window_traverse.py` exercises the same behaviour through the
ROS node (`WindowTraverse`), bound onto a fake namespace, and is skipped
whenever `rclpy` is not installed. This file exercises the policy directly by
constructing real `WindowTraversePolicy` instances, so it always runs —
including on this Windows checkout with no ROS at all.
"""
import json
import math
import time
from types import SimpleNamespace as NS

import yaml

from conftest import ROOT
from imav_autonomy.precision.window_traverse_policy import WindowTraversePolicy

PROFILE = yaml.safe_load(
    (ROOT/'src/imav_bringup/config/profiles/base.yaml').read_text())['window_traverse']


def policy(stage='align', stop='traverse', handover=True, **overrides):
    p = WindowTraversePolicy(dict(PROFILE), stop, handover)
    p.stage = stage
    p.enabled = True
    p.now = lambda: 10.
    for key, value in overrides.items():
        setattr(p, key, value)
    return p


def feed(p, stamp=10., **item):
    payload = {
        'schema_version': 1, 'frame_id': 'odom', 'stamp': stamp,
        'tracking_state': item.get('tracking_state', 'GEOMETRY_LOCKED'),
        'measurement_source': item.get('measurement_source', 'GEOMETRY'),
        'target_id': item.get('target_id', 0),
        'measurement_stamp': item.get('measurement_stamp', stamp),
        'center': item.get('center', [2.0, 0.0, 1.6]),
        'center_camera': item.get('center_camera', [0.0, 0.0, item.get('distance', 1.5)]),
        'normal': item.get('normal', [1.0, 0.0, 0.0]),
        'distance_m': item.get('distance', 1.5),
        'center_uncertainty_m': item.get('center_uncertainty_m', .01),
    }
    p.on_window_track(NS(data=json.dumps(payload)))


def odom_at(x, y=0., z=1.6, yaw=0.):
    return NS(pose=NS(pose=NS(position=NS(x=x, y=y, z=z),
                              orientation=NS(x=0., y=0., z=math.sin(yaw/2),
                                             w=math.cos(yaw/2)))))


# ---- coast (piscada) -------------------------------------------------------

def test_coast_does_not_close_the_dwell_or_release_the_stage():
    """Uma leitura ODOM_COAST pode manter o dwell aceso, mas nunca fecha o
    estagio: so uma medicao visual real (GEOMETRY/FRAME) sela a etapa."""
    p = policy('align', stop='traverse')
    feed(p, distance=PROFILE['align_distance'])
    assert p.tracking_state == 'GEOMETRY_LOCKED'
    p.odom, p.odom_at = odom_at(2.0-PROFILE['align_distance']), time.monotonic()
    p.tracking_state = 'ODOM_COAST'
    p.now = lambda: 10.05
    p.stable_since = time.monotonic()-p.settings['hold_duration']-1
    velocity, note = p.behave(.05)
    assert p.stage == 'align' and not p.completed
    assert note.endswith('_ODOM')


# ---- perda antes e depois do commit ---------------------------------------

def test_a_long_loss_before_commit_stops_instead_of_guessing():
    p = policy('align', stop='traverse')
    feed(p, distance=PROFILE['align_distance'])
    p.passage_at = time.monotonic()-p.settings['coast_timeout']-.5
    p.tracking_state = 'LOST'
    p.track_uncertainty = math.inf
    p.now = lambda: 10.+p.settings['coast_timeout']+.5
    assert p.offset() is None
    velocity, note = p.behave(.05)
    assert note == 'JANELA_PERDIDA' and velocity == (0., 0., 0., 0.)


def test_a_loss_after_commit_keeps_going_by_odometry():
    p = policy('traverse', stop='traverse',
               segment_start=(0., 0., 1.6), segment_direction=(1., 0., 0.),
               segment_length=2.0, committed=True,
               odom=odom_at(.5))
    velocity, note = p.behave(.05)
    assert note == 'CEGO_ODOM' and velocity[0] > 0


# ---- target_id nao troca ----------------------------------------------------

def test_target_id_never_switches_once_locked():
    p = policy('align', stop='traverse')
    feed(p, distance=1.5)
    target = p.passage
    assert p.target_id == 0
    p.now = lambda: 10.1
    feed(p, stamp=10.1, distance=1.4, target_id=1, center=[4., -.35, 1.6])
    assert p.passage is target and p.target_id == 0
    assert p.rejected['troca_de_target_id'] == 1


def test_the_crossing_recentres_before_advancing_when_the_lateral_error_is_out():
    """Run 20260913T050058: 80 s parado a 0.67 m do vao. O escudo recusa a
    proposta inteira quando a borda do painel entra no corredor, e a correcao
    lateral que abriria o corredor ia junto. Primeiro de lado, depois em frente."""
    import time
    from types import SimpleNamespace as NS
    from imav_autonomy.precision.window_traverse_policy import WindowTraversePolicy
    import yaml
    from conftest import ROOT
    cfg = yaml.safe_load((ROOT/'src/imav_bringup/config/profiles/base.yaml').read_text())['window_traverse']
    p = WindowTraversePolicy(dict(cfg), 'traverse', True)
    p.stage = 'traverse'
    p.enabled = True
    p.segment_start = (0., 0., 1.6)
    p.segment_direction = (1., 0., 0.)
    p.segment_length = 2.0
    p.odom = NS(pose=NS(pose=NS(position=NS(x=.1, y=0., z=1.6))))
    p.odom_at = time.monotonic()
    off = cfg['lateral_tolerance']+.1
    p.passage = {'center_camera': [-off, 0., .6], 'distance_m': .6, 'center': [2.48, -.35, 1.6]}
    p.passage_at = time.monotonic()
    p.tracking_state, p.measurement_source = 'FRAME_TRACKED', 'FRAME'
    p.measurement_stamp = p.now()
    velocity, note = p.behave(.05)
    assert note == 'RECENTRANDO' and velocity[0] == 0.0 and velocity[1] > 0
    # "Centrado" e o erro que a politica calcula ser zero: ela soma
    # `lateral_bias_m` a medida da camera, entao a medida centrada e o vies.
    p.passage['center_camera'][0] = cfg['lateral_bias_m']
    velocity, note = p.behave(.05)
    assert note == 'ATRAVESSANDO' and velocity[0] == cfg['crossing_speed']


def test_far_from_the_target_it_cruises_and_only_near_it_creeps():
    """Pedido do operador: a aproximacao de 2.5 m levava ~30 s a 0.20 m/s.
    Longe nao ha folga em jogo; perto o escudo e a folga mandam."""
    import time
    import pytest
    from types import SimpleNamespace as NS
    from imav_autonomy.precision.window_traverse_policy import WindowTraversePolicy
    import yaml
    from conftest import ROOT
    cfg = yaml.safe_load((ROOT/'src/imav_bringup/config/profiles/base.yaml').read_text())['window_traverse']
    assert cfg['cruise_speed'] > cfg['approach_speed']
    p = WindowTraversePolicy(dict(cfg), 'traverse', True)
    p.stage, p.enabled = 'align', True
    p.odom = NS(pose=NS(pose=NS(position=NS(x=0., y=0., z=1.6))))
    p.odom_at = time.monotonic()
    p.tracking_state, p.measurement_source = 'FRAME_TRACKED', 'FRAME'
    p.passage_at, p.measurement_stamp = time.monotonic(), p.now()
    far = cfg['align_distance']+cfg['slow_distance']+1.0
    # Medida lateral igual ao vies: erro lateral zero (ver o teste acima).
    p.passage = {'center_camera': [cfg['lateral_bias_m'], 0., far], 'distance_m': far,
                 'center': [2.48, -.35, 1.6]}
    velocity, note = p.behave(.05)
    assert note == 'ALINHANDO' and velocity[0] == pytest.approx(cfg['cruise_speed'])
    near = cfg['align_distance']+cfg['slow_distance']-.1
    p.passage['center_camera'][2] = near
    velocity, note = p.behave(.05)
    assert 0 < velocity[0] <= cfg['approach_speed']


def test_rearmed_without_a_detection_it_retreats_up_to_the_limit_to_see_the_panel():
    """Arena cotada (ADR 0022): os tubos entregam a ~0.65 m do painel da janela
    2 e dali a camera so ve a moldura (run 20260914T234621, 60 s pairando).
    Rearmada, na cota da travessia anterior e sem deteccao, recua por odom
    ate search_retreat_m; depois volta a pairar."""
    import time
    from types import SimpleNamespace as NS
    from imav_autonomy.precision.window_traverse_policy import WindowTraversePolicy
    import yaml
    from conftest import ROOT
    cfg = yaml.safe_load((ROOT/'src/imav_bringup/config/profiles/base.yaml').read_text())['window_traverse']
    p = WindowTraversePolicy(dict(cfg), 'traverse', True)
    p.stage, p.enabled, p.rearmed, p.crossing_altitude = 'hover', True, True, 1.6
    p.odom = NS(pose=NS(pose=NS(position=NS(x=7.6, y=-.35, z=1.6))))
    p.odom_at = time.monotonic()
    velocity, note = p.behave(.05)
    assert note == 'RECUANDO_PARA_VER' and velocity[0] < 0 and velocity[1] == 0 and velocity[2] == 0
    p.odom = NS(pose=NS(pose=NS(position=NS(x=7.6-cfg['search_retreat_m']-.01, y=-.35, z=1.6))))
    assert p.behave(.05) == (None, 'PAIRANDO')
    q = WindowTraversePolicy(dict(cfg, search_retreat_m=0.0), 'traverse', True)
    q.stage, q.enabled, q.rearmed, q.crossing_altitude = 'hover', True, True, 1.6
    q.odom = NS(pose=NS(pose=NS(position=NS(x=7.6, y=-.35, z=1.6))))
    q.odom_at = time.monotonic()
    assert q.behave(.05) == (None, 'PAIRANDO'), 'zero desliga o recuo'


def test_the_blind_segment_holds_the_lateral_line_by_odometry():
    """Run 20260913T053754: 70 s parado no plano da janela, erro lateral de 7
    a 24 cm, e o trecho cego nao corrigia de lado."""
    import time
    import pytest
    from types import SimpleNamespace as NS
    from imav_autonomy.precision.window_traverse_policy import WindowTraversePolicy
    import yaml
    from conftest import ROOT
    cfg = yaml.safe_load((ROOT/'src/imav_bringup/config/profiles/base.yaml').read_text())['window_traverse']
    p = WindowTraversePolicy(dict(cfg), 'traverse', True)
    p.stage, p.enabled = 'traverse', True
    p.segment_start = (0., 0., 1.6)
    p.segment_direction = (1., 0., 0.)
    p.segment_length = 2.0
    p.odom = NS(pose=NS(pose=NS(position=NS(x=.5, y=.15, z=1.6))))   # 15 cm a esquerda da linha
    velocity, note = p.behave(.05)
    assert note == 'CEGO_ODOM' and velocity[0] == cfg['crossing_speed']
    assert velocity[1] < 0, 'volta para a direita, para a linha'
    assert abs(velocity[1]) <= cfg['max_lateral_speed']
    p.odom.pose.pose.position.y = 0.
    velocity, note = p.behave(.05)
    assert velocity[1] == pytest.approx(0.)


def test_fresh_geometry_refines_the_locked_target_instead_of_replacing_it():
    import json
    import pytest
    from types import SimpleNamespace as NS
    from imav_autonomy.precision.window_traverse_policy import WindowTraversePolicy
    import yaml
    from conftest import ROOT
    cfg = yaml.safe_load((ROOT/'src/imav_bringup/config/profiles/base.yaml').read_text())['window_traverse']
    p = WindowTraversePolicy(dict(cfg), 'traverse', True)
    p.now = lambda: 10.
    def track(stamp, center, state='GEOMETRY_LOCKED', source='GEOMETRY'):
        return NS(data=json.dumps({'schema_version': 1, 'frame_id': 'odom', 'stamp': stamp,
                                   'tracking_state': state, 'measurement_source': source,
                                   'target_id': 0, 'measurement_stamp': stamp, 'center': center,
                                   'center_camera': [0., 0., 1.5], 'normal': [1., 0., 0.],
                                   'distance_m': 1.5, 'center_uncertainty_m': .01}))
    p.on_window_track(track(9.9, [2.48, -.35, 1.6]))
    assert p.target == [2.48, -.35, 1.6]
    p.on_window_track(track(9.95, [2.58, -.35, 1.6]))
    assert p.target[0] == pytest.approx(2.48+.3*.10), 'uma medida move 30%, nao 100%'
    p.on_window_track(track(9.98, [2.58, -.35, 1.6], state='FRAME_TRACKED', source='FRAME'))
    assert p.target[0] == pytest.approx(2.48+.3*.10), 'FRAME nao refina: so geometria'


def test_committed_and_closer_than_standoff_the_camera_no_longer_steers():
    """Run 20260913T060824: a 0.23 m do plano a camera 'reachou' a moldura com
    34 graus de rumo e o comportamento empurrou o veiculo contra a borda. Dali
    em diante a referencia e a posicao em odom."""
    import time
    from types import SimpleNamespace as NS
    from imav_autonomy.precision.window_traverse_policy import WindowTraversePolicy
    import yaml
    from conftest import ROOT
    cfg = yaml.safe_load((ROOT/'src/imav_bringup/config/profiles/base.yaml').read_text())['window_traverse']
    p = WindowTraversePolicy(dict(cfg), 'traverse', True)
    p.stage, p.enabled, p.committed = 'traverse', True, True
    p.segment_start, p.segment_direction, p.segment_length = (0., 0., 1.6), (1., 0., 0.), 2.0
    p.target = [2.48, -.35, 1.6]
    p.odom = NS(pose=NS(pose=NS(position=NS(x=.5, y=-.35, z=1.6),
                                orientation=NS(x=0., y=0., z=0., w=1.))))
    p.odom_at = time.monotonic()
    p.tracking_state, p.measurement_source = 'FRAME_TRACKED', 'FRAME'
    p.passage_at, p.measurement_stamp = time.monotonic(), p.now()
    p.passage = {'center_camera': [-.15, 0., .23], 'distance_m': .23, 'center': [2.48, -.35, 1.6]}
    velocity, note = p.behave(.05)
    assert note == 'ATRAVESSANDO', 'a moldura a 0.23 m nao e medida de janela: vale a posicao'
    assert velocity[0] == cfg['crossing_speed'] and abs(velocity[1]) < .01, 'na linha: sem empurrao lateral'
    p.committed = False
    velocity, note = p.behave(.05)
    assert velocity[1] > 0, 'antes do commit a camera continua valendo'


def test_a_rearmed_search_first_returns_to_the_altitude_of_the_first_crossing():
    """Run 20260913T192629: entregue a 1.0 m e a 0.95 m do painel 2, a camera
    via a abertura cortada em cima e 160 s de PAIRANDO nao acharam painel.
    A janela seguinte e igual a anterior: a busca parte da cota dela."""
    p = policy(stage='hover', stop='traverse')
    p.crossings, p.crossing_altitude = 1, 1.6
    p.rearm()
    p.odom = odom_at(8.5, z=1.0)
    velocity, note = p.behave(0.)
    assert note == 'SUBINDO_PARA_BUSCA' and 0 < velocity[2] <= PROFILE['max_vertical_speed']
    assert velocity[0] == 0.0 and velocity[1] == 0.0
    p.odom = odom_at(8.5, z=1.58)
    velocity, note = p.behave(0.)
    # Na cota e sem deteccao: recua ate search_retreat_m (ADR 0022), depois paira.
    assert note == 'RECUANDO_PARA_VER' and velocity[0] < 0
    p.odom = odom_at(8.5-PROFILE['search_retreat_m']-.01, z=1.58)
    velocity, note = p.behave(0.)
    assert note == 'PAIRANDO' and velocity is None
    q = policy(stage='hover', stop='traverse')          # primeira janela: nada a subir
    q.odom = odom_at(0., z=1.0)
    assert q.behave(0.)[1] == 'PAIRANDO'
