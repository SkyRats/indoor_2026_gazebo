import collections
import json
import math
import time
from types import SimpleNamespace as NS, MethodType

import pytest
import yaml

from conftest import ROOT

pytest.importorskip('rclpy')
from imav_autonomy.precision.window_traverse import WindowTraverse


def node(stage='align'):
    cfg = yaml.safe_load((ROOT/'src/imav_bringup/config/profiles/base.yaml').read_text())['window_traverse']
    # Os testes descrevem o vao ja no frame do corpo; a correcao da camera
    # (lateral_bias_m) tem teste proprio e aqui ficaria somada a todo erro.
    cfg = dict(cfg, lateral_bias_m=0.0)
    fake = NS(settings=cfg, stop_stage=stage, stage='align', enabled=False,
              passage=None, passage_at=-math.inf, passage_stamp=-math.inf,
              measurement_stamp=-math.inf, tracking_state='SEARCH_PANEL',
              measurement_source='NONE', target_id=None,
              track_uncertainty=math.inf, committed=False,
              plane_center=None, plane_normal=None,
              target=None, stable_since=None, segment_start=None,
              segment_direction=None, segment_length=None, completed=[],
              travelled=0., blind_from=None, now=lambda: 10.,
              rejected=collections.Counter(), candidates=0, crossings=0, rearmed=False,
              ap=None, ap_at=-math.inf, odom=None, odom_at=-math.inf,
              healthy=lambda: True, vertical_blocked=False)
    for name in ('on_window_track', 'on_passages', 'fresh', 'bearing', 'offset',
                 'behave', 'advance', 'blind_lateral', 'biased',
                 'flight_ready', 'enable', 'position', 'start_segment'):
        setattr(fake, name, MethodType(getattr(WindowTraverse, name), fake))
    return fake


def passage(distance=1.5, **changes):
    return dict({'class': 'blue', 'geometric_fit': True, 'state': 'DEPTH_VERIFIED',
                 'center_camera': [0., 0., distance], 'center': [2.48, -.35, 1.6],
                 'distance_m': distance}, **changes)


def feed(fake, items, stamp=10.):
    if not items:
        payload = {'schema_version': 1, 'frame_id': 'odom', 'stamp': stamp,
                   'tracking_state': 'SEARCH_PANEL', 'measurement_source': 'NONE',
                   'target_id': None, 'measurement_stamp': None, 'candidates': 0}
    else:
        selected = max(items, key=lambda p: (float(p.get('border_colour_ratio', 0))
                                             * float(p.get('depth_support_ratio', 0)),
                                             -p.get('distance_m', math.inf)))
        verified = selected.get('state') == 'DEPTH_VERIFIED'
        payload = {
            'schema_version': 1, 'frame_id': 'odom', 'stamp': stamp,
            'tracking_state': 'GEOMETRY_LOCKED' if verified else 'ACQUIRING',
            'measurement_source': 'GEOMETRY' if verified else 'NONE',
            'target_id': selected.get('id', 0) if verified else None,
            'measurement_stamp': stamp if verified else None,
            'candidates': len(items),
            'class': selected.get('class'),
            'geometric_fit': selected.get('geometric_fit'),
            'center': selected.get('center'),
            'center_camera': selected.get('center_camera'),
            'normal': selected.get('normal', [1., 0., 0.]),
            'distance_m': selected.get('distance_m'),
            'center_uncertainty_m': .01,
        }
    fake.on_window_track(NS(data=json.dumps(payload)))


def test_cannot_enable_on_ground_even_when_supervisor_is_nominal():
    fake = node()
    result = fake.enable(NS(data=True), NS())
    assert not result.success and not fake.enabled


def test_far_identical_window_and_stale_or_unverified_depth_are_rejected():
    fake = node()
    feed(fake, [passage(15.)])
    feed(fake, [passage()], stamp=8.)
    feed(fake, [passage(state='PNP_ONLY')])
    assert fake.passage is None


def test_target_lock_prevents_switch_to_another_window():
    fake = node()
    fake.enabled = True
    feed(fake, [passage()])
    target = fake.passage
    fake.now = lambda: 10.1
    feed(fake, [passage(center=[4., -.35, 1.6], id=1)], stamp=10.1)
    assert fake.passage is target


def test_receiving_old_detection_again_does_not_renew_freshness():
    fake = node()
    feed(fake, [passage()])
    fake.now = lambda: 11.
    feed(fake, [passage()])
    assert not fake.fresh()


def test_align_goes_to_one_point_five_and_never_advances_when_height_is_wrong():
    fake = node()
    feed(fake, [passage(2.)])
    assert fake.behave(.05)[0][0] > 0
    fake.passage['center_camera'][1] = .2
    assert fake.behave(.05)[0][0] == 0
    assert fake.behave(.05)[1] == 'ALTURA_FORA'


def test_alignment_requires_dwell_and_does_not_approach_in_align_profile():
    fake = node()
    feed(fake, [passage(distance=fake.settings['align_distance'])])
    fake.behave(.05)
    assert not fake.completed
    fake.stable_since = time.monotonic()-4
    fake.behave(.05)
    assert fake.completed == ['align'] and fake.stage == 'align'


def test_blind_progress_is_odometry_not_time_or_requested_velocity():
    fake = node('traverse')
    fake.stage = 'traverse'
    fake.segment_start = (0., 0., 1.6)
    fake.segment_direction = (1., 0., 0.)
    fake.segment_length = 1.2
    fake.odom = NS(pose=NS(pose=NS(position=NS(x=0., y=0., z=1.6))))
    fake.behave(100.)
    assert fake.travelled == 0 and fake.stage == 'traverse'
    fake.odom.pose.pose.position.x = 1.21
    fake.behave(.05)
    assert fake.stage == 'done' and fake.completed == ['traverse']


def test_height_veto_also_applies_while_crossing():
    """O runbook promete que erro vertical fora de tolerancia impede avanco
    frontal. Ate aqui isso valia so para align e approach, e a travessia —
    justamente o trecho sem margem — seguia em frente."""
    fake = node('traverse')
    fake.stage = 'traverse'
    fake.segment_start = (0., 0., 1.6)
    fake.segment_direction = (1., 0., 0.)
    fake.segment_length = 2.0
    fake.odom = NS(pose=NS(pose=NS(position=NS(x=.1, y=0., z=1.6))))
    high = fake.settings['vertical_tolerance']+.05
    feed(fake, [passage(distance=.5, center_camera=[0., high, .5])])
    velocity, note = fake.behave(.05)
    assert note == 'ALTURA_FORA' and velocity[0] == 0.0
    feed(fake, [passage(distance=.5, center_camera=[0., 0., .5])], stamp=10.001)
    velocity, note = fake.behave(.05)
    assert note == 'ATRAVESSANDO' and velocity[0] > 0


def test_blind_crossing_commits_instead_of_stopping_inside_the_opening():
    """Sem janela nao ha medida de altura, e parar dentro do vao e pior que
    seguir pela odometria ate completar o segmento."""
    fake = node('traverse')
    fake.stage = 'traverse'
    fake.segment_start = (0., 0., 1.6)
    fake.segment_direction = (1., 0., 0.)
    fake.segment_length = 2.0
    fake.odom = NS(pose=NS(pose=NS(position=NS(x=.5, y=0., z=1.6))))
    velocity, note = fake.behave(.05)
    assert note == 'CEGO_ODOM' and velocity[0] > 0


def test_a_single_attempt_walks_align_then_approach_then_traverse():
    """A tentativa unica nao pula etapa: a maquina de estados exige as tres,
    e e isso que --attempt-all dispensa de comprovar com relatorio, nao de
    executar."""
    fake = node('traverse')
    fake.odom = NS(pose=NS(pose=NS(position=NS(x=.3, y=-.35, z=1.6))))
    feed(fake, [passage(distance=fake.settings['align_distance'])])
    fake.behave(.05)
    fake.stable_since = time.monotonic()-fake.settings['hold_duration']-1
    fake.behave(.05)
    assert fake.completed == ['align'] and fake.stage == 'approach'
    feed(fake, [passage(distance=fake.settings['standoff'])], stamp=10.001)
    fake.behave(.05)
    fake.stable_since = time.monotonic()-fake.settings['hold_duration']-1
    fake.behave(.05)
    assert fake.completed == ['align', 'approach'] and fake.stage == 'traverse'
    assert fake.segment_start is not None and fake.segment_length > 0


def test_every_discard_is_counted_by_reason():
    """O consumidor explica por que recusou estados do tracker."""
    fake = node()
    feed(fake, [passage(state='POSE_ONLY')])
    assert fake.rejected['aquisicao_sem_geometria'] == 1
    assert fake.passage is None

    fake.now = lambda: 10.1
    feed(fake, [passage(distance_m=99.)], stamp=10.1)
    assert fake.rejected['fora_de_alcance'] == 1
    assert fake.passage is None


def test_an_empty_publication_is_counted_apart_from_a_rejected_one():
    """Uma publicacao sem lock nao e confundida com uma nova medicao."""
    fake = node()
    feed(fake, [])
    assert fake.rejected['aquisicao_sem_geometria'] == 1


def odom_at(x, y, z=1.6, yaw=0., vy=0., vz=0., vx=0.):
    return NS(pose=NS(pose=NS(position=NS(x=x, y=y, z=z),
                              orientation=NS(x=0., y=0., z=math.sin(yaw/2),
                                             w=math.cos(yaw/2)))),
              twist=NS(twist=NS(linear=NS(x=vx, y=vy, z=vz))))


def test_a_short_blink_keeps_the_vehicle_moving_on_the_locked_target():
    """94 perdas em 240 s, bloco visivel mediano de 0.35 s: parar a cada
    piscada fez o dwell de 3 s nunca acumular. A janela e um marco estatico."""
    fake = node()
    fake.enabled = True
    fake.odom, fake.odom_at = odom_at(1.0, -.35), time.monotonic()
    feed(fake, [passage(distance=1.48)])
    assert fake.target is not None
    fake.passage_at = time.monotonic()-.6          # piscou ha 0.6 s, alem do detection_timeout
    lateral, vertical, forward, source = fake.offset()
    assert source == 'ODOM'
    assert forward == pytest.approx(1.48, abs=.02)
    assert abs(lateral) < .01


def test_a_long_silence_keeps_the_locked_target_by_odometry_and_never_closes_a_stage():
    """A referencia e a posicao do vao em odom, sem prazo: silencio longo nao
    e motivo para parar (run 20260913T053754: sem referencia, 24 cm de deriva
    no plano). Sem alvo nenhum, ai sim: parar, nao adivinhar."""
    fake = node()
    fake.enabled = True
    fake.odom, fake.odom_at = odom_at(1.0, -.35), time.monotonic()
    feed(fake, [passage(distance=1.48)])
    fake.passage_at = time.monotonic()-fake.settings['coast_timeout']-.5
    fake.tracking_state = 'LOST'
    fake.track_uncertainty = float('inf')
    fake.now = lambda: 10. + fake.settings['coast_timeout'] + .5
    lateral, vertical, forward, source = fake.offset()
    assert source == 'ODOM' and forward == pytest.approx(1.48, abs=.02)
    fake.stable_since = time.monotonic()-fake.settings['hold_duration']-1
    velocity, note = fake.behave(.05)
    assert note.endswith('_ODOM') and not fake.completed, 'so a camera fecha um estagio'
    fake.target = None
    assert fake.offset() is None
    velocity, note = fake.behave(.05)
    assert note == 'JANELA_PERDIDA' and velocity == (0., 0., 0., 0.)


def test_a_stage_never_closes_on_extrapolation_alone():
    """Extrapolar mantem o veiculo andando; nao prova que ele chegou."""
    fake = node()
    fake.enabled = True
    fake.odom, fake.odom_at = odom_at(2.48-1.5-.0703, -.35), time.monotonic()
    feed(fake, [passage(distance=1.5)])
    fake.passage_at = time.monotonic()-.6
    fake.stable_since = time.monotonic()-fake.settings['hold_duration']-1
    velocity, note = fake.behave(.05)
    assert note.endswith('_ODOM') and not fake.completed


def test_forward_gate_opens_within_the_lateral_budget_not_the_old_angle():
    """0.02 rad valia 30 mm a 1.5 m — mais apertado que o ruido medido de
    3.12 graus, entao o avanco quase nunca era liberado."""
    cfg = node().settings
    assert cfg['lateral_tolerance'] == pytest.approx(.05)
    budget = (.60-.333)/2-.05
    assert cfg['lateral_tolerance'] < budget, 'tolerancia maior que a folga'
    old_angle_at_1m5 = 1.5*math.tan(.02)
    assert cfg['lateral_tolerance'] > old_angle_at_1m5


def test_the_best_classified_window_wins_over_the_nearest_one():
    """Escolher pelo mais proximo entregava o alvo a qualquer falso positivo
    que aparecesse na frente — e o alvo trava depois da primeira aquisicao."""
    fake = node()
    perto_ruim = passage(distance=1.2, border_colour_ratio=.20, depth_support_ratio=.65)
    longe_bom = passage(distance=2.0, border_colour_ratio=.55, depth_support_ratio=.95,
                        center=[2.48, -.35, 1.6])
    feed(fake, [perto_ruim, longe_bom])
    assert fake.passage['distance_m'] == pytest.approx(2.0)
    assert fake.candidates == 2


def test_distance_still_decides_between_equally_classified_windows():
    fake = node()
    a = passage(distance=2.5, border_colour_ratio=.5, depth_support_ratio=.9)
    b = passage(distance=1.4, border_colour_ratio=.5, depth_support_ratio=.9)
    feed(fake, [a, b])
    assert fake.passage['distance_m'] == pytest.approx(1.4)


def test_a_passage_without_quality_fields_scores_zero_instead_of_crashing():
    from imav_autonomy.precision.window_traverse import confidence
    assert confidence({}) == 0.0


def test_the_behaviour_closes_its_own_vertical_error_instead_of_stalling():
    """Medido em pilha limpa: decolagem pedida 1.60 m, pairado a 1.817 m,
    janela em 1.600 m. O comportamento recusava avancar por erro vertical e
    propunha vz=0, entao nao havia quem fechasse esse erro — travava para
    sempre. Ver ADR 0017."""
    fake = node('approach')
    high = fake.settings['vertical_tolerance']+.14
    feed(fake, [passage(distance=1.5, center_camera=[0., high, 1.5])])
    velocity, note = fake.behave(.05)
    assert note.startswith('ALTURA_FORA')
    assert velocity[0] == 0.0, 'erro vertical continua vetando avanco frontal'
    assert velocity[2] < 0, 'janela abaixo do eixo optico pede descida'
    assert abs(velocity[2]) <= fake.settings['max_vertical_speed']


def test_the_vertical_correction_never_exceeds_what_the_shield_accepts():
    import yaml
    base = yaml.safe_load((ROOT/'src/imav_bringup/config/profiles/base.yaml').read_text())
    assert (base['window_traverse']['max_vertical_speed']
            <= base['safety_shield']['max_climb_rate']), (
        'proposta acima do teto e recusada inteira, junto com a correcao lateral')


def test_lateral_damping_brakes_the_approach_when_already_closing_in():
    """P puro sobre a malha de velocidade atrasada do autopiloto cacava o
    alvo: 8 cruzamentos de zero em 495 amostras (run 20260914T025237). Com
    velocidade lateral medida positiva (ja indo para o alvo), o termo em
    velocidade freia o comando; com velocidade medida zero, o resultado e o
    P puro de antes."""
    fake = node('align')
    fake.odom = odom_at(0., 0., vy=.1)
    feed(fake, [passage(distance=2.0, center_camera=[-.05, 0., 2.0])])
    gain, lateral = fake.settings['align_gain'], .05
    vy_damped = fake.behave(.05)[0][1]
    assert vy_damped < gain*lateral

    fake2 = node('align')
    fake2.odom = odom_at(0., 0., vy=0.)
    feed(fake2, [passage(distance=2.0, center_camera=[-.05, 0., 2.0])])
    vy_undamped = fake2.behave(.05)[0][1]
    assert vy_undamped == pytest.approx(gain*lateral)

    fake3 = node('align')
    fake3.odom = NS(pose=odom_at(0., 0.).pose, twist=None)
    feed(fake3, [passage(distance=2.0, center_camera=[-.05, 0., 2.0])])
    fake3.behave(.05)  # nao deve lancar excecao com twist ausente/None


def test_lateral_speed_never_exceeds_the_profile_ceiling_of_zero_point_one_five():
    fake = node('align')
    assert fake.settings['max_lateral_speed'] == pytest.approx(.15)
    fake.odom = odom_at(0., 0., vy=-1.)
    feed(fake, [passage(distance=2.0, center_camera=[-5., 0., 2.0])])
    vy = fake.behave(.05)[0][1]
    assert abs(vy) <= fake.settings['max_lateral_speed']


def test_vertical_veto_has_hysteresis_around_the_tolerance_edge():
    """Sem histerese, ALTURA_FORA apareceu em 98 de ~430 ticks (run
    20260914T025237) porque o veto entrava e saia a cada oscilacao na borda
    da tolerancia de 8 cm. Agora so libera abaixo da metade dela."""
    fake = node('align')
    tol = fake.settings['vertical_tolerance']
    assert tol == pytest.approx(.08)
    distance = fake.settings['align_distance']+.5  # fora de distance_tolerance
    feed(fake, [passage(distance=distance, center_camera=[0., -.09, distance])], stamp=10.)
    velocity, note = fake.behave(.05)
    assert velocity[0] == 0. and note == 'ALTURA_FORA'

    feed(fake, [passage(distance=distance, center_camera=[0., -.06, distance])], stamp=10.001)
    velocity, note = fake.behave(.05)
    assert velocity[0] == 0. and note == 'ALTURA_FORA', 'ainda bloqueado: 0.06 > metade da tolerancia'

    feed(fake, [passage(distance=distance, center_camera=[0., -.03, distance])], stamp=10.002)
    velocity, note = fake.behave(.05)
    assert note != 'ALTURA_FORA' and velocity[0] > 0., 'liberado abaixo da metade da tolerancia'


def test_blind_crossing_speed_is_unaffected_by_damping_or_hysteresis():
    """O trecho cego continua propondo crossing_speed do perfil, sem freio:
    o amortecimento e a histerese so atuam com a janela visivel."""
    fake = node('traverse')
    fake.stage = 'traverse'
    fake.segment_start = (0., 0., 1.6)
    fake.segment_direction = (1., 0., 0.)
    fake.segment_length = 2.0
    fake.odom = odom_at(.5, 0., vy=.5)
    velocity, note = fake.behave(.05)
    assert note == 'CEGO_ODOM'
    assert velocity[0] == pytest.approx(fake.settings['crossing_speed'])


def test_height_is_frozen_inside_the_opening():
    """A correcao vertical serve para chegar na altura certa. No trecho cego,
    com 133 mm de folga por lado, mexer na altura so gasta orcamento."""
    fake = node('traverse')
    fake.stage = 'traverse'
    fake.segment_start = (0., 0., 1.6)
    fake.segment_direction = (1., 0., 0.)
    fake.segment_length = 2.0
    fake.odom = NS(pose=NS(pose=NS(position=NS(x=.1, y=0., z=1.6))))
    feed(fake, [passage(distance=.5, center_camera=[0., 0., .5])])
    velocity, note = fake.behave(.05)
    assert note == 'ATRAVESSANDO' and velocity[2] == 0.0


def test_the_camera_offset_is_added_to_the_lateral_error():
    """O detector dizia "centrado" e a verdade do Gazebo dava o corpo 6-9 cm
    a direita do vao nas duas janelas (runs 20260914T035040, 161805, 164726):
    o comportamento centralizava a camera, que fica a esquerda do corpo. No
    run 164726 isso fechou o corredor no plano da janela 2 e o veiculo bateu."""
    n = node()
    n.settings = dict(n.settings, lateral_bias_m=.07)
    n.passage, n.passage_at = passage(distance=.6), math.inf
    n.passage_stamp = n.measurement_stamp = 10.
    n.tracking_state, n.measurement_source = 'FRAME_TRACKED', 'FRAME'
    lateral, vertical, forward, _ = n.offset()
    assert lateral == pytest.approx(.07)
    assert vertical == 0. and forward == pytest.approx(.6)


def test_the_odom_target_carries_the_same_lateral_bias_as_the_camera():
    """Run 20260914T165649: com a correcao so no caminho da camera, a linha
    cega ia do commit (corrigido) ao centro em odom (nao corrigido) e saia em
    diagonal — o veiculo cruzou o plano a y=-0.65, 30 cm a direita."""
    n = node()
    n.settings = dict(n.settings, lateral_bias_m=.07)
    n.odom = NS(pose=NS(pose=NS(position=NS(x=0., y=0., z=1.6),
                                orientation=NS(x=0., y=0., z=0., w=1.))))
    assert n.biased([2.48, -.35, 1.6]) == pytest.approx([2.48, -.28, 1.6])
    n.odom.pose.pose.orientation = NS(x=0., y=0., z=math.sin(math.pi/4), w=math.cos(math.pi/4))
    assert n.biased([2.48, -.35, 1.6]) == pytest.approx([2.48-.07, -.35, 1.6])
