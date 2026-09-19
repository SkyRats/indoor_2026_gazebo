"""Pure tests for `BarCrossPolicy`: no rclpy, no message types, no skip.

A referencia e a posicao da barra medida pela camera (alcance pela espessura
aparente, elevacao, centro em odom). O LiDAR so veta. Ver ADR 0019.
"""
import json
import math
import time
from types import SimpleNamespace as NS

import pytest
import yaml

from conftest import ROOT
from imav_autonomy.precision.bar_cross_policy import BarCrossPolicy, clearance_consensus

BASE = yaml.safe_load((ROOT/'src/imav_bringup/config/profiles/base.yaml').read_text())
PROFILE = BASE['bar_cross']


def odom_at(z, x=0.):
    return NS(pose=NS(pose=NS(position=NS(x=x, y=0., z=z),
                              orientation=NS(x=0., y=0., z=0., w=1.))))


def policy(stage='climb', stop='done', **overrides):
    p = BarCrossPolicy(dict(PROFILE), stop, handover=True)
    p.stage = stage
    p.enabled = True
    p.odom = odom_at(1.6)
    p.mark_origin()
    p.height, p.height_at = 1.6, time.monotonic()      # rangefinder: chao em odom z=0
    for key, value in overrides.items():
        setattr(p, key, value)
    return p


def settled(p):
    p.stable_since = time.monotonic()-p.settings['clear_dwell']-.1
    return p


def bar(distance=1.5, bearing=0., elevation=0., centre_z=1.6, cls='red', diameter=.06):
    return {'class': cls, 'range_geom_m': distance, 'bearing_rad': bearing,
            'elevation_rad': elevation, 'centre_point_geom': [4.0, 0., centre_z],
            'diameter_m': diameter}


def see(p, **kw):
    p.bar = bar(**kw)
    p.bars_seen = [p.bar]
    p.bar_at = time.monotonic()
    p.remember_edge(p.bar)


def feed(p, bars, stamp=None, trackers=None):
    p.on_bars(NS(data=json.dumps({'schema_version': 1, 'frame_id': 'odom',
                                  'stamp': stamp if stamp is not None else p.now(),
                                  'bars': bars, 'tracking_state': 'TRACKED',
                                  'trackers': trackers or {}})))


# ---- geometria vira posicao -------------------------------------------------

def test_the_top_is_the_geometric_centre_plus_half_the_diameter_filtered():
    p = policy('approach')
    feed(p, [bar(centre_z=1.60)])
    assert p.bar_top_z == pytest.approx(1.63)
    feed(p, [bar(centre_z=1.70)], stamp=p.now()+.01)
    assert p.bar_top_z == pytest.approx(.7*1.63+.3*1.73), 'uma medida move 30%'


def test_only_the_red_bar_is_the_reference_but_blue_still_names_what_blocks():
    p = policy('approach')
    feed(p, [bar(cls='blue', distance=2.05, centre_z=.8, diameter=.05),
             bar(cls='red', distance=.81, centre_z=1.6)],
         trackers={'blue': {'tracking_state': 'TRACKED'}, 'red': {'tracking_state': 'CANDIDATE'}})
    assert p.bar['class'] == 'red' and p.bar_top_z == pytest.approx(1.63)
    assert p.bar_tracking_state == 'CANDIDATE'
    assert p.blocking_class(.8) == 'red' and p.blocking_class(2.0) == 'blue'


# ---- aproximacao ---------------------------------------------------------------

def test_approach_uses_camera_range_and_centres_the_bar_in_the_frame():
    p = policy('approach')
    see(p, distance=2.3, bearing=.1)
    velocity, note = p.approach(math.inf)
    assert note == 'APROXIMANDO' and velocity[0] == pytest.approx(PROFILE['cruise_speed'])
    assert velocity[1] > 0, 'barra a esquerda do quadro: vai para a esquerda'
    see(p, distance=PROFILE['standoff']+.3, bearing=0.)
    velocity, note = p.approach(math.inf)
    assert 0 < velocity[0] <= PROFILE['approach_speed'], 'perto, devagar'
    see(p, distance=PROFILE['standoff'])
    settled(p)
    velocity, note = p.approach(math.inf)
    assert note == 'PRONTO_PARA_SUBIR' and p.stage == 'climb'
    assert p.entry_altitude == pytest.approx(1.6)


def test_a_stale_scan_does_not_stop_the_approach_it_only_vetoes_when_it_measures():
    p = policy('approach')
    see(p, distance=1.5)
    velocity, note = p.approach(None)
    assert note == 'APROXIMANDO' and velocity[0] > 0


def test_something_closer_than_the_bar_in_the_lidar_corridor_stops_the_vehicle():
    p = policy('approach')
    see(p, distance=1.5)
    velocity, note = p.approach(PROFILE['standoff']-.3)
    assert note == 'CORREDOR_FECHADO' and velocity == (0., 0., 0., 0.)
    p.blocked_since = time.monotonic()-PROFILE['clear_dwell']-.1
    p.approach(PROFILE['standoff']-.3)
    assert p.abort == 'OBSTACULO_INESPERADO'


def test_an_echo_near_standoff_without_a_camera_measurement_is_not_an_obstacle():
    """Run 20260913T062555: a janela entregou o veiculo a 0.85 m da barra; o
    LiDAR a via, a camera ainda nao, e o veto disparou contra a propria barra."""
    p = policy('approach')
    velocity, note = p.approach(PROFILE['standoff']-.15)
    assert note.startswith('PROCURANDO') and p.abort is None


def test_a_blue_bar_at_manoeuvre_range_is_refused():
    p = policy('approach')
    see(p, distance=PROFILE['standoff'], cls='blue', centre_z=.8, diameter=.05)
    p.approach(math.inf)
    assert p.abort == 'BARRA_AZUL'


def test_searching_forever_is_not_an_option():
    p = policy('approach')
    p.entered = time.monotonic()-4.0                     # espera parada ja passou
    p.approach(math.inf)                                 # zera a contagem da busca
    p.odom = odom_at(1.6, x=PROFILE['search_distance']+.1)
    velocity, note = p.approach(math.inf)
    assert note == 'BARRA_NAO_ENCONTRADA'


# ---- subida: odom + camera ----------------------------------------------------

def test_the_climb_targets_top_plus_clearance_and_needs_the_camera_to_agree():
    p = policy('climb')
    see(p, distance=.8, elevation=.05, centre_z=1.60)      # barra ainda a altura do eixo
    p.odom = odom_at(1.6)
    velocity, note = p.climb(math.inf)
    assert note == 'SUBINDO_PARA_O_TOPO' and velocity[2] > 0
    target = p.bar_top_z+PROFILE['vertical_clearance']
    p.odom = odom_at(target+.01)
    see(p, distance=.8, elevation=.05, centre_z=1.60)      # odom ok, camera ainda nao
    velocity, note = p.climb(math.inf)
    assert p.stage == 'climb' and 'odom' in p.last_clearance_evidence['positive']
    see(p, distance=.8, elevation=-PROFILE['elevation_margin']-.05, centre_z=1.60)
    velocity, note = p.climb(math.inf)
    assert note == 'SEGURANDO_CONSENSO' and velocity[2] == 0.0
    settled(p)
    velocity, note = p.climb(math.inf)
    assert note.startswith('CONSENSO_') and 'VISUAL' in note and 'ODOM' in note and p.stage == 'over'


def test_a_bar_seen_above_the_axis_contradicts_and_keeps_climbing():
    p = policy('climb')
    see(p, distance=.8, elevation=PROFILE['elevation_margin']+.05, centre_z=1.60)
    p.odom = odom_at(1.9)
    settled(p)
    velocity, note = p.climb(math.inf)
    assert note == 'SUBINDO_CONTRADICAO' and velocity[2] > 0 and p.stage == 'climb'


def test_cleared_visual_from_the_tracker_also_counts():
    p = policy('climb')
    see(p, distance=.8, elevation=0., centre_z=1.60)
    p.bar_tracking_state = 'CLEARED_VISUAL'
    p.visual_clear_stamp = p.now()-.1
    p.odom = odom_at(p.bar_top_z+PROFILE['vertical_clearance']+.01)
    settled(p)
    velocity, note = p.climb(math.inf)
    assert p.stage == 'over'


def test_the_ceiling_without_consensus_aborts_with_a_reason():
    p = policy('climb')
    see(p, distance=.8, elevation=.3, centre_z=2.4)
    p.odom = odom_at(PROFILE['max_altitude']-PROFILE['ceiling_margin'])
    velocity, note = p.climb(math.inf)
    assert p.abort == 'TETO_SEM_LIBERAR'


def test_without_a_measured_top_the_climb_only_creeps_while_the_bar_is_in_view():
    p = policy('climb')
    p.bar = {'class': 'red', 'range_geom_m': .8, 'bearing_rad': 0., 'elevation_rad': 0.}
    p.bar_at = time.monotonic()
    velocity, note = p.climb(math.inf)
    assert note == 'SUBINDO_SEM_TOPO' and 0 < velocity[2] < PROFILE['climb_speed']
    p.bar_at = -math.inf
    velocity, note = p.climb(math.inf)
    assert p.abort == 'TOPO_NAO_MEDIDO'


# ---- por cima, descida, entrega -------------------------------------------------

def test_over_advances_by_odometry_then_descends_to_the_exit_height_and_hands_over():
    """Depois da barra desce ate `exit_height` acima do chao (rangefinder), nao
    ate a altura de entrada: entregue a 1.6 m o veiculo nao via as azuis."""
    p = policy('over', entry_altitude=1.6)
    p.odom = odom_at(1.9)
    p.height = 1.9
    p.mark_origin()
    velocity, note = p.over(math.inf)
    assert note == 'PASSANDO' and velocity[0] == PROFILE['crossing_speed']
    p.odom = odom_at(1.9, x=PROFILE['over_distance']+.01)
    velocity, note = p.over(math.inf)
    assert note == 'PASSOU' and p.stage == 'descend'
    velocity, note = p.descend(math.inf)
    assert note == 'DESCENDO' and velocity[2] < 0
    p.height = PROFILE['exit_height']+.02
    # Recuo opcional (ADR 0022): com exit_back_m > 0, na altura recua por
    # baixo da vermelha antes de entregar. O perfil deixa 0 (sem recuo).
    p.settings['exit_back_m'] = 0.4
    velocity, note = p.descend(math.inf)
    assert note == 'RECUANDO' and velocity[0] < 0 and p.stage == 'descend'
    x0 = p.odom.pose.pose.position.x
    p.odom = odom_at(p.odom.pose.pose.position.z, x=x0-.41)
    velocity, note = p.descend(math.inf)
    assert note == 'NA_ALTURA' and p.stage == 'done' and 'descend' in p.completed
    assert p.behave() == (None, 'ENTREGUE')


def test_the_retreat_only_starts_at_exit_height_and_can_be_switched_off():
    p = policy('descend')
    p.odom = odom_at(1.9)
    p.height = 1.9
    velocity, note = p.descend(math.inf)
    assert note == 'DESCENDO' and velocity[0] == 0.0, 'alto ainda: recuar seria bater na vermelha por tras'
    q = policy('descend')
    q.height = PROFILE['exit_height']
    velocity, note = q.descend(math.inf)
    assert note == 'NA_ALTURA' and q.stage == 'done'
    q = policy('descend')
    q.height_at = -math.inf
    velocity, note = q.descend(math.inf)
    assert note == 'SEM_RANGEFINDER' and velocity == (0., 0., 0., 0.)


def test_over_stops_if_the_lidar_sees_something_closer_than_the_standoff():
    p = policy('over')
    velocity, note = p.over(PROFILE['standoff']-.3)
    assert note == 'CAMINHO_FECHOU' and velocity == (0., 0., 0., 0.)


def test_after_an_abort_it_keeps_proposing_zero_never_hands_over():
    p = policy('climb')
    p.give_up('TETO_SEM_LIBERAR')
    assert p.behave() == ((0., 0., 0., 0.), 'TETO_SEM_LIBERAR')


def test_clearance_consensus_is_a_pure_function_of_three_tri_state_inputs():
    allowed, reason, positive, contradictory = clearance_consensus(True, True, None)
    assert allowed and reason == 'consenso:visual+scan'
    assert positive == ['visual', 'scan'] and not contradictory
    allowed, reason, _, contradictory = clearance_consensus(None, None, None)
    assert not allowed and reason == 'evidencia_insuficiente:nenhuma'


def test_the_profile_speeds_fit_the_shield():
    shield = BASE['safety_shield']
    assert PROFILE['climb_speed'] <= shield['max_climb_rate']
    assert PROFILE['descend_speed'] <= shield['max_climb_rate']
    assert PROFILE['cruise_speed'] <= shield['max_speed']
    assert PROFILE['vertical_clearance'] > BASE['vehicle']['envelope_height']/2


def test_the_red_target_is_the_closest_bar_at_a_rulebook_height_not_the_highest_strip():
    """O topo vermelho do quadro de tubos (2.0 m, a 2.5 m) e 'mais alto' que a
    barra; e uma faixa vermelha do piso nao e barra nenhuma."""
    p = policy('approach')
    tubes = bar(distance=2.6, centre_z=2.0)
    floor_stripe = bar(distance=1.2, centre_z=.05)
    real = bar(distance=.8, centre_z=1.6)
    feed(p, [tubes, real, floor_stripe])
    assert p.bar['range_geom_m'] == .8 and p.bar_top_z == pytest.approx(1.63)
    q = policy('approach')
    feed(q, [bar(distance=1.0, centre_z=2.5)])
    assert q.bar is None, 'acima da faixa do rulebook'


def test_a_visual_clearance_seen_during_the_climb_stays_valid_until_odom_catches_up():
    """Run 20260913T193907: CLEARED_VISUAL a 1.60-1.69 m, alvo em odom 1.71;
    quando o odom liberou, a camera ja nao tinha barra -> ESTOURO_CLIMB."""
    p = policy('climb')
    see(p, distance=.8, elevation=0., centre_z=1.60)
    target = p.bar_top_z+PROFILE['vertical_clearance']
    p.bar_tracking_state = 'CLEARED_VISUAL'
    p.visual_clear_stamp = p.now()-.1
    p.odom = odom_at(target-.05)                       # visual sim, odom ainda nao
    velocity, note = p.climb(math.inf)
    assert p.visual_latched and note == 'SUBINDO_PARA_O_TOPO' and velocity[2] >= .1
    p.bar_at = -math.inf                                # a camera perdeu a barra
    p.odom = odom_at(target+.01)
    settled(p)
    velocity, note = p.climb(math.inf)
    assert p.stage == 'over', p.last_clearance_reason


def test_a_bar_seen_above_the_axis_clears_the_visual_latch():
    p = policy('climb')
    p.visual_latched = True
    see(p, distance=.8, elevation=PROFILE['elevation_margin']+.05, centre_z=1.60)
    p.odom = odom_at(p.bar_top_z+PROFILE['vertical_clearance']+.01)
    settled(p)
    velocity, note = p.climb(math.inf)
    assert not p.visual_latched and p.stage == 'climb' and note == 'SUBINDO_CONTRADICAO'


def test_the_search_waits_still_for_the_camera_before_creeping_forward():
    """Run 20260913T212119: avancando desde o primeiro tick, o embalo da janela
    gastou o search_distance em 1.4 s, antes de o tracker confirmar a barra."""
    p = policy('approach')
    p.bar_at = -math.inf
    velocity, note = p.approach(math.inf)
    assert note == 'PROCURANDO_PARADO' and velocity == (0., 0., 0., 0.)
    p.entered = time.monotonic()-4.0
    velocity, note = p.approach(math.inf)
    assert note == 'PROCURANDO' and velocity[0] > 0


def test_the_scan_opening_above_the_bar_completes_the_consensus_without_the_camera():
    """Run 20260914T222714 (arena cotada): a camera perdeu a barra de perto sem
    CLEARED_VISUAL e a subida estourou com odom liberado. A varredura (faixa
    com a altura do envelope, ADR 0020) fechava a 0.66 m e abriu para 4 m ao
    passar do topo: odom + varredura fecham o consenso; sem ter visto a barra
    na varredura antes, "livre" nao vale."""
    p = policy('climb')
    p.bar_top_z, p.bar_top_source = 1.40, 'geometry'
    p.bar_at = -math.inf                                  # camera sem barra
    p.odom = odom_at(p.bar_top_z+PROFILE['vertical_clearance']+.05)
    velocity, note = p.climb(4.0)
    assert note == 'SUBINDO_PARA_O_TOPO', 'varredura livre sem nunca ter fechado nao libera'
    assert p.last_clearance_evidence['scan_cleared'] is None
    p.odom = odom_at(1.35)
    velocity, note = p.climb(.66)                         # barra na faixa da varredura
    assert p.last_clearance_evidence['scan_cleared'] is False and velocity[2] > 0
    p.odom = odom_at(p.bar_top_z+PROFILE['vertical_clearance']+.05)
    velocity, note = p.climb(4.0)
    assert note == 'SEGURANDO_CONSENSO' and p.last_clearance_evidence['scan_cleared'] is True
    settled(p)
    velocity, note = p.climb(4.0)
    assert note == 'CONSENSO_SCAN_ODOM' and p.stage == 'over'


def test_the_scan_still_blocked_at_the_bar_contradicts_the_odometry():
    p = policy('climb')
    p.bar_top_z, p.bar_top_source = 1.40, 'geometry'
    p.bar_at = -math.inf
    p.odom = odom_at(p.bar_top_z+PROFILE['vertical_clearance']+.05)
    velocity, note = p.climb(.66)
    assert p.stage == 'climb' and 'contradicao:scan' == p.last_clearance_reason


def test_the_search_does_not_creep_into_a_corridor_shorter_than_the_standoff():
    """Runs 20260914T215206 e 222221 (arena cotada): a janela entrega a
    0.35-0.45 m da vermelha, a camera ainda nao da alcance, e rastejar as
    cegas bate nela. Com a varredura acusando algo ate o standoff, espera."""
    p = policy('approach')
    p.bar_at = -math.inf
    p.entered = time.monotonic()-4.0
    velocity, note = p.approach(PROFILE['standoff'])
    assert note == 'PROCURANDO_PARADO' and velocity == (0., 0., 0., 0.)
    velocity, note = p.approach(PROFILE['standoff']+PROFILE['distance_tolerance']+.3)
    assert note == 'PROCURANDO' and velocity[0] > 0


def test_the_coast_after_the_window_does_not_count_as_search_distance():
    """Run 20260914T220852 (arena cotada, barra 1,0 m depois da janela): o
    embalo da travessia andou 0.20 m durante a espera parada e estourou os
    0.20 m de `search_distance` em 0.5 s; o tracker confirmou a barra 1.5 s
    depois do aborto. A busca conta do fim da espera, nao da origem."""
    p = policy('approach')
    p.bar_at = -math.inf
    origin_x = p.odom.pose.pose.position.x
    p.odom = odom_at(p.odom.pose.pose.position.z, x=origin_x+PROFILE['search_distance']+.05)
    velocity, note = p.approach(math.inf)
    assert note == 'PROCURANDO_PARADO', 'embalo durante a espera nao desiste'
    p.entered = time.monotonic()-4.0
    velocity, note = p.approach(math.inf)
    assert note == 'PROCURANDO', 'a busca comeca a contar agora'
    p.odom = odom_at(p.odom.pose.pose.position.z,
                     x=origin_x+2*PROFILE['search_distance']+.15)
    velocity, note = p.approach(math.inf)
    assert note == 'BARRA_NAO_ENCONTRADA' and p.abort
