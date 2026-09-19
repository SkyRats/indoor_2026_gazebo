"""Testes puros de `BarUnderPolicy`: sem rclpy, sem tipos de mensagem.

A referencia e a posicao da barra medida pela camera; a aproximacao desce
servando a elevacao para manter a barra no quadro. O LiDAR so veta.
Ver ADR 0019.
"""
import json
import math
import time
from types import SimpleNamespace as NS

import pytest
import yaml

from conftest import ROOT
from imav_autonomy.precision.bar_under_policy import BarUnderPolicy, STAGES

BASE = yaml.safe_load((ROOT/'src/imav_bringup/config/profiles/base.yaml').read_text())
PROFILE = BASE['bar_under']


def odom_at(z, x=0.):
    return NS(pose=NS(pose=NS(position=NS(x=x, y=0., z=z),
                              orientation=NS(x=0., y=0., z=0., w=1.))))


def policy(stage='approach', stop='done', **overrides):
    p = BarUnderPolicy(dict(PROFILE), stop, handover=True)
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


def bar(distance=1.5, bearing=0., elevation=0., centre_z=.8, cls='blue', diameter=.05):
    return {'class': cls, 'range_geom_m': distance, 'bearing_rad': bearing,
            'elevation_rad': elevation, 'centre_point_geom': [5.35, 0., centre_z],
            'diameter_m': diameter}


def see(p, **kw):
    p.bar = bar(**kw)
    p.bars_seen = [p.bar]
    p.bar_at = time.monotonic()
    p.remember_edge(p.bar)


def feed(p, bars, stamp=None):
    p.on_bars(NS(data=json.dumps({'schema_version': 1, 'frame_id': 'odom',
                                  'stamp': stamp if stamp is not None else p.now(),
                                  'bars': bars, 'tracking_state': 'TRACKED'})))


def test_the_baton_is_the_red_bar_finishing_without_abort():
    p = policy('waiting')
    p.on_bar_cross(NS(data=json.dumps({'stage': 'done', 'abort': None,
                                       'completed_stages': ['approach', 'climb', 'over', 'descend']})))
    assert p.baton()
    q = policy('waiting')
    q.on_bar_cross(NS(data=json.dumps({'stage': 'done', 'abort': 'TETO_SEM_LIBERAR',
                                       'completed_stages': ['approach', 'climb']})))
    assert not q.baton()


def test_the_bottom_is_the_geometric_centre_minus_half_the_diameter_blue_only():
    p = policy()
    feed(p, [bar(cls='red', distance=3., centre_z=1.6, diameter=.06),
             bar(cls='blue', distance=1.2, centre_z=.8)])
    assert p.bar['class'] == 'blue' and p.bar_bottom_z == pytest.approx(.775)


def test_approach_descends_while_advancing_to_keep_the_bar_in_the_frame():
    """Run 20260913T052923: a 1.5 m de altura a barra saiu do quadro e o
    alcance congelou; o veiculo passou POR CIMA das azuis."""
    p = policy()
    see(p, distance=1.5, elevation=-.4, bearing=.05)      # barra abaixo e a esquerda
    velocity, note = p.approach(math.inf)
    assert note == 'APROXIMANDO'
    assert velocity[0] > 0 and velocity[1] > 0 and velocity[2] < 0
    assert -velocity[2] <= PROFILE['descend_speed']


def test_approach_ends_at_standoff_only_with_the_bar_centred_and_level():
    p = policy()
    see(p, distance=PROFILE['standoff'], elevation=-.3)
    settled(p)
    velocity, note = p.approach(math.inf)
    assert p.stage == 'approach', 'barra ainda abaixo do eixo: ainda nao nivelou'
    see(p, distance=PROFILE['standoff'], elevation=0.)
    settled(p)
    velocity, note = p.approach(math.inf)
    assert note == 'PRONTO_PARA_DESCER' and p.stage == 'descend'


def test_the_approach_servo_never_pushes_below_the_manoeuvre_floor():
    p = policy()
    p.height = PROFILE['min_height']-.01
    see(p, distance=1.5, elevation=-.4)
    velocity, note = p.approach(math.inf)
    assert velocity[2] >= 0.0


def test_a_red_bar_at_manoeuvre_range_is_refused_but_a_far_red_thing_is_not():
    p = policy()
    see(p, distance=2.6, cls='red', centre_z=1.6, diameter=.06)
    velocity, note = p.approach(math.inf)
    assert p.abort is None and note == 'APROXIMANDO'
    q = policy()
    see(q, distance=PROFILE['standoff'], cls='red', centre_z=1.6, diameter=.06)
    q.approach(math.inf)
    assert q.abort == 'BARRA_VERMELHA'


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
    assert note == 'PROCURANDO' and p.abort is None


def test_descent_targets_bottom_minus_clearance_and_closes_by_odom_confirmed_still():
    """Run 20260913T075635: esperar a camera afirmar "barra acima do eixo" era
    esperar o impossivel de perto e por baixo (PISO_SEM_LIBERAR). O odom
    contra o fundo medido fecha, confirmado parado; a camera so veta."""
    p = policy('descend')
    see(p, distance=.8, elevation=0., centre_z=.8)        # fundo 0.775
    p.odom = odom_at(.8)
    velocity, note = p.descend(math.inf)
    assert note == 'DESCENDO_PARA_O_FUNDO' and velocity[2] < 0
    target = p.bar_bottom_z-PROFILE['vertical_clearance']
    p.odom = odom_at(target-.01)
    see(p, distance=.8, elevation=.05, centre_z=.8)       # odom ok, camera nao afirma nem nega
    velocity, note = p.descend(math.inf)
    assert note == 'SEGURANDO_CONSENSO' and velocity[2] == 0.0
    assert p.last_clearance_reason == 'odom_confirmado'
    p.bar_at = -math.inf                                  # camera fora do quadro: tanto faz
    settled(p)
    velocity, note = p.descend(math.inf)
    assert note == 'LIBERADO_POR_BAIXO' and p.stage == 'under'


def test_a_bar_seen_below_the_axis_contradicts_the_descent():
    p = policy('descend')
    see(p, distance=.8, elevation=-PROFILE['elevation_margin']-.05, centre_z=.8)
    p.odom = odom_at(.5)
    settled(p)
    velocity, note = p.descend(math.inf)
    assert note == 'DESCENDO_CONTRADICAO' and p.stage == 'descend'


def test_the_floor_is_the_rangefinder_not_odometry():
    """Run 20260913T063856: a cota z do EKF-GPS estava 0.27 m acima da verdade;
    o piso em odom parou a descida 5 cm antes da folga."""
    p = policy('descend')
    see(p, distance=.8, centre_z=.8)
    p.odom = odom_at(.6)                               # acima do alvo (0.525): ainda desce
    p.height = 1.0                                     # ...o rangefinder diz que ha chao de sobra
    velocity, note = p.descend(math.inf)
    assert p.abort is None and velocity[2] < 0
    p.height = PROFILE['min_height']-.01
    p.floor_since = time.monotonic()-1.0                # leitura baixa ja persistente
    p.descend(math.inf)
    assert p.abort == 'PISO_SEM_LIBERAR'
    q = policy('descend')
    see(q, distance=.8, centre_z=.8)
    q.height_at = -math.inf                            # sem leitura recente: desconhecido e piso
    q.descend(math.inf)
    assert q.abort == 'SEM_RANGEFINDER'
    r = policy('descend')
    r.descend(math.inf)
    assert r.abort == 'FUNDO_NAO_MEDIDO'


def test_under_without_a_bar_estimate_at_entry_falls_back_to_under_distance():
    """Construir o estagio `under` direto (como aqui, sem passar por
    `descend`) nunca mede a barra na entrada: `under_end` fica None e `under()`
    cai no fallback `under_distance`, contado da origem do estagio. E o caso
    'sem barra' da revisao 14/set (ADR 0020) — o caso comum, com barra medida
    na entrada, esta em `test_under_end_is_relative_to_the_bar_not_the_origin`."""
    p = policy('under', entry_altitude=1.6)
    p.odom = odom_at(.5)
    p.mark_origin()
    assert p.under_end is None
    velocity, note = p.under(math.inf)
    assert note == 'PASSANDO_POR_BAIXO_SEM_BARRA' and velocity[0] > 0
    p.odom = odom_at(.5, x=PROFILE['under_distance']+.01)
    velocity, note = p.under(math.inf)
    assert note == 'PASSOU' and p.stage == 'climb'
    velocity, note = p.climb(None)
    assert note == 'SUBINDO' and 0 < velocity[2] <= PROFILE['climb_speed']
    p.odom = odom_at(1.6)
    velocity, note = p.climb(None)
    assert note == 'NA_ALTURA' and p.stage == 'done' and 'climb' in p.completed
    assert p.behave() == (None, 'ENTREGUE')


def test_under_end_is_relative_to_the_bar_not_the_origin():
    """Revisao 14/set (ADR 0020): antes `under` fechava por `under_distance`
    contado da origem do estagio, que varia com onde `approach`/`descend`
    pararam (run 20260914T025237.802894Z: a aproximacao parou 0.52 m antes da
    barra em vez do standoff 0.80, e under_distance contado dali passava
    rente demais a barra seguinte). Agora, ao entrar em `under`, guarda-se
    `under_end` = horizontal ate a barra (a ultima estimativa, aqui 0.50 m com
    elevacao 0) + `under_clearance` (0.90, revisao 14/set com o viés da
    câmera perto medido no run 20260914T041759) = 1.40 m — nao 1.0 m, e nao os
    1.50 m de `under_distance`."""
    p = policy('descend')
    see(p, distance=.5, elevation=0., centre_z=.8)         # fundo 0.775; horizontal 0.5 m ate a barra
    p.odom = odom_at(p.bar_bottom_z-PROFILE['vertical_clearance']-.01)
    settled(p)
    velocity, note = p.descend(math.inf)
    assert note == 'LIBERADO_POR_BAIXO' and p.stage == 'under'
    assert p.under_end == pytest.approx(.5+PROFILE['under_clearance'])
    z = p.odom.pose.pose.position.z
    p.odom = odom_at(z, x=1.0)
    velocity, note = p.under(math.inf)
    assert note == 'PASSANDO_POR_BAIXO' and p.stage == 'under', 'a 1.0 m ainda nao chegou aos 1.40 m'
    p.odom = odom_at(z, x=1.40+.01)
    velocity, note = p.under(math.inf)
    assert note == 'PASSOU' and p.stage == 'climb'


def test_under_end_reported_in_status():
    """`under_end_m` e o que o status publica para o trace (bar_under.py); aqui,
    ao nivel da politica pura, e o proprio atributo que `report()` le."""
    p = policy('under', under_end=1.23)
    assert p.under_end == pytest.approx(1.23)


def test_under_stops_if_the_lidar_sees_something_closer_than_the_standoff():
    p = policy('under')
    velocity, note = p.under(PROFILE['standoff']-.3)
    assert note == 'CAMINHO_FECHOU' and velocity == (0., 0., 0., 0.)


def test_after_an_abort_it_keeps_proposing_zero_never_hands_over():
    p = policy('descend')
    p.give_up('PISO_SEM_LIBERAR')
    assert p.behave() == ((0., 0., 0., 0.), 'PISO_SEM_LIBERAR')


def test_the_profile_geometry_lets_the_body_pass_under_a_bar_at_0_80():
    """Cilindro azul r=0.025 a z=0.80: fundo em 0.775 (model.sdf)."""
    centre = .775-PROFILE['vertical_clearance']
    assert centre-BASE['vehicle']['envelope_height']/2 > PROFILE['min_height']-.05, 'o corpo ainda tem chao'
    assert PROFILE['vertical_clearance'] > BASE['vehicle']['envelope_height']/2
    assert PROFILE['descend_speed'] <= BASE['safety_shield']['max_climb_rate']
    assert PROFILE['climb_speed'] <= BASE['safety_shield']['max_climb_rate']


def test_stages_are_the_mirror_of_the_red_bar():
    assert STAGES == ('waiting', 'approach', 'descend', 'under', 'climb', 'done')


def test_a_stale_camera_steers_by_the_remembered_centre_but_cannot_close_the_stage():
    """Run 20260913T063128: sem deteccao fresca a partir de 1.5 m, a busca cega
    avancou por cima das azuis. O centro medido antes e uma posicao em odom."""
    p = policy()
    see(p, distance=1.5, centre_z=.8)                 # centro lembrado em (5.35, 0, 0.8)
    p.bar_at = -math.inf                              # camera velha
    p.odom = odom_at(1.6, x=4.4)
    velocity, note = p.approach(math.inf)
    assert note == 'APROXIMANDO_ODOM'
    assert velocity[0] > 0 and velocity[2] < 0, 'vai ate o centro lembrado, descendo'
    p.odom = odom_at(.8, x=5.35-PROFILE['standoff'])
    settled(p)
    velocity, note = p.approach(math.inf)
    assert p.stage == 'approach', 'so a camera fecha o estagio'


def test_the_blue_target_is_at_a_rulebook_height_above_the_floor_and_the_closest():
    """Run 065718: a travessa da moldura da janela 2 (1.85 m) foi 'a barra' e
    o veiculo passou por baixo dela; run 070542: uma faixa azul do piso foi
    'a barra' e o veiculo mergulhou. A faixa de alturas do rulebook, medida
    do chao pelo rangefinder, exclui as duas."""
    p = policy()
    frame = bar(distance=5.2, centre_z=1.85, elevation=.02)
    floor_stripe = bar(distance=1.3, centre_z=.02, elevation=-.7)
    real = bar(distance=1.0, centre_z=.8, elevation=-.5)
    feed(p, [frame, floor_stripe, real])
    assert p.bar['range_geom_m'] == 1.0 and p.bar_bottom_z == pytest.approx(.775)
    q = policy()
    feed(q, [frame, floor_stripe])
    assert q.bar is None
    r = policy()
    r.height_at = -math.inf                           # sem rangefinder: sem referencia de chao
    feed(r, [real])
    assert r.bar is None


def test_a_far_new_measurement_replaces_the_memory_only_after_insisting():
    """Run 20260913T075635: uma medida a 0.155 m "ganhou" da barra a 0.9 m por
    ser a mais proxima. Longe da memoria ela e ignorada; se insistir por
    REPLACE_FRAMES quadros e a memoria que estava errada (run 070542) e sai."""
    from imav_autonomy.precision.bar_under_policy import REPLACE_FRAMES
    p = policy()
    feed(p, [bar(distance=2.0, centre_z=1.2)])
    assert p.bar_centre[2] == pytest.approx(1.2)
    stamp = p.now()
    for k in range(REPLACE_FRAMES-1):
        stamp += .001                      # carimbos crescentes, nunca "no futuro"
        feed(p, [bar(distance=1.0, centre_z=.8, elevation=-.5)], stamp=stamp)
        assert p.bar_centre[2] == pytest.approx(1.2), 'substituiu cedo demais'
    feed(p, [bar(distance=1.0, centre_z=.8, elevation=-.5)], stamp=stamp+.001)
    assert p.bar_centre[2] == pytest.approx(.8) and p.bar_bottom_z == pytest.approx(.775)


def test_among_plausible_bars_the_one_matching_the_memory_wins_over_the_closest():
    p = policy()
    feed(p, [bar(distance=1.0, centre_z=.8)])
    phantom = dict(bar(distance=.155, centre_z=.7), centre_point_geom=[4.6, 0., .7])
    feed(p, [phantom, bar(distance=.96, centre_z=.8)], stamp=p.now()+.05)
    assert p.bar['range_geom_m'] == pytest.approx(.96)
    assert p.bar_centre[0] == pytest.approx(5.35)


def test_a_lidar_closure_with_a_measured_bottom_means_the_bar_is_here_not_an_obstacle():
    """Run 20260913T194517: camera 0.90 m, LiDAR 0.55 m, verdade 0.59 m — a
    barra entrou no plano da varredura durante a descida e a aproximacao
    abortou em OBSTACULO_INESPERADO contra a propria barra."""
    p = policy('approach')
    see(p, distance=.9, elevation=-.2, centre_z=.8)
    velocity, note = p.approach(.55)
    assert note == 'BARRA_NO_LIDAR' and p.stage == 'descend' and p.abort is None
    q = policy('approach')                     # sem fundo medido, continua sendo obstaculo
    q.bar_at = time.monotonic()
    q.bar = bar(distance=.9); q.bars_seen = [q.bar]
    q.bar_bottom_z = None
    velocity, note = q.approach(.55)
    assert note == 'CORREDOR_FECHADO' and q.stage == 'approach'


def test_one_spurious_low_rangefinder_reading_is_not_the_floor():
    """Run 20260913T202905: 0.096 m entre leituras de 0.60 abortou a 0.42 m."""
    p = policy('descend')
    see(p, distance=.8, centre_z=.8)
    p.odom = odom_at(.6)
    p.height = .096
    velocity, note = p.descend(math.inf)
    assert p.abort is None and note == 'DESCENDO_PARA_O_FUNDO'
    p.height = .6
    p.descend(math.inf)
    assert p.floor_since is None, 'a leitura boa zera a contagem'


# --- Rulebook V5: dois modulos azuis a 1 m ---------------------------------

def feed_pair(p, near=0.6, far=1.6, stamp=None):
    """Um quadro com as duas azuis: `bars` traz uma por cor, `raw_bars` todas."""
    first, second = bar(distance=near), bar(distance=far)
    p.on_bars(NS(data=json.dumps({'schema_version': 1, 'frame_id': 'odom',
                                  'stamp': stamp if stamp is not None else p.now(),
                                  'bars': [second], 'raw_bars': [second, first],
                                  'tracking_state': 'TRACKED'})))


def test_with_two_bars_required_it_does_not_move_until_both_are_seen_together():
    p = policy(odom=odom_at(1.0), height=1.0)
    p.settings['required_bars'] = 2.0
    see(p, distance=0.6)
    assert p.behave() == ((0., 0., 0., 0.), 'AGUARDANDO_DUAS_BARRAS')
    for i in range(3):
        feed_pair(p, stamp=p.now()+.001*i)
    assert p.bar_gap == pytest.approx(1.0) and p.pair_near == pytest.approx(0.6)
    assert p.bar['range_geom_m'] == pytest.approx(0.6), 'a escolhida e a mais proxima, nao a de `bars`'


def test_seeing_both_bars_descends_in_place_and_never_advances_at_bar_height():
    """Run 20260919T192005: reconheceu e avancou 0.6 m em 2.8 s na altura da
    primeira azul. Com o par visto, a aproximacao nao anda: desce parado."""
    p = policy(odom=odom_at(1.0), height=1.0)
    p.settings['required_bars'] = 2.0
    for i in range(3):
        feed_pair(p, stamp=p.now()+.001*i)
    velocity, note = p.behave()
    assert note == 'DUAS_BARRAS_VISTAS' and p.stage == 'descend'
    assert velocity == (0., 0., 0., 0.)
    velocity, note = p.behave()
    assert note.startswith('DESCENDO') and velocity[0] == 0. and velocity[2] < 0.


def test_the_pass_ends_past_the_second_bar_measured_with_the_pair():
    p = policy(odom=odom_at(1.0), height=1.0)
    p.settings['required_bars'] = 2.0
    for i in range(3):
        feed_pair(p, near=0.55, far=1.6, stamp=p.now()+.001*i)
    p.behave()
    p.odom = odom_at(p.bar_bottom_z-p.settings['vertical_clearance']-.05)
    p.height, p.height_at = .45, time.monotonic()
    settled(p)
    _, note = p.behave()
    assert note == 'LIBERADO_POR_BAIXO' and p.stage == 'under'
    assert p.under_end == pytest.approx(0.55+1.05+p.settings['under_clearance'])


def test_two_blue_things_too_close_or_at_different_heights_are_not_the_pair():
    p = policy(odom=odom_at(1.0), height=1.0)
    p.settings['required_bars'] = 2.0
    for i in range(5):
        feed_pair(p, near=0.6, far=0.8, stamp=p.now()+.001*i)
    assert p.bar_gap is None
