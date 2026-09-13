"""Maquina de estados da travessia por cima da barra.

Cada teste prende uma decisao que tem motivo escrito no no ou num ADR, e nao
o formato do codigo. Os numeros vem do perfil, para que mexer no perfil sem
mexer aqui quebre o teste em vez de passar despercebido.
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
           'blocking_class', 'visual_clearance',
           'give_up', 'baton', 'fresh_bar', 'altitude', 'travelled',
           'mark_origin', 'on_bars', 'on_window', 'enable')


def node(stage='waiting', stop='done', ahead=math.inf, **changes):
    fake = NS(settings=dict(PROFILE['bar_cross']), stop_stage=stop, stage=stage,
              entered=time.monotonic(), enabled=True, abort=None, completed=[],
              stable_since=None, blocked_at=None, entry_altitude=None,
              stage_origin=((0., 0.), (1., 0.)), bar=None, bar_at=-math.inf,
              bar_stamp=-math.inf, bar_top_z=None, baton_at=-math.inf,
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


def settled(fake):
    """Coloca o dwell como ja cumprido, sem esperar tempo de relogio."""
    fake.stable_since = time.monotonic()-fake.settings['clear_dwell']-.1
    return fake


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
                                       'completed_stages': ['align', 'approach',
                                                            'traverse'],
                                       'committed': False})))
    assert not fake.baton()
    fake.on_window(NS(data=json.dumps({'stage': 'done',
                                       'completed_stages': ['align', 'approach',
                                                            'traverse'],
                                       'committed': True})))
    assert fake.baton()


def test_an_old_baton_does_not_take_the_vehicle():
    fake = node()
    fake.baton_at = time.monotonic()-PROFILE['bar_cross']['baton_timeout']-.1
    assert not fake.baton()


def test_with_the_baton_it_takes_over_and_starts_approaching():
    fake = node(ahead=3.0, baton_at=time.monotonic())
    velocity, note = fake.behave()
    assert fake.stage == 'approach' and note == 'PROCURANDO'
    assert velocity[0] == pytest.approx(PROFILE['bar_cross']['approach_speed'])


# ---- condicao desconhecida ---------------------------------------------

def test_a_stale_scan_stops_the_vehicle_and_does_not_guess():
    fake = node(stage='approach', baton_at=time.monotonic())
    fake.corridor = lambda: None
    velocity, note = fake.behave()
    assert velocity == (0.0, 0.0, 0.0, 0.0) and note == 'LIDAR_VELHO'


def test_a_stuck_stage_gives_up_instead_of_pushing_against_a_veto():
    fake = node(stage='climb', baton_at=time.monotonic())
    fake.entered = time.monotonic()-PROFILE['bar_cross']['stage_timeout']-.1
    velocity, note = fake.behave()
    assert velocity == (0.0, 0.0, 0.0, 0.0) and note == 'ESTOURO_CLIMB'
    assert fake.abort == 'ESTOURO_CLIMB'


# ---- aproximacao --------------------------------------------------------

def test_a_blue_bar_blocking_the_corridor_is_refused_rather_than_flown_over():
    """Subir e a manobra da barra vermelha. A azul pede o contrario, e supor
    custaria a pontuacao da passagem."""
    fake = node(stage='approach', bar={'class': 'blue', 'range_m': 1.05},
                bar_at=time.monotonic())
    velocity, note = fake.approach(1.0)
    assert note == 'BARRA_AZUL' and velocity == (0.0, 0.0, 0.0, 0.0)


def test_something_blue_elsewhere_in_the_scene_does_not_abort_the_manoeuvre():
    """A travessa de cima da janela azul e uma barra azul legitima, e ela fica
    no portao que este comportamento acabou de atravessar. Abortar por ve-la
    seria abortar por ver o proprio caminho."""
    fake = node(stage='approach', bar={'class': 'blue', 'range_m': 2.40},
                bar_at=time.monotonic())
    assert fake.blocking_class(0.9) is None
    velocity, note = fake.approach(0.9)
    assert note != 'BARRA_AZUL' and fake.abort is None


def test_a_bar_without_a_measured_range_cannot_name_the_obstacle():
    fake = node(stage='approach', bar={'class': 'blue', 'range_m': None},
                bar_at=time.monotonic())
    assert fake.blocking_class(0.9) is None


def test_searching_forever_is_not_an_option():
    fake = node(stage='approach', ahead=9.0)
    fake.odom.pose.pose.position.x = PROFILE['bar_cross']['search_distance']+.1
    velocity, note = fake.approach(9.0)
    assert note == 'BARRA_NAO_ENCONTRADA' and velocity == (0.0, 0.0, 0.0, 0.0)


def test_reaching_the_standoff_records_the_entry_height_and_climbs():
    fake = settled(node(stage='approach'))
    velocity, note = fake.approach(PROFILE['bar_cross']['standoff'])
    assert fake.stage == 'climb' and note == 'PRONTO_PARA_SUBIR'
    assert fake.entry_altitude == pytest.approx(1.6)
    assert fake.blocked_at == pytest.approx(PROFILE['bar_cross']['standoff'])


def test_the_standoff_keeps_the_shield_out_of_the_manoeuvre():
    """Parado, o escudo veta quando o minimo global nao passa de
    parada(v)+raio. Se o standoff ficasse abaixo disso, a subida seria
    recusada junto — e o veiculo ficaria propondo contra um veto, sem
    ninguem conseguir dizer por que."""
    shield = PROFILE['safety_shield']
    needed = stopping_distance(0.0, shield['latency'], shield['deceleration'],
                               shield['margin'])+shield['radius']
    assert PROFILE['bar_cross']['standoff'] > needed
    # E a aproximacao tambem nao pode exigir mais espaco do que o standoff da.
    speed = PROFILE['bar_cross']['approach_speed']
    moving = stopping_distance(speed, shield['latency'], shield['deceleration'],
                               shield['margin'])+shield['radius']
    assert PROFILE['bar_cross']['standoff'] > moving


# ---- subida -------------------------------------------------------------

def test_an_open_corridor_proves_nothing_if_it_was_never_blocked():
    """'Aberto' so quer dizer alguma coisa contra a distancia em que a barra
    fechava o caminho. Sem essa referencia o no continua subindo."""
    fake = node(stage='climb', blocked_at=None)
    velocity, note = fake.climb(9.0)
    assert fake.stage == 'climb' and note == 'SUBINDO_AGUARDANDO_CONSENSO'
    assert velocity[2] == pytest.approx(PROFILE['bar_cross']['climb_speed'])


def test_lidar_clearance_alone_does_not_end_the_climb():
    fake = settled(node(stage='climb', blocked_at=0.8))
    velocity, note = fake.climb(0.8+PROFILE['bar_cross']['clear_margin']+.1)
    assert fake.stage == 'climb' and note == 'SUBINDO_AGUARDANDO_CONSENSO'
    assert velocity[2] > 0


def test_a_measured_bar_top_must_also_be_cleared_before_advancing():
    """Quando a camera mediu o topo, ele conta junto: o LiDAR diz que o plano
    da varredura passou, e a cota diz que o corpo passou com folga."""
    fake = settled(node(stage='climb', blocked_at=0.8, bar_top_z=1.63))
    fake.odom.pose.pose.position.z = 1.70     # so 0.07 acima do topo
    velocity, note = fake.climb(5.0)
    assert fake.stage == 'climb' and note == 'SUBINDO_CONTRADICAO'
    fake = settled(node(stage='climb', blocked_at=0.8, bar_top_z=1.63))
    fake.odom.pose.pose.position.z = 1.63+PROFILE['bar_cross']['vertical_clearance']+.01
    velocity, note = fake.climb(5.0)
    assert fake.stage == 'over'
    assert note == 'CONSENSO_2_DE_3'


def visual_clear(fake, stamp=9.8):
    fake.bar = {'class': 'red', 'range_m': None}
    fake.bar_at = time.monotonic()
    fake.bar_tracking_state = 'CLEARED_VISUAL'
    fake.visual_clear_stamp = stamp
    return fake


def test_visual_plus_lidar_releases_without_a_measured_top():
    fake = settled(visual_clear(node(stage='climb', blocked_at=.8)))
    velocity, note = fake.climb(.8+PROFILE['bar_cross']['clear_margin']+.1)
    assert fake.stage == 'over' and note == 'CONSENSO_2_DE_3'


def test_visual_plus_odometry_releases_when_lidar_is_unavailable():
    fake = settled(visual_clear(node(stage='climb', blocked_at=.8,
                                     bar_top_z=1.5)))
    fake.odom.pose.pose.position.z = 1.5+PROFILE['bar_cross']['vertical_clearance']+.1
    velocity, note = fake.climb(None)
    assert fake.stage == 'over' and note == 'CONSENSO_2_DE_3'


def test_lidar_plus_odometry_releases_when_visual_is_unknown():
    fake = settled(node(stage='climb', blocked_at=.8, bar_top_z=1.5))
    fake.odom.pose.pose.position.z = 1.5+PROFILE['bar_cross']['vertical_clearance']+.1
    velocity, note = fake.climb(.8+PROFILE['bar_cross']['clear_margin']+.1)
    assert fake.stage == 'over' and note == 'CONSENSO_2_DE_3'


def test_fresh_contradictory_visual_track_blocks_two_other_clearances():
    fake = settled(node(stage='climb', blocked_at=.8, bar_top_z=1.5,
                        bar={'class': 'red', 'range_m': None},
                        bar_at=time.monotonic(), bar_tracking_state='TRACKED'))
    fake.odom.pose.pose.position.z = 2.0
    velocity, note = fake.climb(5.0)
    assert fake.stage == 'climb' and note == 'SUBINDO_CONTRADICAO'
    assert fake.last_clearance_evidence['contradictory'] == ['visual']


def test_clearance_consensus_exposes_its_reason():
    allowed, reason, positive, contradictory = clearance_consensus(True, True, None)
    assert allowed and reason == 'consenso:visual+lidar'
    assert positive == ['visual', 'lidar'] and not contradictory
    allowed, reason, _, contradictory = clearance_consensus(True, True, False)
    assert not allowed and contradictory == ['odom'] and reason == 'contradicao:odom'


def test_the_climb_gives_up_below_the_ceiling_so_the_shield_never_has_to():
    cfg = PROFILE['bar_cross']
    fake = node(stage='climb', blocked_at=0.8)
    fake.odom.pose.pose.position.z = cfg['max_altitude']-cfg['ceiling_margin']
    velocity, note = fake.climb(0.8)
    assert note == 'TETO_SEM_LIBERAR' and velocity == (0.0, 0.0, 0.0, 0.0)
    assert fake.abort == 'TETO_SEM_LIBERAR'


def test_the_climb_never_asks_for_more_than_the_shield_allows():
    assert PROFILE['bar_cross']['climb_speed'] <= PROFILE['safety_shield']['max_climb_rate']
    assert PROFILE['bar_cross']['max_altitude'] <= PROFILE['safety_shield']['max_altitude']


# ---- passagem e descida -------------------------------------------------

def test_losing_height_over_the_bar_climbs_again_before_advancing():
    fake = node(stage='over', blocked_at=0.8)
    velocity, note = fake.over(0.9)
    assert fake.stage == 'climb' and note == 'CAMINHO_FECHOU'
    assert velocity == (0.0, 0.0, 0.0, 0.0)


def test_advancing_the_full_distance_starts_the_descent():
    fake = node(stage='over', blocked_at=0.8)
    fake.odom.pose.pose.position.x = PROFILE['bar_cross']['over_distance']+.01
    velocity, note = fake.over(9.0)
    assert fake.stage == 'descend' and note == 'PASSOU'


def test_the_over_distance_puts_the_whole_vehicle_past_the_bar():
    cfg, shield = PROFILE['bar_cross'], PROFILE['safety_shield']
    assert cfg['over_distance'] > cfg['standoff']+shield['radius']


def test_the_descent_returns_to_the_height_the_climb_started_from():
    fake = node(stage='descend', entry_altitude=1.6)
    fake.odom.pose.pose.position.z = 2.0
    velocity, note = fake.descend(9.0)
    assert note == 'DESCENDO' and velocity[2] < 0
    assert abs(velocity[2]) <= PROFILE['bar_cross']['descend_speed']
    fake.odom.pose.pose.position.z = 1.65
    fake.descend(9.0)
    assert fake.stage == 'done'


def test_the_corridor_the_behaviour_reads_starts_at_the_vehicle_radius():
    """Zero metro nao e obstaculo: e um eco ao lado do veiculo. Medido em voo,
    191 de 802 ticks liam abaixo de 0.3 m e 20% pulavam mais de 0.5 m entre
    ticks vizinhos — e cada decisao lendo um numero que pisca faz a mesma
    missao tomar caminhos diferentes a cada execucao."""
    import numpy as np
    from imav_autonomy.safety.corridor import clearance
    rente = np.array([[0.04, 0.23]])
    assert clearance(rente, 1.0, 0.0, 0.23) == pytest.approx(0.04), (
        'o escudo continua contando o que esta rente, como o ADR 0014 quis')
    assert clearance(rente, 1.0, 0.0, 0.23, start=0.23) == math.inf
    fonte = (ROOT/'src/imav_autonomy/imav_autonomy/precision/bar_cross.py').read_text()
    assert "start=self.settings['corridor_radius']" in fonte


def test_the_corridor_the_behaviour_reads_is_never_narrower_than_the_shield():
    """Corredor mais estreito declararia livre o que o escudo ainda veta, e o
    veiculo avancaria contra o veto ate estourar o estagio."""
    assert (PROFILE['bar_cross']['corridor_radius']
            >= PROFILE['safety_shield']['radius'])


# ---- percepcao ----------------------------------------------------------

def test_the_highest_bar_is_the_one_kept_and_its_top_is_remembered():
    fake = node()
    fake.on_bars(NS(data=json.dumps({
        'schema_version': 1, 'frame_id': 'odom', 'stamp': 9.5,
        'bars': [{'class': 'red', 'range_m': 1.2, 'top_point': [4.0, 0.0, 1.62]},
                 {'class': 'red', 'range_m': 1.2, 'top_point': [4.0, 0.0, 1.0]}]})))
    assert fake.bar['top_point'][2] == 1.62 and fake.bar_top_z == 1.62


def test_a_bar_without_a_measured_point_leaves_the_height_unknown():
    fake = node()
    fake.on_bars(NS(data=json.dumps({
        'schema_version': 1, 'frame_id': 'odom', 'stamp': 9.5,
        'bars': [{'class': 'red', 'range_m': None, 'top_point': None}]})))
    assert fake.fresh_bar() and fake.bar_top_z is None


def test_the_detector_only_wakes_up_after_the_gate_in_the_sequence_profile():
    """Procurar barra durante a travessia do portao nao serve para nada — o
    comportamento esta calado ate o bastao — e custa: 44 ms por quadro viraram
    81 ms. O perfil da sequencia liga o detector pelo mesmo bastao."""
    import yaml
    profile = yaml.safe_load((ROOT/'src/imav_bringup/config/profiles'
                              /'sim_m1_gps_bar.yaml').read_text())
    assert profile['perception']['bars_after_gate'] is True
    base = yaml.safe_load((ROOT/'src/imav_bringup/config/profiles/base.yaml').read_text())
    assert base['perception']['bars_after_gate'] is False, (
        'o padrao tem de continuar sempre ligado: um perfil sem o '
        'comportamento de portao nunca receberia o bastao')
