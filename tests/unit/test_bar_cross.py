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
from imav_autonomy.precision.bar_cross import BarCross

PROFILE = yaml.safe_load((ROOT/'src/imav_bringup/config/profiles/base.yaml').read_text())
METHODS = ('behave', 'approach', 'climb', 'over', 'descend', 'advance', 'hold',
           'blocking_class', 'seek_blue', 'duck', 'under', 'recover',
           'lateral_error', 'hold_lateral', 'gap_centre', 'red_ahead',
           'blue_ahead', 'ground_clearance',
           'give_up', 'baton', 'fresh_bar', 'altitude', 'travelled',
           'mark_origin', 'on_bars', 'on_window', 'enable')


def node(stage='waiting', stop='done', ahead=math.inf, **changes):
    fake = NS(settings=dict(PROFILE['bar_cross']), stop_stage=stop, stage=stage,
              entered=time.monotonic(), enabled=True, abort=None, completed=[],
              stable_since=None, blocked_at=None, entry_altitude=None,
              height=1.20, height_at=time.monotonic(), blue_range=None,
              blue_found_at=None, blue_bottom=None, bar_bottom_z=None,
              corridor_at_entry=None, pending=None, scan=None,
              cruise_altitude=None,
              scan_at=-math.inf,
              lateral_origin=None,
              stage_origin=((0., 0.), (1., 0.)), bar=None, bar_at=-math.inf,
              bar_stamp=-math.inf, bar_top_z=None, baton_at=-math.inf,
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
                                       'completed_stages': ['align', 'approach']})))
    assert not fake.baton()
    fake.on_window(NS(data=json.dumps({'stage': 'done',
                                       'completed_stages': ['align', 'approach',
                                                            'traverse']})))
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
    fake = node(stage='approach')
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
    assert fake.stage == 'climb' and note == 'SUBINDO'
    assert velocity[2] == pytest.approx(PROFILE['bar_cross']['climb_speed'])


def test_the_corridor_opening_past_the_bar_ends_the_climb():
    fake = settled(node(stage='climb', blocked_at=0.8))
    velocity, note = fake.climb(0.8+PROFILE['bar_cross']['clear_margin']+.1)
    assert fake.stage == 'over' and note == 'CAMINHO_ABERTO'


def test_a_measured_bar_top_must_also_be_cleared_before_advancing():
    """Quando a camera mediu o topo, ele conta junto: o LiDAR diz que o plano
    da varredura passou, e a cota diz que o corpo passou com folga."""
    fake = settled(node(stage='climb', blocked_at=0.8, bar_top_z=1.63))
    fake.odom.pose.pose.position.z = 1.70     # so 0.07 acima do topo
    velocity, note = fake.climb(5.0)
    assert fake.stage == 'climb' and note == 'SUBINDO_ATE_A_FOLGA'
    fake = settled(node(stage='climb', blocked_at=0.8, bar_top_z=1.63))
    fake.odom.pose.pose.position.z = 1.63+PROFILE['bar_cross']['vertical_clearance']+.01
    fake.climb(5.0)
    assert fake.stage == 'over'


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
    assert fake.stage == 'seek_blue', (
        'depois da barra vermelha vem a procura pelas azuis, descendo')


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


# ---- passagem por baixo das barras azuis --------------------------------

def azul(alcance=0.90, base=None):
    d = {'class': 'blue', 'range_m': alcance}
    if base is not None:
        d['bottom_point'] = [5.35, 0.0, base]
    return d


def test_the_search_for_the_blue_bars_descends_and_never_advances():
    """Procurar avancando na altura de cruzeiro levou o veiculo a passar por
    **cima** das duas barras azuis: medido em voo, 799 ticks sem a camera ver
    barra nenhuma enquanto ele andava 1.54 m e cruzava os planos de 5.35 e
    5.65 a 1.69 m de altura, com as barras em 0.80 m.

    A causa e de regime: da altura de cruzeiro a camera olha as barras de
    cima, onde o ADR 0016 mediu 38%; descendo, ela as ve de frente, onde
    mediu 93%.
    """
    fake = node(stage='seek_blue', height=1.20)
    velocity, note = fake.seek_blue(9.0)
    assert note == 'PROCURANDO_AZUL'
    assert velocity[0] == 0.0, 'avancar procurando passa por cima das barras'
    assert velocity[2] == pytest.approx(-PROFILE['bar_cross']['duck_speed'])


def test_the_lidar_cannot_mark_the_height_of_the_blue_bars():
    """Ele nao distingue barra de poste, e os postes vao de 0 a 1.5 m: estao
    no plano da varredura em qualquer altura. Medido em voo, o corredor
    fechou nos postes, o comportamento gravou a propria altitude de 1.23 m
    como se fosse a da barra, desceu 0.30 m abaixo disso e passou por cima
    das barras, que estavam em 0.8 m."""
    fake = node(stage='seek_blue', height=1.20)
    velocity, note = fake.seek_blue(0.5)          # corredor fechado: os postes
    assert fake.stage == 'seek_blue' and note == 'PROCURANDO_AZUL'
    assert fake.blue_bottom is None


def test_the_camera_measures_the_edge_and_only_it_marks_the_height():
    cfg = PROFILE['bar_cross']
    fake = node(stage='seek_blue', height=1.20, bar=azul(0.9),
                bar_at=time.monotonic(), bar_bottom_z=0.50)
    fake.odom.pose.pose.position.z = 1.30
    velocity, note = fake.seek_blue(9.0)
    assert fake.stage == 'duck' and note == 'AZUL_PELA_CAMERA'
    assert fake.blue_bottom == pytest.approx(0.50)


def test_an_edge_at_the_vehicle_own_height_is_not_something_to_duck_under():
    """Uma borda na altura do proprio veiculo nao e coisa de passar por
    baixo, e foi exatamente o que o LiDAR fazia acreditar."""
    fake = node(stage='seek_blue', height=1.20, bar=azul(0.9),
                bar_at=time.monotonic(), bar_bottom_z=1.23)
    fake.odom.pose.pose.position.z = 1.30
    velocity, note = fake.seek_blue(9.0)
    assert fake.stage == 'seek_blue' and note == 'PROCURANDO_AZUL'


def test_the_search_gives_up_at_the_floor_instead_of_pushing_against_the_veto():
    fake = node(stage='seek_blue', height=PROFILE['bar_cross']['floor_guard'],
                corridor_at_entry=9.0)
    velocity, note = fake.seek_blue(9.0)
    assert note == 'AZUL_NAO_ENCONTRADA' and velocity == (0.0, 0.0, 0.0, 0.0)


def test_the_floor_guard_stays_above_the_shield_descent_veto():
    from imav_autonomy.safety.braking_model import stopping_distance
    cfg, shield = PROFILE['bar_cross'], PROFILE['safety_shield']
    piso = stopping_distance(cfg['duck_speed'], shield['latency'],
                             shield['deceleration'], shield['margin'])+shield['radius']
    assert cfg['floor_guard'] > piso


def test_the_duck_goes_further_below_where_the_bar_was_found():
    cfg = PROFILE['bar_cross']
    fake = node(stage='duck', blue_range=0.9, blue_bottom=0.62, height=0.95)
    fake.odom.pose.pose.position.z = 0.62
    velocity, note = fake.duck(0.9)
    assert note == 'ABAIXANDO' and velocity[2] == pytest.approx(-cfg['duck_speed'])


def test_without_a_recent_rangefinder_reading_it_does_not_descend():
    fake = node(stage='duck', blue_range=0.9, blue_bottom=0.62, height=0.95)
    fake.height_at = time.monotonic()-PROFILE['bar_cross']['range_max_age']-.1
    velocity, note = fake.duck(9.0)
    assert note == 'SEM_RANGEFINDER' and velocity == (0.0, 0.0, 0.0, 0.0)


def test_the_under_passage_does_not_wait_for_a_corridor_that_never_reopens():
    """Por cima da barra vermelha o corredor reabria porque o caminho
    descortinava o fundo do hall. Por baixo das azuis os postes ficam na
    mesma distancia que as barras e o veiculo passa **entre** eles: eles
    nunca saem do corredor.

    Medido em voo: o veiculo desceu ate a altura certa, no meio entre o chao
    e a barra, e ficou 545 ticks parado esperando o corredor passar de 2.05 m
    enquanto lia 0.98 m em 308 de 327 leituras, em qualquer altura."""
    cfg = PROFILE['bar_cross']
    def baixo():
        f = settled(node(stage='duck', blue_range=0.9, blue_bottom=0.62, height=0.90))
        f.odom.pose.pose.position.z = 0.62-cfg['duck_clearance']-.01
        return f
    fake = baixo()
    velocity, note = fake.duck(0.98)          # postes, e nao caminho fechado
    assert fake.stage == 'under' and note == 'ALTURA_DE_PASSAGEM'


#: Base da barra azul acima do chao, do asset da arena: cilindros de r=0.025
#: em z=0.80, com o piso em 0.133.
BASE_AZUL = 0.642


def test_the_duck_clearance_fits_between_the_bar_and_the_shield_floor():
    """A camera mede a **borda de baixo**, entao o que falta descer e a meia
    altura do veiculo mais margem — e nao um valor generoso qualquer.

    Medido em voo: com 0.30 m o alvo caia em 0.342 m do chao, abaixo do piso
    de 0.40 m que o escudo impoe, e a propria conferencia de viabilidade
    recusava a manobra com `ALTURA_NAO_CABE`. O aperto vem dos dois lados.
    """
    cfg, veiculo = PROFILE['bar_cross'], PROFILE['vehicle']
    meia = veiculo['envelope_height']/2
    assert cfg['duck_clearance'] > meia, 'o corpo nao passaria'
    alvo = BASE_AZUL-cfg['duck_clearance']
    assert alvo > cfg['floor_guard'], 'o alvo fica abaixo do piso e a manobra e recusada'
    assert alvo+meia < BASE_AZUL, 'o topo do veiculo raspa a barra'


def test_the_passage_underneath_is_committed_like_the_one_above():
    cfg = PROFILE['bar_cross']
    fake = node(stage='under')
    velocity, note = fake.under(9.0)
    assert note == 'PASSANDO_EMBAIXO'
    assert velocity[0] == pytest.approx(cfg['crossing_speed'])
    fake.odom.pose.pose.position.x = cfg['under_distance']+.01
    fake.under(9.0)
    assert fake.stage == 'recover'


def test_the_under_distance_clears_both_blue_bars():
    """As duas barras ficam a 0.30 m uma da outra; parar entre elas seria
    subir com o veiculo ainda sob a segunda."""
    cfg, shield = PROFILE['bar_cross'], PROFILE['safety_shield']
    assert cfg['under_distance'] >= cfg['standoff']+0.30+shield['radius']


def test_the_recovery_climbs_back_and_never_exceeds_the_shield_rate():
    fake = node(stage='recover', entry_altitude=1.60)
    fake.odom.pose.pose.position.z = 0.60
    velocity, note = fake.recover(9.0)
    assert note == 'SUBINDO_DE_VOLTA' and velocity[2] > 0
    assert velocity[2] <= PROFILE['safety_shield']['max_climb_rate']
    fake.odom.pose.pose.position.z = 1.57
    fake.recover(9.0)
    assert fake.stage == 'done'


def test_the_behaviour_holds_the_lateral_line_it_inherited():
    """Medido em tres voos, a margem lateral no plano da barra vermelha foi
    +130 mm, +67 mm e **-89 mm** — no terceiro o envelope do veiculo invadiu
    o poste. Propor `vy = 0` em tudo nao segurava a deriva."""
    cfg = PROFILE['bar_cross']
    fake = node(stage='over', lateral_origin=(0.0, 0.0, 0.0))
    fake.odom.pose.pose.position.y = -0.20      # derivou para a direita da linha
    assert fake.lateral_error() == pytest.approx(-0.20)
    assert fake.hold_lateral() == pytest.approx(min(cfg['lateral_gain']*0.20,
                                                    cfg['max_lateral_speed']))
    velocity, note = fake.behave()
    assert note == 'PASSANDO' and velocity[1] > 0, 'a correcao entra em todo estagio'


def test_advancing_along_the_line_is_not_lateral_error():
    """Decompor pelo rumo **atual** mistura a distancia percorrida dentro do
    desvio: medido em voo, `lateral_error` chegou a -5.73 m depois de alguns
    metros de avanco, a correcao saturou o voo inteiro e levou o veiculo para
    cima do poste da barra vermelha, cruzado em y = -0.811 com o poste em
    -0.75."""
    fake = node(stage='over', lateral_origin=(0.0, 0.0, 0.0))
    fake.odom.pose.pose.position.x = 5.0        # andou 5 m na linha
    assert fake.lateral_error() == pytest.approx(0.0)
    assert fake.hold_lateral() == pytest.approx(0.0)
    q = fake.odom.pose.pose.orientation
    q.z, q.w = math.sin(.25), math.cos(.25)     # guinou depois
    assert fake.lateral_error() == pytest.approx(0.0), (
        'a linha e a de quando foi capturada, nao a do instante')


def test_without_a_line_there_is_no_lateral_correction():
    fake = node(stage='over', lateral_origin=None)
    assert fake.lateral_error() is None and fake.hold_lateral() == 0.0


def test_the_lateral_correction_never_exceeds_what_the_shield_accepts():
    assert (PROFILE['bar_cross']['max_lateral_speed']
            <= PROFILE['safety_shield']['max_speed'])


def test_the_height_where_the_bar_was_seen_is_not_the_height_of_the_bar():
    """Medido em voo: a camera achou a barra com o veiculo a 1.44 m do chao,
    o comportamento gravou **essa** altura como se fosse a da barra, desceu
    0.30 m abaixo dela e passou 0.50 m por cima das barras, que estavam a
    0.64 m do chao. As duas alturas nao tem relacao."""
    fonte = (ROOT/'src/imav_autonomy/imav_autonomy/precision/bar_cross.py').read_text()
    corpo = fonte[fonte.index('def seek_blue('):fonte.index('def duck(')]
    assert 'self.blue_bottom = base' in corpo, 'a camera marca pela borda medida'
    assert 'self.altitude()' in corpo and 'duck_clearance' in corpo, (
        'a borda tem de estar abaixo do veiculo com a folga da manobra')
    alvo = fonte[fonte.index('def duck('):fonte.index('def under(')]
    assert 'self.blue_bottom-' in alvo and 'blue_found_at' not in alvo


def test_a_rangefinder_jump_needs_two_confirmations():
    """Medido em voo, leituras de 0.09 m no meio de leituras de 1.30 m. Uma
    confirmacao so nao bastou: elas apareciam em pares."""
    from types import SimpleNamespace as N
    fake = node(stage='duck', height=1.30)
    fake.pending = None
    leitura = lambda v: N(range=v, min_range=0.05, max_range=10.0)
    for _ in range(2):
        MethodType(BarCross.on_range, fake)(leitura(0.09))
        assert fake.height == pytest.approx(1.30), 'dois saltos ainda nao sao verdade'
    MethodType(BarCross.on_range, fake)(leitura(0.09))
    assert fake.height == pytest.approx(0.09), 'tres seguidas sao descida real'


def test_the_duck_stops_descending_while_it_confirms():
    """Continuar descendo durante o dwell de 0.5 s custa 7.5 cm a 0.15 m/s.
    Medido em voo, isso bastou para furar o piso de 0.40 m antes de a
    confirmacao fechar: o veiculo chegava na altura certa, `CHAO_ANTES_DA_
    ALTURA`, e pousava."""
    cfg = PROFILE['bar_cross']
    fake = node(stage='duck', blue_range=0.9, blue_bottom=0.56, height=0.46)
    fake.odom.pose.pose.position.z = 0.56-cfg['duck_clearance']-.01
    velocity, note = fake.duck(0.98)
    assert note == 'CONFIRMANDO_ALTURA'
    assert velocity[2] == 0.0, 'no alvo nao se desce mais'
    fake.stable_since = time.monotonic()-cfg['clear_dwell']-.1
    velocity, note = fake.duck(0.98)
    assert fake.stage == 'under' and note == 'ALTURA_DE_PASSAGEM'


def test_a_target_below_the_shield_floor_is_refused_before_the_descent():
    """Perguntar antes de gastar a descida inteira para descobrir que nao
    cabe. O deslocamento entre odom e rangefinder e medido no instante, com
    os dois olhando para o mesmo momento."""
    cfg = PROFILE['bar_cross']
    fake = node(stage='duck', blue_range=0.9, blue_bottom=0.30, height=1.20)
    fake.odom.pose.pose.position.z = 1.20      # sem deslocamento entre os dois
    velocity, note = fake.duck(0.98)
    assert note == 'ALTURA_NAO_CABE' and fake.abort == 'ALTURA_NAO_CABE'


def test_the_gap_centre_is_the_middle_between_the_two_nearest_sides():
    """Passar **entre** dois postes exige estar entre eles. Medido em voo,
    saindo da janela em y=-0.43 com os postes em +-0.75, o poste da esquerda
    ficava a 0.32 m do veiculo e o escudo vetava o avanco a qualquer
    velocidade acima de 0.15 m/s."""
    import numpy as np
    from imav_autonomy.safety.corridor import gap_centre
    postes = np.array([[1.0, -0.32], [1.0, 1.18]])   # eixos do corpo
    assert gap_centre(postes, 2.0, 1.5) == pytest.approx(0.43)
    # Sem um dos lados nao ha vao definido, e inventar um centro e pior.
    assert gap_centre(np.array([[1.0, -0.32]]), 2.0, 1.5) is None
    assert gap_centre(np.empty((0, 2)), 2.0, 1.5) is None


def test_only_the_stages_that_pass_between_posts_centre_on_the_gap():
    """Por cima da barra vermelha o veiculo voa a 2.1 m, acima dos postes de
    2.0 m: eles nem existem para o LiDAR, e a linha herdada da janela serve."""
    from imav_autonomy.precision.bar_cross import BETWEEN_POSTS
    assert BETWEEN_POSTS == ('seek_blue', 'duck', 'under')
    fake = node(stage='over', lateral_origin=(0.0, 0.0, 0.0))
    fake.odom.pose.pose.position.y = -0.20
    fake.gap_centre = lambda: 0.43
    assert fake.hold_lateral() == pytest.approx(min(PROFILE['bar_cross']['lateral_gain']*0.20,
                                                    PROFILE['bar_cross']['max_lateral_speed']))
    fake.stage = 'under'
    assert fake.hold_lateral() == pytest.approx(min(PROFILE['bar_cross']['lateral_gain']*0.43,
                                                    PROFILE['bar_cross']['max_lateral_speed']))


def test_without_a_measured_gap_it_falls_back_to_holding_the_line():
    fake = node(stage='under', lateral_origin=(0.0, 0.0, 0.0))
    fake.odom.pose.pose.position.y = -0.20
    fake.gap_centre = lambda: None
    assert fake.hold_lateral() > 0


def test_the_camera_also_finds_the_red_bar_when_the_lidar_looks_under_it():
    """Medido em voo: o veiculo afundou de 1.667 m para 1.03 m entre a janela
    e a barra, e a 1.03 m o plano da varredura passa **por baixo** da barra,
    que fica em 1.57-1.63. O corredor lia 3.77 m, limpo, o comportamento
    concluiu que nao havia barra, avancou procurando e entrou nela.

    E o regime em que a camera e forte: 93% com ela na altura da barra ou
    abaixo (ADR 0016)."""
    cfg = PROFILE['bar_cross']
    vermelha = {'class': 'red', 'range_m': 1.20}
    fake = node(stage='approach', bar=vermelha, bar_at=time.monotonic())
    velocity, note = fake.approach(3.77)          # corredor limpo, por baixo
    assert note != 'PROCURANDO', 'a camera viu; nao ha o que procurar'
    assert fake.blocked_at == pytest.approx(1.20), 'o alcance vale o da camera'
    # Sem nenhum dos dois, ai sim procura.
    fake = node(stage='approach')
    velocity, note = fake.approach(3.77)
    assert note == 'PROCURANDO'


def test_the_approach_holds_the_altitude_it_started_from():
    """Afundar 0.64 m entre a janela e a barra tirou o veiculo do plano em
    que o LiDAR a enxerga."""
    cfg = PROFILE['bar_cross']
    fake = node(stage='approach', cruise_altitude=1.60, baton_at=time.monotonic())
    fake.odom.pose.pose.position.z = 1.20
    velocity, note = fake.behave()
    assert velocity[2] > 0, 'afundou: tem de voltar'
    assert velocity[2] <= cfg['climb_speed']
    fake.odom.pose.pose.position.z = 1.60
    velocity, note = fake.behave()
    assert velocity[2] == pytest.approx(0.0)


def test_only_the_approach_holds_altitude_other_stages_own_their_vz():
    fonte = (ROOT/'src/imav_autonomy/imav_autonomy/precision/bar_cross.py').read_text()
    assert "if self.stage == 'approach' and self.cruise_altitude is not None:" in fonte


def test_close_enough_is_enough_there_is_no_dwell_on_an_exact_distance():
    """Exigir assentar dentro de 0.10 m por 0.5 s criou uma classe inteira de
    travamento: voando rente a altura da barra, o plano da varredura raspa a
    borda dela, a leitura pisca entre 0.8 m e 3.7 m e o erro nunca assenta.
    Medido, 802 ticks em `approach` sem fechar, e o veiculo raspou a barra."""
    cfg = PROFILE['bar_cross']
    fake = node(stage='approach')          # sem dwell acumulado
    assert fake.stable_since is None
    fake.approach(cfg['standoff'])
    assert fake.stage == 'climb', 'perto o bastante basta, na primeira leitura'
    # E longe continua sendo aproximar.
    fake = node(stage='approach')
    velocity, note = fake.approach(cfg['standoff']+1.0)
    assert fake.stage == 'approach' and note == 'APROXIMANDO' and velocity[0] > 0
