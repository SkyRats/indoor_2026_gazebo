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
#: Arena cotada (ADR 0022): postes frontais em y=+-frame_width/2 (0.375, raio
#: 0.05), poste de tras 1.0 m atras no centro, travessa a 0.461, diagonal do
#: poste baixo (0.922) ao alto do outro.
HALF = PROFILE['frame_width']/2
POST_INNER, BACK_POST_EDGE, DEPTH, RADIUS = HALF-0.05, 0.05, 1.0, 0.05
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
              range_min=.1, range_max=12., header=NS(frame_id='base_link'))


def frame_points(x=1.5, centre=0., back=True):
    posts = [(x, centre+HALF), (x, centre-HALF)]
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
    width = 2*HALF
    x, centre, back = find_frame(frame_points(1.5, .1), width, 1.0, .15)
    assert x == pytest.approx(1.5) and centre == pytest.approx(.1) and back
    assert find_frame(frame_points(1.5, 0., back=False), width, 1.0, .15)[2] is False
    assert find_frame([(1.5, .75), (1.5, -.75)], width, 1.0, .15) is None, 'postes de janela a 1.5 m nao sao o quadro'
    assert find_frame([(1.5, HALF)], width, 1.0, .15) is None, 'um poste sozinho nao e quadro'


def test_the_passage_height_clears_the_crossbar_and_the_diagonal_on_its_worst_side():
    half = ENVELOPE['envelope_height']/2
    body_bottom = PROFILE['pass_height']-half
    body_top = PROFILE['pass_height']+half
    assert body_bottom-(CROSSBAR_Z+RADIUS) > .15
    # A diagonal so existe no plano frontal: do poste direito (y=-HALF, 0.922)
    # ao esquerdo (y=+HALF), a 45 graus. O plano frontal e cruzado a
    # entry_offset (esquerda positivo); o pior caso e o P lateral errar 6 cm
    # para a direita (runs 20260913T204725 e 211251).
    y_worst = PROFILE['entry_offset']-.06
    diag_at_entry = DIAG_LOW_Z+(HALF+y_worst)
    assert diag_at_entry-RADIUS-body_top > .12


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
    """Desde o estagio `recentre`, `pass_` nao entrega mais direto: `ATRAVESSOU`
    avanca para `recentre` (a volta ate a linha central do quadro), e so o
    `recentre` entrega. O comportamento do `recentre` propriamente dito esta
    nos testes abaixo."""
    p = policy('pass', x=PROFILE['standoff'], centre=-PROFILE['entry_offset'])   # postes a frente, ja na entrada
    p.side, p.course = 1, ((5.5, 0.), (1., 0.))
    velocity, note = p.pass_(3.0)
    assert note == 'ATRAVESSANDO_POSTES' and velocity[0] == PROFILE['crossing_speed']
    assert abs(velocity[1]) < 5e-3, 'no standoff a deriva ainda nao comecou'
    p.odom = odom_at(5.5+PROFILE['standoff'])                                  # no plano frontal
    p.scan = scan_of([(0.0, HALF-PROFILE['entry_offset']), (0.0, -HALF-PROFILE['entry_offset']), (1.0, -PROFILE['entry_offset'])])
    velocity, note = p.pass_(3.0)
    # Arena cotada (ADR 0022): no plano frontal a deriva ainda NAO comecou —
    # os postes a 0.75 m nao deixam sair do eixo antes de passar por eles.
    assert note == 'ATRAVESSANDO_POSTE_DE_TRAS' and abs(velocity[1]) < 5e-3, 'no plano frontal, centrado'
    from imav_autonomy.precision.tube_pass_policy import DRIFT_START_M, DRIFT_END_M
    p.odom = odom_at(5.5+PROFILE['standoff']+(DRIFT_START_M+DRIFT_END_M)/2)   # meio da janela de deriva
    p.scan = scan_of([(-(DRIFT_START_M+DRIFT_END_M)/2, HALF), (-(DRIFT_START_M+DRIFT_END_M)/2, -HALF), (1.0-(DRIFT_START_M+DRIFT_END_M)/2, 0.)])
    velocity, note = p.pass_(3.0)
    assert velocity[1] > 0, 'meio caminho da deriva, pelo poste de tras'
    p.odom = odom_at(5.5+PROFILE['standoff']+DRIFT_END_M+.05)               # deriva completa
    p.scan = scan_of([])
    velocity, note = p.pass_(3.0)
    assert note == 'ATRAVESSANDO_ODOM' and velocity[1] > 0
    p.odom.pose.pose.position.y = PROFILE['exit_offset']-PROFILE['entry_offset']
    velocity, note = p.pass_(3.0)
    assert abs(velocity[1]) < 1e-6, 'na lateral de saida a deriva para'
    p.odom = odom_at(5.5+PROFILE['pass_distance']+.01, y=.28)
    velocity, note = p.pass_(3.0)
    assert note == 'ATRAVESSOU' and p.stage == 'recentre' and 'pass' in p.completed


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
    # `recentre`, entre `pass` e `done`: a volta a linha central do quadro
    # antes de entregar (ADR 0019, paragrafo "Recentro apos os tubos").
    assert STAGES == ('waiting', 'approach', 'pass', 'recentre', 'done')


def test_recentre_corrects_only_laterally_towards_the_remembered_centre_line():
    """Depois de `ATRAVESSOU` o veiculo esta a `exit_offset` a esquerda do eixo
    do quadro (gravado por `mark_centre_line` ao entrar em `pass`); `recentre`
    so mexe a lateral (`vx=0`) ate voltar a ele. A esquerda da linha central
    (erro positivo), a correcao vai para a direita: `vy` negativo."""
    p = policy('recentre')
    p.completed = ['approach', 'pass']
    p.centre_line = ((5.5, 0.), (1., 0.))          # linha central: eixo x, y=0
    p.odom = odom_at(6.0, y=.3)                    # 0.3 m a esquerda dela
    velocity, note = p.recentre(math.inf)
    assert note == 'RECENTRANDO'
    assert velocity[0] == 0.0, 'so lateral: o avanco ja terminou em pass_distance'
    assert velocity[1] < 0.0, 'a esquerda da linha: corrige para a direita'


def test_recentre_completes_once_within_tolerance_and_stopped():
    """So fecha com o desvio dentro de `recentre_tolerance` **e** a velocidade
    lateral medida (odom) abaixo de 0.05 m/s parado o tempo do `clear_dwell`;
    so entao `advance('done')`, com `pass` e `recentre` ja em `completed_stages`."""
    p = policy('recentre')
    p.settings['exit_height'] = PROFILE['pass_height']   # ja na altura: so a lateral conta aqui
    p.completed = ['approach', 'pass']
    p.centre_line = ((5.5, 0.), (1., 0.))
    p.odom = odom_at(6.0, y=.02)                   # dentro dos 0.05 m de tolerancia
    settled(p)
    velocity, note = p.recentre(math.inf)
    assert note == 'RECENTRADO' and p.stage == 'done'
    assert 'pass' in p.completed and 'recentre' in p.completed
    assert p.behave() == (None, 'ENTREGUE')


def test_recentre_aims_at_the_offset_line_and_the_exit_height():
    """Arena cotada (ADR 0022): a janela 2 azul esta 0.35 m a direita do eixo do
    quadro e 1.6 m de altura, 1.0 m depois do poste de tras. `recentre` leva o
    veiculo a `recentre_offset` (aqui -0.35) e a `exit_height`, sem avancar."""
    p = policy('recentre')
    p.settings.update(recentre_offset=-.35, exit_height=1.4)
    p.completed = ['approach', 'pass']
    p.centre_line = ((5.5, 0.), (1., 0.))
    p.odom = odom_at(6.0, y=0.)                    # em cima do eixo: 0.35 a esquerda da linha pedida
    velocity, note = p.recentre(math.inf)
    assert note == 'RECENTRANDO' and velocity[0] == 0.0
    assert velocity[1] < 0.0, 'linha pedida a direita: corrige para a direita'
    assert velocity[2] > 0.0, 'exit_height 1.4 acima da pass_height 0.76: sobe'
    p.odom = odom_at(6.0, y=-.35)
    settled(p)
    velocity, note = p.recentre(math.inf)
    assert note == 'RECENTRANDO' and p.stage == 'recentre', 'na linha mas ainda baixo: nao entrega'
    p.height, p.height_at = 1.4, time.monotonic()
    p.stable_since = None
    settled(p)
    velocity, note = p.recentre(math.inf)
    assert note == 'RECENTRADO' and p.stage == 'done'


def test_recentre_does_not_finish_without_a_fresh_rangefinder():
    p = policy('recentre')
    p.settings['exit_height'] = PROFILE['pass_height']
    p.completed = ['approach', 'pass']
    p.centre_line = ((5.5, 0.), (1., 0.))
    p.odom = odom_at(6.0, y=0.)
    p.height_at = time.monotonic()-5.
    settled(p)
    velocity, note = p.recentre(math.inf)
    assert note == 'RECENTRANDO' and velocity[2] == 0.0 and p.stage == 'recentre'


def test_tubes_handover_complete_is_true_only_after_done():
    """`recentre` preserva `pass` em `completed_stages`, mas o bastao so vale
    com `stage == 'done'` — no meio do recentro o proximo comportamento nao
    pode assumir."""
    from imav_autonomy.precision.handover import tubes_handover_complete
    recentring = {'stage': 'recentre', 'abort': None, 'completed_stages': ['approach', 'pass']}
    assert not tubes_handover_complete(recentring)
    done = {'stage': 'done', 'abort': None, 'completed_stages': ['approach', 'pass', 'recentre']}
    assert tubes_handover_complete(done)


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
    x, centre, back = find_frame(points, 2*HALF, 1.0, .15)
    assert abs(x-1.2) < .1 and back
    assert find_frame([turned(1.2, HALF), turned(2.2, -HALF)], 2*HALF, 1.0, .15) is None, 'dois postes em diagonal nao sao o plano frontal'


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


# --- memoria do quadro: a estereo perde os postes antes do standoff (ADR 0020) ---

def test_a_frame_seen_while_waiting_is_remembered_in_odom_and_recalled_in_the_body():
    p = policy('waiting', x=2.0, centre=.1)
    p.odom = odom_at(5.0, y=-.2)
    assert p.behave() == (None, 'AGUARDANDO_BARRAS_AZUIS')
    assert p.memory is not None
    assert p.memory[0] == pytest.approx(7.0, abs=.01) and p.memory[1] == pytest.approx(-.1, abs=.01)
    p.odom = odom_at(6.4, y=.05)                                 # avancou 1.4 m e foi para a esquerda
    x, centre, back = p.recall()
    assert x == pytest.approx(.6, abs=.01) and centre == pytest.approx(-.15, abs=.01) and back is True


def test_the_memory_follows_the_vehicle_yaw():
    p = policy('waiting', x=2.0)
    p.odom = odom_at(5.0)
    p.measure_frame()
    p.odom = odom_at(6.0, yaw=math.radians(10))
    x, centre, _ = p.recall()
    assert x == pytest.approx(math.cos(math.radians(10)), abs=.01)
    assert centre == pytest.approx(-math.sin(math.radians(10)), abs=.01)


def test_approach_uses_the_remembered_frame_when_the_posts_leave_the_scan():
    """Run 20260914T020244: bastao a 0.53 m do plano, postes fora dos 70 graus da
    estereo, 1.09 m 'PROCURANDO' ate parar no poste de tras."""
    p = policy('waiting', x=2.0)
    p.odom = odom_at(5.0)
    p.measure_frame()
    p.stage = 'approach'
    p.odom = odom_at(6.47)
    p.mark_origin()
    p.scan = scan_of([(1.53, 0.)])                              # so o poste de tras
    velocity, note = p.approach(1.53)
    assert note.endswith('_MEMORIA') and note.startswith(('ALINHANDO', 'APROXIMANDO'))
    assert velocity[0] < 0, 'a 0.53 m do plano, ainda aquem do standoff: volta'
    assert velocity[1] > 0, 'e vai para a entrada, a esquerda'
    p.odom = odom_at(7.0-PROFILE['standoff'], y=PROFILE['entry_offset'])   # no standoff do plano lembrado (x=7.0)
    settled(p)
    velocity, note = p.approach(1.6)
    assert note == 'ALINHADO_NA_ENTRADA' and p.stage == 'pass'


def test_without_memory_the_blind_search_is_unchanged():
    p = policy()
    p.scan = scan_of([])
    assert p.memory is None
    assert p.approach(3.0)[1] == 'PROCURANDO'


def test_memory_behind_the_vehicle_is_not_a_frame_ahead():
    """Revisao 14/set (ADR 0020): antes, uma memoria atras do veiculo so era
    ignorada em `approach` (`recalled[0] > NEAR_M`); agora `recall()` a
    descarta de vez (`memory=None`) e a primeira nota vira MEMORIA_DESCARTADA
    (run 20260914T025237: memoria valia -3.79 m no handover e foi usada mesmo
    assim). So depois, sem memoria nenhuma, volta a ser PROCURANDO."""
    p = policy('waiting', x=1.0)
    p.odom = odom_at(5.0)
    p.measure_frame()
    p.stage = 'approach'
    p.odom = odom_at(6.2)                                        # ja passou o plano lembrado
    p.mark_origin()
    p.scan = scan_of([])
    assert p.approach(3.0)[1] == 'MEMORIA_DESCARTADA' and p.memory is None
    assert p.approach(3.0)[1] == 'PROCURANDO'


def test_remember_only_keeps_a_frame_ahead_within_search_distance():
    """Run 20260914T025237: a memoria gravada em `waiting` vinha de um par a
    frame_x=3.01, fora de search_distance (2.5 m) — os postes da janela/barra
    vermelha, nao os do quadro. `remember()` recusa quadro atras do veiculo ou
    alem de search_distance antes mesmo de guarda-lo."""
    p = policy('waiting')
    p.odom = odom_at(5.0)
    p.remember((-.1, 0., True))
    assert p.memory is None, 'atras do veiculo nao e esta aproximacao'
    p.remember((PROFILE['search_distance']+.1, 0., True))
    assert p.memory is None, 'alem de search_distance nao e mais procurado'
    p.remember((1.5, 0., True))
    assert p.memory is not None, 'a frente e dentro do alcance: vale'


def test_recall_discards_a_memory_that_fell_behind_after_travelling():
    """Revisao 14/set: um quadro visto a 3,0 m em `waiting` e, com o veiculo
    tendo andado 6 m, a memoria cai bem atras do corpo — `recall()` descarta
    (mesmo caso do run 20260914T025237, do lado de quem usa a memoria). A
    1,5 m a frente, sem ter andado, ela continua valendo."""
    p = policy('waiting')
    p.settings = dict(p.settings, search_distance=4.0)   # so para caber o quadro a 3.0 m nesta memoria de teste
    p.odom = odom_at(5.0)
    p.remember((3.0, 0., True))
    assert p.memory is not None
    p.odom = odom_at(11.0)                                # andou 6 m
    assert p.recall() is None and p.memory is None and p.memory_discarded
    q = policy('waiting')
    q.odom = odom_at(5.0)
    q.remember((1.5, 0., True))
    x, centre, back = q.recall()
    assert x == pytest.approx(1.5, abs=.01)


def test_a_lone_front_post_is_not_the_back_post():
    """Run 20260914T021720: a 0.5 m do plano so o poste esquerdo cabia na
    estereo; tomado por poste de tras, o "centro" puxou o veiculo para cima dele."""
    p = policy('waiting', x=2.0)
    p.odom = odom_at(5.0)
    p.measure_frame()                                            # lembra o quadro em x=7.0
    p.stage = 'pass'
    p.odom = odom_at(6.5, y=.2)
    p.scan = scan_of([(.5, .3)])                                 # so o poste frontal esquerdo
    assert p.find_back_post() is None
    assert p.lateral_reference()[1] == 'odom'
    p.scan = scan_of([(.5, .3), (1.5, -.2)])                     # e o de tras, onde a memoria o preve
    assert p.find_back_post() == pytest.approx((1.5, -.2), abs=.02)
    q = policy('pass', x=.5)
    q.memory = None
    q.scan = scan_of([(.5, .5), (.5, -.5)])                      # sem memoria: postes a +-0.5 nao sao o de tras
    assert q.find_back_post() is None


def test_a_second_pair_far_away_does_not_replace_the_remembered_frame():
    """Run 20260914T023305: a moldura da segunda janela, 2.7 m adiante, virou
    "quadro" na travessia e a memoria pulou para la."""
    p = policy('waiting', x=2.0)
    p.odom = odom_at(5.0)
    assert p.measure_frame() is not None
    p.stage = 'pass'
    p.odom = odom_at(6.4, y=.1)
    p.scan = scan_of(frame_points(2.7, centre=1.0, back=False))
    assert p.measure_frame() is None
    assert p.memory[0] == pytest.approx(7.0, abs=.02)
    p.scan = scan_of(frame_points(.6, centre=-.1))               # o mesmo quadro, visto de perto
    assert p.measure_frame() is not None


def test_before_the_pass_the_latest_sighting_replaces_a_false_first_pair():
    """Run 20260914T025237: um par falso visto cedo ficou como memoria e o
    quadro real, visto de 2.2 m, foi recusado por discordar dela."""
    p = policy('waiting', x=2.0, centre=.8)                      # par falso
    p.odom = odom_at(2.0)
    assert p.measure_frame() is not None
    p.odom = odom_at(4.8)
    p.scan = scan_of(frame_points(2.2))                          # o quadro real, em x=7.0
    assert p.measure_frame() is not None
    assert p.memory[0] == pytest.approx(7.0, abs=.02) and abs(p.memory[1]) < .02


# --- a diagonal nasce num poste frontal (run 20260919T200216) ---------------

def _arc(x, y_from, y_to, step=0.006):
    n = int(round(abs(y_to-y_from)/step))
    return [(x, y_from+(y_to-y_from)*i/n) for i in range(n+1)]


def test_a_front_post_fused_with_the_start_of_the_diagonal_still_makes_the_frame():
    """Medido a 1.07 m do plano: o poste direito e o comeco da diagonal viram
    um eco so de 0.27-0.32 m, largo demais para `clusters`. Sem ele o par
    verdadeiro nao existia e `find_frame` casava poste de tras + poste da
    janela 2; o veiculo contornou o quadro por fora."""
    from imav_autonomy.precision.tube_pass_policy import clusters, find_frame, post_ends
    right_with_diagonal = _arc(1.06, -0.55, -0.24)      # poste (-0.55..-0.45) + diagonal
    back = _arc(2.05, -0.03, 0.10)
    left = _arc(1.05, 0.46, 0.55)
    points = right_with_diagonal+back+left
    assert all(abs(c[1]+0.4) > 0.2 for c in clusters(points)), 'o grupo largo nao e um poste'
    ends = post_ends(points, 1.0)
    assert any(abs(y+0.50) < 0.02 for _, y in ends), 'a ponta externa e o poste direito'
    frame = find_frame(points, 1.0, 1.0, 0.15)
    assert frame is not None
    x, centre, back_seen = frame
    assert x == pytest.approx(1.055, abs=0.02) and centre == pytest.approx(0.0, abs=0.03)
    assert back_seen


def test_a_wall_is_never_split_into_post_ends():
    from imav_autonomy.precision.tube_pass_policy import post_ends
    assert post_ends(_arc(1.5, -0.8, 0.8), 1.0) == []


# --- arena montada em 21/set/2026: espelhada e a 1,0 m das azuis ------------

def test_posts_joined_by_the_crossbar_are_still_the_frame():
    """Por baixo das barras azuis a camera esta a altura da travessa (0,461 m):
    ela une os dois postes num eco so de largura + diametro. Com os tubos a
    1,0 m da segunda azul e dali que o quadro tem de ficar lembrado — a 0,5 m
    do plano os postes estao a +-45 graus, fora do campo de visao."""
    from imav_autonomy.precision.tube_pass_policy import post_ends
    plane = _arc(1.8, -0.55, 0.55)                       # poste + travessa + poste
    back = _arc(2.8, -0.05, 0.05)
    assert clusters(plane) == [], 'largo demais para ser um poste'
    ends = post_ends(plane, 1.0, 0.15)
    assert sorted(round(y, 2) for _, y in ends) == [-0.5, 0.5]
    x, centre, back_seen = find_frame(plane+back, 1.0, 1.0, 0.15)
    assert x == pytest.approx(1.8, abs=.02) and centre == pytest.approx(0., abs=.02) and back_seen
    assert find_frame(_arc(1.8, -0.78, 0.78), 1.0, 1.0, 0.15) is None, 'modulo de barra (1,5 m) nao e o quadro'


def test_the_side_of_the_back_post_comes_from_the_profile_and_mirrors_the_whole_path():
    """A arena veio com a diagonal espelhada (alto a direita): passa-se pela
    direita, imagem no espelho da trajetoria que ja voou."""
    with pytest.raises(ValueError):
        TubePassPolicy(dict(PROFILE), 'done', pass_side='middle')
    paths = {}
    for side, sign in (('left', 1), ('right', -1)):
        p = TubePassPolicy(dict(PROFILE, entry_offset=.1), 'done', handover=True, pass_side=side)
        p.stage, p.enabled, p.odom = 'approach', True, odom_at(5.5)
        p.mark_origin()
        p.height, p.height_at = PROFILE['pass_height'], time.monotonic()
        p.scan, p.scan_at, p.scan_stamp = scan_of(frame_points(1.5)), time.monotonic(), p.now()
        velocity, _ = p.approach(math.inf)
        assert p.side == sign and velocity[1]*sign > 0, 'a entrada fica do lado pedido'
        p.stage, p.course = 'pass', ((5.5, 0.), (1., 0.))
        p.mark_origin()
        from imav_autonomy.precision.tube_pass_policy import DRIFT_END_M
        p.odom = odom_at(5.5+PROFILE['standoff']+DRIFT_END_M+.05)
        p.scan = scan_of([(1.0-DRIFT_END_M-.05, 0.)])          # so o poste de tras, no eixo
        velocity, note = p.pass_(3.0)
        paths[side] = velocity
        assert velocity[1]*sign > 0, 'deriva para longe do poste de tras, do lado pedido'
    assert paths['left'][1] == pytest.approx(-paths['right'][1])
    assert paths['left'][0] == paths['right'][0]


def test_at_half_a_metre_from_the_plane_the_approach_aligns_on_the_remembered_frame():
    """Com 1,0 m entre a segunda azul e os tubos o bastao chega a ~0,5 m do
    plano: os postes nao cabem no campo de visao e so a memoria alinha. O
    standoff desse perfil e 0,55 — recuar para 1,2 seria entrar de re, a
    0,85 m de altura, na barra azul."""
    p = policy('waiting', x=2.3, standoff=None)
    p.settings['standoff'] = .55
    p.odom = odom_at(2.0)
    assert p.measure_frame() is not None, 'visto por baixo das azuis, a 2,3 m'
    p.stage = 'approach'
    p.odom = odom_at(2.0+2.3-.57)                          # entregue a 0,57 m do plano
    p.mark_origin()
    p.scan = scan_of([(1.57, 0.)])                         # so o poste de tras a frente
    velocity, note = p.approach(math.inf)
    assert note.endswith('_MEMORIA') and abs(velocity[0]) < .05, 'ja esta no standoff: nao recua'
    settled(p)
    velocity, note = p.approach(math.inf)
    assert note == 'ALINHADO_NA_ENTRADA' and p.stage == 'pass'


def test_a_farther_pair_never_replaces_the_remembered_frame_still_ahead():
    """Run 20260921T075051: a 0,5 m do plano os postes de verdade estao fora do
    campo de visao e o painel da janela 2, recortado pelo vao do quadro, passou
    por quadro a 2,34 m. Trocou a memoria certa e o veiculo seguiu para ele."""
    p = policy('waiting', x=0.8)
    p.settings['standoff'] = .55
    p.odom = odom_at(3.0)
    assert p.measure_frame() is not None                       # o quadro, de 0,8 m
    right = p.memory
    p.odom = odom_at(3.3)                                      # entregue a 0,5 m do plano
    for stage in ('waiting', 'approach'):
        p.stage = stage
        p.scan = scan_of(frame_points(2.34, .36, back=False))  # par falso, mais longe
        assert p.measure_frame() is None
        assert p.memory == right
    p.mark_origin()
    velocity, note = p.approach(math.inf)
    assert note.endswith('_MEMORIA') and abs(velocity[0]) < .06, 'fica no standoff do quadro lembrado'


def test_a_nearer_pair_still_replaces_a_remembered_one():
    """O quadro de verdade e a primeira estrutura adiante: o que aparece mais
    perto que a memoria vence — e assim que uma memoria falsa e corrigida."""
    p = policy('waiting', x=2.6, centre=.3)                    # par falso visto de longe
    p.odom = odom_at(1.0)
    assert p.measure_frame() is not None
    p.scan = scan_of(frame_points(1.2, 0.))                    # o quadro, mais perto
    frame = p.measure_frame()
    assert frame is not None
    assert p.memory[0] == pytest.approx(2.2, abs=.02) and abs(p.memory[1]) < .02


def test_past_the_front_plane_nothing_ahead_is_the_frame():
    """Run 20260921T075932: entre os planos, com a memoria ja descartada, o
    painel da janela 2 visto pelo vao passou por quadro a 1,64 m e virou
    referencia lateral. Depois do plano frontal so o poste de tras e odom."""
    p = policy('pass', x=PROFILE['standoff'])
    p.side, p.course = 1, ((5.5, 0.), (1., 0.))
    p.odom = odom_at(5.5+PROFILE['standoff']+.3)               # 0,3 m alem do plano frontal
    p.scan = scan_of(frame_points(1.64, -.14, back=False))     # par falso adiante
    velocity, note = p.pass_(3.0)
    assert note == 'ATRAVESSANDO_ODOM', 'o par falso nao e referencia'
    assert p.memory is None
