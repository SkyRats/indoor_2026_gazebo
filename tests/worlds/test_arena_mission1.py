"""A arena da Missao 1: tubos vermelhos e segunda janela (construcao do V4),
nas posicoes do rulebook V5 (docs/rulebook_v5_arena.md)."""
import xml.etree.ElementTree as ET

import pytest

from conftest import ROOT

ARENA = ROOT/'src/imav_sim/models/imav2026_arena/model.sdf'
#: V5 (Fig. 7 p.14): percurso 2.3 m a direita da decolagem; cadeia 1502.5 /
#: +1000 / +1000 / +1000 / +1000 (medido na arena montada em 21/set/2026; a
#: figura cota 1700) / tubos 1000 / +1000 (medido no local), com a decolagem
#: em Yf = 1000.
COURSE_Y = -2.3
TUBE_FRONT_X = 4.5025
TUBE_BACK_X = 5.5025
WINDOW_1_X = 0.5025
WINDOW_2_X = 6.5025


def visuals():
    return {v.get('name'): v for v in ET.parse(ARENA).getroot().iter('visual')}


def material(visual):
    return visual.find('material/script/name').text


def pose(visual):
    return [float(v) for v in visual.find('pose').text.split()]


def test_the_tube_frame_is_red_like_the_rest_of_the_course():
    tubes = {name: v for name, v in visuals().items() if name.startswith('tube_')}
    assert len(tubes) == 5
    assert {material(v) for v in tubes.values()} == {'IMAV/ObstacleRed'}


def test_the_tube_obstacle_follows_figure_13b_of_the_v4_rulebook():
    """Dois postes frontais a 1,0 m, travessa a 0,461, diagonal a 45 graus e o
    terceiro poste 1,0 m atras. A arena montada (21/set/2026) veio espelhada
    em relacao a figura: a diagonal nasce no poste ESQUERDO (0,922) e sobe
    ate o alto do direito."""
    v = visuals()
    assert pose(v['tube_front_l'])[:3] == pytest.approx([TUBE_FRONT_X, COURSE_Y+0.5, 1.0])
    assert pose(v['tube_front_r'])[:3] == pytest.approx([TUBE_FRONT_X, COURSE_Y-0.5, 1.0])
    assert pose(v['tube_back'])[:3] == pytest.approx([TUBE_BACK_X, COURSE_Y, 1.0])
    assert pose(v['tube_h_low'])[:3] == pytest.approx([TUBE_FRONT_X, COURSE_Y, 0.461])
    x, y, z, roll, *_ = pose(v['tube_diag'])
    assert (x, y) == pytest.approx((TUBE_FRONT_X, COURSE_Y)) and z == pytest.approx((0.922+1.922)/2)
    assert roll == pytest.approx(0.7854, abs=1e-4)  # +pi/4: o alto cai para -y (direita)
    assert float(v['tube_diag'].find('geometry/cylinder/length').text) == pytest.approx(2**.5, abs=1e-3)
    assert all(float(t.find('geometry/cylinder/radius').text) == 0.05 for t in
               (v['tube_front_l'], v['tube_front_r'], v['tube_back'], v['tube_h_low'], v['tube_diag']))
    assert 'tube_top' not in v, 'o rulebook nao desenha travessa no topo'


def clone_name(name):
    """`win_post_l` -> `win2_post_l`: o lado fica no fim, como os testes de percepcao esperam."""
    head, rest = name.split('_', 1)
    return f'{head}2_{rest}'


@pytest.mark.parametrize('name', ['win_post_l', 'win_post_r', 'win_panel_bottom', 'win_panel_top',
                                  'win_panel_edge_l', 'win_panel_mid', 'win_panel_edge_r',
                                  'frame_blue_b', 'frame_blue_t', 'frame_blue_l', 'frame_blue_r',
                                  'frame_red_b', 'frame_red_t', 'frame_red_l', 'frame_red_r'])
def test_the_second_window_is_the_first_one_moved_down_the_course(name):
    all_visuals = visuals()
    first, second = all_visuals[name], all_visuals[clone_name(name)]
    x1, y1, z1, *rot1 = pose(first)
    x2, y2, z2, *rot2 = pose(second)
    assert x2-x1 == pytest.approx(WINDOW_2_X-WINDOW_1_X)
    assert (y2, z2, rot2) == (y1, z1, rot1)
    assert material(second) == material(first)
    assert second.find('geometry/box/size').text == first.find('geometry/box/size').text \
        if first.find('geometry/box') is not None else True


@pytest.mark.xfail(strict=True, reason=(
    'PENDENCIA V5 (etapa de voo): o rulebook V5 poe o painel 2 a ~1.0 m do poste de tras dos '
    'tubos (distancia nao cotada, parametro 1000 mm); a escada de alinhamento da janela usa '
    '1.5 m e cairia dentro do quadro de tubos. Resolver em window_traverse, nao na arena.'))
def test_the_second_window_sits_after_the_tubes_and_clear_of_the_dark_room():
    x = pose(visuals()['frame2_blue_b'])[0]
    assert TUBE_BACK_X+0.05+0.4 <= x-1.5, ('a escada da janela alinha 1.5 m antes do painel: depois do '
                                   'poste de tras do quadro de tubos, nao em cima dele')
    assert x <= 10.5, 'a sala escura (Fig. 7) fica no canto do fundo, fora do eixo; o painel nao passa de x = 10.5'
