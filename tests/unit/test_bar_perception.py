"""Portoes do detector de barra, cada um contra o caso que o obrigou a existir.

Cada teste aqui corresponde a uma rejeicao medida no dataset `barra`, e nao a
uma preocupacao imaginada. Os numeros dos comentarios sao os medidos.
"""
import numpy as np
import pytest

from conftest import CONFIG
from imav_autonomy.perception.bar_geometry import bars, ground, row_bands
from imav_bringup.profiles import load

MATRIX = np.array([[320., 0, 320], [0, 320, 240], [0, 0, 1]])


def settings():
    return load('sim_m1_perception', CONFIG)['perception']


def floor_depth(shape=(480, 640), height=1.6):
    """Chao plano `height` abaixo da camera nivelada, em metros por pixel."""
    v = np.arange(shape[0])[:, None].astype(np.float32)
    with np.errstate(divide='ignore'):
        depth = np.where(v > 240, height*320/np.maximum(v-240, 1e-6), np.inf)
    return np.broadcast_to(depth, shape).astype(np.float32).copy()


def scene(distance=1.2, thickness_m=.06, background=7.0, span=(120, 520),
          colour='red', shape=(480, 640)):
    """Barra frontal a `distance`, com fundo distante acima e abaixo dela."""
    depth = np.full(shape, background, np.float32)
    mask = np.zeros(shape, np.uint8)
    half = max(1, int(round(320*thickness_m/distance/2)))
    rows = slice(240-half, 240+half+1)
    depth[rows, span[0]:span[1]] = distance
    mask[rows, span[0]:span[1]] = 255
    masks = {'red': np.zeros(shape, np.uint8), 'blue': np.zeros(shape, np.uint8)}
    masks[colour] = mask
    return depth, masks


def test_bar_in_front_of_far_background_is_found_with_range_and_top():
    depth, masks = scene(distance=1.2)
    found = bars(depth, masks, MATRIX, settings())
    assert len(found) == 1
    assert found[0]['class'] == 'red'
    assert found[0]['range_m'] == pytest.approx(1.2, abs=.05)
    # Topo 30 mm acima do eixo optico, que e onde a barra foi desenhada.
    assert found[0]['top_height_m'] == pytest.approx(.03, abs=.02)


def test_floor_is_not_a_bar_even_painted_the_same_red():
    """O carpete da arena e vermelho e ocupa um terco da imagem.

    Ele morre por dois caminhos independentes: o plano do chao e removido
    antes da busca, e abaixo dele nao ha espaco medido.
    """
    depth = floor_depth()
    mask = np.zeros(depth.shape, np.uint8)
    mask[300:, :] = 255
    assert not bars(depth, {'red': mask, 'blue': np.zeros_like(mask)},
                    MATRIX, settings())


def test_vertical_post_is_not_a_bar():
    depth = np.full((480, 640), 7.0, np.float32)
    mask = np.zeros(depth.shape, np.uint8)
    depth[100:400, 310:330] = 1.2
    mask[100:400, 310:330] = 255
    assert not bars(depth, {'red': mask, 'blue': np.zeros_like(mask)},
                    MATRIX, settings())


def test_pair_of_posts_spanning_the_same_width_is_not_a_bar():
    """O caso que custou 48 falsos positivos: dois postes abrangem a mesma
    largura que a barra, ficam na mesma distancia e, vistos de cima, ficam
    **acima** dela — entao ganhavam a selecao pela faixa mais alta."""
    depth = np.full((480, 640), 7.0, np.float32)
    mask = np.zeros(depth.shape, np.uint8)
    for column in (130, 500):
        depth[200:260, column:column+15] = 1.2
        mask[200:260, column:column+15] = 255
    found = bars(depth, {'red': mask, 'blue': np.zeros_like(mask)},
                 MATRIX, settings())
    assert not found


def test_bar_with_sparse_depth_is_reported_seen_and_not_measured():
    """De perto a barra horizontal quase nao devolve retorno: baseline
    horizontal contra estrutura horizontal nao tem o que casar, e o pouco que
    volta e fundo vazando entre os pixels dela. A barra continua sendo
    publicada, sem alcance — e nao com um alcance inventado."""
    cfg = settings()
    depth, masks = scene(distance=0.6)
    sparse = np.isfinite(depth) & (depth < 1.0)
    keep = np.zeros_like(sparse)
    keep[::1, ::20] = True          # uma coluna em vinte sobrevive
    depth[sparse & ~keep] = np.nan
    found = bars(depth, masks, MATRIX, cfg)
    assert len(found) == 1
    assert found[0]['depth_support'] < cfg['bar_depth_evidence']
    assert found[0]['range_m'] is None
    assert found[0]['top_height_m'] is None


def test_band_with_no_return_at_all_is_refused():
    """Sem nenhuma medida nao da para separar barra de parede sem textura.
    Condicao desconhecida e insegura: a faixa nao e publicada."""
    depth, masks = scene(distance=0.6)
    depth[np.isfinite(depth) & (depth < 1.0)] = np.nan
    assert not bars(depth, masks, MATRIX, settings())


def test_range_that_implies_an_absurd_diameter_is_not_published():
    """O percentil leu o fundo em vez da barra: espessura de 27 px a 3.58 m
    implicaria uma barra de 300 mm. A faixa segue publicada, o numero nao."""
    cfg = settings()
    # Espessura de 27 px, como a barra de 60 mm a 0.70 m no dataset.
    depth, masks = scene(distance=.70, thickness_m=.06)
    # A mesma faixa, com a profundidade toda no fundo: o p10 sai errado.
    depth[np.isfinite(depth) & (depth < 2.0)] = 3.58
    found = bars(depth, masks, MATRIX, cfg)
    assert len(found) == 1
    assert found[0]['implied_thickness_m'] > cfg['bar_thickness_max_m']
    assert found[0]['range_m'] is None


def test_bar_beyond_the_gate_is_ignored():
    cfg = settings()
    depth, masks = scene(distance=cfg['gate_depth']+2.0, background=12.0)
    assert not bars(depth, masks, MATRIX, cfg)


def test_only_the_colours_the_mission_can_handle_are_searched():
    """Barra azul se passa por **baixo**, e essa manobra nao existe. Procurar
    por ela hoje nao habilita nada e ja custou: a travessa de cima do portao
    azul e uma barra azul legitima, e o comportamento abortava na frente do
    portao que precisa atravessar."""
    cfg = settings()
    assert cfg['bar_classes'] == 'red'
    depth, masks = scene(colour='blue')
    assert not bars(depth, masks, MATRIX, cfg)
    # A cor volta pelo perfil no dia em que a passagem por baixo existir.
    depth, masks = scene(colour='blue')
    assert [b['class'] for b in bars(depth, masks, MATRIX,
                                     dict(cfg, bar_classes='red,blue'))] == ['blue']


def test_a_passage_rim_is_not_an_obstacle_to_climb_over():
    """A travessa de cima de um portao tem o proprio vao logo abaixo dela:
    fundo distante, degrau perfeito, assinatura identica a de uma barra.
    Nenhum teste de profundidade separa os dois, porque geometricamente nao ha
    diferenca. Quem sabe o que aquilo e e o detector de vao."""
    cfg = settings()
    depth, masks = scene(distance=1.2)
    banda = masks['red'] > 0
    assert bars(depth, masks, MATRIX, cfg)
    anel = {'rim': banda.astype(np.uint8)*255}
    assert not bars(depth, masks, MATRIX, cfg, openings=[anel])


def test_highest_band_comes_first():
    """A selecao do comportamento e a faixa mais alta: subir acima da coisa
    vermelha mais alta livra tambem qualquer faixa espuria abaixo dela."""
    depth = np.full((480, 640), 7.0, np.float32)
    mask = np.zeros(depth.shape, np.uint8)
    for row in (150, 300):
        depth[row:row+16, 120:520] = 1.2
        mask[row:row+16, 120:520] = 255
    found = bars(depth, {'red': mask, 'blue': np.zeros_like(mask)},
                 MATRIX, settings())
    assert [bar['box'][1] for bar in found] == sorted(bar['box'][1] for bar in found)


def test_ground_plane_is_removed_and_a_frontal_panel_is_not():
    cfg = settings()
    assert ground(floor_depth(), MATRIX, cfg)[400, 320]
    frontal = np.full((480, 640), 2.0, np.float32)
    assert not ground(frontal, MATRIX, cfg).any()


def test_ground_without_enough_returns_is_unknown_and_not_presumed():
    cfg = settings()
    empty = np.full((480, 640), np.nan, np.float32)
    assert not ground(empty, MATRIX, cfg).any()


def test_row_bands_separates_a_bar_from_the_carpet_it_touches():
    """Barra e carpete ligados pelos postes. Um piso absoluto devolvia os
    dois como um trecho so, `span=640 thickness=184`."""
    component = np.zeros((480, 640), bool)
    component[200:216, 120:520] = True      # barra
    component[216:400, 300:330] = True      # poste que desce ate o carpete
    component[400:, :] = True               # carpete
    bands = row_bands(component, 60, .5)
    assert (200, 215) in bands
    assert all(bottom < 216 or top >= 400 for top, bottom in bands)
