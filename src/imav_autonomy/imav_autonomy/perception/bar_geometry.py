"""Barras: o oposto geometrico de um vao, e medidas pelo que esta em volta.

O ADR 0009 procura vao partindo da superficie proxima e exige anel proximo em
volta — um portao escrito de proposito para **rejeitar barra**. Uma barra nao
tem superficie em volta: tem fundo distante acima e abaixo. Procurar barra com
o detector de vao nao e questao de afrouxar limiar, e a pergunta invertida.
Medido: o detector de vao acha 0 de 22 barras anotadas, derrubadas em
`surround_near_ratio` e `min_opening_area_px`.

Mas ha um fato do sensor que manda no desenho, e nao e limiar nenhum: com
baseline **horizontal**, uma barra **horizontal** longa nao tem gradiente ao
longo do proprio eixo. O SGBM nao tem o que casar, e a barra sai preta no
depth. Medido neste dataset, mediana da profundidade dentro da caixa anotada:

    distancia   0.4 m    0.6 m    0.8 m    1.0 m    1.3 m
    esperado    0.40     0.60     0.80     1.00     1.30
    mediana     6.32     6.72     6.72     6.86     2.88   <- fundo vazando

A mediana le o **fundo entre os pixels da barra**, nao a barra. Os pixels da
barra existem, mas sao minoria proxima: o percentil 10 devolve 0.78 / 0.97 /
1.26 para 0.80 / 1.00 / 1.30, e nada abaixo de 0.8 m, quando as pontas saem do
quadro e nao sobra ancora nenhuma para a agregacao do SGBM.

Daí as tres decisoes deste modulo:

1. A busca comeca na **cor**, nao na profundidade. Uma barra pintada tem cor
   forte e depth pobre; e o caso simetrico da janela, que tem depth forte e
   cor so na moldura.
2. O alcance vem do **percentil**, nao da mediana, e vem acompanhado de
   quantos pixels o sustentam. Sem sustentacao, `range_m` e None — e nao um
   numero inventado (invariante 3).
3. O que prova que e barra e a **profundidade acima e abaixo**, que existe,
   e nao a da propria barra, que nao existe de perto.

O carpete vermelho, que domina a mascara de cor, morre no portao 3: nao ha
fundo distante **abaixo** do chao. Voar por baixo do que nao se ve o fundo nao
e opcao, e o mesmo teste cobre os dois casos.
"""
import cv2
import numpy as np

from .window_geometry import back_project, plane_depth, plane_fit


def ground(depth, camera_matrix, settings):
    """O chao, ajustado como plano e devolvido como mascara para ser tirado.

    O carpete da arena e **vermelho**, cobre um terco da imagem e encosta nos
    postes, que encostam na barra: cor sozinha devolve barra, postes e chao
    como um componente so. O perfil por linha separa os dois primeiros, e nao
    separa o terceiro — medido, com a camera 0.6 m acima da barra o carpete e
    so 1.7x mais largo que ela, e a engole dentro do mesmo trecho.

    Chao nao e ambiguo para a profundidade: e o plano dominante da metade de
    baixo e o unico cuja normal aponta para cima. Tirar o chao pela geometria
    antes de procurar barra pela cor poe cada sensor onde ele e forte, que e
    o mesmo criterio do ADR 0009 invertido.

    Devolve mascara vazia quando nao ha plano nivelado — chao desconhecido nao
    vira chao presumido.
    """
    height = depth.shape[0]
    band = np.zeros(depth.shape, bool)
    band[int(height*settings['ground_search_top']):] = True
    band &= np.isfinite(depth)
    if band.sum() < settings['ground_min_points']:
        return np.zeros(depth.shape, bool)
    fitted = plane_fit(back_project(band, depth, camera_matrix),
                       settings['ground_plane_tolerance'])
    if fitted is None:
        return np.zeros(depth.shape, bool)
    normal, centre, _ = fitted
    # A normal do chao aponta para cima; em eixos de camera, para -y. Sem
    # este teste, um painel frontal grande na metade de baixo viraria "chao"
    # e seria apagado justamente onde a barra pode estar.
    if abs(normal[1]) < settings['ground_level_min']:
        return np.zeros(depth.shape, bool)
    plane = plane_depth(normal, centre, depth.shape, camera_matrix)
    usable = np.isfinite(depth) & np.isfinite(plane)
    on_plane = np.zeros(depth.shape, bool)
    on_plane[usable] = (np.abs(depth[usable]-plane[usable])
                        <= settings['ground_plane_tolerance'])
    return on_plane


def row_bands(component, minimum, ratio):
    """Todo trecho largo do componente, decomposto por pico do perfil de linhas.

    Barra, postes e carpete sao **um unico componente vermelho**: os postes
    encostam na barra em cima e no carpete embaixo. A razao do retangulo
    envolvente desse componente e ~1.6 e rejeitaria a barra junto com o resto.

    Dois criterios ingenuos falham, e os dois foram medidos:

    - So o trecho do pico: o carpete e mais largo que a barra em toda pose a
      partir de 1.3 m, entao examinava-se o chao e nunca a barra.
    - Todo trecho acima de um piso absoluto: barra e carpete ficam ligados
      pelos postes e viram um trecho so, `span=640 thickness=184`.

    O que separa e a **queda** de largura: a linha da barra tem centenas de
    pixels e a linha do poste logo abaixo tem dezenas. Entao cada pico cresce
    ate cair a `ratio` do proprio pico, e nao de um pico global — e o trecho
    encontrado sai do perfil antes de procurar o proximo.
    """
    rows = component.sum(axis=1).astype(int)
    bands = []
    while True:
        peak = int(rows.max()) if rows.size else 0
        if peak < minimum:
            return bands
        centre = int(np.argmax(rows))
        floor = max(minimum, ratio*peak)
        top = centre
        while top > 0 and rows[top-1] >= floor:
            top -= 1
        bottom = centre
        while bottom+1 < len(rows) and rows[bottom+1] >= floor:
            bottom += 1
        bands.append((top, bottom))
        rows[top:bottom+1] = 0


def probe(depth, rows, columns, settings):
    """Mediana e sustentacao de uma faixa; (None, 0.0) se a faixa nem existe.

    Faixa fora da imagem devolve sustentacao zero de proposito: 'nao ha nada
    ali' e 'nao se sabe o que ha ali' tem de cair no mesmo portao.
    """
    top, bottom = rows
    if bottom <= top:
        return None, 0.0
    patch = depth[top:bottom, columns[0]:columns[1]]
    if patch.size == 0:
        return None, 0.0
    finite = np.isfinite(patch)
    support = float(finite.mean())
    if support < settings['bar_probe_evidence']:
        return None, support
    return float(np.median(patch[finite])), support


def bars(depth, masks, camera_matrix, settings, openings=(), trace=None):
    """Barras pintadas, com alcance e altura da borda de cima quando medidos.

    `range_m` e `top_height_m` sao None quando a profundidade nao sustenta o
    numero. A barra continua sendo devolvida: de perto ela e vista e nao e
    medida, e essa e exatamente a informacao que o comportamento precisa
    receber — 'esta ali, nao sei a que distancia' — para entregar a decisao
    vertical ao LiDAR em vez de inventar uma cota.
    """
    def reject(stage, **numbers):
        if trace is not None:
            trace.append(dict(stage=stage, **numbers))
    # A moldura pintada de uma passagem e, por definicao, o anel da abertura
    # que o detector de vao (ADR 0009) ja encontrou. Recebe-lo aqui e a unica
    # forma de os dois detectores nao se contradizerem sobre o mesmo pixel.
    rims = np.zeros(depth.shape, bool)
    for opening in openings:
        rims |= opening['rim'] > 0
    height, width = depth.shape
    fx, fy = camera_matrix[0][0], camera_matrix[1][1]
    cy = camera_matrix[1][2]
    found = []
    # So as cores que a missao sabe tratar. Barra azul se passa por **baixo**,
    # e essa manobra nao existe: procura-la hoje nao habilita nada e ja custou
    # — a travessa de cima do portao azul e uma barra azul legitima, com o
    # proprio vao abaixo dela, e o comportamento recusava a manobra na frente
    # do portao que precisa atravessar. A cor volta pelo perfil no dia em que
    # a passagem por baixo existir.
    wanted = [c.strip() for c in settings['bar_classes'].split(',') if c.strip()]
    if not any(name in wanted for name in masks):
        return found
    floor = ground(depth, camera_matrix, settings)
    for name, mask in masks.items():
        if name not in wanted:
            continue
        count, labels, stats, _ = cv2.connectedComponentsWithStats(
            ((mask > 0) & ~floor).astype(np.uint8), 8)
        for index in range(1, count):
            if stats[index][4] < settings['bar_min_area_px']:
                continue
            component = labels == index
            for top, bottom in row_bands(component, settings['bar_min_span_px'],
                                       settings['bar_row_ratio']):
                found.extend(band_of(depth, component, top, bottom, name,
                                     camera_matrix, settings, reject, rims))
    # Mais alta primeiro. Passar por cima da coisa vermelha mais alta do
    # caminho e conservador por construcao: se uma faixa mais baixa for
    # espuria, subir acima da de cima ainda a livra. Escolher "a maior" ou
    # "a mais proxima" nao tem essa propriedade.
    found.sort(key=lambda bar: bar['box'][1])
    return found


def band_of(depth, component, top, bottom, name, camera_matrix, settings,
            reject, rims):
    """Os portoes de um trecho largo: e barra, ou e chao, moldura, respingo?"""
    height, width = depth.shape
    fx, fy = camera_matrix[0][0], camera_matrix[1][1]
    cy = camera_matrix[1][2]
    thickness = bottom-top+1
    if thickness < settings['bar_min_thickness_px']:
        reject('bar_min_thickness_px', thickness_px=thickness, colour=name)
        return []
    columns = np.flatnonzero(component[top:bottom+1].any(axis=0))
    span = int(columns[-1]-columns[0]+1) if columns.size else 0
    aspect = span/thickness
    if aspect < settings['bar_min_aspect']:
        reject('bar_min_aspect', aspect=aspect, colour=name,
               span_px=span, thickness_px=thickness)
        return []
    if span < settings['bar_min_span_px']:
        reject('bar_min_span_px', span_px=span, colour=name)
        return []
    # Cobertura: quanto da largura que a faixa abrange esta de fato pintado.
    # Os dois postes verticais que seguram a barra sao vermelhos, estao na
    # mesma distancia dela e, vistos de cima, ficam **acima** dela — entao a
    # faixa deles ganhava a selecao pela mais alta e a barra era perdida. O
    # retangulo envolvente nao os distingue: de poste a poste a largura e a
    # mesma da barra. O que distingue e o preenchimento, medido, 0.08 no par
    # de postes contra 1.00 na barra.
    #
    # Isto le **cor**, e nao profundidade, de proposito: a versao por
    # profundidade foi medida e nao separa nada (mediana 0.17 na faixa certa
    # contra 0.15 nas erradas), porque a barra horizontal devolve retorno
    # esparso justamente onde precisaria devolver.
    filled = component[top:bottom+1].sum(axis=1)
    coverage = float(np.median(filled))/max(1, span)
    if coverage < settings['bar_coverage_ratio']:
        reject('bar_coverage_ratio', coverage=coverage, colour=name,
               span_px=span, thickness_px=thickness)
        return []
    strip = np.zeros(depth.shape, bool)
    strip[top:bottom+1] = component[top:bottom+1]
    # A travessa de cima da janela azul (`frame_blue_t`, 0.66 m de azul em
    # z=1.85) tem o **proprio vao logo abaixo dela**: fundo distante, degrau
    # perfeito, assinatura identica a de uma barra. Visto em voo, com o
    # `bar_cross` prestes a abortar com BARRA_AZUL na frente do portao que
    # precisa atravessar.
    #
    # Nenhum teste de profundidade separa os dois, porque geometricamente
    # **nao ha diferenca**: e uma barra azul com espaco livre embaixo. O que
    # separa e o significado, e quem o conhece e o outro detector: aquilo ali
    # e a borda de uma passagem, e passagem se atravessa, nao se sobrevoa.
    painted = float((strip & rims).sum())/max(1, int(strip.sum()))
    if painted >= settings['bar_rim_overlap']:
        reject('bar_is_a_passage_rim', painted=painted, colour=name,
               span_px=span, thickness_px=thickness)
        return []
    inside = depth[strip & np.isfinite(depth)]
    support = inside.size/max(1, int(strip.sum()))
    if not inside.size:
        reject('bar_no_return', colour=name)
        return []
    # Percentil, e nao mediana: os pixels da barra sao a minoria
    # proxima dentro da faixa; a mediana le o fundo que vaza entre
    # eles. Medido, 6.72 contra 0.78 a 0.80 m de distancia.
    near = float(np.percentile(inside, settings['bar_depth_percentile']))
    if near > settings['gate_depth']:
        reject('gate_depth', range_m=near, colour=name)
        return []
    reach = settings['bar_probe_px']
    limits = (int(columns[0]), int(columns[-1])+1)
    above, above_support = probe(depth, (max(0, top-reach), top), limits, settings)
    below, below_support = probe(
        depth, (bottom+1, min(height, bottom+1+reach)), limits, settings)
    # So a sonda de **baixo** e portao. Acima da barra fica o teto da arena,
    # sem textura: o estereo nao tem o que casar e devolve vazio, medido em
    # todo quadro com a camera abaixo da barra. Exigir espaco medido para
    # cima seria exigir do sensor o que ele nao mede, e o ADR 0015 ja decidiu
    # que esse eixo e protegido pela cota do perfil, nao por leitura.
    if below is None:
        reject('bar_probe_evidence', above=above_support,
               below=below_support, colour=name)
        return []
    # O que prova que e barra e o degrau **para baixo**: ha espaco medido sob
    # ela. O carpete morre aqui, porque abaixo do chao o que se ve e chao mais
    # perto, e o degrau fica negativo.
    if below-near < settings['bar_standoff_m']:
        reject('bar_standoff_m', step_m=below-near, above_m=above,
               below_m=below, near_m=near, colour=name)
        return []
    clear = below if above is None else min(above, below)
    # `near` so vira alcance publicado se sobreviver a duas conferencias.
    #
    # A primeira e sustentacao: com poucos retornos o percentil le o fundo
    # que vaza entre os pixels da barra.
    #
    # A segunda e consistencia entre espessura e alcance. Uma barra de
    # diametro D a distancia R ocupa `fy*D/R` pixels, entao alcance e
    # espessura juntos dizem qual D foi implicado — e um D absurdo denuncia
    # um alcance absurdo sem precisar saber D de antemao. Medido: os quadros
    # bons implicam 56 a 83 mm, e o quadro a 0.60 m que publicava 3.58 m
    # implicava 300 mm. Publicar 3.58 m quando a barra esta a 0.60 m e pior
    # que nao publicar nada: o comportamento acharia que tem espaco.
    implied = thickness*near/fy
    range_m = near if (support >= settings['bar_depth_evidence']
                       and settings['bar_thickness_min_m'] <= implied
                       <= settings['bar_thickness_max_m']) else None
    if range_m is None and support >= settings['bar_depth_evidence']:
        reject('bar_thickness_implied_m', implied_m=implied, range_m=near,
               thickness_px=thickness, colour=name)
    top_height_m = (-(top-cy)/fy*range_m) if range_m is not None else None
    # A borda de baixo importa tanto quanto a de cima: por cima de uma barra
    # se passa livrando o topo, por baixo se passa livrando a base.
    bottom_height_m = (-(bottom-cy)/fy*range_m) if range_m is not None else None
    return [{
        'class': name, 'component': strip,
        'box': [float(columns[0]), float(top), float(columns[-1]), float(bottom)],
        'range_m': range_m, 'top_height_m': top_height_m,
        'bottom_height_m': bottom_height_m,
        'span_px': span, 'thickness_px': int(thickness), 'aspect': aspect,
        'depth_support': support, 'clearance_m': clear,
        'implied_thickness_m': implied, 'coverage': coverage,
        'above_m': above, 'below_m': below, 'area_px': int(strip.sum()),
        'width_m': (span/fx*range_m) if range_m is not None else None}]
