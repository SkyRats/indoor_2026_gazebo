"""Barras: deteccao visual orientada e medida metrica quando depth permite.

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
3. O que prova que e barra combina forma longa/fina, contexto e persistencia.
   Depth na propria faixa melhora a medida, mas nao e requisito de visibilidade.

O carpete vermelho, que domina a mascara de cor, morre no portao 3: nao ha
fundo distante **abaixo** do chao. Voar por baixo do que nao se ve o fundo nao
e opcao, e o mesmo teste cobre os dois casos.
"""
import math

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
        search = ((mask > 0) & ~floor & ~rims).astype(np.uint8)*255
        contours = cv2.findContours(search, cv2.RETR_EXTERNAL,
                                    cv2.CHAIN_APPROX_SIMPLE)[0]
        for contour in contours:
            if cv2.contourArea(contour) < settings['bar_min_area_px']:
                continue
            candidate = oriented_band(contour, search, mask > 0, rims,
                                      settings, reject, name)
            candidates = ([candidate] if candidate is not None else
                          rectified_bands(contour, search, mask > 0, rims,
                                          settings, reject, name))
            for candidate in candidates:
                measured = measure_oriented_band(depth, candidate, name,
                                                 camera_matrix, settings, reject)
                if measured is not None:
                    found.append(measured)
    # Mais alta primeiro. Passar por cima da coisa vermelha mais alta do
    # caminho e conservador por construcao: se uma faixa mais baixa for
    # espuria, subir acima da de cima ainda a livra. Escolher "a maior" ou
    # "a mais proxima" nao tem essa propriedade.
    found.sort(key=lambda bar: bar['box'][1])
    return found


def oriented_band(contour, search, colour, rims, settings, reject, name):
    """Long thin coloured component, with its main axis independent of roll."""
    rect = cv2.minAreaRect(contour)
    box = cv2.boxPoints(rect).astype(np.float64)
    edges = np.roll(box, -1, axis=0)-box
    lengths = np.linalg.norm(edges, axis=1)
    longest = int(np.argmax(lengths))
    span = float(lengths[longest])
    thickness = float(lengths[(longest+1) % 4])
    if thickness > span:
        span, thickness = thickness, span
        longest = (longest+1) % 4
    if thickness < settings['bar_min_thickness_px']:
        reject('bar_min_thickness_px', thickness_px=thickness, colour=name)
        return None
    if span < settings['bar_min_span_px']:
        reject('bar_min_span_px', span_px=span, colour=name)
        return None
    aspect = span/max(1e-6, thickness)
    if aspect < settings['bar_min_aspect']:
        reject('bar_min_aspect', aspect=aspect, colour=name,
               span_px=span, thickness_px=thickness)
        return None
    direction = edges[longest]/max(1e-9, lengths[longest])
    angle = math.degrees(math.atan2(direction[1], direction[0]))
    angle = (angle+90.0) % 180.0-90.0
    # Roll da aeronave inclina a barra; poste continua aproximadamente vertical.
    if abs(angle) > 35.0:
        reject('bar_axis_vertical', angle_deg=angle, colour=name)
        return None
    polygon = np.rint(box).astype(np.int32)
    region = np.zeros(search.shape, np.uint8)
    cv2.fillConvexPoly(region, polygon, 1)
    ys, xs = np.nonzero(region.astype(bool) & colour)
    if not len(xs):
        return None
    along = np.column_stack((xs, ys)) @ direction
    occupied = np.unique(np.rint(along-along.min()).astype(int)).size
    coverage = float(occupied)/max(1, int(round(span))+1)
    if coverage < settings['bar_coverage_ratio']:
        reject('bar_coverage_ratio', coverage=coverage, colour=name,
               span_px=span, thickness_px=thickness)
        return None
    painted = float((region.astype(bool) & colour & rims).sum())/max(
        1, int((region.astype(bool) & colour).sum()))
    if painted >= settings['bar_rim_overlap']:
        reject('bar_is_a_passage_rim', painted=painted, colour=name)
        return None
    axis_start = box[longest]
    axis_end = box[(longest+1) % 4]
    if float(axis_start[0]) > float(axis_end[0]):
        axis_start, axis_end = axis_end, axis_start
    return {
        'component': region.astype(bool) & colour,
        'box': [float(xs.min()), float(ys.min()), float(xs.max()), float(ys.max())],
        'rotated_box': box,
        'segment': [axis_start.tolist(), axis_end.tolist()],
        'center_px': [float(rect[0][0]), float(rect[0][1])],
        'orientation_deg': float(angle),
        'span_px': float(span),
        'thickness_px': float(thickness),
        'aspect': float(aspect),
        'coverage': coverage,
        'area_px': int(len(xs)),
    }


def rectified_bands(contour, search, colour, rims, settings, reject, name):
    """Recover a bar joined to posts by rectifying its fitted long axis.

    A connected bar/post/carpet silhouette is not long and thin as a whole.
    Hough supplies only the roll angle; after rectification the old width-drop
    idea is applied perpendicular to that angle, rather than to image rows.
    """
    component = np.zeros(search.shape, np.uint8)
    cv2.drawContours(component, [contour], -1, 255, cv2.FILLED)
    component &= search
    minimum = max(20, int(.5*settings['bar_min_span_px']))
    lines = cv2.HoughLinesP(component, 1, np.pi/180,
                            threshold=max(12, minimum//2),
                            minLineLength=minimum,
                            maxLineGap=max(3, 2*settings['bar_min_thickness_px']))
    if lines is None:
        return []
    axes = []
    for x0, y0, x1, y1 in lines.reshape(-1, 4):
        length = math.hypot(x1-x0, y1-y0)
        angle = (math.degrees(math.atan2(y1-y0, x1-x0))+90.) % 180.-90.
        if abs(angle) <= 35.:
            axes.append((length, angle))
    if not axes:
        reject('bar_axis_vertical', colour=name)
        return []
    # The longest supported segment is the least influenced by the posts.
    _, angle = max(axes)
    height, width = component.shape
    matrix = cv2.getRotationMatrix2D((width/2., height/2.), angle, 1.)
    inverse = cv2.invertAffineTransform(matrix)
    rectified = cv2.warpAffine(component, matrix, (width, height),
                               flags=cv2.INTER_NEAREST) > 0
    result = []
    for top, bottom in row_bands(rectified, settings['bar_min_span_px'],
                                 settings['bar_row_ratio']):
        ys, xs = np.nonzero(rectified[top:bottom+1])
        if not len(xs):
            continue
        x0, x1 = int(xs.min()), int(xs.max())
        span, thickness = float(x1-x0+1), float(bottom-top+1)
        if thickness < settings['bar_min_thickness_px']:
            continue
        aspect = span/max(1., thickness)
        if aspect < settings['bar_min_aspect']:
            continue
        filled = rectified[top:bottom+1, x0:x1+1].sum(axis=1)
        coverage = float(np.median(filled))/max(1., span)
        if coverage < settings['bar_coverage_ratio']:
            continue
        band = np.zeros(component.shape, np.uint8)
        band[top:bottom+1, x0:x1+1] = rectified[top:bottom+1, x0:x1+1]
        original = (cv2.warpAffine(band, inverse, (width, height),
                                   flags=cv2.INTER_NEAREST) > 0) & (colour > 0)
        count = int(original.sum())
        if count < settings['bar_min_area_px']:
            continue
        painted = float((original & rims).sum())/count
        if painted >= settings['bar_rim_overlap']:
            reject('bar_is_a_passage_rim', painted=painted, colour=name)
            continue
        box_rectified = np.array([[x0, top], [x1, top], [x1, bottom],
                                  [x0, bottom]], np.float64)
        box = cv2.transform(box_rectified[None].astype(np.float32),
                            inverse)[0].astype(np.float64)
        segment_rectified = np.array([[[x0, (top+bottom)/2],
                                       [x1, (top+bottom)/2]]], np.float32)
        segment = cv2.transform(segment_rectified, inverse)[0].astype(np.float64)
        oy, ox = np.nonzero(original)
        direction = segment[1]-segment[0]
        fitted_angle = (math.degrees(math.atan2(direction[1], direction[0]))
                        +90.) % 180.-90.
        result.append({
            'component': original,
            'box': [float(ox.min()), float(oy.min()),
                    float(ox.max()), float(oy.max())],
            'rotated_box': box,
            'segment': segment.tolist(),
            'center_px': box.mean(axis=0).tolist(),
            'orientation_deg': fitted_angle,
            'span_px': span, 'thickness_px': thickness,
            'aspect': aspect, 'coverage': coverage, 'area_px': count,
        })
    return result


def measure_oriented_band(depth, candidate, name, camera_matrix, settings, reject):
    """Attach metric evidence when valid; otherwise preserve visual evidence."""
    fx, fy = float(camera_matrix[0][0]), float(camera_matrix[1][1])
    cy = float(camera_matrix[1][2])
    height = depth.shape[0]
    component = candidate['component']
    x0, top, x1, bottom = candidate['box']
    limits = (max(0, int(math.floor(x0))),
              min(depth.shape[1], int(math.ceil(x1))+1))
    reach = settings['bar_probe_px']
    above, above_support = probe(
        depth, (max(0, int(top)-reach), max(0, int(top))), limits, settings)
    below, below_support = probe(
        depth, (min(height, int(bottom)+1),
                min(height, int(bottom)+1+reach)), limits, settings)
    # Context remains required even when the bar itself has no return.  A
    # missing strip surrounded by unmeasured space is unknown, not a bar.
    if below is None:
        reject('bar_probe_evidence', above=above_support,
               below=below_support, colour=name)
        return None
    inside = depth[component & np.isfinite(depth)]
    support = inside.size/max(1, int(component.sum()))
    near = None
    if inside.size:
        value = float(np.percentile(inside, settings['bar_depth_percentile']))
        if (support >= settings['bar_depth_evidence']
                and value > settings['gate_depth']):
            reject('gate_depth', range_m=value, colour=name)
            return None
        near = value if value <= settings['gate_depth'] else None
    if near is not None and below-near < settings['bar_standoff_m']:
        reject('bar_standoff_m', step_m=below-near, above_m=above,
               below_m=below, near_m=near, colour=name)
        return None
    implied = (candidate['thickness_px']*near/fy
               if near is not None else None)
    range_m = (near if near is not None
               and support >= settings['bar_depth_evidence']
               and settings['bar_thickness_min_m'] <= implied
               <= settings['bar_thickness_max_m'] else None)
    if range_m is None and near is not None and support >= settings['bar_depth_evidence']:
        reject('bar_thickness_implied_m', implied_m=implied, range_m=near,
               thickness_px=candidate['thickness_px'], colour=name)
    top_height_m = (-(top-cy)/fy*range_m) if range_m is not None else None
    result = dict(candidate)
    result.update({
        'class': name,
        'detection_state': ('BAR_DEPTH_MEASURED' if range_m is not None
                            else 'BAR_VISUAL_ONLY'),
        'range_m': range_m,
        'top_height_m': top_height_m,
        'depth_support': float(support),
        'clearance_m': below if above is None else min(above, below),
        'implied_thickness_m': implied,
        'above_m': above,
        'below_m': below,
        'width_m': (candidate['span_px']/fx*range_m
                    if range_m is not None else None),
    })
    return result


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


#: Piso de taxa de subida (m/s) acima do qual um ganho de z em odom conta como
#: "subindo", e nao como ruido de localizacao. `climb_speed` do `bar_cross`
#: (schema.yaml) vai de 0.05 a 1.0 m/s; 0.03 fica claramente abaixo do minimo
#: configuravel, entao qualquer subida real de fato comandada cruza o piso e
#: jitter de VIO/EKF (ordem de mm por quadro) nao chega perto.
CLIMB_RATE_FLOOR_MPS = 0.03


class ClimbRateEstimator:
    """Mede subida por odom na janela da track atual, sem olhar o controle.

    O sinal `climbing` que o `BarTracker` recebe usava o proprio estagio e a
    velocidade **propostos** pelo `bar_cross` — um laco pela camada que devia
    so consumir percepcao, nunca alimenta-la. Isto mede a mesma coisa a partir
    do que a odometria de fato fez: o quanto `z` subiu desde que esta track
    comecou, numa taxa acima do piso de ruido.

    `track_key` identifica a track atual (por exemplo, `BarTracker.first_seen`
    do quadro anterior); `None` significa nenhuma track, e reinicia a origem.
    Trocar de `track_key` tambem reinicia a origem: a janela e sempre a da
    track em curso, nunca uma memoria de tracks antigas.
    """

    def __init__(self, rate_floor=CLIMB_RATE_FLOOR_MPS):
        self.rate_floor = rate_floor
        self._origin = None  # (track_key, z0, stamp0)

    def update(self, track_key, z, stamp):
        if track_key is None:
            self._origin = None
            return False
        if self._origin is None or self._origin[0] != track_key:
            self._origin = (track_key, float(z), float(stamp))
            return False
        _, z0, stamp0 = self._origin
        elapsed = float(stamp)-stamp0
        if elapsed <= 0:
            return False
        return (float(z)-z0)/elapsed > self.rate_floor


#: Tetos internos de incerteza para aceitar um topo triangulado por paralaxe.
#: Nao sao parametros publicos (invariante 5: nada aqui varia por hardware ou
#: cenario) — sao o ponto em que a estimativa deixa de ser util para quem a
#: consome. `vertical_clearance` do `bar_cross` (schema.yaml) e 0.25 m; um
#: sigma_H acima de um quinto disso deixaria o teto "z_drone_bottom > H +
#: folga + 2*sigma_H" do `bar_cross` comendo a folga inteira so de incerteza.
#: sigma_D importa menos (a decisao vertical nao usa alcance), e um teto largo
#: so filtra geometria degenerada (baseline vertical quase nula).
BAR_PARALLAX_MAX_SIGMA_H_M = 0.05
BAR_PARALLAX_MAX_SIGMA_D_M = 0.5
#: Spread minimo de tan(elevacao) entre observacoes para haver baseline
#: vertical: abaixo disso a subida nao ofereceu paralaxe nenhuma, e o sistema
#: 2x2 e proximo de singular por construcao, nao por ruido de pixel.
BAR_PARALLAX_MIN_TAN_SPREAD = 1e-3


def triangulate_bar_top_by_odom_parallax(observations, focal_length_px,
                                          max_range_m=math.inf):
    """Topo da barra por baseline **vertical** da propria subida, nao estereo.

    ADR 0016: baseline horizontal contra estrutura horizontal nao mede o topo
    da barra (por isso `range_m`/`top_height_m` ficam `None` no visual-only).
    Mas a subida do proprio veiculo da uma segunda baseline, desta vez
    vertical, contra a mesma estrutura horizontal — e essa combinacao mede.

    `observations` e uma sequencia de `(camera_odom, ray_odom)`, ambos
    iteraveis de 3 floats: a posicao da camera em `odom` no instante do
    quadro, e a direcao (nao precisa ser unitaria) do raio do pixel do topo da
    barra na coluna central, ja back-projetado e rotacionado para `odom`. A
    conversao pixel -> raio -> odom e do chamador; esta funcao so faz a
    triangulacao, e por isso nao importa `rclpy` nem tipo de mensagem nenhum.

    Modelo (h = eixo horizontal da direcao de visada media, D = distancia
    horizontal da barra ao longo de h, H = altura do topo em odom):

        tan(theta_i) = ray_z_i / |ray_xy_i|              (elevacao do raio)
        x_i          = camera_xy_i . h                   (avanco da camera)
        H - D*tan(theta_i) = z_i - x_i*tan(theta_i)       (colinear com o raio)

    Linear em (H, D); minimos quadrados pesados pelo erro de pixel propagado
    (~1px/fy, escalado pelo alcance implicito de cada observacao) e pelo
    residuo do ajuste — o que sobra depois do modelo e o que o pixel isolado
    nao explica (fit imperfeito, curvatura, drift). Devolve `None` sem
    baseline vertical suficiente, sem convergencia numerica, ou com sigma
    acima do que valeria a pena publicar.
    """
    cameras = np.asarray([c for c, _ in observations], dtype=np.float64)
    rays = np.asarray([r for _, r in observations], dtype=np.float64)
    n = len(cameras)
    if n < 3 or cameras.shape[1:] != (3,) or rays.shape != cameras.shape:
        return None
    ray_norms = np.linalg.norm(rays, axis=1, keepdims=True)
    if np.any(ray_norms < 1e-9):
        return None
    rays = rays/ray_norms
    mean_ray = rays.mean(axis=0)
    horizontal_speed = math.hypot(mean_ray[0], mean_ray[1])
    if horizontal_speed < 1e-6:
        # Visada media proxima da vertical: nao ha "avanco" para projetar.
        return None
    h = np.array([mean_ray[0], mean_ray[1]])/horizontal_speed
    ray_xy_norm = np.linalg.norm(rays[:, :2], axis=1)
    if np.any(ray_xy_norm < 1e-9):
        return None
    tan_theta = rays[:, 2]/ray_xy_norm
    if tan_theta.max()-tan_theta.min() < BAR_PARALLAX_MIN_TAN_SPREAD:
        # Sem subida (ou subida demais reta em cima do alvo): zero baseline
        # vertical. O sistema 2x2 e quase singular por construcao.
        return None
    x = cameras[:, :2] @ h
    z = cameras[:, 2]
    a = np.column_stack((np.ones(n), -tan_theta))
    b = z-x*tan_theta
    try:
        fit0, *_ = np.linalg.lstsq(a, b, rcond=None)
    except np.linalg.LinAlgError:
        return None
    h0, d0 = fit0
    resid0 = b-a @ fit0
    residual_rms = float(np.sqrt(np.mean(resid0**2)))
    sin_theta = tan_theta/np.sqrt(1+tan_theta**2)
    with np.errstate(divide='ignore', invalid='ignore'):
        slant_range = np.abs(h0-z)/np.maximum(np.abs(sin_theta), 1e-6)
    pixel_sigma = slant_range/focal_length_px
    sigma = np.maximum(pixel_sigma, residual_rms if residual_rms > 0 else 1e-6)
    weights = 1.0/sigma**2
    wa = a*weights[:, None]
    ata = a.T @ wa
    try:
        cov = np.linalg.inv(ata)
    except np.linalg.LinAlgError:
        return None
    fit = cov @ (wa.T @ b)
    H, D = float(fit[0]), float(fit[1])
    if not (math.isfinite(H) and math.isfinite(D) and 0 < D <= max_range_m):
        return None
    resid = b-a @ fit
    dof = max(n-2, 1)
    chi2_red = float(np.sum(weights*resid**2))/dof
    if chi2_red > 1.0:
        cov = cov*chi2_red
    sigma_h = math.sqrt(max(cov[0, 0], 0.0))
    sigma_d = math.sqrt(max(cov[1, 1], 0.0))
    if not (math.isfinite(sigma_h) and math.isfinite(sigma_d)
            and sigma_h <= BAR_PARALLAX_MAX_SIGMA_H_M
            and sigma_d <= BAR_PARALLAX_MAX_SIGMA_D_M):
        return None
    return {'top_height_m': H, 'range_m': D,
            'top_height_uncertainty_m': sigma_h, 'range_uncertainty_m': sigma_d}


class BarTracker:
    """Small temporal tracker that distinguishes disappearance from exit."""
    UNSEEN = 'UNSEEN'
    CANDIDATE = 'CANDIDATE'
    TRACKED = 'TRACKED'
    EXITING_BOTTOM = 'EXITING_BOTTOM'
    CLEARED_VISUAL = 'CLEARED_VISUAL'
    LOST_UNKNOWN = 'LOST_UNKNOWN'

    def __init__(self, settings):
        self.settings = settings
        self.state = self.UNSEEN
        self.state_stamp = None
        self.first_seen = None
        self.last_seen = None
        self.last_observation = None
        self.confirmations = 0
        self.confirmed_once = False
        self.velocity_y = 0.0
        self.clearance_stamp = None
        self.lost_reason = None
        self.last_range_m = None
        self.last_top_point = None
        self.last_top_source = None
        self.last_top_uncertainty_m = None

    @staticmethod
    def _centre(observation):
        if observation.get('center_px') is not None:
            return np.asarray(observation['center_px'], np.float64)
        x0, y0, x1, y1 = observation['box']
        return np.array([(x0+x1)/2, (y0+y1)/2], np.float64)

    def _associated(self, observation):
        if self.last_observation is None:
            return False
        old, new = self._centre(self.last_observation), self._centre(observation)
        width = max(1.0, float(observation['box'][2]-observation['box'][0]))
        return (observation.get('class') == self.last_observation.get('class')
                and np.linalg.norm(new-old) <= max(50.0, .35*width)
                and abs(float(observation.get('orientation_deg', 0.0))
                        - float(self.last_observation.get('orientation_deg', 0.0))) <= 15.0)

    def _transition(self, state, stamp):
        if state != self.state:
            self.state = state
            self.state_stamp = float(stamp)

    def update(self, observations, stamp, image_height, climbing=False):
        """Update with current visual candidates; timestamps are sensor time."""
        stamp = float(stamp)
        chosen = observations[0] if observations else None
        if chosen is not None:
            chosen = dict(chosen)
            centre = self._centre(chosen)
            if not self._associated(chosen):
                self.first_seen = stamp
                self.confirmations = 1
                self.velocity_y = 0.0
                self.confirmed_once = False
                self.clearance_stamp = None
                self._transition(self.CANDIDATE, stamp)
            else:
                dt = max(1e-6, stamp-self.last_seen)
                raw_velocity = (centre[1]-self._centre(self.last_observation)[1])/dt
                self.velocity_y = (.5*self.velocity_y+.5*float(raw_velocity)
                                   if self.confirmations > 1 else float(raw_velocity))
                self.confirmations += 1
                if (self.confirmations >= 2 and stamp-self.first_seen
                        >= self.settings['bar_confirmation_time']):
                    self.confirmed_once = True
                    margin = self.settings['bar_exit_margin_ratio']*image_height
                    near_bottom = float(chosen['box'][3]) >= image_height-margin
                    moving_down = self.velocity_y > .02*image_height
                    self._transition(self.EXITING_BOTTOM if climbing and near_bottom
                                     and moving_down else self.TRACKED, stamp)
            self.last_seen = stamp
            self.last_observation = chosen
            self.lost_reason = None
            # Metric evidence only becomes the remembered clearance reference
            # after the visual structure itself has been confirmed in time.
            if self.confirmed_once and chosen.get('range_m') is not None:
                self.last_range_m = float(chosen['range_m'])
            point = chosen.get('top_point')
            if (self.confirmed_once and point is not None
                    and all(math.isfinite(float(v)) for v in point)):
                self.last_top_point = [float(v) for v in point]
                self.last_top_source = chosen.get('range_source')
                uncertainty = chosen.get('top_height_uncertainty_m')
                self.last_top_uncertainty_m = (None if uncertainty is None
                                               else float(uncertainty))
            return self.snapshot(stamp, image_height)

        if self.last_seen is None:
            self._transition(self.UNSEEN, stamp)
            return self.snapshot(stamp, image_height)
        missing = stamp-self.last_seen
        if missing < self.settings['bar_missing_time']:
            # One absent frame retains the track and never clears it.
            return self.snapshot(stamp, image_height)
        if self.state == self.CLEARED_VISUAL:
            # Clearance is a timestamped event, not a one-frame pulse.  The
            # consumer expires clearance_stamp by its own freshness budget.
            return self.snapshot(stamp, image_height)
        last_bottom = float(self.last_observation['box'][3])
        predicted_bottom = last_bottom+self.velocity_y*missing
        margin = self.settings['bar_exit_margin_ratio']*image_height
        coherent_exit = (
            self.confirmed_once and self.state == self.EXITING_BOTTOM and climbing
            and self.velocity_y > .02*image_height
            and last_bottom >= image_height-margin
            and predicted_bottom >= image_height)
        if coherent_exit:
            if self.state != self.CLEARED_VISUAL:
                self.clearance_stamp = stamp
            self._transition(self.CLEARED_VISUAL, stamp)
            self.lost_reason = None
        elif self.confirmed_once:
            self._transition(self.LOST_UNKNOWN, stamp)
            self.lost_reason = 'disappeared_before_crossing_bottom_edge'
        else:
            self._transition(self.UNSEEN, stamp)
            self.lost_reason = 'candidate_not_confirmed'
        return self.snapshot(stamp, image_height)

    def snapshot(self, stamp, image_height):
        observation = self.last_observation
        bottom = None if observation is None else float(observation['box'][3])
        return {
            'tracking_state': self.state,
            'state_stamp': self.state_stamp,
            'last_observation_stamp': self.last_seen,
            'clearance_stamp': self.clearance_stamp,
            'confirmations': self.confirmations,
            'center_px': (None if observation is None
                          else self._centre(observation).tolist()),
            'box': None if observation is None else [float(v) for v in observation['box']],
            'segment': None if observation is None else observation.get('segment'),
            'thickness_px': (None if observation is None
                             else float(observation.get('thickness_px', 0.0))),
            'span_px': (None if observation is None
                        else float(observation.get('span_px', 0.0))),
            'orientation_deg': (None if observation is None
                                else float(observation.get('orientation_deg', 0.0))),
            'vertical_velocity_px_s': float(self.velocity_y),
            'bottom_proximity_ratio': (None if bottom is None or image_height <= 0
                                       else bottom/image_height),
            'visual_cleared': self.state == self.CLEARED_VISUAL,
            'lost_reason': self.lost_reason,
            'last_range_m': self.last_range_m,
            'last_top_point': self.last_top_point,
            'last_top_source': self.last_top_source,
            'last_top_uncertainty_m': self.last_top_uncertainty_m,
        }
