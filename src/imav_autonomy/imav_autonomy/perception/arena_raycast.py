"""Geometria da arena por ray-casting 2D: o "esperado" contra o qual o /scan
estereo (depth_scan.py) e medido.

Isto e ferramenta de bancada (AGENTS.md): so serve para comparar, em poses
CONHECIDAS de antemao, o que o `/scan` deveria enxergar contra o que ele
enxergou de fato. Nao decide nada em voo, nao entra em nenhum comportamento,
e nao tem rclpy — e por isso pode ser testado sem subir simulacao.

O modelo geometrico e deliberadamente 2D: um plano horizontal na altura do
envelope do veiculo, exatamente como o scan em si (ADR 0020) reduz a
profundidade a um plano. Primitivas 3D da arena (caixa, cilindro) viram, na
faixa de altura pedida, segmentos de reta ou circulos nesse plano:

  - caixa -> 4 segmentos (as quatro faces vistas de cima), girados pelo yaw
    da pose. Rolagem/arfagem da caixa sao ignoradas (nenhum obstaculo do
    corredor da Missao 1 usa isso; os dois casos que usam — turbine_blade,
    ring_brace — ficam fora do trecho medido e a face que essa simplificacao
    desenharia errado nao aparece na faixa 0.5-2.0 m que a bancada usa).
  - cilindro vertical (poste) -> um circulo (cx, cy, r), altura dada por
    z +/- length/2.
  - cilindro deitado (barra) -> um retangulo (4 segmentos): comprimento ao
    longo do eixo do cilindro projetado no plano XY, largura 2r. A arena so
    deita cilindro girando **roll** de +-pi/2 (ver redbar, bluebar_1/2,
    tube_h_low no model.sdf); um roll de qualquer outro valor (ex.:
    tube_diag, a 45 graus) nao e uma barra horizontal para este modulo e cai
    no ramo de poste vertical — outra simplificacao deliberada, pois o
    unico caso assim no SDF (tube_diag) fica fora da faixa de altura que os
    testes e a bancada usam.

A arena sozinha nao e a cena inteira: o mundo que a bancada sobe
(imav2026_indoor.world, para o perfil sim_m1_perception — nao precision.world,
que e outro cenario menor, sem arena nem hall) tambem inclui o
`indoor_hall`, que envolve a gaiola com paredes e teto para dar referencia ao
SLAM visual. A estereo enxerga essas paredes como qualquer outra superficie;
um "esperado" que so conhece a arena chama isso de "eco falso" por engano
(medido em 20260914: centenas de eco falso/tendencia distante por pose, todos
a 4-10 m, exatamente onde as paredes do hall estao). `load_world` resolve
cada `<include>` do arquivo de mundo para o `model.sdf` correspondente e
compoe a pose do include com a pose de cada primitiva — sem isso, um include
deslocado da origem (nenhum deste mundo esta, mas outro poderia estar)
desenharia a geometria no lugar errado.
"""
import math
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

#: Tolerancia para reconhecer um cilindro deitado: a arena so usa roll exato
#: de +-pi/2 para isso (redbar, bluebar_1, bluebar_2, tube_h_low); tube_diag
#: usa -pi/4 e cai no ramo de poste (ver docstring do modulo).
_HORIZONTAL_ROLL_TOL = 1e-3
#: Boxes de piso (tapete, faixa de textura, marcador de pouso) nao sao
#: obstaculo — sao finas (sz <= 2 cm) e rentes ao chao (centro <= 5 cm).
#: Valores vistos no SDF real: 0.01/0.005 (tapete), 0.01/0.015 (textura),
#: 0.006/0.023 (marcador ArUco), 0.02/0.025 (piso da sala escura).
_FLOOR_MAX_THICKNESS = 0.02
_FLOOR_MAX_CENTER_Z = 0.05


def _compose(offset, x, y, z, roll, pitch, yaw):
    """Poe a pose local (de uma primitiva) no frame do mundo, dado o offset
    do `<include>` do modelo (ou a identidade, para um SDF lido sozinho).

    So o yaw do offset gira a posicao (x, y); nenhum mundo deste projeto
    inclui um modelo com roll/pitch de include diferente de zero (conferido
    em todos os `src/imav_sim/worlds/*.world`), entao compor so a posicao e
    o yaw e exato para todo caso real — e mais barato que multiplicar
    matrizes de rotacao 3D por primitiva so para um caso que nao acontece.
    Roll/pitch do offset, se um dia existirem, apenas somam (soma de Euler
    nao e composicao de rotacao correta em geral; fica documentado como
    simplificacao, nao como o caso comum).
    """
    ox, oy, oz, oroll, opitch, oyaw = offset
    co, so = math.cos(oyaw), math.sin(oyaw)
    return (ox+co*x-so*y, oy+so*x+co*y, oz+z, roll+oroll, pitch+opitch, yaw+oyaw)


def _primitive_from_element(element, offset, model_name):
    """Um <visual> ou <collision> com <box>/<cylinder> -> primitiva no mundo,
    ou None (geometria nao suportada, ou box de piso — ver _FLOOR_MAX_*)."""
    geometry = element.find('geometry')
    if geometry is None:
        return None
    pose_text = element.findtext('pose') or '0 0 0 0 0 0'
    x, y, z, roll, pitch, yaw = (float(v) for v in pose_text.split())
    x, y, z, roll, pitch, yaw = _compose(offset, x, y, z, roll, pitch, yaw)
    box = geometry.find('box')
    cylinder = geometry.find('cylinder')
    if box is not None:
        sx, sy, sz = (float(v) for v in box.findtext('size').split())
        if sz <= _FLOOR_MAX_THICKNESS and z <= _FLOOR_MAX_CENTER_Z:
            return None
        return {'kind': 'box', 'model': model_name, 'x': x, 'y': y, 'z': z,
               'yaw': yaw, 'sx': sx, 'sy': sy, 'sz': sz}
    if cylinder is not None:
        r = float(cylinder.findtext('radius'))
        length = float(cylinder.findtext('length'))
        horizontal = abs(abs(roll)-math.pi/2) < _HORIZONTAL_ROLL_TOL
        return {'kind': 'bar' if horizontal else 'post', 'model': model_name,
               'x': x, 'y': y, 'z': z, 'roll': roll, 'pitch': pitch, 'yaw': yaw,
               'r': r, 'length': length}
    return None


def _model_primitives(model_root, model_name, offset=(0., 0., 0., 0., 0., 0.)):
    """Primitivas de um `<model>` (raiz do SDF ja parseado), no mundo.

    `<visual>` primeiro. Um `<collision>` so entra se NENHUM `<visual>` tiver
    o mesmo nome base (o nome menos o sufixo "_col", convencao usada em toda
    a arena) — e assim que se pega o teto do indoor_hall, que e so colisao
    (o SDF do hall documenta o motivo: desenhado, o teto inutilizava a vista
    de cima do Gazebo). Na arena isso nao muda nada: toda colisao de la tem
    um visual do mesmo nome, entao nenhuma primitiva nova aparece — conferido
    nos 104 <visual>/48 <collision> do model.sdf real, zero colisao orfa.
    """
    primitives = []
    visual_bases = set()
    for visual in model_root.findall('.//visual'):
        visual_bases.add(visual.attrib.get('name', ''))
        primitive = _primitive_from_element(visual, offset, model_name)
        if primitive is not None:
            primitives.append(primitive)
    for collision in model_root.findall('.//collision'):
        name = collision.attrib.get('name', '')
        base = name[:-4] if name.endswith('_col') else name
        if base in visual_bases:
            continue
        primitive = _primitive_from_element(collision, offset, model_name)
        if primitive is not None:
            primitives.append(primitive)
    return primitives


def load_arena(sdf_path):
    """Primitivas de UM model.sdf (por padrao, so a arena), em coordenadas
    do mundo, supondo que o modelo esta na origem sem rotacao.

    Isto NAO e a cena inteira — desde 20260914 sabe-se que o hall ao redor
    (`indoor_hall`) tambem aparece no /scan; use `load_world` para a bancada.
    Mantido porque e o que os testes de geometria pura da arena (fora do
    `load_world`) continuam usando, e porque "so a arena" e uma pergunta
    valida por si (ex.: verificar a barra vermelha isoladamente).
    """
    model_name = Path(sdf_path).parent.name
    root = ET.parse(sdf_path).getroot()
    return _model_primitives(root, model_name)


def load_world(world_path):
    """Primitivas de TODOS os modelos estaticos que um arquivo .world inclui.

    So `<include>` cujo `model://<nome>` resolve para um
    `<nome>/model.sdf` existente ao lado do mundo (em `../models/`) E cujo
    modelo e `<static>true</static>`. Isso exclui, sem lista especial:
      - o veiculo (`iris_imav`): nao tem model.sdf fixo, e gerado por run
        (`imav_sim.model_builder`) num diretorio de artifacts — e de
        qualquer forma nao seria obstaculo do proprio scan;
      - `landing_platform`: tem model.sdf, mas NAO e static (a calha se
        move); uma plataforma que anda nao tem uma pose unica para
        comparar contra um /scan parado, entao fica de fora do "esperado".

    A pose de cada `<include>` (ausente = identidade, como no `indoor_hall`
    deste mundo) e composta com a pose de cada primitiva por `_compose`.
    """
    world_path = Path(world_path)
    models_dir = world_path.resolve().parent.parent/'models'
    root = ET.parse(world_path).getroot()
    primitives = []
    for include in root.findall('.//include'):
        uri = (include.findtext('uri') or '').strip()
        name = uri.split('model://', 1)[-1] if 'model://' in uri else uri
        if not name:
            continue
        model_file = models_dir/name/'model.sdf'
        if not model_file.is_file():
            continue
        model_root = ET.parse(model_file).getroot()
        if (model_root.findtext('.//static') or '').strip() != 'true':
            continue
        pose_text = include.findtext('pose')
        offset = (tuple(float(v) for v in pose_text.split()) if pose_text
                 else (0., 0., 0., 0., 0., 0.))
        primitives.extend(_model_primitives(model_root, name, offset))
    return primitives


def _in_band(primitive, z_low, z_high):
    """Se a extensao vertical da primitiva cruza [z_low, z_high]."""
    if primitive['kind'] == 'box':
        z_min, z_max = primitive['z']-primitive['sz']/2, primitive['z']+primitive['sz']/2
    elif primitive['kind'] == 'post':
        z_min, z_max = (primitive['z']-primitive['length']/2,
                        primitive['z']+primitive['length']/2)
    else:  # 'bar': deitado, a secao transversal (circulo de raio r) e o que varre a altura
        z_min, z_max = primitive['z']-primitive['r'], primitive['z']+primitive['r']
    return not (z_max < z_low or z_min > z_high)


def primitives_in_band(primitives, z_low, z_high):
    """Primitivas (nao reduzidas a 2D) cuja extensao cruza [z_low, z_high].

    Para contar "quantas entraram, de qual modelo" sem contar em segmentos
    (uma caixa vira 4 no `slice_at`, o que infla a contagem por 4x)."""
    return [p for p in primitives if _in_band(p, z_low, z_high)]


def _rectangle_segments(cx, cy, ux, uy, half_length, half_width):
    """Retangulo centrado em (cx,cy), eixo longo (ux,uy) unitario, como
    4 segmentos em ordem (para caixa vista de cima e para barra deitada)."""
    px, py = -uy, ux
    corners = [
        (cx+half_length*ux+half_width*px, cy+half_length*uy+half_width*py),
        (cx+half_length*ux-half_width*px, cy+half_length*uy-half_width*py),
        (cx-half_length*ux-half_width*px, cy-half_length*uy-half_width*py),
        (cx-half_length*ux+half_width*px, cy-half_length*uy+half_width*py),
    ]
    return [{'kind': 'segment', 'a': corners[i], 'b': corners[(i+1) % 4]}
            for i in range(4)]


def _bar_axis_xy(roll, pitch, yaw):
    """Projecao no plano XY do eixo local Z do cilindro, girado por
    R = Rz(yaw) @ Ry(pitch) @ Rx(roll) — a convencao de pose do SDF."""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy_, sy_ = math.cos(yaw), math.sin(yaw)
    # Rx(roll) @ (0,0,1)
    x1, y1, z1 = 0.0, -sr, cr
    # Ry(pitch) @ (x1,y1,z1); a componente z resultante nao interessa aqui.
    x2, y2 = cp*x1+sp*z1, y1
    # Rz(yaw) @ (x2,y2,*)
    x3, y3 = cy_*x2-sy_*y2, sy_*x2+cy_*y2
    return x3, y3


def slice_at(primitives, z_low, z_high):
    """Primitivas que cruzam [z_low, z_high], reduzidas a segmentos/circulos.

    Cada elemento devolvido e {'kind': 'segment', 'a':, 'b':, 'model':} ou
    {'kind': 'circle', 'cx':, 'cy':, 'r':, 'model':}.
    """
    shapes = []
    for p in primitives_in_band(primitives, z_low, z_high):
        model = p.get('model')
        if p['kind'] == 'box':
            ux, uy = math.cos(p['yaw']), math.sin(p['yaw'])
            new_shapes = _rectangle_segments(p['x'], p['y'], ux, uy, p['sx']/2, p['sy']/2)
        elif p['kind'] == 'post':
            new_shapes = [{'kind': 'circle', 'cx': p['x'], 'cy': p['y'], 'r': p['r']}]
        else:  # 'bar'
            ax, ay = _bar_axis_xy(p['roll'], p['pitch'], p['yaw'])
            norm = math.hypot(ax, ay) or 1.0
            ux, uy = ax/norm, ay/norm
            new_shapes = _rectangle_segments(p['x'], p['y'], ux, uy, p['length']/2, p['r'])
        for shape in new_shapes:
            shape['model'] = model
        shapes.extend(new_shapes)
    return shapes


def ray_segment(o, d, a, b):
    """Distancia t>=0 ate o segmento a-b ao longo do raio o+t*d, ou inf.

    `d` deve ser unitario para que t seja a distancia real. Raio paralelo ao
    segmento (incluindo colinear) devolve inf — nao ha "quase-toque" aqui.
    """
    ox, oy = o
    dx, dy = d
    ax, ay = a
    bx, by = b
    ex, ey = bx-ax, by-ay
    denom = ex*dy-ey*dx
    if abs(denom) < 1e-12:
        return math.inf
    t = (ex*(ay-oy)-ey*(ax-ox))/denom
    s = (dx*(ay-oy)-dy*(ax-ox))/denom
    if t >= 0 and 0 <= s <= 1:
        return t
    return math.inf


def ray_circle(o, d, c, r):
    """Distancia t>=0 ate o circulo (c, r) ao longo do raio o+t*d, ou inf.

    Discriminante negativo (nenhuma interseccao) devolve inf antes de
    qualquer sqrt — nunca ha NaN, nem no caso tangente em que o discriminante
    fica a um bit de zero para qualquer lado.
    """
    ox, oy = o
    dx, dy = d
    cx, cy = c
    ocx, ocy = ox-cx, oy-cy
    a = dx*dx+dy*dy
    b = 2*(ocx*dx+ocy*dy)
    cc = ocx*ocx+ocy*ocy-r*r
    disc = b*b-4*a*cc
    if disc < 0:
        return math.inf
    sq = math.sqrt(disc)
    t1, t2 = (-b-sq)/(2*a), (-b+sq)/(2*a)
    lo, hi = min(t1, t2), max(t1, t2)
    if lo >= 0:
        return lo
    if hi >= 0:
        return hi
    return math.inf


def _segment_hits(ox, oy, dx, dy, a, b):
    """Vetorizado: t de `ray_segment` para um array de direcoes (dx, dy)."""
    ax, ay = a
    bx, by = b
    ex, ey = bx-ax, by-ay
    denom = ex*dy-ey*dx
    with np.errstate(divide='ignore', invalid='ignore'):
        t = (ex*(ay-oy)-ey*(ax-ox))/denom
        s = (dx*(ay-oy)-dy*(ax-ox))/denom
    valid = (np.abs(denom) > 1e-12) & (t >= 0) & (s >= 0) & (s <= 1)
    return np.where(valid, t, np.inf)


def _circle_hits(ox, oy, dx, dy, c, r):
    """Vetorizado: t de `ray_circle` para um array de direcoes (dx, dy)."""
    cx, cy = c
    ocx, ocy = ox-cx, oy-cy
    a = dx*dx+dy*dy
    b = 2*(ocx*dx+ocy*dy)
    cc = ocx*ocx+ocy*ocy-r*r
    disc = b*b-4*a*cc
    valid = disc >= 0
    sq = np.sqrt(np.where(valid, disc, 0.0))
    t1, t2 = (-b-sq)/(2*a), (-b+sq)/(2*a)
    lo, hi = np.minimum(t1, t2), np.maximum(t1, t2)
    t = np.where(lo >= 0, lo, np.where(hi >= 0, hi, np.inf))
    return np.where(valid, t, np.inf)


def expected_scan(shapes2d, x, y, yaw, angle_min, angle_increment, count,
                  range_min, range_max):
    """LaserScan.ranges esperado, por ray-casting 2D a partir de (x, y, yaw).

    `angle_min/angle_increment/count/range_min/range_max` sao os da mensagem
    medida — comparar so faz sentido setor a setor, na mesma grade angular
    que o `/scan` publicou. Um raio sem nada dentro de `range_max` devolve
    inf; um obstaculo mais perto que `range_min` e ignorado e o raio
    continua ate o proximo (a estereo tambem nao mede abaixo disso).

    Vetorizado por forma (nao por raio x forma): cada segmento/circulo
    resolve os `count` raios de uma vez com numpy, entao o custo e ~linear
    no numero de formas — a arena inteira (< 700 segmentos/circulos) para
    400 raios roda em milissegundos.
    """
    angles = yaw+angle_min+np.arange(count)*angle_increment
    dx, dy = np.cos(angles), np.sin(angles)
    ranges = np.full(count, np.inf)
    for shape in shapes2d:
        if shape['kind'] == 'segment':
            t = _segment_hits(x, y, dx, dy, shape['a'], shape['b'])
        else:
            t = _circle_hits(x, y, dx, dy, (shape['cx'], shape['cy']), shape['r'])
        # Abaixo do alcance minimo nao conta: nem para vencer o minimo
        # corrente, nem como retorno valido — o raio segue para o proximo.
        t = np.where(t >= range_min, t, np.inf)
        np.minimum(ranges, t, out=ranges)
    ranges[ranges > range_max] = np.inf
    return ranges
