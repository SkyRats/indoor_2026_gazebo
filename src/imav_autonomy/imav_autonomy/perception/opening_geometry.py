"""Passages found in metric depth first; colour only names what was found.

A window is a hole: a region beyond the working range, or with no return at
all, enclosed by a near surface that is itself planar. A bar has nothing
around it and a square painted on a panel has no step behind it, so both fail
here before the detector ever looks at a pixel's colour. Colour then answers
the only question left, red or blue, which is what the score depends on.

Ordering matters on hardware: hue under arena lighting is the least trustworthy
input available, and using it to search means a bad threshold finds nothing.
Using it to label means a bad threshold downgrades a passage that was already
located geometrically.
"""
import cv2
import numpy as np

from .window_geometry import (back_project, ordered_quad, plane_depth, plane_fit,
                              quad_on_plane)


def range_gate(depth, settings):
    """Pixels carrying a usable metric return inside the working range."""
    return (np.isfinite(depth) & (depth >= settings['min_depth'])
            & (depth <= settings['gate_depth']))


def panel_side_support(quad, near, opening, reach):
    """Near-surface support outside each opening side, independently.

    A global ring ratio can stay high when one entire side is absent.  Four
    outward strips make that failure explicit and observable.
    """
    quad = ordered_quad(quad)
    centre = quad.mean(axis=0)
    names = ('top', 'right', 'bottom', 'left')
    result = {}
    for index, name in enumerate(names):
        start, end = quad[index], quad[(index+1) % 4]
        middle = (start+end)/2
        outward = middle-centre
        length = np.linalg.norm(outward)
        if length < 1e-6:
            result[name] = 0.0
            continue
        outward = outward/length*reach
        polygon = np.rint(np.array([start, end, end+outward, start+outward])).astype(np.int32)
        strip = np.zeros(near.shape, np.uint8)
        cv2.fillConvexPoly(strip, polygon, 1)
        usable = (strip > 0) & ~opening
        result[name] = float((usable & near).sum())/max(1, int(usable.sum()))
    return result


def openings(depth, camera_matrix, settings, trace=None, dark=None):
    """Buracos atras de uma superficie proxima, medidos contra o plano dela.

    A busca parte da **superficie**, e nao da regiao distante. Procurar
    regiao distante em termos absolutos funciona de longe e falha de perto,
    que e quando importa: aproximando-se da janela, o que se ve pelo vao —
    a barra vermelha da Missao 1, o piso, a estrutura do hall — entra dentro
    do portao de alcance e passa a contar como superficie. O buraco deixa de
    existir como regiao distante e o candidato nunca se forma.

    Medido: com painel a 1.0 m e barra a 3.2 m pelo vao, a versao anterior
    devolvia zero candidato, enquanto com fundo a 8.0 m devolvia um.

    O portao de alcance agora so serve para achar superficie. O que conta
    como *atras* e sempre relativo ao plano ajustado nela, entao um obstaculo
    a 3.2 m fica atras de um painel a 1.0 m qualquer que seja o absoluto.

    `dark` (mascara de pixels ESCUROS da imagem de cor, ou None): a sala escura
    da Missao 2 e um vao sem fundo medivel — la dentro e preto e sem textura, a
    estereo nao devolve nada, e a regra "ausencia de leitura nao e prova de vao"
    (ADR 0008) a recusaria para sempre (run 20260920T110132: 0 ou 1 vao na parede
    da sala, nunca o azul). Com `dark`, um buraco sem profundidade mas ESCURO em
    `dark_opening_ratio` da area passa (e pixel escuro conta como "atras", porque
    no preto a estereo devolve ruido), marcado `DARK_INTERIOR` em vez de
    `MEASURED_BACKGROUND`. Quem chama so passa `dark` quando a travessia da sala
    foi pedida: nas janelas do percurso a regra do ADR 0008 continua inteira.

    Passando uma lista em `trace`, cada rejeicao registra o portao e o numero
    que a causou. Sem isso, "nao achou" e uma informacao so, e nao da para
    saber qual dos dez testes derrubou o quadro.
    """
    def reject(stage, **numbers):
        if trace is not None:
            trace.append(dict(stage=stage, **numbers))
    near = range_gate(depth, settings)
    count, labels, stats, _ = cv2.connectedComponentsWithStats(
        near.astype(np.uint8), 8)
    radius = settings['surround_ring_px']
    kernel = np.ones((2*radius+1, 2*radius+1), np.uint8)
    rim_kernel = np.ones((2*settings['border_band_px']+1,)*2, np.uint8)
    height, width = depth.shape
    found, claimed = [], np.zeros(depth.shape, bool)
    surfaces = sorted(range(1, count), key=lambda i: -stats[i][4])
    for index in surfaces:
        if stats[index][4] < settings['min_surface_area_px']:
            reject('min_surface_area_px', area=int(stats[index][4]))
            break
        surface = labels == index
        fitted = plane_fit(back_project(surface, depth, camera_matrix),
                           settings['surround_plane_tolerance'],
                           facing=settings['surface_facing_min'])
        if fitted is None:
            reject('surface_not_facing_camera', area=int(stats[index][4]))
            continue
        normal, centre, residual = fitted
        if residual > settings['surround_plane_tolerance']:
            reject('surface_not_planar', residual_m=residual)
            continue
        plane = plane_depth(normal, centre, depth.shape, camera_matrix)
        behind = ~np.isfinite(depth) | (depth > plane+settings['background_step_m'])
        if dark is not None:
            # Sala escura: no preto a estereo casa ruido com ruido e devolve
            # profundidade espuria, parte dela NO plano da parede — o vao de
            # ~21000 px virava pedacos de 30 a 1700 px (run 20260920T111152).
            # Pixel escuro nao tem profundidade confiavel: conta como atras.
            behind |= dark
        # O depth dentro da abertura vira sal-e-pimenta no alcance, e a regiao
        # 'atras' quebra em dezenas de pedacos abaixo da area minima: medido,
        # 48 a 75 rejeicoes por quadro alem de 2 m, com o vao inteiro valendo
        # 7700 px. Fechar antes de rotular junta o que a textura separou.
        span = settings['behind_close_px']
        if span > 1:
            behind = cv2.morphologyEx(behind.astype(np.uint8), cv2.MORPH_CLOSE,
                                      np.ones((span, span), np.uint8)) > 0
        # Confina a busca a silhueta da propria superficie. Uma passagem e um
        # buraco *na* superficie, e nao qualquer coisa atras do plano dela: de
        # longe o painel vira uma ilha pequena na imagem, "atras" passa a
        # incluir o corredor inteiro em volta, a abertura se funde com o mundo
        # e o conjunto encosta na borda — medido, 24 rejeicoes por
        # touches_image_border a 3.5 e 4.0 m.
        silhouette = np.zeros(depth.shape, np.uint8)
        cv2.drawContours(silhouette, cv2.findContours(
            surface.astype(np.uint8), cv2.RETR_EXTERNAL,
            cv2.CHAIN_APPROX_SIMPLE)[0], -1, 255, cv2.FILLED)
        behind &= silhouette > 0
        parts, part_labels, part_stats, _ = cv2.connectedComponentsWithStats(
            behind.astype(np.uint8), 8)
        reachable = (cv2.dilate(surface.astype(np.uint8), kernel) > 0)
        for part in range(1, parts):
            x, y, w, h, area = part_stats[part]
            if area < settings['min_opening_area_px']:
                reject('min_opening_area_px', area=int(area))
                continue
            if x == 0 or y == 0 or x+w == width or y+h == height:
                reject('touches_image_border', box=[int(x), int(y), int(w), int(h)])
                continue
            component = part_labels == part
            if not (component & reachable).any() or (component & claimed).any():
                continue
            ring = (cv2.dilate(component.astype(np.uint8), kernel) > 0) & ~component
            ring_near = ring & near
            surround_ratio = float(ring_near.sum())/max(1, int(ring.sum()))
            if surround_ratio < settings['surround_near_ratio']:
                reject('surround_near_ratio', ratio=surround_ratio, area=int(area))
                continue
            surround_depth = float(np.median(depth[ring_near]))
            finite = component & np.isfinite(depth)
            evidence = float(finite.sum())/max(1, int(component.sum()))
            # Ausencia de leitura nao e prova de vao. Antes, um buraco sem
            # retorno nenhum virava degrau infinito e era aceito — e qualquer
            # trecho sem textura cercado por superficie proxima e plana virava
            # janela no fundo da cena, com muita frequencia. O ADR 0008 ja
            # exigia que depth ausente permanecesse desconhecido.
            darkness = (0.0 if dark is None else
                        float((component & dark).sum())/max(1, int(component.sum())))
            dark_interior = dark is not None and darkness >= settings['dark_opening_ratio']
            if not dark_interior and evidence < settings['opening_evidence_ratio']:
                reject('opening_evidence_ratio', evidence=evidence, area=int(area),
                       darkness=darkness)
                continue
            # Degrau negativo e a borda mais longe que o meio: nao e vao, e
            # uma saliencia. O mesmo teste cobre os dois casos. Num interior
            # escuro nao ha fundo medido: o degrau registrado e o minimo exigido.
            step = (float(settings['background_step_m']) if dark_interior
                    else float(np.median(depth[finite]))-surround_depth)
            if step < settings['background_step_m']:
                reject('background_step_m', step_m=step, area=int(area))
                continue
            contour = max(cv2.findContours((component*255).astype(np.uint8),
                                           cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0],
                          key=cv2.contourArea)
            quad = cv2.approxPolyDP(contour, .03*cv2.arcLength(contour, True), True)
            if len(quad) != 4 or not cv2.isContourConvex(quad):
                reject('not_a_convex_quad', corners=len(quad), area=int(area))
                continue
            quad = ordered_quad(quad)
            shortest = float(np.min(np.linalg.norm(quad-np.roll(quad, 1, axis=0), axis=1)))
            if shortest < settings['min_quad_side_px']:
                reject('min_quad_side_px', side_px=shortest)
                continue
            side_support = panel_side_support(quad, near, component, radius)
            weakest = min(side_support.values(), default=0.0)
            if weakest < settings['window_side_support_min']:
                reject('window_side_support_min', weakest=weakest,
                       sides=side_support, area=int(area))
                continue
            metric = quad_on_plane(quad, camera_matrix, normal, centre)
            if metric is None:
                reject('opening_metric_projection', area=int(area))
                continue
            filled = np.zeros(depth.shape, np.uint8)
            cv2.drawContours(filled, [contour], -1, 255, cv2.FILLED)
            far_ratio = float(component.sum())/max(1, int((filled > 0).sum()))
            if far_ratio < settings['opening_far_ratio']:
                reject('opening_far_ratio', ratio=far_ratio, area=int(area))
                continue
            claimed |= component
            # Anel fino, da largura da tinta, para classificar cor. O anel
            # largo de suporte e dominado pelo painel e dilui a moldura.
            rim = (cv2.dilate(component.astype(np.uint8), rim_kernel) > 0) & ~component
            filled_mask = filled > 0
            measured_background = (filled_mask & np.isfinite(depth)
                                   & (depth > plane+settings['background_step_m']))
            missing_depth = filled_mask & ~np.isfinite(depth)
            panel_surface = (filled_mask & np.isfinite(depth)
                             & (np.abs(depth-plane) <= settings['surround_plane_tolerance']))
            filled_count = max(1, int(filled_mask.sum()))
            found.append({'component': component, 'ring': ring, 'rim': rim,
                          'depth_quad': quad, 'plane_normal': normal,
                          'plane_centre': centre, 'surround_ratio': surround_ratio,
                          'surround_depth_m': surround_depth,
                          'surround_plane_residual_m': residual, 'far_ratio': far_ratio,
                          'background_step_m': step, 'depth_evidence': evidence,
                          'background_depth_state': ('DARK_INTERIOR' if dark_interior
                                                     else 'MEASURED_BACKGROUND'),
                          'background_measured_ratio': float(measured_background.sum())/filled_count,
                          'missing_depth_ratio': float(missing_depth.sum())/filled_count,
                          'panel_surface_ratio': float(panel_surface.sum())/filled_count,
                          'panel_side_support': side_support,
                          'measured_width_m': metric['width_m'],
                          'measured_height_m': metric['height_m'],
                          'metric_corners_camera': metric['corners'],
                          'area_px': int(component.sum())})
    return found


def colour_masks(bgr, settings):
    """Blue and red masks. Red wraps around zero in the OpenCV hue circle."""
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    saturation, value = settings['saturation_min'], settings['value_min']
    blue = cv2.inRange(hsv, (settings['blue_h_min'], saturation, value),
                       (settings['blue_h_max'], 255, 255))
    red = cv2.bitwise_or(
        cv2.inRange(hsv, (0, saturation, value), (settings['red_h_low_max'], 255, 255)),
        cv2.inRange(hsv, (settings['red_h_high_min'], saturation, value), (179, 255, 255)))
    return {'blue': blue, 'red': red}


def classify_border(opening, masks, settings):
    """Name the passage by the colour painted on the rim that encloses it.

    An unpainted hole is a door or a gap between obstacles: it scores nothing
    and is not a passage this mission cares about.
    """
    rim = opening['rim']
    total = max(1, int(rim.sum()))
    ratios = {name: float((rim & (mask > 0)).sum())/total for name, mask in masks.items()}
    ranked = sorted(ratios.items(), key=lambda item: -item[1])
    (name, best), (_, runner_up) = ranked[0], ranked[1]
    # Absoluto e relativo: a tinta encolhe com a distancia, entao o piso
    # sozinho nao serve, e duas cores parecidas na borda nao decidem nada.
    if best < settings['border_colour_ratio'] or best < 2*runner_up:
        return None, ratios
    return name, ratios


def colour_on_opening_plane(mask, depth, camera_matrix, opening, settings):
    """Keep a candidate's colour only on its supporting panel plane.

    A second object with the same paint can be visible through the opening.
    In HSV both depths become one connected component, filling the frame hole
    before :func:`colour_hole_quads` can recover its inner edge.  Depth has
    already established which pixels are the opening and which plane encloses
    it, so use that evidence to separate the two colour layers.

    Missing depth outside the opening stays eligible: thin painted bars are
    exactly where stereo commonly has no return.  Pixels geometrically inside
    the measured opening are always removed, while finite returns outside it
    must agree with the panel plane.
    """
    expected = plane_depth(opening['plane_normal'], opening['plane_centre'],
                           depth.shape, camera_matrix)
    finite = np.isfinite(depth) & np.isfinite(expected)
    on_plane = ~finite | (np.abs(depth-expected) <= settings['depth_tolerance'])

    component = opening['component'].astype(bool)
    reach = max(settings['surround_ring_px'], settings['border_band_px'])
    local = cv2.dilate(component.astype(np.uint8),
                       np.ones((2*reach+1, 2*reach+1), np.uint8)) > 0
    # Missing stereo on the thin frame can make the geometric component grow
    # over the paint itself.  Preserve only a narrow unknown band at that
    # component boundary; unknown same-colour background deeper in the hole
    # must not fill it again.
    inside_distance = cv2.distanceTransform(component.astype(np.uint8),
                                             cv2.DIST_L2, 3)
    unknown_edge = (component & ~finite
                    & (inside_distance <= settings['border_band_px']))
    selected = ((mask > 0) & local & on_plane
                & (~component | unknown_edge))
    return (selected.astype(np.uint8)*255)
