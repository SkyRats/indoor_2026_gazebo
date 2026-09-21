"""Known geometric projections and failure cases for the RGB-D prototype."""
import math
import xml.etree.ElementTree as ET

import cv2
import numpy as np
import pytest

from conftest import CONFIG, ROOT
from imav_bringup.profiles import load
from imav_autonomy.perception.opening_geometry import (
    classify_border, colour_masks, colour_on_opening_plane, openings)
from imav_autonomy.perception.scan_geometry import panel_direction, scan_points
from imav_autonomy.perception.window_geometry import (
    PassageTracker, WindowTargetTracker, colour_hole_quads, estimate_window,
    metric_size_matches, orientation_from_line, transform_matrix,
    window_handover_complete)
from imav_autonomy.perception.stereo_geometry import StereoDepth


ARENA = ROOT / 'src/imav_sim/models/imav2026_arena/model.sdf'


def frame_bars(material):
    """Painted bars of the arena asset, grouped by window, as (pose, size)."""
    groups = {}
    for visual in ET.parse(ARENA).getroot().findall('.//visual'):
        if visual.findtext('material/script/name', '') != material:
            continue
        name = visual.attrib['name']
        pose = [float(v) for v in visual.findtext('pose').split()][:3]
        size = [float(v) for v in visual.findtext('geometry/box/size').split()]
        groups.setdefault(name.rsplit('_', 1)[0], {})[name.rsplit('_', 1)[1]] = (pose, size)
    return groups


def scene(distance=2.0, rotation=(.1, .2, .03), background=8.0):
    cfg = load('sim_m1_perception', CONFIG)['perception']
    matrix = np.array([[320., 0, 320], [0, 320, 240], [0, 0, 1]])
    half_w, half_h = cfg['blue_frame_inner_width']/2, cfg['blue_frame_inner_height']/2
    points = np.array([[-half_w, -half_h, 0], [half_w, -half_h, 0],
                       [half_w, half_h, 0], [-half_w, half_h, 0]])
    rvec, tvec = np.array(rotation), np.array([0., 0., distance])
    quad = cv2.projectPoints(points, rvec, tvec, matrix, np.zeros(5))[0].reshape(-1, 2)
    mask = np.zeros((480, 640), np.uint8)
    cv2.polylines(mask, [quad.astype(np.int32)], True, 255, 5)
    depth = np.full(mask.shape, background, np.float32)
    v, u = np.nonzero(mask)
    normal = cv2.Rodrigues(rvec)[0][:, 2]
    rays = np.column_stack(((u-320)/320, (v-240)/320, np.ones(len(u))))
    depth[v, u] = (normal @ tvec)/(rays @ normal)
    return cfg, matrix, quad, mask, depth, normal


@pytest.mark.parametrize('distance', [1.0, 2.5, 9.0])
def test_same_window_at_different_distances_has_distinct_metric_pose(distance):
    cfg, matrix, quad, mask, depth, normal = scene(distance)
    result = estimate_window(quad, depth, matrix, mask, cfg,
                             cfg['blue_frame_inner_width'], cfg['blue_frame_inner_height'])
    assert result['center'] == pytest.approx([0, 0, distance], abs=1e-5)
    assert result['rotation'][:, 2] == pytest.approx(normal, abs=1e-5)
    assert result['state'] == 'DEPTH_VERIFIED'


@pytest.mark.parametrize('bad_depth', [np.nan, 0., 8.0])
def test_missing_or_background_depth_never_confirms_window(bad_depth):
    cfg, matrix, quad, mask, depth, _ = scene()
    depth[mask > 0] = bad_depth
    result = estimate_window(quad, depth, matrix, mask, cfg,
                             cfg['blue_frame_inner_width'], cfg['blue_frame_inner_height'])
    assert result['state'] == 'POSE_ONLY'
    assert result['depth_support'] == 0


def test_window_center_background_does_not_change_frame_pose():
    cfg, matrix, quad, mask, depth, _ = scene(background=11.0)
    result = estimate_window(quad, depth, matrix, mask, cfg,
                             cfg['blue_frame_inner_width'], cfg['blue_frame_inner_height'])
    assert result['center'][2] == pytest.approx(2.0, abs=1e-5)
    assert result['state'] == 'DEPTH_VERIFIED'


def test_blue_solid_panel_is_not_a_window():
    cfg = load('sim_m1_perception', CONFIG)['perception']
    image = np.zeros((480, 640, 3), np.uint8)
    cv2.rectangle(image, (200, 120), (400, 320), (255, 0, 0), -1)
    assert not colour_hole_quads(colour_masks(image, cfg)['blue'], cfg)[1]
    cv2.rectangle(image, (210, 130), (390, 310), (0, 0, 0), -1)
    assert len(colour_hole_quads(colour_masks(image, cfg)['blue'], cfg)[1]) == 1


def test_hole_smaller_than_the_profile_threshold_is_not_a_candidate():
    """O limiar em pixel decide se a janela distante existe; ele e do perfil."""
    cfg = dict(load('sim_m1_perception', CONFIG)['perception'])
    image = np.zeros((480, 640, 3), np.uint8)
    cv2.rectangle(image, (300, 220), (340, 260), (255, 0, 0), -1)
    cv2.rectangle(image, (308, 228), (332, 252), (0, 0, 0), -1)
    assert len(colour_hole_quads(colour_masks(image, cfg)['blue'], cfg)[1]) == 1
    cfg['min_contour_area_px'] = 5000
    assert not colour_hole_quads(colour_masks(image, cfg)['blue'], cfg)[1]


def test_tracker_keeps_near_and_far_identical_windows_separate():
    tracker = PassageTracker()
    first = tracker.update([{'center': np.array([2., 0, 0])},
                            {'center': np.array([10., 0, 0])}], 1.)
    second = tracker.update([{'center': np.array([10.01, 0, 0])},
                             {'center': np.array([2.01, 0, 0])}], 1.1)
    assert first[0]['id'] == second[1]['id']
    assert first[1]['id'] == second[0]['id']
    assert first[0]['id'] != first[1]['id']
    tracker.update([], 3.)
    assert not tracker.tracks


def test_stereo_recovers_depth_from_known_disparity_and_rejects_blank():
    rng = np.random.default_rng(42)
    left = rng.integers(0, 256, (120, 320), dtype=np.uint8)
    right = np.zeros_like(left)
    right[:, :-10] = left[:, 10:]
    lp = np.array([[200., 0, 160, 0], [0, 200, 60, 0], [0, 0, 1, 0]])
    rp = lp.copy()
    rp[0, 3] = -20
    engine = StereoDepth(64, 5)
    depth, _ = engine.compute(left, right, lp, rp, .3, 12.)
    assert np.nanmedian(depth[20:-20, 80:240]) == pytest.approx(2., abs=.05)
    blank, confidence = engine.compute(left*0, right*0, lp, rp, .3, 12.)
    assert not np.isfinite(blank).any()
    assert np.all(confidence == 100)
    with pytest.raises(ValueError, match='baseline'):
        engine.compute(left, right, lp, lp, .3, 12.)


def test_invalid_tf_quaternion_is_rejected():
    with pytest.raises(ValueError):
        transform_matrix((0, 0, 0), (0, 0, 0, 0))


def test_pnp_dimension_is_the_painted_edge_measured_in_the_arena_asset():
    """A pose escala com a dimensao assumida: 3 cm de tinta viraram 19 cm de erro."""
    cfg = load('sim_m1_perception', CONFIG)['perception']
    for window, bars in frame_bars('IMAV/WindowFrameBlue').items():
        (left, left_size), (right, _) = bars['l'], bars['r']
        (bottom, bottom_size), (top, _) = bars['b'], bars['t']
        inner_width = abs(right[1]-left[1])-left_size[1]
        inner_height = abs(top[2]-bottom[2])-bottom_size[2]
        assert inner_width == pytest.approx(cfg['blue_frame_inner_width'], abs=1e-6), window
        assert inner_height == pytest.approx(cfg['blue_frame_inner_height'], abs=1e-6), window
        # A tinta invade o vao; o vao passavel e maior que a borda detectada.
        assert cfg['blue_aperture_width'] > cfg['blue_frame_inner_width']
        assert cfg['blue_aperture_height'] > cfg['blue_frame_inner_height']


def test_aperture_matches_the_panel_opening_the_vehicle_flies_through():
    """O vao vem do painel OSB e do rulebook, nao da moldura pintada."""
    cfg = load('sim_m1_perception', CONFIG)['perception']
    panels = {}
    for visual in ET.parse(ARENA).getroot().findall('.//visual'):
        if not visual.attrib['name'].startswith('win_panel_'):
            continue
        pose = [float(v) for v in visual.findtext('pose').split()][:3]
        size = [float(v) for v in visual.findtext('geometry/box/size').split()]
        panels[visual.attrib['name']] = (pose, size)
    left, left_size = panels['win_panel_edge_l']
    mid, mid_size = panels['win_panel_mid']
    bottom, bottom_size = panels['win_panel_bottom']
    top, top_size = panels['win_panel_top']
    # Distancia entre as faces que se olham, sem supor de que lado do eixo o
    # vao azul esta (arena_builder: window_panel.blue_side espelha o painel).
    assert abs(mid[1]-left[1])-mid_size[1]/2-left_size[1]/2 == pytest.approx(cfg['blue_aperture_width'])
    assert (top[2]-top_size[2]/2)-(bottom[2]+bottom_size[2]/2) == pytest.approx(cfg['blue_aperture_height'])


# --- busca por profundidade: a cor rotula, nao procura (ADR 0009) ---

MATRIX = np.array([[320., 0, 320], [0, 320, 240], [0, 0, 1]])


def depth_scene(kind, panel=2.5, background=8.0):
    """Cenarios sinteticos em profundidade, sem nenhuma cor envolvida."""
    depth = np.full((480, 640), np.nan, np.float32)
    if kind == 'window_in_panel':
        depth[80:400, 160:480] = panel          # painel largo
        depth[180:300, 260:380] = background    # vao, atras do alcance
    elif kind == 'painted_square':
        depth[80:400, 160:480] = panel          # tudo no mesmo plano
    elif kind == 'bars':                        # moldura fina, nada em volta
        cv2.rectangle(depth, (260, 180), (380, 300), panel, 5)
    elif kind == 'window_with_bar_behind':      # missao 1: barra atras do vao
        depth[80:400, 160:480] = panel
        depth[180:300, 260:380] = background
        depth[232:240, 250:390] = panel+1.6     # barra atras, cruzando o vao inteiro
    elif kind == 'open_to_border':              # buraco que toca a borda
        depth[80:400, 160:480] = panel
        depth[180:300, 260:640] = background
    return depth


def painted(colour, thickness=14):
    image = np.zeros((480, 640, 3), np.uint8)
    bgr = (255, 0, 0) if colour == 'blue' else (0, 0, 255)
    cv2.rectangle(image, (260, 180), (380, 300), bgr, thickness)
    return image


def test_depth_alone_finds_the_opening_without_looking_at_colour():
    cfg = load('sim_m1_perception', CONFIG)['perception']
    found = openings(depth_scene('window_in_panel'), MATRIX, cfg)
    assert len(found) == 1
    assert found[0]['surround_ratio'] > .9
    assert found[0]['background_step_m'] == pytest.approx(5.5, abs=.1)


def test_square_painted_on_a_flat_panel_has_no_step_and_is_rejected():
    cfg = load('sim_m1_perception', CONFIG)['perception']
    assert not openings(depth_scene('painted_square'), MATRIX, cfg)


def test_bars_have_no_supporting_surface_and_are_rejected():
    """Duas barras e dois postes fecham um retangulo, mas nao ha painel em volta."""
    cfg = load('sim_m1_perception', CONFIG)['perception']
    assert not openings(depth_scene('bars'), MATRIX, cfg)


def test_region_touching_the_image_border_is_not_an_enclosed_opening():
    cfg = load('sim_m1_perception', CONFIG)['perception']
    assert not openings(depth_scene('open_to_border'), MATRIX, cfg)


def test_background_inside_the_gate_removes_the_step():
    """Fundo a 3 m com portao em 5 m: o degrau existe mas nao e uma abertura util."""
    cfg = dict(load('sim_m1_perception', CONFIG)['perception'])
    cfg['background_step_m'] = 2.0
    assert not openings(depth_scene('window_in_panel', background=3.0), MATRIX, cfg)


@pytest.mark.parametrize('colour', ['blue', 'red'])
def test_colour_names_the_passage_after_depth_has_found_it(colour):
    cfg = load('sim_m1_perception', CONFIG)['perception']
    opening = openings(depth_scene('window_in_panel'), MATRIX, cfg)[0]
    name, ratios = classify_border(opening, colour_masks(painted(colour), cfg), cfg)
    assert name == colour
    assert ratios[colour] > ratios['red' if colour == 'blue' else 'blue']


def test_depth_separates_blue_frame_from_same_blue_object_behind_it():
    """Run 20260914T041759: the final frame and background merged in HSV."""
    cfg = load('sim_m1_perception', CONFIG)['perception']
    depth = depth_scene('window_in_panel')
    image = painted('blue')
    # A blue surface behind the opening touches its blue frame in the image.
    # Colour alone therefore sees a filled component, not a square hole.
    image[180:301, 260:381] = (255, 0, 0)
    raw = colour_masks(image, cfg)['blue']
    assert not colour_hole_quads(raw, cfg)[1]

    opening = openings(depth, MATRIX, cfg)[0]
    separated = colour_on_opening_plane(raw, depth, MATRIX, opening, cfg)
    quads = colour_hole_quads(separated, cfg)[1]
    assert len(quads) == 1
    assert quads[0].mean(axis=0) == pytest.approx(
        opening['depth_quad'].mean(axis=0), abs=2)


def test_depth_colour_fusion_keeps_unmeasured_pixels_of_the_thin_frame():
    """No stereo return on paint is unknown, not a reason to erase colour."""
    cfg = load('sim_m1_perception', CONFIG)['perception']
    depth = depth_scene('window_in_panel')
    mask = colour_masks(painted('blue'), cfg)['blue']
    depth[mask > 0] = np.nan
    opening = openings(depth, MATRIX, cfg)[0]
    separated = colour_on_opening_plane(mask, depth, MATRIX, opening, cfg)
    assert len(colour_hole_quads(separated, cfg)[1]) == 1


def test_unpainted_hole_is_found_but_not_classified():
    """Uma porta e um buraco de verdade; sem pintura, nao pontua e nao interessa."""
    cfg = load('sim_m1_perception', CONFIG)['perception']
    opening = openings(depth_scene('window_in_panel'), MATRIX, cfg)[0]
    blank = np.full((480, 640, 3), 90, np.uint8)
    assert classify_border(opening, colour_masks(blank, cfg), cfg)[0] is None


def test_red_window_does_not_fit_the_vehicle_and_blue_does():
    """A auditoria do rulebook vira checagem executavel, por classe."""
    profile = load('sim_m1_perception', CONFIG)
    cfg, vehicle = profile['perception'], profile['vehicle']
    needed = vehicle['envelope_width']+2*vehicle['clearance_margin']
    assert cfg['blue_aperture_width'] > needed
    assert cfg['red_aperture_width'] < needed


def test_a_bar_seen_through_the_window_does_not_split_the_opening():
    """O que aparece atras do vao nao pode quebrar a abertura em lascas."""
    cfg = load('sim_m1_perception', CONFIG)['perception']
    found = openings(depth_scene('window_with_bar_behind'), MATRIX, cfg)
    assert len(found) == 1
    assert found[0]['area_px'] > 12000          # o vao inteiro, nao um pedaco
    assert found[0]['far_ratio'] > .8


# --- fusao LiDAR + camera: a guinada que a camera de frente nao ve (ADR 0010) ---

def wall_scan(yaw_deg, distance=1.7, through=True, noise=0.010, seed=3):
    """Ecos de uma parede inclinada, com raios atravessando o vao no meio."""
    rng = np.random.default_rng(seed)
    normal = np.array([math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg)), 0.])
    points = []
    for offset in np.linspace(-.75, .75, 90):
        along = np.array([-normal[1], normal[0], 0.])
        point = normal*distance+along*offset
        if through and abs(offset) < .30:          # vao: o raio segue e bate longe
            point = point*2.4
        points.append(point+rng.normal(0, noise, 3)*[1, 1, 0])
    return np.array(points)


def test_lidar_recovers_wall_yaw_far_better_than_a_frontal_camera():
    """16 graus do IPPE contra decimos de grau daqui; e a mesma parede."""
    cfg = load('sim_m1_perception', CONFIG)['perception']
    for truth in (0., 5., -8.):
        points = wall_scan(truth)
        normal = np.array([1., 0, 0])                      # plano de visao, so um palpite
        found = panel_direction(points, normal, np.array([1.7, 0, 0]), cfg)
        assert found is not None, truth
        along = found['direction']
        measured = math.degrees(math.atan2(along[0], along[1]))
        error = abs((measured-(-truth)+90) % 180-90)
        assert error < 1.0, (truth, measured, error)


def test_returns_through_the_opening_do_not_bend_the_wall():
    """A media entre painel e fundo nao pertence a nenhum dos dois."""
    cfg = load('sim_m1_perception', CONFIG)['perception']
    points = wall_scan(0., through=True)
    found = panel_direction(points, np.array([1., 0, 0]), np.array([1.7, 0, 0]), cfg)
    assert found['points'] < len(points)          # o fundo ficou de fora
    assert found['residual_m'] < .03


def test_too_short_a_wall_segment_is_refused():
    """Precisao angular e ruido sobre extensao: trecho curto mente bem."""
    cfg = load('sim_m1_perception', CONFIG)['perception']
    points = wall_scan(0.)[42:48]
    assert panel_direction(points, np.array([1., 0, 0]), np.array([1.7, 0, 0]), cfg) is None


def test_orientation_from_line_keeps_the_lidar_angle_and_drops_the_rest():
    """A normal fica perpendicular a reta; nenhuma referencia de gravidade entra."""
    direction = np.array([1., 0., 0.])
    vision = np.array([.15, .1, -.98])            # normal da visao, varios graus torta
    center = np.array([0., 0., 2.])
    rotation = orientation_from_line(direction, vision, center)
    assert np.linalg.det(rotation) == pytest.approx(1., abs=1e-9)
    assert rotation[:, 2] @ center > 0            # normal sai pelo vao
    assert abs(rotation[:, 2] @ direction) < 1e-12   # perpendicular a reta do LiDAR
    assert abs(abs(rotation[:, 0] @ direction)-1) < 1e-12  # X segue a reta


def test_orientation_ignores_the_vision_error_along_the_lidar_line():
    """Erro de visao na direcao que o LiDAR mede nao sobrevive."""
    direction = np.array([1., 0., 0.])
    center = np.array([0., 0., 2.])
    clean = orientation_from_line(direction, np.array([0., 0., -1.]), center)
    tilted = orientation_from_line(direction, np.array([.30, 0., -.95]), center)
    assert np.allclose(clean, tilted, atol=1e-9)


def test_scan_points_drop_invalid_and_out_of_range():
    class Scan:
        ranges = [float('nan'), .05, 1.5, 40., float('inf')]
        angle_min, angle_increment = 0., .1
        range_min, range_max = .1, 12.
    points = scan_points(Scan(), .3, 12.)
    assert len(points) == 1
    assert np.linalg.norm(points[0]) == pytest.approx(1.5)


def test_a_long_wall_along_the_view_is_not_the_panel():
    """Medido no simulador: o RANSAC preferia 15 m de parede lateral a 1.5 m de painel."""
    cfg = load('sim_m1_perception', CONFIG)['perception']
    corridor = np.column_stack((np.linspace(.5, 12., 120), np.full(120, -1.4), np.zeros(120)))
    points = np.vstack([wall_scan(0.), corridor])
    found = panel_direction(points, np.array([1., 0, 0]), np.array([1.7, 0, 0]), cfg)
    assert found is not None
    assert found['span_m'] < 2.0
    assert found['off_plane_deg'] < cfg['scan_max_disagreement_deg']


def test_a_hole_with_no_depth_reading_is_unknown_and_not_a_passage():
    """O codigo tratava buraco sem retorno como degrau infinito e aceitava.
    Qualquer trecho sem textura cercado por superficie proxima e plana virava
    janela no fundo da cena. ADR 0008: depth ausente nao implica vao livre."""
    cfg = load('sim_m1_perception', CONFIG)['perception']
    depth = np.full((480, 640), np.nan, np.float32)
    depth[80:400, 160:480] = 2.5          # painel proximo e plano
    depth[180:300, 260:380] = np.nan      # buraco sem leitura nenhuma
    assert not openings(depth, MATRIX, cfg)


def test_the_same_hole_is_accepted_once_the_background_is_actually_measured():
    cfg = load('sim_m1_perception', CONFIG)['perception']
    depth = np.full((480, 640), np.nan, np.float32)
    depth[80:400, 160:480] = 2.5
    depth[180:300, 260:380] = 8.0         # fundo medido, degrau de 5.5 m
    found = openings(depth, MATRIX, cfg)
    assert len(found) == 1
    assert found[0]['depth_evidence'] == pytest.approx(1.0)


def test_a_rim_farther_than_the_middle_is_a_bulge_and_not_an_opening():
    """Borda mais longe que o meio da degrau negativo: e saliencia."""
    cfg = load('sim_m1_perception', CONFIG)['perception']
    depth = np.full((480, 640), np.nan, np.float32)
    depth[80:400, 160:480] = 4.0          # painel longe
    depth[180:300, 260:380] = 1.5         # meio perto
    assert not openings(depth, MATRIX, cfg)


def test_partial_readings_below_the_evidence_floor_are_refused():
    cfg = load('sim_m1_perception', CONFIG)['perception']
    depth = np.full((480, 640), np.nan, np.float32)
    depth[80:400, 160:480] = 2.5
    depth[180:300, 260:380] = np.nan
    depth[180:195, 260:380] = 8.0         # so ~12% do vao tem leitura
    assert not openings(depth, MATRIX, cfg)


@pytest.mark.parametrize('panel,behind', [(2.5, 8.0), (1.0, 8.0), (1.0, 3.2),
                                          (1.0, 4.5), (0.7, 2.0)])
def test_the_opening_is_found_whatever_is_visible_through_it(panel, behind):
    """Procurar regiao distante em absoluto funciona de longe e falha de
    perto: aproximando-se, o que se ve pelo vao — a barra vermelha a 3.2 m,
    o piso, o hall — entra no portao de alcance e conta como superficie.
    Medido antes da correcao: painel a 1.0 m com barra a 3.2 m devolvia zero.
    """
    cfg = load('sim_m1_perception', CONFIG)['perception']
    depth = np.full((480, 640), np.nan, np.float32)
    depth[40:440, 60:580] = panel
    depth[170:310, 240:400] = behind
    found = openings(depth, MATRIX, cfg)
    assert len(found) == 1, (panel, behind)
    assert found[0]['background_step_m'] == pytest.approx(behind-panel, abs=.05)


def test_a_shallow_step_is_still_refused_at_close_range():
    """A busca ficou relativa ao plano, nao mais permissiva."""
    cfg = load('sim_m1_perception', CONFIG)['perception']
    depth = np.full((480, 640), np.nan, np.float32)
    depth[40:440, 60:580] = 1.0
    depth[170:310, 240:400] = 1.2
    assert not openings(depth, MATRIX, cfg)


def test_the_floor_is_not_a_supporting_surface():
    """De longe a mascara de proximidade funde painel, tapete e paredes num
    componente so, e o tapete tem area muito maior: o RANSAC escolhia o CHAO
    e tudo acima dele virava falso vao. Medido no dataset, |nz| do painel a
    1.2 m e 1.00 e o do chao a 2.0 m e 0.01."""
    from imav_autonomy.perception.window_geometry import plane_fit
    rng = np.random.default_rng(1)
    # Chao: plano horizontal no frame optico, normal ~ (0, 1, 0).
    floor = np.column_stack((rng.uniform(-2, 2, 400), np.full(400, 1.5),
                             rng.uniform(1, 6, 400)))
    assert plane_fit(floor, .05, facing=.5) is None
    # Painel: plano frontal, normal ~ (0, 0, 1).
    panel = np.column_stack((rng.uniform(-1, 1, 400), rng.uniform(-1, 1, 400),
                             np.full(400, 2.5)))
    normal = plane_fit(panel, .05, facing=.5)[0]
    assert abs(normal[2]) > .99


def test_the_dominant_plane_is_the_panel_even_when_the_floor_has_more_area():
    from imav_autonomy.perception.window_geometry import plane_fit
    rng = np.random.default_rng(2)
    floor = np.column_stack((rng.uniform(-2, 2, 3000), np.full(3000, 1.5),
                             rng.uniform(1, 6, 3000)))
    panel = np.column_stack((rng.uniform(-.7, .7, 600), rng.uniform(-.5, .5, 600),
                             np.full(600, 2.5)))
    normal, centre, _ = plane_fit(np.vstack([floor, panel]), .05, facing=.5)
    assert abs(normal[2]) > .99, 'escolheu o chao apesar do facing'
    assert centre[2] == pytest.approx(2.5, abs=.1)


def test_an_opening_is_a_hole_in_the_surface_and_not_the_world_around_it():
    """De longe o painel vira uma ilha pequena e 'atras do plano dele' passava
    a incluir o corredor inteiro: a abertura fundia com o mundo e o conjunto
    encostava na borda da imagem."""
    cfg = load('sim_m1_perception', CONFIG)['perception']
    depth = np.full((480, 640), 9.0, np.float32)   # mundo longe, em toda volta
    depth[170:310, 250:390] = 3.0                  # painel: ilha no meio
    depth[210:270, 290:350] = 8.0                  # vao dentro dele
    found = openings(depth, MATRIX, cfg)
    assert len(found) == 1
    assert found[0]['area_px'] < 5000, 'engoliu o mundo em volta do painel'


# --- aquisicao temporal e tracking local da moldura ---

def tracked_observation(distance=2.0, target_id=0, **changes):
    cfg = load('sim_m1_perception', CONFIG)['perception']
    width, height = cfg['blue_aperture_width'], cfg['blue_aperture_height']
    centre = np.array([0., 0., distance])
    corners = np.array([[-width/2, -height/2, distance],
                        [width/2, -height/2, distance],
                        [width/2, height/2, distance],
                        [-width/2, height/2, distance]])
    base = {
        'id': target_id, 'class': 'blue', 'state': 'DEPTH_VERIFIED',
        'center': centre, 'center_camera': centre.copy(),
        'normal': np.array([0., 0., 1.]), 'corners': corners,
        'aperture_width_m': width, 'aperture_height_m': height,
        'measured_width_m': width, 'measured_height_m': height,
        'panel_side_support': {side: .9 for side in ('left', 'right', 'top', 'bottom')},
        'background_depth_state': 'MEASURED_BACKGROUND',
        'panel_confirmed': True,
        'scan': {'distance_m': 0.01, 'panel_range_m': distance,
                  'off_plane_deg': 0.2},
        'geometric_fit': True,
    }
    base.update(changes)
    return base


def lock_tracker():
    cfg = load('sim_m1_perception', CONFIG)['perception']
    tracker = WindowTargetTracker(cfg)
    observation = tracked_observation()
    tracker.update_geometry([observation], 1.0)
    locked = tracker.update_geometry(
        [tracked_observation()], 1.0+cfg['window_confirmation_time']+.01)
    assert locked['tracking_state'] == 'GEOMETRY_LOCKED'
    return tracker


def test_nearest_front_panel_beats_a_stronger_blue_object_in_the_background():
    tracker = WindowTargetTracker(load('sim_m1_perception', CONFIG)['perception'])
    front = tracked_observation(distance=2.0, border_colour_ratio=.25)
    background = tracked_observation(distance=6.0, target_id=1,
                                     border_colour_ratio=.99)
    assert tracker.select_front_panel([background, front]) is front


def test_acquisition_rejects_one_wholly_unsupported_panel_side():
    tracker = WindowTargetTracker(load('sim_m1_perception', CONFIG)['perception'])
    sides = {side: .95 for side in ('left', 'right', 'top', 'bottom')}
    sides['right'] = 0.0
    assert tracker.select_front_panel([
        tracked_observation(panel_side_support=sides)]) is None


def test_acquisition_rejects_wrong_independent_metric_size():
    cfg = load('sim_m1_perception', CONFIG)['perception']
    tracker = WindowTargetTracker(cfg)
    wrong = tracked_observation(measured_width_m=1.2, measured_height_m=.2)
    assert not metric_size_matches((1.2, .2), (.6, .5), cfg['window_size_tolerance'])
    assert tracker.select_front_panel([wrong]) is None


def test_one_geometry_observation_cannot_lock_but_a_stable_sequence_does():
    cfg = load('sim_m1_perception', CONFIG)['perception']
    tracker = WindowTargetTracker(cfg)
    first = tracker.update_geometry([tracked_observation()], 2.0)
    assert first['tracking_state'] == 'ACQUIRING'
    second = tracker.update_geometry(
        [tracked_observation()], 2.0+cfg['window_confirmation_time']+.01)
    assert second['tracking_state'] == 'GEOMETRY_LOCKED'


def test_locked_target_never_switches_to_a_stronger_background_object():
    tracker = lock_tracker()
    target_id = tracker.target_id
    result = tracker.update_geometry([
        tracked_observation(distance=6.0, target_id=99,
                            border_colour_ratio=1.0)], 2.0)
    assert tracker.target_id == target_id
    assert result['last_rejection'] == 'global_acquisition_disabled_after_lock'


def frame_mask(edges=('top', 'right', 'bottom', 'left')):
    mask = np.zeros((480, 640), np.uint8)
    corners = np.array([[272, 200], [368, 200], [368, 280], [272, 280]])
    names = ('top', 'right', 'bottom', 'left')
    for index, name in enumerate(names):
        if name in edges:
            cv2.line(mask, tuple(corners[index]), tuple(corners[(index+1) % 4]),
                     255, 5)
    return mask


def test_panel_may_leave_the_image_while_blue_frame_tracking_continues():
    tracker = lock_tracker()
    result = tracker.track_frame(frame_mask(), (np.eye(3), np.zeros(3)), MATRIX, 1.6)
    assert result['tracking_state'] == 'FRAME_TRACKED'
    assert result['measurement_source'] == 'FRAME'
    assert set(result['visible_edges']) == {'top', 'right', 'bottom', 'left'}


def test_three_visible_sides_are_enough_but_one_side_is_not_a_full_pose():
    tracker = lock_tracker()
    partial = tracker.track_frame(frame_mask(('top', 'right', 'left')),
                                  (np.eye(3), np.zeros(3)), MATRIX, 1.6)
    assert partial['tracking_state'] == 'FRAME_TRACKED'
    tracker = lock_tracker()
    geometry_stamp = tracker.measurement_stamp
    one = tracker.track_frame(frame_mask(('top',)),
                              (np.eye(3), np.zeros(3)), MATRIX, 1.6)
    assert one['tracking_state'] == 'ODOM_COAST'
    assert one['measurement_source'] == 'ODOMETRY'
    assert one['measurement_stamp'] == geometry_stamp
    assert one['last_rejection'] == 'one_dimension_only'


def test_short_loss_is_odom_coast_without_a_fake_measurement_and_long_loss_is_lost():
    tracker = lock_tracker()
    visual = tracker.track_frame(frame_mask(), (np.eye(3), np.zeros(3)), MATRIX, 1.6)
    measurement_stamp = visual['measurement_stamp']
    short = tracker.track_frame(np.zeros((480, 640), np.uint8),
                                (np.eye(3), np.zeros(3)), MATRIX, 1.7)
    assert short['tracking_state'] == 'ODOM_COAST'
    assert short['measurement_stamp'] == measurement_stamp
    assert short['measurement_source'] == 'ODOMETRY'
    long = tracker.track_frame(np.zeros((480, 640), np.uint8),
                               (np.eye(3), np.zeros(3)), MATRIX,
                               1.6+tracker.track_timeout+.1)
    assert long['tracking_state'] == 'LOST'


def test_synthetic_flow_arms_bar_only_after_committed_window_traverse():
    cfg = load('sim_m1_perception', CONFIG)['perception']
    tracker = WindowTargetTracker(cfg)
    flow = [tracker.snapshot(0., 'NONE')['tracking_state']]
    flow.append(tracker.update_geometry([tracked_observation()], 1.)['tracking_state'])
    flow.append(tracker.update_geometry(
        [tracked_observation()], 1.+cfg['window_confirmation_time']+.01
    )['tracking_state'])
    flow.append(tracker.track_frame(
        frame_mask(), (np.eye(3), np.zeros(3)), MATRIX, 1.6
    )['tracking_state'])

    for stage, completed, committed in (
            ('approach', ['align'], False),
            ('traverse', ['align', 'approach'], True),
            ('done', ['align', 'approach', 'traverse'], True)):
        status = {'stage': stage, 'completed_stages': completed,
                  'committed': committed}
        flow.append({'approach': 'COMMIT', 'traverse': 'TRAVERSE',
                     'done': 'DONE'}[stage])
        assert window_handover_complete(status) == (stage == 'done')

    assert flow == ['SEARCH_PANEL', 'ACQUIRING', 'GEOMETRY_LOCKED',
                    'FRAME_TRACKED', 'COMMIT', 'TRAVERSE', 'DONE']


# --- sala escura (Missao 2, ADR 0027): vao sem fundo medivel -------------------

def dark_room_wall(panel=1.2):
    """Parede da sala a 1.2 m com um vao onde a estereo nao devolve NADA: la
    dentro e preto e sem textura."""
    depth = np.full((480, 640), panel, np.float32)
    depth[170:310, 230:400] = np.nan
    return depth


def test_a_hole_with_no_depth_is_still_not_an_opening_on_the_course():
    """ADR 0008: ausencia de leitura nao e prova de vao. Sem o pedido da sala
    escura (`dark=None`) a regra continua inteira."""
    cfg = load('sim_m1_perception', CONFIG)['perception']
    trace = []
    assert not openings(dark_room_wall(), MATRIX, cfg, trace=trace)
    assert any(step['stage'] == 'opening_evidence_ratio' for step in trace)


def test_a_dark_hole_is_an_opening_once_the_dark_room_asked_for_it():
    cfg = load('sim_m1_perception', CONFIG)['perception']
    dark = np.zeros((480, 640), bool)
    dark[170:310, 230:400] = True                       # o interior da sala na imagem de cor
    found = openings(dark_room_wall(), MATRIX, cfg, dark=dark)
    assert len(found) == 1
    assert found[0]['background_depth_state'] == 'DARK_INTERIOR'
    assert found[0]['measured_width_m'] == pytest.approx(170*1.2/320, abs=0.03)
    assert found[0]['measured_height_m'] == pytest.approx(140*1.2/320, abs=0.03)


def test_a_textureless_patch_that_is_not_dark_stays_unknown_even_then():
    """A excecao e para interior ESCURO, nao para qualquer trecho sem leitura."""
    cfg = load('sim_m1_perception', CONFIG)['perception']
    bright = np.zeros((480, 640), bool)                 # a mascara existe, mas ali nao e escuro
    assert not openings(dark_room_wall(), MATRIX, cfg, dark=bright)


def test_the_tracker_accepts_a_dark_interior_only_when_released_for_the_dark_room():
    from imav_autonomy.perception.window_geometry import WindowTargetTracker
    cfg = load('sim_m1_perception', CONFIG)['perception']
    tracker = WindowTargetTracker(cfg)
    assert not getattr(tracker, 'dark_interior', False)
    tracker.release()
    assert tracker.dark_interior is False, 'a janela 2 do percurso continua exigindo fundo medido'
    tracker.release('blue', dark_interior=True)
    assert tracker.dark_interior is True and tracker.wanted == 'blue'


def test_in_the_dark_stereo_returns_noise_and_the_opening_is_still_one_piece():
    """Run 20260920T111152: no interior preto a estereo casava ruido com ruido;
    parte caia no plano da parede e o vao virava pedacos de 30 a 1700 px
    (`min_opening_area_px`, `not_a_convex_quad`). Pixel escuro conta como atras."""
    cfg = load('sim_m1_perception', CONFIG)['perception']
    depth = dark_room_wall()
    rng = np.random.default_rng(4)
    hole = np.zeros(depth.shape, bool)
    hole[170:310, 230:400] = True
    noisy = hole & (rng.random(depth.shape) < 0.45)
    depth[noisy] = rng.choice([1.2, 1.25, 2.0, 3.5], size=int(noisy.sum()))   # metade no plano da parede
    assert not openings(depth.copy(), MATRIX, cfg), 'no percurso isto continua nao sendo vao'
    found = openings(depth, MATRIX, cfg, dark=hole)
    assert len(found) == 1 and found[0]['background_depth_state'] == 'DARK_INTERIOR'
    assert found[0]['area_px'] > 0.9*hole.sum()
