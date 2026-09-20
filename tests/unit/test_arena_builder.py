"""Gerador parametrico da arena IMAV 2026 (Rulebook V5)."""
import math
import xml.etree.ElementTree as ET

import pytest

from imav_sim import arena_builder

from conftest import ROOT

SHARE = ROOT / 'src' / 'imav_sim'
CONFIG_PATH = SHARE / 'config' / 'imav2026_arena.yaml'
COMMITTED = ROOT / 'src' / 'imav_sim' / 'models' / 'imav2026_arena' / 'model.sdf'


@pytest.fixture(scope='module')
def cfg():
    return arena_builder.load_config(CONFIG_PATH)


def test_module_positions_follow_the_configured_chain(cfg):
    """Cada modulo e o anterior + o incremento da cadeia, como no config."""
    yf = arena_builder.module_chain_yf(cfg)
    chain = cfg['course']['chain_mm']
    assert yf['window1'] == pytest.approx(1502.5)
    assert yf['redbar'] == pytest.approx(yf['window1'] + chain['window1_to_redbar'])
    assert yf['bluebar1'] == pytest.approx(yf['redbar'] + chain['redbar_to_bluebar1'])
    assert yf['bluebar2'] == pytest.approx(yf['bluebar1'] + chain['bluebar1_to_bluebar2'])
    assert yf['tube_front'] == pytest.approx(yf['bluebar2'] + chain['bluebar2_to_tube_front'])
    assert yf['tube_back'] == pytest.approx(yf['tube_front'] + chain['tube_depth'])
    assert yf['window2'] == pytest.approx(yf['tube_back'] + chain['tube_back_to_window2'])
    assert yf['hotspot'] == pytest.approx(yf['window2'] + chain['window2_to_hotspot'])
    # Valores finais citados no brief, para o config default.
    assert yf['redbar'] == pytest.approx(2502.5)
    assert yf['bluebar1'] == pytest.approx(3502.5)
    assert yf['bluebar2'] == pytest.approx(4502.5)
    assert yf['tube_front'] == pytest.approx(6202.5)
    assert yf['tube_back'] == pytest.approx(7202.5)
    assert yf['window2'] == pytest.approx(8202.5)
    assert yf['hotspot'] == pytest.approx(9702.5)


def test_world_frame_matches_the_documented_coordinates(cfg):
    positions = arena_builder.module_world_positions(cfg)
    assert positions['landing_x'] == pytest.approx(0.0)
    assert positions['landing_y'] == pytest.approx(-4.5)
    assert positions['course_y'] == pytest.approx(-2.3)
    assert positions['takeoff_x'] == pytest.approx(0.0)
    assert positions['takeoff_y'] == pytest.approx(0.0)
    assert positions['arena_xmin'] == pytest.approx(-1.0)
    assert positions['arena_xmax'] == pytest.approx(13.0)
    assert positions['arena_ymin'] == pytest.approx(-5.8)
    assert positions['arena_ymax'] == pytest.approx(1.2)
    assert positions['room_xmin'] == pytest.approx(10.5)
    assert positions['room_xmax'] == pytest.approx(13.0)
    assert positions['room_ymin'] == pytest.approx(-1.3)
    assert positions['room_ymax'] == pytest.approx(1.2)


def _box_corners(x, y, sx, sy):
    return [(x + dx * sx / 2.0, y + dy * sy / 2.0)
            for dx in (-1.0, 1.0) for dy in (-1.0, 1.0)]


def test_hotboxes_are_entirely_inside_the_circle(cfg):
    positions = arena_builder.module_world_positions(cfg)
    centre = (positions['hotspot_x'], positions['course_y'])
    radius = cfg['hotspot']['diameter_mm'] / 2000.0
    size = tuple(v / 1000.0 for v in cfg['hotspot']['box_top_mm'])
    boxes = arena_builder.sample_hotboxes(
        centre, radius, size, cfg['hotspot']['min_gap_mm'] / 1000.0,
        cfg['hotspot']['box_count'], seed=1)
    for box in boxes:
        for cx, cy in _box_corners(box['x'], box['y'], *size):
            assert math.hypot(cx - centre[0], cy - centre[1]) <= radius + 1e-9


def test_hotboxes_do_not_overlap_with_the_configured_gap(cfg):
    positions = arena_builder.module_world_positions(cfg)
    centre = (positions['hotspot_x'], positions['course_y'])
    radius = cfg['hotspot']['diameter_mm'] / 2000.0
    size = tuple(v / 1000.0 for v in cfg['hotspot']['box_top_mm'])
    min_gap = cfg['hotspot']['min_gap_mm'] / 1000.0
    boxes = arena_builder.sample_hotboxes(
        centre, radius, size, min_gap, cfg['hotspot']['box_count'], seed=1)
    for i, a in enumerate(boxes):
        for b in boxes[i + 1:]:
            gap_x = abs(a['x'] - b['x']) - size[0]
            gap_y = abs(a['y'] - b['y']) - size[1]
            assert gap_x >= min_gap - 1e-9 or gap_y >= min_gap - 1e-9


def test_exactly_one_hotbox_is_hot(cfg):
    positions = arena_builder.module_world_positions(cfg)
    centre = (positions['hotspot_x'], positions['course_y'])
    radius = cfg['hotspot']['diameter_mm'] / 2000.0
    size = tuple(v / 1000.0 for v in cfg['hotspot']['box_top_mm'])
    boxes = arena_builder.sample_hotboxes(
        centre, radius, size, cfg['hotspot']['min_gap_mm'] / 1000.0,
        cfg['hotspot']['box_count'], seed=1)
    assert sum(box['hot'] for box in boxes) == 1
    assert len(boxes) == cfg['hotspot']['box_count']


def test_sampling_is_deterministic_for_a_fixed_seed(cfg):
    positions = arena_builder.module_world_positions(cfg)
    centre = (positions['hotspot_x'], positions['course_y'])
    radius = cfg['hotspot']['diameter_mm'] / 2000.0
    size = tuple(v / 1000.0 for v in cfg['hotspot']['box_top_mm'])
    args = (centre, radius, size, cfg['hotspot']['min_gap_mm'] / 1000.0,
            cfg['hotspot']['box_count'])
    first = arena_builder.sample_hotboxes(*args, seed=42)
    second = arena_builder.sample_hotboxes(*args, seed=42)
    assert first == second


def test_different_seeds_give_different_layouts(cfg):
    positions = arena_builder.module_world_positions(cfg)
    centre = (positions['hotspot_x'], positions['course_y'])
    radius = cfg['hotspot']['diameter_mm'] / 2000.0
    size = tuple(v / 1000.0 for v in cfg['hotspot']['box_top_mm'])
    args = (centre, radius, size, cfg['hotspot']['min_gap_mm'] / 1000.0,
            cfg['hotspot']['box_count'])
    layouts = [arena_builder.sample_hotboxes(*args, seed=s) for s in range(1, 6)]
    assert len({tuple((round(b['x'], 6), round(b['y'], 6), b['hot'])
                      for b in layout) for layout in layouts}) > 1


def test_build_writes_model_sdf_model_config_materials_and_hotboxes_json(tmp_path, cfg):
    model_dir = arena_builder.build(cfg, tmp_path, seed=7, share=SHARE)
    assert (model_dir / 'model.sdf').is_file()
    assert (model_dir / 'model.config').is_file()
    assert (model_dir / 'materials' / 'scripts' / 'imav2026.material').is_file()
    assert (model_dir / 'hotboxes.json').is_file()
    root = ET.parse(model_dir / 'model.sdf').getroot()
    assert root.find('model').get('name') == 'imav2026_arena'
    assert root.find('model/static').text == 'true'
    assert root.find('model/link').get('name') == 'arena'
    # todo <collision ..._col> tem um <visual> irmao com o mesmo nome base
    visuals = {v.get('name').replace('_hot', '') for v in root.findall('.//visual')}
    for collision in root.findall('.//collision'):
        name = collision.get('name')
        assert name.endswith('_col')
        assert name[:-4] in visuals


def test_build_is_deterministic_for_a_fixed_seed(tmp_path, cfg):
    a = arena_builder.build(cfg, tmp_path / 'a', seed=99, share=SHARE)
    b = arena_builder.build(cfg, tmp_path / 'b', seed=99, share=SHARE)
    assert (a / 'model.sdf').read_text() == (b / 'model.sdf').read_text()


def test_committed_model_matches_generator_defaults(cfg):
    """O model.sdf commitado E a saida do gerador para o config e a semente
    padrao (hotspot.seed) -- e assim que todo consumidor do caminho fixo
    (thermal_camera de bancada, arena_raycast, testes antigos) continua
    funcionando sem saber que a arena agora e gerada."""
    import tempfile
    with tempfile.TemporaryDirectory() as tmp:
        model_dir = arena_builder.build(cfg, tmp, seed=cfg['hotspot']['seed'], share=SHARE)
        generated = (model_dir / 'model.sdf').read_text()
    assert COMMITTED.read_text() == generated


def test_the_generated_model_is_well_formed_xml(cfg):
    ET.parse(COMMITTED)


def test_the_long_side_of_the_boxes_lies_across_the_course(cfg):
    """Fig. 7 p.14 desenha o lado de 550 atravessado ao percurso: no SDF o
    tamanho em X (percurso) e 0.36 e em Y (lateral) e 0.55."""
    along, across = (v / 1000.0 for v in cfg['hotspot']['box_top_mm'])
    assert (along, across) == (0.36, 0.55)
    sizes = {visual.findtext('geometry/box/size')
             for visual in ET.parse(COMMITTED).getroot().iter('visual')
             if visual.get('name', '').startswith('hotbox_')}
    assert sizes == {'0.36 0.55 0.15'}


def test_no_box_sits_inside_the_keepout_after_window_2(cfg):
    positions = arena_builder.module_world_positions(cfg)
    centre = (positions['hotspot_x'], positions['course_y'])
    size = tuple(v / 1000.0 for v in cfg['hotspot']['box_top_mm'])
    min_x = positions['window2_x'] + cfg['hotspot']['window2_keepout_mm'] / 1000.0
    for seed in range(200):
        boxes = arena_builder.sample_hotboxes(
            centre, cfg['hotspot']['diameter_mm'] / 2000.0, size,
            cfg['hotspot']['min_gap_mm'] / 1000.0, cfg['hotspot']['box_count'],
            seed=seed, min_x=min_x)
        assert all(box['x'] - size[0] / 2.0 >= min_x - 1e-9 for box in boxes), seed


def test_side_markers_close_the_two_side_passages(cfg):
    positions = arena_builder.module_world_positions(cfg)
    poses = {visual.get('name'): (visual.findtext('pose').split(),
                                  visual.findtext('material/script/name'))
             for visual in ET.parse(COMMITTED).getroot().iter('visual')
             if visual.get('name', '').startswith('side_marker_')}
    assert set(poses) == {'side_marker_left', 'side_marker_right'}
    strip_end = arena_builder.world_x(cfg['floor']['strip_length_yf_range_mm'][1], cfg)
    expected_x = strip_end + cfg['side_markers']['marker_size_mm'] / 2000.0
    for name, lane, marker_id in (('side_marker_left', 'takeoff_y', 'left_id'),
                                  ('side_marker_right', 'landing_y', 'right_id')):
        pose, material = poses[name]
        assert float(pose[0]) == pytest.approx(expected_x)
        assert float(pose[1]) == pytest.approx(positions[lane])
        assert material == f"IMAV/Aruco{cfg['side_markers'][marker_id]}"


def test_regenerating_in_place_keeps_the_source_materials(tmp_path, cfg):
    """Regerar o modelo commitado tem origem == destino dos materiais; o
    gerador nao pode apagar a propria fonte (aconteceu em 19/set/2026)."""
    import shutil
    share = tmp_path / 'share'
    shutil.copytree(SHARE / 'models' / 'imav2026_arena' / 'materials',
                    share / 'models' / 'imav2026_arena' / 'materials')
    before = sorted(p.name for p in (share / 'models').rglob('*') if p.is_file())
    arena_builder.build(cfg, share / 'models', seed=1, share=share)
    after = sorted(p.name for p in (share / 'models').rglob('*') if p.is_file())
    assert set(before) <= set(after)


def test_ground_truth_matches_what_the_model_draws(cfg):
    """A verdade dos avaliadores de voo tem de ser a do SDF, nao uma copia."""
    visuals = {v.get('name'): v for v in ET.parse(COMMITTED).getroot().iter('visual')}

    def pose(name):
        return [float(value) for value in visuals[name].findtext('pose').split()]

    boxes = arena_builder.sample_hotboxes(
        (0.0, 0.0), 1.5, (0.36, 0.55), 0.1, 3, seed=5)
    truth = arena_builder.ground_truth(cfg, boxes)
    assert truth['window_1']['plane_x'] == pytest.approx(pose('frame_blue_b')[0])
    assert truth['window_2']['plane_x'] == pytest.approx(pose('frame2_blue_b')[0])
    assert truth['window_2']['blue']['y'] == pytest.approx(pose('frame2_blue_b')[1])
    assert truth['window_2']['red']['y'] == pytest.approx(pose('frame2_red_b')[1])
    assert truth['red_bar']['plane_x'] == pytest.approx(pose('redbar')[0])
    assert truth['red_bar']['top_z'] == pytest.approx(pose('redbar')[2] + 0.03)
    assert truth['blue_bars']['x_first'] == pytest.approx(pose('bluebar1')[0])
    assert truth['blue_bars']['x_last'] == pytest.approx(pose('bluebar2')[0])
    assert truth['blue_bars']['bottom_z'] == pytest.approx(pose('bluebar1')[2] - 0.025)
    assert truth['tubes']['front_x'] == pytest.approx(pose('tube_front_l')[0])
    assert truth['tubes']['back_x'] == pytest.approx(pose('tube_back')[0])
    assert truth['tubes']['y'] + truth['tubes']['half_width'] == pytest.approx(pose('tube_front_l')[1])
    assert truth['tubes']['bar_z'] == pytest.approx(pose('tube_h_low')[2])
    hot = next(box for box in boxes if box['hot'])
    assert (truth['hotbox']['x'], truth['hotbox']['y']) == (hot['x'], hot['y'])
    assert (truth['hotbox']['half_width'], truth['hotbox']['half_depth']) == (0.18, 0.275)


@pytest.mark.parametrize('mode', [0, 1, 2])
def test_the_landing_platform_is_generated_with_the_mode_of_the_profile(tmp_path, mode):
    """O modo decide quanto vale o pouso (1 / 1.5 / 2 pt) e o SDF nao le perfil."""
    model = arena_builder.build_landing_platform(tmp_path, mode, share=SHARE)
    root = ET.parse(model / 'model.sdf').getroot()
    assert root.find(".//plugin[@name='moving_platform']/mode").text == str(mode)
    assert (model / 'model.config').is_file()
    with pytest.raises(ValueError):
        arena_builder.build_landing_platform(tmp_path, 3, share=SHARE)
