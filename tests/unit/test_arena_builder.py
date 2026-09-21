"""Gerador parametrico da arena IMAV 2026 (Rulebook V5)."""
import json
import math
import xml.etree.ElementTree as ET

import pytest
import yaml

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
    assert yf['tube_front'] == pytest.approx(5502.5)
    assert yf['tube_back'] == pytest.approx(6502.5)
    assert yf['window2'] == pytest.approx(7502.5)
    assert yf['hotspot'] == pytest.approx(9002.5)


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
    # A diagonal da verdade e a do SDF: pe e alto no lado que o roll manda.
    (foot_y, foot_z), (top_y, top_z) = truth['tubes']['diag']
    assert (foot_z, top_z) == pytest.approx((0.922, 1.922))
    high = -1.0 if pose('tube_diag')[3] > 0 else 1.0
    assert (foot_y, top_y) == pytest.approx((-high * 0.5, high * 0.5))
    assert high == (1.0 if cfg['tube']['diagonal_high_side'] == 'left' else -1.0)
    hot = next(box for box in boxes if box['hot'])
    assert (truth['hotbox']['x'], truth['hotbox']['y']) == (hot['x'], hot['y'])
    assert (truth['hotbox']['half_width'], truth['hotbox']['half_depth']) == (0.18, 0.275)


# ---------------------------------------------------------------------
# bebes da sala escura (Missao 2)
# ---------------------------------------------------------------------

def test_sample_babies_is_deterministic_for_a_fixed_seed(cfg):
    first = arena_builder.sample_babies(cfg, seed=11)
    second = arena_builder.sample_babies(cfg, seed=11)
    assert first == second


def test_sample_babies_does_not_change_sample_hotboxes_for_the_same_seed(cfg):
    positions = arena_builder.module_world_positions(cfg)
    centre = (positions['hotspot_x'], positions['course_y'])
    size = tuple(v / 1000.0 for v in cfg['hotspot']['box_top_mm'])
    args = (centre, cfg['hotspot']['diameter_mm'] / 2000.0, size,
            cfg['hotspot']['min_gap_mm'] / 1000.0, cfg['hotspot']['box_count'])
    before = arena_builder.sample_hotboxes(*args, seed=23)
    arena_builder.sample_babies(cfg, seed=23)
    after = arena_builder.sample_hotboxes(*args, seed=23)
    assert before == after


def test_the_baby_count_stays_within_the_configured_range_and_all_values_occur(cfg):
    spec = cfg['dark_room']['babies']
    lo, hi = spec['count_range']
    counts = {len(arena_builder.sample_babies(cfg, seed=s)['babies']) for s in range(200)}
    assert counts <= set(range(lo, hi + 1))
    assert counts == set(range(lo, hi + 1))


def test_every_baby_is_inside_the_room_or_on_its_bed(cfg):
    spec = cfg['dark_room']['babies']
    xmin, xmax, ymin, ymax = arena_builder.room_bounds(cfg)
    margin = spec['wall_margin_mm'] / 1000.0
    for seed in range(60):
        layout = arena_builder.sample_babies(cfg, seed=seed)
        for baby in layout['babies']:
            if baby['on_bed']:
                bed = next(b for b in layout['beds']
                          if abs(baby['x'] - b['x']) <= b['sx'] / 2 + 1e-6
                          and abs(baby['y'] - b['y']) <= b['sy'] / 2 + 1e-6)
                assert abs(baby['x'] - bed['x']) <= bed['sx'] / 2 + 1e-9
                assert abs(baby['y'] - bed['y']) <= bed['sy'] / 2 + 1e-9
            else:
                assert xmin + margin - 1e-9 <= baby['x'] <= xmax - margin + 1e-9
                assert ymin + margin - 1e-9 <= baby['y'] <= ymax - margin + 1e-9


def test_no_two_babies_are_closer_than_the_configured_gap(cfg):
    spec = cfg['dark_room']['babies']
    length = spec['baby_length_mm'] / 1000.0
    gap = spec['min_gap_mm'] / 1000.0
    for seed in range(60):
        babies = arena_builder.sample_babies(cfg, seed=seed)['babies']
        for i, a in enumerate(babies):
            for b in babies[i + 1:]:
                assert math.hypot(a['x'] - b['x'], a['y'] - b['y']) >= length + gap - 1e-9


def test_beds_do_not_overlap_and_leave_the_area_behind_the_front_wall_free(cfg):
    xmin, _, _, _ = arena_builder.room_bounds(cfg)
    for seed in range(60):
        beds = arena_builder.sample_babies(cfg, seed=seed)['beds']
        for bed in beds:
            assert bed['x'] - bed['sx'] / 2.0 >= xmin + 0.8 - 1e-9
        for i, a in enumerate(beds):
            for b in beds[i + 1:]:
                overlap_x = abs(a['x'] - b['x']) < (a['sx'] + b['sx']) / 2.0
                overlap_y = abs(a['y'] - b['y']) < (a['sy'] + b['sy']) / 2.0
                assert not (overlap_x and overlap_y)


def test_build_writes_babies_json_matching_the_heads_drawn_in_the_model(tmp_path, cfg):
    model_dir = arena_builder.build(cfg, tmp_path, seed=13, share=SHARE)
    babies_path = model_dir / 'babies.json'
    assert babies_path.is_file()
    data = json.loads(babies_path.read_text())
    heads = [v for v in ET.parse(model_dir / 'model.sdf').getroot().iter('visual')
             if v.get('name', '').startswith('baby_') and v.get('name', '').endswith('_head')]
    assert data['count'] == len(heads) == len(data['babies'])
    assert data['seed'] == 13
    assert data['room'] == dict(zip(('xmin', 'xmax', 'ymin', 'ymax'), arena_builder.room_bounds(cfg)))


def test_ground_truth_reports_the_room_windows_and_one_entry_per_baby(cfg):
    xmin, xmax, ymin, ymax = arena_builder.room_bounds(cfg)
    layout = arena_builder.sample_babies(cfg, seed=17)
    boxes = arena_builder.sample_hotboxes((0.0, 0.0), 1.5, (0.36, 0.55), 0.1, 3, seed=5)
    truth = arena_builder.ground_truth(cfg, boxes, layout)['dark_room']
    assert truth['xmin'] == pytest.approx(xmin)
    assert truth['xmax'] == pytest.approx(xmax)
    assert truth['ymin'] == pytest.approx(ymin)
    assert truth['ymax'] == pytest.approx(ymax)
    assert truth['windows']['blue']['y'] == pytest.approx(ymin + 1.75)
    assert truth['windows']['blue']['z'] == pytest.approx(1.50)
    assert len(truth['babies']) == len(layout['babies'])
    assert {(b['x'], b['y']) for b in truth['babies']} == {(b['x'], b['y']) for b in layout['babies']}


@pytest.mark.parametrize('mode', [0, 1, 2])
def test_the_landing_platform_is_generated_with_the_mode_of_the_profile(tmp_path, mode):
    """O modo decide quanto vale o pouso (1 / 1.5 / 2 pt) e o SDF nao le perfil."""
    model = arena_builder.build_landing_platform(tmp_path, mode, share=SHARE)
    root = ET.parse(model / 'model.sdf').getroot()
    assert root.find(".//plugin[@name='moving_platform']/mode").text == str(mode)
    assert (model / 'model.config').is_file()
    with pytest.raises(ValueError):
        arena_builder.build_landing_platform(tmp_path, 3, share=SHARE)


def test_every_generated_geometry_is_wrapped_the_way_gazebo_requires():
    """Uma esfera sem <geometry> em volta derrubou o gzserver inteiro ("Invalid
    geometry element", run 20260920T102745): a arena nem carregava."""
    config = arena_builder.load_config(CONFIG_PATH)
    positions = arena_builder.module_world_positions(config)
    sdf = arena_builder.render_sdf(config, positions, [{'x': 8.7, 'y': -2.3, 'hot': True}],
                                   arena_builder.sample_babies(config, 7))
    root = ET.fromstring(sdf)
    for element in list(root.iter('visual'))+list(root.iter('collision')):
        assert [child.tag for child in element if child.tag in ('box', 'sphere', 'cylinder')] == []
        assert element.find('geometry') is not None and len(element.find('geometry')) == 1
    assert len(list(root.iter('sphere'))) > 0


def test_the_net_behind_the_takeoff_is_there_to_be_hit(cfg):
    """Arena montada (21/set/2026): rede ~0,8 m atras da borda do marcador de
    decolagem, 1,2 m do centro. E para la que o course_entry recua (back_m):
    no simulador tem de haver onde bater, e o recuo tem de caber."""
    root = ET.parse(COMMITTED).getroot()
    nets = [c for c in root.iter('collision') if c.get('name') == 'back_net_col']
    assert len(nets) == 1
    x = float(nets[0].findtext('pose').split()[0])
    assert x == pytest.approx(-cfg['takeoff']['back_net_from_centre_mm'] / 1000.0)
    profile = yaml.safe_load((ROOT / 'src/imav_bringup/config/profiles/base.yaml').read_text())
    vehicle, entry = profile['vehicle'], profile['course_entry']
    clearance = -x - entry['back_m'] - vehicle['envelope_width'] / 2.0
    assert clearance >= 0.40, 'o recuo do course_entry tem de deixar 0,40 m de envelope ate a rede'


def test_material_values_carry_no_trailing_comment():
    """O parser de material do Ogre (Gazebo classico) nao aceita `//` depois de
    um valor: a linha inteira e descartada e o material cai no branco padrao,
    sem erro nenhum. Em 21/set/2026 o painel OSB e as duas molduras sumiram
    assim (run 20260921T074521: 1336 `aquisicao_sem_geometria`). Comentario so
    em linha propria ou na linha do `material`."""
    import re
    script = SHARE / 'models' / 'imav2026_arena' / 'materials' / 'scripts' / 'imav2026.material'
    bad = [line for line in script.read_text().splitlines()
           if re.match(r'\s*(ambient|diffuse|specular|emissive|texture|scale|\{|\})', line)
           and '//' in line and not line.lstrip().startswith('material')]
    assert bad == []
