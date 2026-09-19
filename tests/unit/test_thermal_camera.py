"""Contrato da cena termica: verdade fica no sim, detector ve so pixels."""
import xml.etree.ElementTree as ET

import numpy as np
import pytest

from imav_autonomy.perception.thermal_detector import detect_hot_regions
from imav_sim.thermal_camera import _first_model_pose
from imav_sim.thermal_scene import HOT_CELSIUS, load_hotboxes, render

from conftest import ROOT


ARENA = ROOT / 'src' / 'imav_sim' / 'models' / 'imav2026_arena' / 'model.sdf'


def test_boxes_are_after_second_window_and_collisions_follow_visuals():
    root = ET.parse(ARENA).getroot()
    window = root.find(".//visual[@name='win2_panel_bottom']/pose")
    window_x = float(window.text.split()[0])
    visuals = {visual.get('name').replace('_hot', ''): visual
               for visual in root.findall('.//visual')
               if visual.get('name', '').startswith('hotbox_')}
    assert set(visuals) == {'hotbox_1', 'hotbox_2', 'hotbox_3'}
    for name, visual in visuals.items():
        pose = [float(value) for value in visual.findtext('pose').split()]
        size = [float(value) for value in
                visual.findtext('geometry/box/size').split()]
        assert pose[0]-size[0]/2 > window_x
        collision = root.find(f".//collision[@name='{name}_col']")
        assert collision.findtext('pose') == visual.findtext('pose')
        assert collision.findtext('geometry/box/size') == \
            visual.findtext('geometry/box/size')


def test_exactly_one_box_is_hot_but_all_have_the_same_rgb_material():
    root = ET.parse(ARENA).getroot()
    boxes = load_hotboxes(ARENA)
    # Desde a arena V5 a semente decide qual das tres e a quente; o contrato
    # e "exatamente uma", nao "a do meio".
    assert len([box.name for box in boxes if box.hot]) == 1
    materials = {
        visual.findtext('material/script/name')
        for visual in root.findall('.//visual')
        if visual.get('name', '').startswith('hotbox_')}
    assert materials == {'IMAV/Cardboard'}


def test_radiometric_image_exposes_hot_box_to_pixel_only_detector():
    boxes = load_hotboxes(ARENA)
    identity = ((0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0))
    # Arena V5: caixas sorteadas num circulo de 3 m; a 2 m de altura o quadro
    # nao cobre o circulo inteiro, entao o veiculo paira sobre a caixa quente.
    hot = next(box for box in boxes if box.hot)
    vehicle = ((hot.centre[0], hot.centre[1], 2.0), (0.0, 0.0, 0.0, 1.0))
    image, visible = render(
        boxes, vehicle, identity, 256, 192, 0.977384,
        np.random.default_rng(7))
    regions, background, threshold = detect_hot_regions(image, 50.0, 15.0, 6)
    assert 1 <= visible <= 3
    assert background == pytest.approx(24.0, abs=0.03)
    assert threshold == pytest.approx(50.0)
    assert len(regions) == 1
    assert regions[0].max_celsius == pytest.approx(HOT_CELSIUS)
    assert regions[0].area_px > 100


def test_world_instance_name_arena_is_accepted():
    fake_pose = type('Pose', (), {})()

    class Message:
        name = ['ground', 'arena']
        pose = [object(), fake_pose]

    # The helper reaches _pose only for the selected value; a tiny fake pose
    # keeps this test independent from a running Gazebo process.
    pose = Message.pose[1]
    pose.position = type('Point', (), {'x': 0.0, 'y': 0.0, 'z': 0.0})()
    pose.orientation = type(
        'Quaternion', (), {'x': 0.0, 'y': 0.0, 'z': 0.0, 'w': 1.0})()
    assert _first_model_pose(Message(), ('arena', 'imav2026_arena')) == (
        (0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0))
