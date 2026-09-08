"""Mundos: XML valido, geometria coerente e o drone gerado sendo o unico."""
import math
import xml.etree.ElementTree as ET

import pytest

from conftest import ROOT

WORLDS = sorted((ROOT / 'src' / 'imav_sim' / 'worlds').glob('*.world'))
ENVELOPE, MARGIN = 0.333, 0.05


@pytest.mark.parametrize('path', WORLDS, ids=lambda p: p.name)
def test_world_is_valid_xml(path):
    """Um `--` dentro de comentario ja invalidou um mundo deste repo."""
    ET.parse(path)


@pytest.mark.parametrize('path', WORLDS, ids=lambda p: p.name)
def test_world_includes_exactly_one_generated_drone(path):
    uris = [e.text for e in ET.parse(path).getroot().iter('uri')]
    assert uris.count('model://iris_imav') == 1
    assert 'model://iris_with_depth_cam' not in uris


@pytest.mark.parametrize('path', WORLDS, ids=lambda p: p.name)
def test_world_has_a_single_world_element(path):
    assert len(ET.parse(path).getroot().findall('world')) == 1


def gate_opening(path, name='gate'):
    """Reconstroi a largura do vao a partir dos batentes do mundo."""
    root = ET.parse(path).getroot()
    posts = {}
    for model in root.iter('model'):
        label = model.get('name') or ''
        if label.startswith(f'{name}_left') or label.startswith(f'{name}_right'):
            pose = [float(v) for v in model.find('pose').text.split()]
            size = [float(v) for v in model.find('.//box/size').text.split()]
            posts[label] = (pose, size)
    (left_pose, left_size), (right_pose, right_size) = (
        posts[f'{name}_left'], posts[f'{name}_right'])
    centre_gap = math.dist(left_pose[:2], right_pose[:2])
    return centre_gap - left_size[1] / 2 - right_size[1] / 2


def test_gate_600_matches_its_name_and_is_passable():
    opening = gate_opening(ROOT / 'src/imav_sim/worlds/gate_600.world')
    assert opening == pytest.approx(0.60, abs=1e-6)
    assert opening - ENVELOPE - 2 * MARGIN > 0


def test_gate_400_matches_its_name_and_is_not_passable():
    """Cenario de recusa: o centro do drone cabe, o drone nao."""
    opening = gate_opening(ROOT / 'src/imav_sim/worlds/gate_400.world')
    assert opening == pytest.approx(0.40, abs=1e-6)
    assert opening - ENVELOPE - 2 * MARGIN < 0
    assert opening > ENVELOPE / 2


def test_misaligned_gate_is_rotated_relative_to_the_approach():
    root = ET.parse(ROOT / 'src/imav_sim/worlds/misaligned.world').getroot()
    yaws = {float(m.find('pose').text.split()[5])
            for m in root.iter('model') if (m.get('name') or '').startswith('gate_')}
    assert yaws and all(abs(y) > 0.1 for y in yaws)


def test_thin_posts_are_50_mm():
    root = ET.parse(ROOT / 'src/imav_sim/worlds/thin_posts.world').getroot()
    radii = [float(m.find('.//cylinder/radius').text)
             for m in root.iter('model') if (m.get('name') or '').startswith('post_')]
    assert radii and all(r == pytest.approx(0.025) for r in radii)


def test_braking_wall_is_far_enough_to_measure_a_stop():
    """A parede precisa estar alem da distancia de parada, senao nada se mede."""
    from imav_autonomy.safety.braking_model import stopping_distance
    root = ET.parse(ROOT / 'src/imav_sim/worlds/braking.world').getroot()
    wall = next(m for m in root.iter('model') if m.get('name') == 'wall')
    distance = float(wall.find('pose').text.split()[0])
    assert distance > stopping_distance(0.35, 0.2, 0.5, 0.1) + 0.23
