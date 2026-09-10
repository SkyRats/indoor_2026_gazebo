"""Geracao do modelo do drone a partir do perfil."""
import xml.etree.ElementTree as ET

import pytest

from imav_bringup import profiles
from imav_sim import model_builder

from conftest import CONFIG, ROOT

SHARE = ROOT / 'src' / 'imav_sim'


def build(tmp_path, name='sim_precision', **faults):
    profile = profiles.load(name, CONFIG)
    profile['fault_injection'].update(faults)
    directory = model_builder.build(profile, tmp_path, share=SHARE)
    return profile, ET.parse(directory / 'model.sdf').getroot()


def test_generated_model_is_valid_xml_and_named_iris_imav(tmp_path):
    _, root = build(tmp_path)
    assert root.find('model').get('name') == 'iris_imav'


def test_indoor_world_has_one_point_light():
    root = ET.parse(SHARE / 'worlds' / 'imav2026_indoor.world').getroot()
    lights = root.findall('./world/light')
    assert [(light.get('name'), light.get('type')) for light in lights] == [
        ('hall_lamp', 'point'),
    ]


def test_sensor_values_come_from_the_profile(tmp_path):
    profile, root = build(tmp_path)
    sensors = profile['sensors']
    lidar = root.find(".//sensor[@name='lidar_2d']")
    assert int(lidar.find('ray/scan/horizontal/samples').text) == sensors['lidar_samples']
    assert float(lidar.find('update_rate').text) == sensors['lidar_hz']
    assert float(lidar.find('ray/range/max').text) == sensors['lidar_max']
    left = root.find(".//sensor[@name='zed_mini_left']")
    assert int(left.find('camera/image/width').text) == sensors['camera_width']


def test_smoke_and_precision_generate_different_lidars(tmp_path):
    _, smoke = build(tmp_path / 'a', 'sim_smoke')
    _, precision = build(tmp_path / 'b', 'sim_precision')
    def samples(root):
        return int(root.find(".//sensor[@name='lidar_2d']/ray/scan/horizontal/samples").text)
    assert samples(smoke) < samples(precision)


def test_fdm_ports_follow_the_instance(tmp_path):
    """O SITL soma 10*instancia a todas as portas; o plugin tem de acompanhar."""
    profile, root = build(tmp_path)
    instance = profile['launch']['instance']
    plugin = root.find(".//plugin[@name='arducopter_plugin']")
    assert int(plugin.find('fdm_port_in').text) == 9002 + 10 * instance
    assert int(plugin.find('fdm_port_out').text) == 9003 + 10 * instance


def test_without_faults_gazebo_owns_the_canonical_topics(tmp_path):
    _, root = build(tmp_path)
    remap = root.find(".//plugin[@name='lidar_2d_plugin']/ros/remapping").text
    assert remap == '~/out:=/scan'


def test_with_faults_gazebo_publishes_raw_and_the_injector_owns_canonical(tmp_path):
    _, root = build(tmp_path, dropout=0.1)
    assert root.find(".//plugin[@name='lidar_2d_plugin']/ros/remapping").text == \
        '~/out:=/sim/raw/scan'
    assert root.find(".//plugin[@name='range_down_plugin']/ros/remapping").text == \
        '~/out:=/sim/raw/range/down'


def test_stereo_desync_reroutes_only_the_right_eye(tmp_path):
    """Relayar 1280x720 dos dois olhos em Python custaria caro sem motivo."""
    _, root = build(tmp_path, stereo_offset=0.03)
    assert root.find(".//plugin[@name='zed_mini_right_plugin']/ros/namespace").text == \
        'sim/raw/zed_mini'
    assert root.find(".//plugin[@name='zed_mini_left_plugin']/ros/namespace").text == \
        'zed_mini'


def test_lidar_beam_clears_the_propeller_collision(tmp_path):
    """Sem essa folga cada volta devolveria quatro ecos do proprio drone."""
    _, root = build(tmp_path)
    pose = root.find(".//link[@name='lidar_link']/pose").text.split()
    beam_z = float(pose[2])
    base_link_z = 0.09138          # <pose> do iris incluido
    propeller_top = base_link_z + 0.023 + 0.005 / 2
    assert beam_z > propeller_top


@pytest.mark.parametrize('faults, expected', [
    ({}, False),
    ({'latency': 0.05}, True),
    ({'stereo_offset': 0.01}, True),
    ({'seed': 7}, False),          # semente sozinha nao e falha
])
def test_faults_active_only_when_something_degrades(faults, expected):
    base = profiles.load('sim_precision', CONFIG)['fault_injection']
    base.update(faults)
    assert model_builder.faults_active(base) is expected
