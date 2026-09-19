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


def test_indoor_world_has_balanced_ceiling_lights_and_one_over_the_course_entry():
    """Rulebook V5: o centro da arena foi de (5.5, 0) para (6.0, -2.3); as
    luzes se deslocam pelo mesmo offset (+0.5, -2.3) para continuarem sobre
    o percurso -- ver o comentario no topo do .world."""
    root = ET.parse(SHARE / 'worlds' / 'imav2026_indoor.world').getroot()
    lights = root.findall('./world/light')
    assert [(light.get('name'), light.get('type')) for light in lights] == [
        ('hall_lamp', 'point'),
        ('hall_lamp_rear', 'point'),
        ('hall_lamp_entry', 'point'),
    ]
    assert [float(light.findtext('pose').split()[0]) for light in lights] == [6.0, 11.0, -0.9]
    front, rear, entry = lights
    # A da entrada fica ATRAS do painel 1 visto do percurso (x < 0.5): e a
    # face que o veiculo ve ao alinhar a janela 1.
    assert float(entry.findtext('pose').split()[0]) < 0.5
    assert front.findtext('diffuse') == '0.45 0.45 0.48 1'
    assert rear.findtext('diffuse') == '0.12 0.12 0.13 1'
    assert float(rear.findtext('attenuation/constant')) == 1.0
    assert float(rear.findtext('attenuation/quadratic')) == 0.02


def test_sensor_values_come_from_the_profile(tmp_path):
    profile, root = build(tmp_path)
    sensors = profile['sensors']
    left = root.find(".//sensor[@name='zed_mini_left']")
    assert int(left.find('camera/image/width').text) == sensors['camera_width']
    assert float(left.find('update_rate').text) == sensors['camera_hz']
    down = root.find(".//sensor[@name='range_down']")
    assert float(down.find('update_rate').text) == sensors['range_hz']
    assert root.find(".//link[@name='thermal_cam_link']") is not None
    assert root.find(".//joint[@name='thermal_cam_joint']/child").text == 'thermal_cam_link'


def test_the_model_has_no_lidar_and_no_ray_sensor_publishes_scan(tmp_path):
    """O LiDAR queimou (ADR 0020). O /scan sai do depth_scan, e um segundo
    produtor no modelo violaria "um topico, um produtor" (invariante 10)."""
    _, root = build(tmp_path)
    assert root.find(".//sensor[@name='lidar_2d']") is None
    assert root.find(".//link[@name='lidar_link']") is None
    for plugin in root.iter('plugin'):
        remap = plugin.find('ros/remapping')
        assert remap is None or 'scan' not in remap.text, plugin.get('name')


def test_smoke_and_precision_generate_different_cameras(tmp_path):
    _, smoke = build(tmp_path / 'a', 'sim_smoke')
    _, precision = build(tmp_path / 'b', 'sim_precision')
    def rate(root):
        return float(root.find(".//sensor[@name='zed_mini_left']/update_rate").text)
    assert rate(smoke) < rate(precision)


def test_fdm_ports_follow_the_instance(tmp_path):
    """O SITL soma 10*instancia a todas as portas; o plugin tem de acompanhar."""
    profile, root = build(tmp_path)
    instance = profile['launch']['instance']
    plugin = root.find(".//plugin[@name='arducopter_plugin']")
    assert int(plugin.find('fdm_port_in').text) == 9002 + 10 * instance
    assert int(plugin.find('fdm_port_out').text) == 9003 + 10 * instance


def test_without_faults_gazebo_owns_the_canonical_topics(tmp_path):
    _, root = build(tmp_path)
    remap = root.find(".//plugin[@name='range_down_plugin']/ros/remapping").text
    assert remap == '~/out:=/range/down'


def test_with_faults_gazebo_publishes_raw_and_the_injector_owns_canonical(tmp_path):
    _, root = build(tmp_path, dropout=0.1)
    assert root.find(".//plugin[@name='range_down_plugin']/ros/remapping").text == \
        '~/out:=/sim/raw/range/down'


def test_stereo_desync_reroutes_only_the_right_eye(tmp_path):
    """Relayar 1280x720 dos dois olhos em Python custaria caro sem motivo."""
    _, root = build(tmp_path, stereo_offset=0.03)
    assert root.find(".//plugin[@name='zed_mini_right_plugin']/ros/namespace").text == \
        'sim/raw/zed_mini'
    assert root.find(".//plugin[@name='zed_mini_left_plugin']/ros/namespace").text == \
        'zed_mini'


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


def _pose_z(element):
    pose = element.find('pose')
    return float(pose.text.split()[2]) if pose is not None else 0.0


def _z_extent(link, collision, offset=0.0):
    """(z_min, z_max) da colisao no frame do modelo externo, so para caixa ou
    cilindro sem rotacao — o que os links do iris usam."""
    geometry = collision.find('geometry')
    if geometry.find('box') is not None:
        half = float(geometry.find('box/size').text.split()[2])/2
    else:
        half = float(geometry.find('cylinder/length').text)/2
    centre = offset+_pose_z(link)+_pose_z(collision)
    return centre-half, centre+half


def test_no_extra_link_collision_hangs_below_the_body(tmp_path):
    """Run 20260914T161315: a colisao do cone (cilindro de 0.10 centrado em
    z=-0.015 do modelo externo) ficava abaixo da caixa do corpo; o veiculo
    pousava sobre ela, tombava e deslizava a 0.15 m/s ate a parede do hall —
    'Not Armable' a 9 m do spawn. Um link preso ao corpo nao pode ser o pe do
    drone. O corpo vem do modelo incluido (`imav_iris_small`), cujas poses
    sao relativas a ele; os links extras do template sao relativos ao modelo
    externo, que o inclui sem pose."""
    _, root = build(tmp_path)
    outer = root.find('model')
    include = outer.find('include')
    assert include.find('pose') is None, 'o teste supoe include sem pose'
    inner = ET.parse(SHARE / 'models' / include.find('uri').text.split('//')[1]
                     / 'model.sdf').getroot().find('model')
    body = next(link for link in inner.findall('link') if link.get('name') == 'base_link')
    body_bottom = min(_z_extent(body, c, _pose_z(inner))[0] for c in body.findall('collision'))
    checked = 0
    for link in outer.findall('link'):
        for collision in link.findall('collision'):
            bottom, _ = _z_extent(link, collision)
            assert bottom >= body_bottom, (link.get('name'), bottom, body_bottom)
            checked += 1
    assert checked >= 1, 'o cone tem colisao; sem ela nao ha o que checar'
