"""A arvore de TF estatica tem de bater com a geometria do SDF.

Dois arquivos descrevem a mesma coisa: o modelo diz onde o sensor esta e o
frames.launch.py diz onde o ROS acha que ele esta. Divergencia entre eles nao
quebra nada visivelmente — so desloca tudo o que depende do sensor.
"""
import importlib.util
import xml.etree.ElementTree as ET

import pytest

from imav_bringup import profiles
from imav_sim import model_builder

from conftest import CONFIG, ROOT

#: <pose> do modelo iris incluido; todo z do SDF externo soma este offset.
BASE_LINK_Z = 0.09138
TOLERANCE = 1e-5


def frames_module():
    path = ROOT / 'src/imav_localization/launch/frames.launch.py'
    spec = importlib.util.spec_from_file_location('frames_launch', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def model_poses(tmp_path):
    profile = profiles.load('sim_precision', CONFIG)
    directory = model_builder.build(profile, tmp_path, share=ROOT / 'src' / 'imav_sim')
    root = ET.parse(directory / 'model.sdf').getroot()
    poses = {}
    for link in root.iter('link'):
        pose = link.find('pose')
        if pose is not None and link.get('name'):
            poses[link.get('name')] = [float(v) for v in pose.text.split()]
    return poses


@pytest.mark.parametrize('frame', ['range_down_link', 'down_cam_link', 'thermal_cam_link'])
def test_sensor_frames_match_the_model(tmp_path, frame):
    poses = model_poses(tmp_path)
    x, y, z, roll, pitch, yaw = poses[frame]
    expected = frames_module().CHILDREN[frame]
    assert (x, y, z - BASE_LINK_Z, roll, pitch, yaw) == pytest.approx(expected, abs=TOLERANCE)


def test_camera_frame_matches_the_model_pose(tmp_path):
    """The backend always emits base_link; camera extrinsics remain static."""
    x, y, z = model_poses(tmp_path)['zed_mini_link'][:3]
    expected = frames_module().CHILDREN['zed_mini_link']
    assert (x, y, z - BASE_LINK_Z, 0.0, 0.0, 0.0) == pytest.approx(expected, abs=TOLERANCE)


def test_down_camera_optical_axis_points_down():
    """The ROS optical +Z axis must point toward the floor."""
    import math
    import numpy as np
    roll, pitch, yaw = frames_module().CHILDREN['down_cam_optical_frame'][3:]
    rx = np.array([[1, 0, 0], [0, math.cos(roll), -math.sin(roll)],
                   [0, math.sin(roll), math.cos(roll)]])
    ry = np.array([[math.cos(pitch), 0, math.sin(pitch)], [0, 1, 0],
                   [-math.sin(pitch), 0, math.cos(pitch)]])
    rz = np.array([[math.cos(yaw), -math.sin(yaw), 0],
                   [math.sin(yaw), math.cos(yaw), 0], [0, 0, 1]])
    assert rz @ ry @ rx @ np.array([0, 0, 1]) == pytest.approx([0, 0, -1], abs=1e-5)


def test_thermal_camera_optical_axis_points_down():
    import math
    import numpy as np
    roll, pitch, yaw = frames_module().CHILDREN['thermal_cam_optical_frame'][3:]
    rx = np.array([[1, 0, 0], [0, math.cos(roll), -math.sin(roll)],
                   [0, math.sin(roll), math.cos(roll)]])
    ry = np.array([[math.cos(pitch), 0, math.sin(pitch)], [0, 1, 0],
                   [-math.sin(pitch), 0, math.cos(pitch)]])
    rz = np.array([[math.cos(yaw), -math.sin(yaw), 0],
                   [math.sin(yaw), math.cos(yaw), 0], [0, 0, 1]])
    assert rz @ ry @ rx @ np.array([0, 0, 1]) == pytest.approx([0, 0, -1], abs=1e-5)


def test_ardupilot_camera_offset_matches_the_model(tmp_path):
    """VISO_POS_* esta em NED (Z para baixo); o SDF esta em ENU."""
    x, y, z = model_poses(tmp_path)['zed_mini_link'][:3]
    text = (ROOT / 'src/imav_bringup/config/ardupilot/ek3_external_nav.parm').read_text()
    values = {}
    for line in text.splitlines():
        parts = line.split('#')[0].split()
        if len(parts) == 2 and parts[0].startswith('VISO_POS_'):
            values[parts[0]] = float(parts[1])
    assert values['VISO_POS_X'] == pytest.approx(x, abs=1e-4)
    assert values['VISO_POS_Y'] == pytest.approx(y, abs=1e-4)
    assert values['VISO_POS_Z'] == pytest.approx(-(z - BASE_LINK_Z), abs=1e-4)


def test_gazebo_rangefinder_uses_the_supported_sitl_analog_backend():
    """The installed ArduPilotPlugin does not forward its RaySensor block."""
    text = (ROOT / 'src/imav_bringup/config/ardupilot/ek3_external_nav.parm').read_text()
    parameters = {}
    for line in text.splitlines():
        parts = line.split('#')[0].split()
        if len(parts) == 2:
            parameters[parts[0]] = parts[1]
    assert parameters['RNGFND1_TYPE'] == '1'
    assert parameters['RNGFND1_PIN'] == '0'
    assert parameters['RNGFND1_SCALING'] == parameters['SIM_SONAR_SCALE']
    assert parameters['SIM_TERRAIN'] == '0'  # no Canberra terrain inside the arena
    assert 'RNGFND1_MIN_CM' not in parameters
    assert 'RNGFND1_MAX_CM' not in parameters
