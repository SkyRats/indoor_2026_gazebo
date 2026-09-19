"""A soltura e uma acao discreta; nunca contorna a cadeia de movimento."""
import xml.etree.ElementTree as ET

import pytest

from imav_autonomy.mission.hotbox_release import centre_error, release_blocker
from imav_bringup import profiles
from imav_sim import model_builder

from conftest import CONFIG, ROOT


def test_centre_error_uses_half_frame_as_unit():
    assert centre_error({'centre_px': (127.5, 95.5)}, 256, 192) == 0.0
    assert centre_error({'centre_px': (255.5, 95.5)}, 256, 192) == \
        pytest.approx(1.0)


def test_release_requires_every_observable_gate():
    cfg = {
        'detection_timeout': 0.30,
        'min_release_height': 0.50,
        'max_release_height': 1.50,
        'centre_tolerance_ratio': 0.08,
    }
    candidate = [{'centre_px': (127.5, 95.5)}]

    def blocker(**changes):
        values = dict(
            health='NOMINAL', health_age=0.1, detection_age=0.1,
            candidates=candidate, image_size=(256, 192), height_m=1.0,
            height_age=0.1, payload_state='ARMED', cfg=cfg)
        values.update(changes)
        return release_blocker(**values)

    assert blocker() is None
    assert blocker(health='HOLD') == 'saude'
    assert blocker(detection_age=0.31) == 'deteccao_velha'
    assert blocker(candidates=[]) == 'esperada_uma_regiao_quente'
    assert blocker(candidates=candidate*2) == 'esperada_uma_regiao_quente'
    assert blocker(image_size=None) == 'camera_info_ausente'
    assert blocker(height_age=0.31) == 'altura_ausente'
    assert blocker(height_m=0.49) == 'altura_fora_do_envelope'
    assert blocker(candidates=[{'centre_px': (160, 96)}]) == 'alinhar'
    assert blocker(payload_state='RELEASED') == 'atuador'


def test_profile_enables_release_only_in_the_mission3_bench():
    base = profiles.load('sim_m1_perception', CONFIG)
    mission = profiles.load('sim_m3_hotbox', CONFIG)
    assert base['launch']['hotbox_release'] is False
    assert base['launch']['thermal_detection'] is False
    assert mission['launch']['perception'] is True
    assert mission['launch']['thermal_detection'] is True
    assert mission['launch']['hotbox_release'] is True
    assert mission['launch']['world'] == 'imav2026_indoor.world'


def test_generated_drone_carries_attached_cone_and_release_plugin(tmp_path):
    profile = profiles.load('sim_m3_hotbox', CONFIG)
    directory = model_builder.build(
        profile, tmp_path, share=ROOT / 'src' / 'imav_sim')
    root = ET.parse(directory / 'model.sdf').getroot()
    joint = root.find(".//joint[@name='payload_joint']")
    plugin = root.find(".//plugin[@name='payload_release']")
    assert joint.findtext('child') == 'payload_cone_link'
    assert root.find(".//link[@name='payload_cone_link']") is not None
    assert plugin.get('filename') == 'libPayloadReleasePlugin.so'
    assert plugin.findtext('joint_name') == 'payload_joint'


def test_release_guard_does_not_publish_or_propose_vehicle_motion():
    text = (ROOT / 'src' / 'imav_autonomy' / 'imav_autonomy' /
            'mission' / 'hotbox_release.py').read_text()
    assert '/payload/release' in text
    for forbidden in ('/ap/cmd_vel', '/autonomy/cmd_selected',
                      '/autonomy/cmd_safe', '/autonomy/proposals/'):
        assert forbidden not in text


def test_release_aims_where_the_cone_falls_not_the_frame_centre():
    """Run 20260914T163949: camera centralizada sobre a caixa, cone 14 cm ao
    lado (1.6 mm fora do topo). O alvo e o pixel do ponto de queda."""
    from imav_autonomy.mission.hotbox_release import drop_target_px
    width, height, focal, h = 32, 32, 30.0, 0.6
    tu, tv = drop_target_px(width, height, focal, h, 0.0094, 0.130)
    assert tu == pytest.approx(15.5+0.130*focal/h) and tv == pytest.approx(15.5+0.0094*focal/h)
    assert drop_target_px(width, height, None, h, 0.0094, 0.130) == (15.5, 15.5)
    cfg = {'centre_tolerance_ratio': .08, 'detection_timeout': .3,
           'min_release_height': .5, 'max_release_height': 1.5,
           'drop_back_m': 0.0094, 'drop_right_m': 0.130}
    on_target = [{'centre_px': (tu, tv)}]
    assert release_blocker('NOMINAL', 0., 0., on_target, (width, height), h, 0.,
                           'ARMED', cfg, focal_px=focal) is None
    centred = [{'centre_px': (15.5, 15.5)}]
    assert release_blocker('NOMINAL', 0., 0., centred, (width, height), h, 0.,
                           'ARMED', cfg, focal_px=focal) == 'alinhar'
