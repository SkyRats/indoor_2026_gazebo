"""Perfis: heranca, completude, faixa e nomes removidos."""
import textwrap

import pytest

from imav_bringup import profiles

from conftest import CONFIG


def test_every_shipped_profile_validates():
    for name in profiles.available(CONFIG):
        resolved = profiles.load(name, CONFIG)
        assert profiles.validate(resolved, profiles.load_schema(CONFIG)) == []


def test_inheritance_keeps_the_parent_value_when_the_child_is_silent():
    """Compara filho com pai, e nao com um literal: o valor pode mudar por
    decisao de engenharia sem que a heranca tenha deixado de funcionar."""
    import yaml
    parent = yaml.safe_load((CONFIG/'profiles'/'base.yaml').read_text())
    child = yaml.safe_load((CONFIG/'profiles'/'sim_precision.yaml').read_text())
    assert 'max_speed' not in child.get('safety_shield', {}), 'filho declara; use outra chave'
    resolved = profiles.load('sim_precision', CONFIG)
    assert resolved['safety_shield']['max_speed'] == parent['safety_shield']['max_speed']


def test_child_overrides_only_what_it_declares():
    smoke = profiles.load('sim_smoke', CONFIG)
    precision = profiles.load('sim_precision', CONFIG)
    assert smoke['sensors']['lidar_samples'] != precision['sensors']['lidar_samples']
    assert smoke['safety_shield'] == precision['safety_shield']


def test_hardware_profile_drops_simulation_sections():
    hardware = profiles.load('hardware_bench', CONFIG)
    assert 'sensors' not in hardware
    assert 'fault_injection' not in hardware
    assert 'world' not in hardware['launch']
    assert hardware['launch']['use_sim_time'] is False


def _write(tmp_path, name, body, extra=None):
    config = tmp_path / 'config'
    (config / 'profiles').mkdir(parents=True, exist_ok=True)
    (config / 'schema.yaml').write_text((CONFIG / 'schema.yaml').read_text())
    (config / 'profiles' / 'base.yaml').write_text(
        (CONFIG / 'profiles' / 'base.yaml').read_text())
    for other, text in (extra or {}).items():
        (config / 'profiles' / f'{other}.yaml').write_text(textwrap.dedent(text))
    (config / 'profiles' / f'{name}.yaml').write_text(textwrap.dedent(body))
    return config


def test_unknown_parameter_is_an_error(tmp_path):
    config = _write(tmp_path, 'bad', """
        extends: base
        target: sim
        safety_shield:
          ganho_secreto: 1.0
        """)
    with pytest.raises(profiles.ProfileError, match='ganho_secreto'):
        profiles.load('bad', config)


def test_value_out_of_range_is_an_error(tmp_path):
    config = _write(tmp_path, 'bad', """
        extends: base
        target: sim
        safety_shield:
          max_speed: 99.0
        """)
    with pytest.raises(profiles.ProfileError, match='acima do maximo'):
        profiles.load('bad', config)


def test_value_outside_choices_is_an_error(tmp_path):
    config = _write(tmp_path, 'bad', """
        extends: base
        target: sim
        launch:
          localization_mode: telepatia
        """)
    with pytest.raises(profiles.ProfileError, match='fora de'):
        profiles.load('bad', config)


def test_duplicate_key_in_yaml_is_an_error(tmp_path):
    config = _write(tmp_path, 'bad', """
        extends: base
        target: sim
        safety_shield:
          max_speed: 0.2
          max_speed: 0.3
        """)
    with pytest.raises(profiles.ProfileError, match='duplicada'):
        profiles.load('bad', config)


def test_incomplete_profile_is_an_error(tmp_path):
    """Sem heranca, faltar uma secao inteira tem de doer."""
    config = _write(tmp_path, 'bad', """
        target: sim
        launch:
          world: precision.world
        """)
    with pytest.raises(profiles.ProfileError, match='obrigatoria ausente'):
        profiles.load('bad', config)


def test_simulation_section_in_a_hardware_profile_is_an_error(tmp_path):
    config = _write(tmp_path, 'bad', """
        extends: base
        target: hardware
        sensors:
          lidar_hz: 10.0
        """)
    with pytest.raises(profiles.ProfileError, match='sensors'):
        profiles.load('bad', config)


def test_circular_inheritance_is_detected(tmp_path):
    config = _write(tmp_path, 'a', """
        extends: b
        target: sim
        """, extra={'b': """
        extends: a
        target: sim
        """})
    with pytest.raises(profiles.ProfileError, match='circular'):
        profiles.load('a', config)


def test_removed_names_are_explained_not_just_rejected(tmp_path):
    config = _write(tmp_path, 'bad', """
        extends: base
        target: sim
        vision_pose_bridge:
          max_age: 0.5
        """)
    with pytest.raises(profiles.ProfileError, match='external_nav_bridge.odom_timeout'):
        profiles.load('bad', config)


def test_vio_profiles_select_one_provider():
    expected = {'hardware_zed_vio': 'zed_sdk', 'hardware_cuvslam': 'cuvslam',
                'sim_cuvslam': 'cuvslam', 'hardware_precision': 'zed_sdk'}
    for name, provider in expected.items():
        assert profiles.load(name, CONFIG)['launch']['localization_provider'] == provider


def test_cuvslam_stereo_sync_and_frame_interval_are_distinct():
    profile = profiles.load('sim_cuvslam', CONFIG)
    assert profile['launch']['world'] == 'imav2026_indoor.world'
    # Na simulacao, o SDF e o conversor leem sensors.camera_*. Uma segunda
    # resolucao em cuvslam foi a origem de um contrato 640x480/1280x720.
    assert 'image_width' not in profile['cuvslam']
    assert 'image_height' not in profile['cuvslam']
    assert profile['cuvslam']['stereo_sync_tolerance_ms'] == 5.0
    assert profile['cuvslam']['image_jitter_threshold_ms'] >= 1000.0 / 30.0
    assert profile['cuvslam']['num_cameras'] == 2
    assert profile['cuvslam']['min_num_images'] == 2


def test_three_camera_profile_is_isolated_and_synchronous():
    reference = profiles.load('sim_cuvslam', CONFIG)
    experiment = profiles.load('sim_cuvslam_3cam', CONFIG)
    assert reference['cuvslam']['num_cameras'] == 2
    assert experiment['cuvslam']['num_cameras'] == 3
    assert experiment['cuvslam']['min_num_images'] == 3
    assert experiment['sensors']['down_camera_hz'] == reference['sensors']['camera_hz']


def test_hardware_cuvslam_keeps_the_zed_driver_resolution():
    profile = profiles.load('hardware_cuvslam', CONFIG)
    assert profile['cuvslam']['image_width'] == 1280
    assert profile['cuvslam']['image_height'] == 720


def test_migration_table_only_mentions_names_that_are_really_gone():
    schema = profiles.load_schema(CONFIG)
    for path in list(profiles.RENAMED) + list(profiles.REMOVED):
        section, key = path.split('.', 1)
        assert key not in schema.get(section, {}), f'{path} ainda existe no schema'
