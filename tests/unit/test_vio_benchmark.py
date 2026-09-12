import importlib.util
from pathlib import Path

import pytest

from conftest import ROOT


def module():
    path = ROOT / 'tools' / 'vio_benchmark.py'
    spec = importlib.util.spec_from_file_location('vio_benchmark', path)
    loaded = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(loaded)
    return loaded


def measure_module():
    path = ROOT / 'tools' / 'measure_cuvslam.py'
    spec = importlib.util.spec_from_file_location('measure_cuvslam', path)
    loaded = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(loaded)
    return loaded


def result(provider, **changes):
    data = {key: 1.0 for key in module().NUMERIC}
    data.update({'provider': provider, 'dataset_id': 'same', 'route_id': 'same',
                 'throttling': False, 'perception_resources_ok': True,
                 'long_run_stable': True,
                 'scenario_results': {name: {'completed': True}
                                      for name in module().SCENARIOS}})
    data.update(changes)
    return data


def test_cuvslam_is_not_promoted_without_full_system_margin():
    promote, reasons = module().decide(result('zed_sdk'), result(
        'cuvslam', ram_margin_gib_min=0.5))
    assert not promote
    assert any('ram_margin' in reason for reason in reasons)


def test_equal_or_better_stable_cuvslam_can_be_promoted():
    zed = result('zed_sdk', translation_drift_m=0.2, ram_margin_gib_min=2.0)
    cu = result('cuvslam', translation_drift_m=0.1, ram_margin_gib_min=1.5)
    assert module().decide(zed, cu) == (True, [])


def test_runtime_measurement_reports_message_and_wall_rates():
    result = measure_module().timing([1.0, 1.1, 1.2], [5.0, 5.2, 5.4])
    assert result['stamp_hz'] == pytest.approx(10.0)
    assert result['wall_hz'] == pytest.approx(5.0)


def test_relative_orientation_error_ignores_quaternion_sign():
    measure = measure_module()
    assert measure.quat_angle((0.0, 0.0, 0.0, 1.0),
                              (0.0, 0.0, 0.0, -1.0)) == pytest.approx(0.0)


def test_runtime_verdict_requires_down_camera_synchronization():
    measure = measure_module()
    probe = object.__new__(measure.Probe)
    probe.stamps = {
        'left': [1.0 + i * 0.05 for i in range(40)],
        'right': [1.0 + i * 0.05 for i in range(40)],
        'down': [1.02 + i * 0.05 for i in range(40)],
        'odom': [1.0 + i * 0.05 for i in range(40)],
        'canonical_odom': [1.0 + i * 0.05 for i in range(40)],
        'ap_tf': [1.0 + i * 0.05 for i in range(40)],
    }
    probe.arrivals = {name: list(values) for name, values in probe.stamps.items()}
    probe.status = [(1, 0.001, 0.001)] * 40
    identity = (0.0, 0.0, 0.0, 1.0)
    probe.pairs = [(((i * 0.01, 0.0, 0.0), identity),
                    ((i * 0.01, 0.0, 0.0), identity)) for i in range(40)]
    report = probe.report(2.0, expected_hz=20.0, num_cameras=3)
    assert report['synchronization']['left_down']['within_5ms_ratio'] == 0.0
    assert report['verdict'] == 'FAIL'
    assert report['verdict_scope'] == 'runtime_pipeline_only'


def test_two_camera_runtime_verdict_does_not_require_down_camera():
    measure = measure_module()
    probe = object.__new__(measure.Probe)
    probe.stamps = {
        'left': [i / 30 for i in range(60)],
        'right': [i / 30 for i in range(60)],
        'down': [],
        'odom': [i / 30 for i in range(60)],
        'canonical_odom': [i / 30 for i in range(60)],
        'ap_tf': [i / 30 for i in range(60)],
    }
    probe.arrivals = {name: list(values) for name, values in probe.stamps.items()}
    probe.status = [(1, 0.001, 0.001)] * 60
    pose = ((0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0))
    probe.pairs = [(pose, pose)] * 60
    report = probe.report(2.0, expected_hz=30.0, num_cameras=2)
    assert report['verdict'] == 'PASS'
    assert report['num_cameras'] == 2


@pytest.mark.parametrize('stream', ['left', 'right', 'odom', 'canonical_odom', 'ap_tf'])
@pytest.mark.parametrize('failure', ['slow', 'silent', 'burst', 'duplicates', 'slow_wall'])
def test_requested_cadence_must_reach_every_stage(stream, failure):
    measure = measure_module()
    probe = object.__new__(measure.Probe)
    probe.stamps = {name: [i / 30 for i in range(60)]
                    for name in ('left', 'right', 'odom', 'canonical_odom', 'ap_tf')}
    probe.stamps['down'] = []
    if failure == 'slow':
        probe.stamps[stream] = [i / 10 for i in range(20)]
    elif failure == 'silent':
        probe.stamps[stream] = []
    elif failure == 'burst':
        probe.stamps[stream] = [i / 30 for i in range(10)]
    elif failure == 'duplicates':
        probe.stamps[stream] = [i // 2 / 15 for i in range(60)]
    probe.arrivals = {name: list(values) for name, values in probe.stamps.items()}
    if failure == 'slow_wall':
        probe.arrivals[stream] = [i / 15 for i in range(60)]
    probe.status = [(1, 0.001, 0.001)] * 60
    pose = ((0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0))
    probe.pairs = [(pose, pose)] * 60
    report = probe.report(2.0, expected_hz=30.0, num_cameras=2)
    assert report['verdict'] == 'FAIL'
    assert not report['cadence']['streams_pass'][stream]
