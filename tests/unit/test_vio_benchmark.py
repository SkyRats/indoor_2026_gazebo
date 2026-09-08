import importlib.util
from pathlib import Path

from conftest import ROOT


def module():
    path = ROOT / 'tools' / 'vio_benchmark.py'
    spec = importlib.util.spec_from_file_location('vio_benchmark', path)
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
