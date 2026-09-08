#!/usr/bin/env python3
"""Validate comparable VIO result JSON files and apply the promotion rule."""
import argparse
import json
import math
from pathlib import Path

NUMERIC = (
    'translation_drift_m', 'angular_drift_rad', 'return_error_m',
    'frequency_hz', 'latency_ms_p95', 'tracking_failures', 'recovery_time_s_p95',
    'cpu_percent_p95', 'gpu_percent_p95', 'ram_used_gib_p95',
    'ram_margin_gib_min', 'temperature_c_max', 'ekf_pose_jump_m_max',
)
BOOLEAN = ('throttling', 'perception_resources_ok', 'long_run_stable')
SCENARIOS = ('nominal', 'fast_motion', 'low_texture', 'low_light',
             'temporary_occlusion', 'vibration', 'full_system_load')


def load(path):
    data = json.loads(Path(path).read_text())
    missing = [key for key in ('provider', 'dataset_id', 'route_id', *NUMERIC,
                               *BOOLEAN, 'scenario_results') if key not in data]
    if missing:
        raise ValueError('missing fields: ' + ', '.join(missing))
    if data['provider'] not in ('cuvslam', 'zed_sdk'):
        raise ValueError('provider must be cuvslam or zed_sdk')
    if any(not isinstance(data[key], (int, float)) or isinstance(data[key], bool)
           or not math.isfinite(data[key]) for key in NUMERIC):
        raise ValueError('all numeric metrics must be finite numbers')
    missing_scenarios = [name for name in SCENARIOS if name not in data['scenario_results']]
    if missing_scenarios:
        raise ValueError('missing scenarios: ' + ', '.join(missing_scenarios))
    return data


def decide(zed, cuvslam):
    if (zed['dataset_id'], zed['route_id']) != (cuvslam['dataset_id'], cuvslam['route_id']):
        return False, ['dataset_id/route_id differ']
    failures = []
    comparisons = (
        ('translation_drift_m', '<='), ('angular_drift_rad', '<='),
        ('return_error_m', '<='), ('tracking_failures', '<='),
        ('recovery_time_s_p95', '<='), ('ekf_pose_jump_m_max', '<='),
    )
    for key, _ in comparisons:
        if cuvslam[key] > zed[key]:
            failures.append(f'{key}: {cuvslam[key]} > baseline {zed[key]}')
    if cuvslam['ram_margin_gib_min'] < 1.0:
        failures.append('ram_margin_gib_min below 1.0 GiB')
    for key in ('throttling',):
        if cuvslam[key]:
            failures.append(key + ' observed')
    for key in ('perception_resources_ok', 'long_run_stable'):
        if not cuvslam[key]:
            failures.append(key + ' is false')
    return not failures, failures


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--zed', required=True)
    parser.add_argument('--cuvslam', required=True)
    parser.add_argument('--report')
    args = parser.parse_args(argv)
    try:
        zed, cuvslam = load(args.zed), load(args.cuvslam)
        promote, failures = decide(zed, cuvslam)
    except (OSError, ValueError, json.JSONDecodeError) as error:
        parser.error(str(error))
    result = {'decision': 'promote_cuvslam' if promote else 'keep_zed_sdk',
              'reasons': failures, 'dataset_id': zed['dataset_id'],
              'route_id': zed['route_id']}
    text = json.dumps(result, indent=2, sort_keys=True)
    if args.report:
        Path(args.report).write_text(text + '\n')
    print(text)
    return 0 if promote else 2


if __name__ == '__main__':
    raise SystemExit(main())
