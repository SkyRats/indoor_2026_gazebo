"""Hardware composition using the same localization and autonomy contracts."""
import os
import uuid
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

from imav_bringup import profiles


def _setup(context, *args, **kwargs):
    share = Path(get_package_share_directory('imav_bringup'))
    config = share / 'config'
    name = LaunchConfiguration('profile').perform(context)
    profile = profiles.load(name, config)
    if profile['target'] != 'hardware':
        raise RuntimeError(f'{name} has target={profile["target"]}; hardware profile required')
    run_dir = Path(LaunchConfiguration('run_dir').perform(context))
    run_dir.mkdir(parents=True, exist_ok=True)
    profile_file = run_dir / 'profile_resolved.yaml'
    if profile_file.exists():
        raise RuntimeError(f'run directory already used: {run_dir}')
    profile_file.write_text(yaml.safe_dump(profile, sort_keys=True, allow_unicode=True))

    def include(package, filename):
        path = Path(get_package_share_directory(package)) / 'launch' / filename
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(path)),
            launch_arguments={'profile_file': str(profile_file)}.items())
    return [include('imav_localization', 'localization.launch.py'),
            include('imav_autonomy', 'autonomy.launch.py')]


def generate_launch_description():
    default_run = Path(os.environ.get(
        'IMAV_RUN_DIR', Path.cwd() / 'artifacts' / 'runs' /
        ('hardware-'+uuid.uuid4().hex[:12])))
    return LaunchDescription([
        DeclareLaunchArgument('profile', default_value='hardware_precision'),
        DeclareLaunchArgument('run_dir', default_value=str(default_run)),
        OpaqueFunction(function=_setup),
    ])
