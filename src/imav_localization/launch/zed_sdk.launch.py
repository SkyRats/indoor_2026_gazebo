"""ZED SDK VIO fallback for memory constrained hardware."""
from pathlib import Path
import yaml
from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def _setup(context, *args, **kwargs):
    with open(LaunchConfiguration('profile_file').perform(context)) as handle:
        profile = yaml.safe_load(handle)
    if profile['target'] != 'hardware':
        raise RuntimeError('zed_sdk provider is a hardware fallback; use cuvslam in simulation')
    try:
        share = Path(get_package_share_directory('zed_wrapper'))
    except PackageNotFoundError as error:
        raise RuntimeError(
            'localization_provider=zed_sdk requires zed-ros2-wrapper at the '
            'version pinned in dependencies/versions.yaml') from error
    return [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(share / 'launch' / 'zed_camera.launch.py')),
        launch_arguments={
            'camera_model': 'zedm', 'camera_name': 'zed', 'publish_urdf': 'true',
            'publish_tf': 'false', 'publish_map_tf': 'false',
            'publish_imu_tf': 'true', 'use_sim_time': 'false',
            'ros_params_override_path': str(Path(get_package_share_directory(
                'imav_localization')) / 'config' / 'zed_sdk.yaml'),
        }.items())]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('profile_file'),
        OpaqueFunction(function=_setup),
    ])
