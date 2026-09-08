"""Select exactly one local odometry backend and expose one canonical API."""
from pathlib import Path
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


PROVIDERS = {
    'cuvslam': 'cuvslam.launch.py',
    'zed_sdk': 'zed_sdk.launch.py',
    'rtabmap_legacy': 'rtabmap_legacy.launch.py',
}


def _include(name, arguments):
    share = Path(get_package_share_directory('imav_localization'))
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(share / 'launch' / name)),
        launch_arguments=arguments.items())


def _setup(context, *args, **kwargs):
    profile_file = LaunchConfiguration('profile_file').perform(context)
    with open(profile_file) as handle:
        profile = yaml.safe_load(handle)
    provider = profile['launch']['localization_provider']
    if provider not in PROVIDERS:
        raise RuntimeError(f'unsupported localization_provider={provider!r}')
    use_sim_time = bool(profile['launch']['use_sim_time'])
    faults = profile.get('fault_injection', {})
    faulted_odom = profile['target'] == 'sim' and any(float(faults.get(key, 0)) > 0 for key in (
        'latency', 'jitter', 'dropout', 'noise', 'freeze_duration',
        'lidar_loss_duration', 'odom_loss_duration', 'stereo_offset'))

    if provider == 'zed_sdk':
        backend_output = '/zed/zed_node/odom'
        provider_args = {'profile_file': profile_file}
    else:
        backend_output = '/sim/raw/backend_odom' if faulted_odom else '/localization/backend/odom'
        provider_args = {'profile_file': profile_file, 'output_odom': backend_output}

    actions = []
    if profile['target'] == 'hardware' and provider == 'cuvslam':
        actions.append(_include('zed_sensors.launch.py', {}))
    actions.append(_include(PROVIDERS[provider], provider_args))
    adapter_remaps = []
    if provider == 'zed_sdk':
        adapter_remaps.append(('/localization/backend/odom', backend_output))
    actions.append(Node(
        package='imav_localization', executable='odometry_adapter',
        name='odometry_adapter', output='screen',
        parameters=[{'use_sim_time': use_sim_time, 'provider': provider,
                     'backend_child_frame': ('zed_camera_link' if provider == 'zed_sdk'
                                             else 'base_link')},
                    profile['odometry_adapter']],
        remappings=adapter_remaps))
    actions.append(Node(
        package='imav_localization', executable='external_nav_bridge',
        name='external_nav_bridge', output='screen',
        parameters=[{'use_sim_time': use_sim_time}, profile['external_nav_bridge']]))
    actions.append(_include('frames.launch.py', {'use_sim_time': str(use_sim_time).lower()}))
    if profile['launch']['localization_mode'] == 'mapping':
        actions.append(_include('rtabmap_mapping.launch.py', {'profile_file': profile_file}))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('profile_file', description='resolved and validated profile'),
        OpaqueFunction(function=_setup),
    ])
