"""Optional global mapping: RTAB-Map consumes canonical local odometry."""
from pathlib import Path
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


REMAPS = [
    ('left/image_rect', '/zed_mini/left/image_raw'),
    ('right/image_rect', '/zed_mini/right/image_raw'),
    ('left/camera_info', '/zed_mini/left/camera_info'),
    ('right/camera_info', '/zed_mini/right/camera_info'),
    ('odom', '/localization/odom'),
]


def _setup(context, *args, **kwargs):
    profile_path = Path(LaunchConfiguration('profile_file').perform(context))
    with profile_path.open() as handle:
        profile = yaml.safe_load(handle)
    database = profile_path.resolve().parent / 'rtabmap_mapping.db'
    if database.exists():
        raise RuntimeError(f'mapping database already exists: {database}')
    cfg = profile['rtabmap_mapping']
    fixed_config = str(Path(get_package_share_directory(
        'imav_localization')) / 'config' / 'rtabmap_mapping.yaml')
    return [Node(
        package='rtabmap_slam', executable='rtabmap', name='rtabmap_mapping',
        output='screen', parameters=[fixed_config, {
            'use_sim_time': profile['launch']['use_sim_time'],
            'approx_sync': cfg['approx_sync'], 'database_path': str(database),
        }], remappings=REMAPS)]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('profile_file'),
        OpaqueFunction(function=_setup),
    ])
