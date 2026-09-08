"""Temporary benchmark backend: RTAB-Map StereoOdometry, never a default."""
import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


REMAPS = [
    ('left/image_rect', '/zed_mini/left/image_raw'),
    ('right/image_rect', '/zed_mini/right/image_raw'),
    ('left/camera_info', '/zed_mini/left/camera_info'),
    ('right/camera_info', '/zed_mini/right/camera_info'),
]


def _setup(context, *args, **kwargs):
    with open(LaunchConfiguration('profile_file').perform(context)) as handle:
        profile = yaml.safe_load(handle)
    output = LaunchConfiguration('output_odom').perform(context)
    return [Node(
        package='rtabmap_odom', executable='stereo_odometry',
        name='rtabmap_stereo_odometry_legacy', output='screen',
        parameters=[{'use_sim_time': profile['launch']['use_sim_time'],
                     'frame_id': 'base_link', 'odom_frame_id': 'odom',
                     'approx_sync': False, 'publish_tf': False,
                     'subscribe_imu': True, 'wait_imu_to_init': True}],
        remappings=REMAPS + [('imu', '/imu/data'), ('odom', output)])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('profile_file'),
        DeclareLaunchArgument('output_odom', default_value='/localization/backend/odom'),
        OpaqueFunction(function=_setup),
    ])
