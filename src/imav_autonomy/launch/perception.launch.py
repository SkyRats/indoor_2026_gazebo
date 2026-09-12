"""Common RGB-D detector; only sensor topic wiring differs by target."""
import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _setup(context, *args, **kwargs):
    with open(LaunchConfiguration('profile_file').perform(context)) as handle:
        profile = yaml.safe_load(handle)
    common = {'use_sim_time': profile['launch']['use_sim_time']}
    cfg = profile['perception']
    nodes = []
    if profile['target'] == 'sim':
        rgb = '/zed_mini/left/image_raw'
        info = '/zed_mini/left/camera_info'
        depth = '/perception/depth/image'
        confidence = '/perception/depth/confidence'
        stereo = dict(profile['stereo_depth'])
        stereo.update({key: cfg[key] for key in ('max_rate', 'min_depth', 'max_depth', 'max_age')})
        nodes.append(Node(package='imav_autonomy', executable='stereo_depth',
                          name='stereo_depth', output='screen', parameters=[common, stereo],
                          remappings=[('left/image', rgb), ('left/camera_info', info),
                                      ('right/image', '/zed_mini/right/image_raw'),
                                      ('right/camera_info', '/zed_mini/right/camera_info')]))
    else:
        # Topic layout of the pinned ZED wrapper v5.2.2.
        rgb = '/zed/zed_node/left/color/rect/image'
        info = '/zed/zed_node/left/color/rect/camera_info'
        depth = '/zed/zed_node/depth/depth_registered'
        confidence = '/zed/zed_node/confidence/confidence_map'
    nodes.append(Node(package='imav_autonomy', executable='window_rgbd',
                      name='window_rgbd', output='screen',
                      parameters=[common, cfg, profile['vehicle']],
                      remappings=[('rgb', rgb), ('depth', depth),
                                  ('camera_info', info), ('confidence', confidence),
                                  ('scan', '/scan')]))
    return nodes


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('profile_file'), OpaqueFunction(function=_setup)])
