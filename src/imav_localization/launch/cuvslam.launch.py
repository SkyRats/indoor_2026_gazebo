"""Isaac ROS Visual SLAM release-3.2 backend for canonical localization."""
from pathlib import Path
import yaml
from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode


def _setup(context, *args, **kwargs):
    try:
        get_package_share_directory('isaac_ros_visual_slam')
        get_package_share_directory('isaac_ros_image_proc')
    except PackageNotFoundError as error:
        raise RuntimeError(
            'localization_provider=cuvslam requires Isaac ROS release-3.2; '
            'this machine has no compatible installation. See docs/setup.md') from error
    with open(LaunchConfiguration('profile_file').perform(context)) as handle:
        profile = yaml.safe_load(handle)
    use_sim_time = bool(profile['launch']['use_sim_time'])
    output = LaunchConfiguration('output_odom').perform(context)
    cfg = profile['cuvslam']
    common = {'use_sim_time': use_sim_time}
    fixed_config = str(Path(get_package_share_directory(
        'imav_localization')) / 'config' / 'cuvslam.yaml')
    if profile['target'] == 'hardware':
        image_width = cfg['image_width']
        image_height = cfg['image_height']
        left_image = '/zed/zed_node/left/image_rect_color'
        right_image = '/zed/zed_node/right/image_rect_color'
        left_info = '/zed/zed_node/left/camera_info'
        right_info = '/zed/zed_node/right/camera_info'
        imu = '/zed/zed_node/imu/data'
        camera_frames = ['zed_left_camera_optical_frame',
                         'zed_right_camera_optical_frame']
        imu_frame = 'zed_camera_imu_link'
    else:
        # O SDF e os conversores precisam receber a mesma geometria. Manter
        # outra largura em ``cuvslam`` já fez o Gazebo publicar 640x480 para
        # um conversor configurado em 1280x720.
        image_width = profile['sensors']['camera_width']
        image_height = profile['sensors']['camera_height']
        left_image = '/zed_mini/left/image_raw'
        right_image = '/zed_mini/right/image_raw'
        left_info = '/zed_mini/left/camera_info'
        right_info = '/zed_mini/right/camera_info'
        imu = '/imu/data'
        camera_frames = ['zed_mini_left_optical_frame',
                         'zed_mini_right_optical_frame']
        imu_frame = 'imu_link'
    left = ComposableNode(
        package='isaac_ros_image_proc',
        plugin='nvidia::isaac_ros::image_proc::ImageFormatConverterNode',
        name='cuvslam_left_mono', parameters=[common, {
            'encoding_desired': 'mono8',
            'image_width': image_width,
            'image_height': image_height,
        }], remappings=[('image_raw', left_image),
                        ('image', '/localization/cuvslam/left/image_mono')])
    right = ComposableNode(
        package='isaac_ros_image_proc',
        plugin='nvidia::isaac_ros::image_proc::ImageFormatConverterNode',
        name='cuvslam_right_mono', parameters=[common, {
            'encoding_desired': 'mono8',
            'image_width': image_width,
            'image_height': image_height,
        }], remappings=[('image_raw', right_image),
                        ('image', '/localization/cuvslam/right/image_mono')])
    visual_slam = ComposableNode(
        package='isaac_ros_visual_slam',
        plugin='nvidia::isaac_ros::visual_slam::VisualSlamNode',
        name='cuvslam', parameters=[fixed_config, common, {
            'camera_optical_frames': camera_frames,
            'imu_frame': imu_frame,
            # These limits describe different intervals.  The sync limit is
            # between left/right images in one pair; the jitter limit is
            # between consecutive stereo pairs (about 33 ms at 30 Hz).
            'sync_matching_threshold_ms': cfg['stereo_sync_tolerance_ms'],
            'image_jitter_threshold_ms': cfg['image_jitter_threshold_ms'],
        }], remappings=[
            ('/visual_slam/image_0', '/localization/cuvslam/left/image_mono'),
            ('/visual_slam/camera_info_0', left_info),
            ('/visual_slam/image_1', '/localization/cuvslam/right/image_mono'),
            ('/visual_slam/camera_info_1', right_info),
            ('/visual_slam/imu', imu),
            ('visual_slam/tracking/odometry', output),
        ])
    return [ComposableNodeContainer(
        name='cuvslam_container', namespace='', package='rclcpp_components',
        executable='component_container_mt', output='screen',
        composable_node_descriptions=[left, right, visual_slam])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('profile_file'),
        DeclareLaunchArgument('output_odom', default_value='/localization/backend/odom'),
        OpaqueFunction(function=_setup),
    ])
