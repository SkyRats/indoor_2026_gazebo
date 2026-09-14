"""Static calibrated transforms from ``base_link`` to sensors.

The odometry adapter owns dynamic ``odom -> base_link``. Distinct optical
frames and the 63 mm stereo baseline are represented here.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


CHILDREN = {
    'zed_mini_link': (0.0703, 0.0, 0.00942, 0.0, 0.0, 0.0),
    'zed_camera_link': (0.0703, 0.0, 0.00942, 0.0, 0.0, 0.0),
    'zed_mini_left_optical_frame': (0.0703, 0.0315, 0.00942,
                                    -1.570796, 0.0, -1.570796),
    'zed_mini_right_optical_frame': (0.0703, -0.0315, 0.00942,
                                     -1.570796, 0.0, -1.570796),
    'imu_link': (0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
    'range_down_link': (0.118, 0.0, -0.04, 0.0, 1.570796, 0.0),
    'down_cam_link': (0.0094, 0.0, -0.04, 0.0, 1.570796, 0.0),
    # Composicao da montagem Ry(+90 deg) com a convencao optica ROS. O eixo
    # +Z optico aponta para baixo no frame do drone.
    'down_cam_optical_frame': (0.0094, 0.0, -0.04,
                               -3.141593, 0.0, -1.570796),
    'thermal_cam_link': (0.0094, 0.055, -0.04, 0.0, 1.570796, 0.0),
    'thermal_cam_optical_frame': (0.0094, 0.055, -0.04,
                                  -3.141593, 0.0, -1.570796),
}


def _static(name, child, pose, use_sim_time):
    x, y, z, roll, pitch, yaw = pose
    return Node(
        package='tf2_ros', executable='static_transform_publisher', name=name,
        parameters=[{'use_sim_time': use_sim_time}],
        arguments=['--x', str(x), '--y', str(y), '--z', str(z),
                   '--roll', str(roll), '--pitch', str(pitch), '--yaw', str(yaw),
                   '--frame-id', 'base_link', '--child-frame-id', child])


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time')
    nodes = [_static(f'tf_{child}', child, pose, use_sim_time)
             for child, pose in CHILDREN.items()]
    return LaunchDescription(
        [DeclareLaunchArgument('use_sim_time', default_value='true')] + nodes)
