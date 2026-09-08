"""ZED camera/IMU producer for cuVSLAM; SDK positional tracking is disabled."""
from pathlib import Path
from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource


def _setup(context, *args, **kwargs):
    try:
        zed_share = Path(get_package_share_directory('zed_wrapper'))
    except PackageNotFoundError as error:
        raise RuntimeError('hardware cuVSLAM requires the pinned ZED wrapper for sensors') from error
    local_share = Path(get_package_share_directory('imav_localization'))
    return [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(zed_share / 'launch' / 'zed_camera.launch.py')),
        launch_arguments={
            'camera_model': 'zedm', 'camera_name': 'zed', 'publish_urdf': 'true',
            'publish_tf': 'false', 'publish_map_tf': 'false',
            'publish_imu_tf': 'true', 'use_sim_time': 'false',
            'ros_params_override_path': str(local_share / 'config' / 'zed_sensors.yaml'),
        }.items())]


def generate_launch_description():
    return LaunchDescription([OpaqueFunction(function=_setup)])
