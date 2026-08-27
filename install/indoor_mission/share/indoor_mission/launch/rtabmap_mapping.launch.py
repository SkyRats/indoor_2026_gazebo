"""
Sobe o RTAB-Map em modo de MAPEAMENTO (usar na vistoria/dia anterior à missão).
Constroi o mapa da arena do zero e salva em ~/indoor_2026_gazebo/maps/arena.db.

Uso:
  ros2 launch indoor_mission rtabmap_mapping.launch.py
"""
import os
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    rtabmap_launch_dir = get_package_share_directory('rtabmap_launch')
    db_path = os.path.expanduser('~/indoor_2026_gazebo/maps/arena.db')

    rtabmap = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(rtabmap_launch_dir, 'launch', 'rtabmap.launch.py')
        ),
        launch_arguments={
            'rgb_topic': '/zed_mini/zed_mini/image_raw',
            'depth_topic': '/zed_mini/zed_mini/depth/image_raw',
            'camera_info_topic': '/zed_mini/zed_mini/camera_info',
            'frame_id': 'zed_mini_link',
            'approx_sync': 'true',
            'database_path': db_path,
            'localization': 'false',
            'rtabmap_args': '--delete_db_on_start',
            'rtabmap_viz': 'false',
        }.items(),
    )

    return LaunchDescription([rtabmap])
