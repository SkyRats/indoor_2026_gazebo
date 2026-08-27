"""
Sobe o RTAB-Map em modo de LOCALIZAÇÃO (usar no dia da missão).
Carrega o mapa já construído na vistoria (~/indoor_2026_gazebo/maps/arena.db)
e localiza o drone nele desde o início, sem reconstruir nada.

Uso:
  ros2 launch indoor_mission rtabmap_localization.launch.py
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
            # não recria o mapa: só localiza dentro do que já foi mapeado
            'localization': 'true',
            'rtabmap_args': 'Mem/IncrementalMemory:=false Mem/InitWMWithAllNodes:=true',
            'rtabmap_viz': 'false',
        }.items(),
    )

    return LaunchDescription([rtabmap])
