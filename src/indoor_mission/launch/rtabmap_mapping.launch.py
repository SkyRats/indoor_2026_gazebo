"""
Sobe o RTAB-Map em modo de MAPEAMENTO ESTEREO (usar na vistoria/dia anterior à missão).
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
            # os stamps vem do relogio da SIMULACAO; sem isto os nos
            # rodam no relogio de parede e descartam todo frame como
            # velho demais ('Did not receive data since 5 seconds')
            'use_sim_time': 'true',
            'stereo': 'true',
            'left_image_topic': '/zed_mini/left/image_raw',
            'right_image_topic': '/zed_mini/right/image_raw',
            'left_camera_info_topic': '/zed_mini/left/camera_info',
            'right_camera_info_topic': '/zed_mini/right/camera_info',
            'frame_id': 'zed_mini_link',
            # os dois <sensor> do par estereo sao atualizados no mesmo
            # passo de fisica do Gazebo e saem com timestamp IDENTICO
            # (medido: 0 ns de diferenca), entao da pra exigir sincronismo
            # exato em vez de aproximado
            'approx_sync': 'false',
            'database_path': db_path,
            'localization': 'false',
            'rtabmap_args': '--delete_db_on_start',
            'rtabmap_viz': 'false',
        }.items(),
    )

    return LaunchDescription([rtabmap])
