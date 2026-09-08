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
from launch_ros.actions import Node


def generate_launch_description():
    rtabmap_launch_dir = get_package_share_directory('rtabmap_launch')
    # NAO escreve em maps/arena.db. Esta launch roda com --delete_db_on_start e
    # destruiria o levantamento versionado a cada vez que subisse — ja aconteceu
    # duas vezes. Grava numa sessao propria; promover para arena.db e manual,
    # quando o mapa ficar bom:
    #     cp maps/mapping_session.db maps/arena.db
    db_path = os.path.expanduser('~/indoor_2026_gazebo/maps/mapping_session.db')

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

    # O plugin de IMU vive no modelo ANINHADO (imav_iris_small), e o Gazebo
    # escopa o frame dele: /imu/data sai com frame_id
    # 'iris_demo::iris::base_link', que NAO existe na arvore de tf. O RTAB-Map
    # falha o lookupTransform e DESCARTA o IMU inteiro, reclamando a 1 Hz
    # (MsgConversion.cpp:2026). Ou seja: o palpite inercial que existe para
    # impedir a divergencia da odometria nunca chegou a ser usado. As cameras
    # escapam do escopo por estarem no modelo externo, e saem como zed_mini_link.
    # O offset abaixo foi MEDIDO em /link_states, nao deduzido do SDF — o
    # aninhamento de <pose> ali ja induziu erro antes (a ZED foi parar a 2 cm
    # do chao). Rotacao e identidade: a camera e montada sem rpy.
    imu_frame_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='imu_frame_tf',
        arguments=['--x', '-0.0703', '--y', '0', '--z', '-0.0094',
                   '--roll', '0', '--pitch', '0', '--yaw', '0',
                   '--frame-id', 'zed_mini_link',
                   '--child-frame-id', 'iris_demo::iris::base_link'],
        parameters=[{'use_sim_time': True}],
    )

    return LaunchDescription([imu_frame_tf, rtabmap])
