"""
Sobe os nós da missão em si: detector ArUco, ponte de localização (SLAM -> DDS/ArduPilot)
e o nó de missão com a lógica de duas fases. Comunicação 100% via DDS nativo do
ArduPilot (AP_DDS) -- sem MAVROS.

Pré-requisitos rodando à parte:
  - gazebo com worlds/imav2026_indoor.world (arena oficial)
    ou worlds/indoor_arena.world (portal de treino)
  - sim_vehicle.py (ArduPilot SITL) com --enable-DDS, conectado ao Gazebo
  - MicroXRCEAgent udp4 -p 2019 (agente DDS, compilado do zero -- ver TUTORIAL_LAUNCH.md)
  - rtabmap_mapping.launch.py (vistoria) ou rtabmap_localization.launch.py (dia da missão)

Uso:
  # arena oficial IMAV 2026 (ArUco 5x5) -- padrão:
  ros2 launch indoor_mission mission.launch.py

  # portal de treino antigo (ArUco 4x4):
  ros2 launch indoor_mission mission.launch.py arena:=training
"""
import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def _setup(context, *args, **kwargs):
    pkg_share = get_package_share_directory('indoor_mission')
    arena = LaunchConfiguration('arena').perform(context)

    if arena == 'training':
        # portal vermelho/azul de treino -> marcadores 4x4
        aruco_params = os.path.join(pkg_share, 'config', 'aruco_tracker.yaml')
    else:
        # arena oficial IMAV 2026 -> marcadores 5x5
        aruco_params = os.path.join(pkg_share, 'config', 'aruco_tracker_imav.yaml')

    # 'aruco_tracker' é um lifecycle node e fica parado em 'unconfigured' se
    # nada o ativar. 'aruco_tracker_autostart' é a mesma coisa mas já se
    # auto-configura/ativa sozinho ao subir.
    aruco_node = Node(
        package='aruco_opencv',
        executable='aruco_tracker_autostart',
        name='aruco_tracker',
        output='screen',
        parameters=[aruco_params],
    )

    # unica fonte de posicao do EKF sem GPS: respawn e use_sim_time nao sao
    # opcionais. Para roda-la sozinha (o caso normal, ja que ela precisa subir
    # antes de tudo e ficar de pe o voo todo), use vision_bridge.launch.py.
    vision_bridge_node = Node(
        package='indoor_mission',
        executable='vision_pose_bridge',
        name='vision_pose_bridge',
        output='screen',
        emulate_tty=True,
        respawn=True,
        respawn_delay=1.0,
        parameters=[{'use_sim_time': True}],
    )

    mission_node = Node(
        package='indoor_mission',
        executable='gate_mission',
        name='gate_mission',
        output='screen',
    )

    return [aruco_node, vision_bridge_node, mission_node]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'arena',
            default_value='imav',
            choices=['imav', 'training'],
            description="'imav' = arena oficial IMAV 2026 (ArUco 5x5); "
                        "'training' = portal vermelho/azul de treino (ArUco 4x4)",
        ),
        OpaqueFunction(function=_setup),
    ])
