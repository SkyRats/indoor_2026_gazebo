"""
Sobe SOZINHA a ponte de localização SLAM -> ArduPilot (`/rtabmap/odom` -> `/ap/tf`).

Por que ela tem launch própria e não vive só dentro da mission.launch.py:
sem GPS, esta ponte é a **única** fonte de posição do EKF3. Ela precisa estar
de pé desde antes do arme e continuar de pé o voo inteiro — inclusive quando
o piloto está no manual, porque o EKF depende dela do mesmo jeito. Se ela cai
em voo, o EKF perde a posição e entra em failsafe.

Por isso o nó sobe com `respawn`: se morrer, o launch o levanta de novo em
1 segundo, sem precisar de ninguém no teclado.

Uso:
  ros2 launch indoor_mission vision_bridge.launch.py

  # em hardware real (relógio de parede em vez do relógio da simulação):
  ros2 launch indoor_mission vision_bridge.launch.py use_sim_time:=false

Pré-requisitos:
  - rtabmap publicando em /rtabmap/odom
  - MicroXRCEAgent de pé (é por ele que /ap/tf chega no ArduPilot)
  - no ArduPilot: VISO_TYPE=1 e EK3_SRC1_*=6 (ExternalNav) — com a config em
    modo GPS o EKF ignora o /ap/tf e esta ponte não serve pra nada
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time')

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            description='true na simulação (relógio do Gazebo), false em hardware. '
                        'Se errado, os stamps saem em relógio de parede contra dados '
                        'em tempo de simulação e o ArduPilot descarta tudo calado.',
        ),
        DeclareLaunchArgument(
            'odom_topic',
            default_value='/rtabmap/odom',
            description='odometria de entrada (nav_msgs/Odometry)',
        ),
        DeclareLaunchArgument(
            'odom_timeout',
            default_value='1.0',
            description='segundos sem odometria antes de avisar que a fonte de '
                        'posição secou. 0 desliga o aviso.',
        ),
        Node(
            package='indoor_mission',
            executable='vision_pose_bridge',
            name='vision_pose_bridge',
            output='screen',
            emulate_tty=True,
            # unica fonte de posicao: nao pode ficar morta se cair
            respawn=True,
            respawn_delay=1.0,
            parameters=[{
                'use_sim_time': use_sim_time,
                'odom_topic': LaunchConfiguration('odom_topic'),
                'odom_timeout': LaunchConfiguration('odom_timeout'),
            }],
        ),
    ])
