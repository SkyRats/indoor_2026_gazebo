"""Cadeia de comando: arbitro, escudo, ponte e supervisor.

A ordem dos nos nao e a ordem em que sobem — todos sobem juntos e comecam em
HOLD; quem libera e o supervisor, quando todos os topicos obrigatorios
aparecem. O fluxo e:

    propostas -> command_arbiter -> /autonomy/cmd_selected
              -> safety_shield   -> /autonomy/cmd_safe
              -> vehicle_command_bridge -> /ap/cmd_vel

Nenhum outro no deste repositorio publica em /ap/cmd_vel (AGENTS.md), e o
proprio vehicle_command_bridge se recusa a publicar se detectar mais de um
publisher no topico.
"""
from pathlib import Path
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

NODES = ('command_arbiter', 'safety_shield', 'vehicle_command_bridge', 'health_supervisor')


def _setup(context, *args, **kwargs):
    with open(LaunchConfiguration('profile_file').perform(context)) as handle:
        profile = yaml.safe_load(handle)
    use_sim_time = bool(profile['launch']['use_sim_time'])
    nodes = [Node(package='imav_autonomy', executable=name, name=name, output='screen',
                 parameters=[{'use_sim_time': use_sim_time}, profile[name],
                             {'localization_provider': profile['launch']['localization_provider']}])
            for name in NODES]
    if profile['launch']['course_entry']:
        nodes.append(Node(package='imav_autonomy', executable='course_entry',
                          name='course_entry', output='screen',
                          parameters=[{'use_sim_time': use_sim_time},
                                      profile['course_entry']]))
    if profile['launch']['window_traverse']:
        nodes.append(Node(package='imav_autonomy', executable='window_traverse',
                          name='window_traverse', output='screen',
                          parameters=[{'use_sim_time': use_sim_time},
                                      profile['window_traverse']]))
    if profile['launch']['bar_cross']:
        nodes.append(Node(package='imav_autonomy', executable='bar_cross',
                          name='bar_cross', output='screen',
                          parameters=[{'use_sim_time': use_sim_time},
                                      profile['bar_cross']]))
    if profile['launch']['bar_under']:
        nodes.append(Node(package='imav_autonomy', executable='bar_under',
                          name='bar_under', output='screen',
                          parameters=[{'use_sim_time': use_sim_time},
                                      profile['bar_under']]))
    if profile['launch']['tube_pass']:
        nodes.append(Node(package='imav_autonomy', executable='tube_pass',
                          name='tube_pass', output='screen',
                          parameters=[{'use_sim_time': use_sim_time},
                                      profile['tube_pass']]))
    if profile['launch']['hotbox_release']:
        nodes.append(Node(package='imav_autonomy', executable='hotbox_release',
                          name='hotbox_release', output='screen',
                          parameters=[{'use_sim_time': use_sim_time},
                                      profile['hotbox_release']]))
    if profile['launch']['hotbox_seek']:
        nodes.append(Node(package='imav_autonomy', executable='hotbox_seek',
                          name='hotbox_seek', output='screen',
                          parameters=[{'use_sim_time': use_sim_time},
                                      profile['hotbox_seek']]))
    if profile['launch']['precision_land']:
        nodes.append(Node(package='imav_autonomy', executable='aruco_detector',
                          name='aruco_detector', output='screen',
                          parameters=[{'use_sim_time': use_sim_time}]))
        nodes.append(Node(package='imav_autonomy', executable='precision_land',
                          name='precision_land', output='screen',
                          parameters=[{'use_sim_time': use_sim_time},
                                      profile['precision_land']]))
    if profile['launch']['room_inspect']:
        nodes.append(Node(package='imav_autonomy', executable='baby_detector',
                          name='baby_detector', output='screen',
                          parameters=[{'use_sim_time': use_sim_time},
                                      profile['baby_detector']]))
        # A janela da sala vista de dentro, pela camera esquerda da ZED (mesmos
        # topicos do perception.launch.py).
        front = (('/zed_mini/left/image_raw', '/zed_mini/left/camera_info')
                 if profile['target'] == 'sim' else
                 ('/zed/zed_node/left/color/rect/image', '/zed/zed_node/left/color/rect/camera_info'))
        nodes.append(Node(package='imav_autonomy', executable='bright_opening_detector',
                          name='bright_opening_detector', output='screen',
                          parameters=[{'use_sim_time': use_sim_time},
                                      profile['bright_opening_detector']],
                          remappings=[('image', front[0]), ('camera_info', front[1])]))
        nodes.append(Node(package='imav_autonomy', executable='room_inspect',
                          name='room_inspect', output='screen',
                          parameters=[{'use_sim_time': use_sim_time},
                                      profile['room_inspect']]))
    # Sempre: a profundidade e o /scan derivado dela (ADR 0020) sao entrada
    # do supervisor e do escudo. O detector dentro dele obedece a launch.perception.
    nodes.append(IncludeLaunchDescription(PythonLaunchDescriptionSource(str(
        Path(get_package_share_directory('imav_autonomy')) / 'launch' / 'perception.launch.py')),
        launch_arguments={'profile_file': LaunchConfiguration('profile_file').perform(context),
                          'scan_topic': LaunchConfiguration('scan_topic').perform(context)}.items()))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('profile_file', description='perfil ja resolvido e validado'),
        DeclareLaunchArgument('scan_topic', default_value='/scan',
                              description='onde o depth_scan publica a varredura'),
        OpaqueFunction(function=_setup),
    ])
