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
import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

NODES = ('command_arbiter', 'safety_shield', 'vehicle_command_bridge', 'health_supervisor')


def _setup(context, *args, **kwargs):
    with open(LaunchConfiguration('profile_file').perform(context)) as handle:
        profile = yaml.safe_load(handle)
    use_sim_time = bool(profile['launch']['use_sim_time'])
    return [Node(package='imav_autonomy', executable=name, name=name, output='screen',
                 parameters=[{'use_sim_time': use_sim_time}, profile[name]])
            for name in NODES]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('profile_file', description='perfil ja resolvido e validado'),
        OpaqueFunction(function=_setup),
    ])
