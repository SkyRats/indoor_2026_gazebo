"""Sobe a pilha, verifica e derruba. Nao existe modo interativo aqui.

Inclui sim.launch.py sem duplicar nenhum no: quem compoe continua sendo o
sim.launch.py. Quando o smoke_check termina, a pilha inteira cai — inclusive
se ele terminar por falha, que e o ponto.
"""
import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, IncludeLaunchDescription,
                            OpaqueFunction, RegisterEventHandler)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _setup(context, *args, **kwargs):
    run_dir = Path(LaunchConfiguration('run_dir').perform(context))
    timeout = LaunchConfiguration('timeout').perform(context)
    skip = [s for s in LaunchConfiguration('skip').perform(context).split(',') if s]

    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(Path(get_package_share_directory(
            'imav_bringup')) / 'launch' / 'sim.launch.py')),
        launch_arguments={
            'profile': LaunchConfiguration('profile').perform(context),
            'run_dir': str(run_dir),
            'gui': LaunchConfiguration('gui').perform(context),
        }.items())

    check = Node(
        package='imav_bringup', executable='smoke_check', name='smoke_check',
        output='screen', parameters=[{'use_sim_time': False}],
        arguments=['--timeout', timeout, '--report', str(run_dir / 'smoke_report.json')]
                 + (['--skip'] + skip if skip else []))

    return [simulation, check, RegisterEventHandler(OnProcessExit(
        target_action=check,
        on_exit=[EmitEvent(event=Shutdown(reason='smoke_check terminou'))]))]


def generate_launch_description():
    default_run = Path(os.environ.get('IMAV_RUN_DIR', Path.cwd() / 'artifacts' / 'runs' / 'smoke'))
    return LaunchDescription([
        DeclareLaunchArgument('profile', default_value='sim_cuvslam'),
        DeclareLaunchArgument('run_dir', default_value=str(default_run)),
        DeclareLaunchArgument('gui', default_value='false',
                              description='abre o gzclient durante a validacao'),
        DeclareLaunchArgument('timeout', default_value='180.0'),
        DeclareLaunchArgument('skip', default_value='',
                              description='checagens a pular, separadas por virgula; '
                                          'qualquer uma pulada faz o veredito ser INCOMPLETE'),
        OpaqueFunction(function=_setup),
    ])
