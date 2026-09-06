"""Inicia a navegacao A* entre a pose atual e um destino no mapa."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    arguments = [
        DeclareLaunchArgument('goal_x', default_value='4.0'),
        DeclareLaunchArgument('goal_y', default_value='0.0'),
        DeclareLaunchArgument('flight_altitude', default_value='1.5'),
        DeclareLaunchArgument('robot_radius', default_value='0.45'),
        DeclareLaunchArgument('safety_margin', default_value='0.20'),
    ]
    navigator = Node(
        package='indoor_mission',
        executable='point_to_point_nav',
        name='point_to_point_nav',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'goal_x': ParameterValue(LaunchConfiguration('goal_x'), value_type=float),
            'goal_y': ParameterValue(LaunchConfiguration('goal_y'), value_type=float),
            'flight_altitude': ParameterValue(
                LaunchConfiguration('flight_altitude'), value_type=float),
            'robot_radius': ParameterValue(
                LaunchConfiguration('robot_radius'), value_type=float),
            'safety_margin': ParameterValue(
                LaunchConfiguration('safety_margin'), value_type=float),
        }],
    )
    return LaunchDescription(arguments + [navigator])
