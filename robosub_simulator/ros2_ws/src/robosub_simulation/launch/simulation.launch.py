"""
simulation.launch.py
Internal launch file for the robosub_simulation package.
Launches the mission manager with configuration.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time',        default_value='true'),
        DeclareLaunchArgument('auto_start_mission',  default_value='false'),
        DeclareLaunchArgument('mission_config_path', default_value=''),

        Node(
            package='robosub_simulation',
            executable='mission_manager',
            name='mission_manager',
            output='screen',
            parameters=[
                PathJoinSubstitution([
                    FindPackageShare('robosub_simulation'),
                    'config', 'simulation_params.yaml'
                ]),
                {
                    'use_sim_time':          LaunchConfiguration('use_sim_time'),
                    'auto_start_mission':    LaunchConfiguration('auto_start_mission'),
                    'default_mission_config': LaunchConfiguration('mission_config_path'),
                },
            ],
        ),
    ])
