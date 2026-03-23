"""
run_mission.launch.py
Launch a mission by calling the /robosub/run_mission action after simulation is running.

Usage:
  ros2 launch robosub_simulator run_mission.launch.py mission:=robosub_2026
  ros2 launch robosub_simulator run_mission.launch.py \
      mission:=training_mission randomize:=true
"""

import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    args = [
        DeclareLaunchArgument('mission',     default_value='robosub_2026',
            description='Mission config name (without .yaml)'),
        DeclareLaunchArgument('randomize',   default_value='false',
            description='Enable domain randomization'),
        DeclareLaunchArgument('time_limit',  default_value='0.0',
            description='Override time limit (0=use mission default)'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
    ]

    # Mission runner node: sends RunMission action goal to mission_manager
    mission_runner = Node(
        package='robosub_simulation',
        executable='mission_runner',
        name='mission_runner',
        output='screen',
        parameters=[{
            'mission_config_path': PathJoinSubstitution([
                FindPackageShare('robosub_simulator'),
                '..', '..', '..', '..',
                'mission_configs',
                [LaunchConfiguration('mission'), '.yaml']
            ]),
            'randomize_environment': LaunchConfiguration('randomize'),
            'time_limit_sec': LaunchConfiguration('time_limit'),
            'use_sim_time': LaunchConfiguration('use_sim_time'),
        }],
    )

    return LaunchDescription(args + [mission_runner])
