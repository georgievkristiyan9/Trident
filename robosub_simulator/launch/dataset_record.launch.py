"""
dataset_record.launch.py
Launch dataset recording for ML training.

Usage:
  ros2 launch robosub_simulator dataset_record.launch.py
  ros2 launch robosub_simulator dataset_record.launch.py \
      output_dir:=/mnt/data/robosub_dataset rate:=10 randomize:=true
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    args = [
        DeclareLaunchArgument('namespace',   default_value='bluerov2'),
        DeclareLaunchArgument('output_dir',  default_value='/tmp/robosub_dataset'),
        DeclareLaunchArgument('rate',        default_value='10.0',
            description='Maximum recording frame rate (Hz)'),
        DeclareLaunchArgument('randomize',   default_value='false'),
        DeclareLaunchArgument('randomize_interval', default_value='0.0',
            description='Auto-randomize every N seconds (0=manual only)'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
    ]

    recorder_node = Node(
        package='robosub_dataset_tools',
        executable='dataset_recorder',
        name='dataset_recorder',
        output='screen',
        parameters=[{
            'namespace':        LaunchConfiguration('namespace'),
            'output_dir':       LaunchConfiguration('output_dir'),
            'max_frame_rate_hz': LaunchConfiguration('rate'),
            'record_front_cam': True,
            'record_down_cam':  True,
            'record_on_start':  True,
            'use_sim_time':     LaunchConfiguration('use_sim_time'),
        }],
    )

    randomizer_node = Node(
        package='robosub_dataset_tools',
        executable='domain_randomizer',
        name='domain_randomizer',
        output='screen',
        parameters=[{
            'auto_randomize_sec':  LaunchConfiguration('randomize_interval'),
            'randomize_on_start':  LaunchConfiguration('randomize'),
            'use_sim_time':        LaunchConfiguration('use_sim_time'),
        }],
    )

    return LaunchDescription(args + [recorder_node, randomizer_node])
