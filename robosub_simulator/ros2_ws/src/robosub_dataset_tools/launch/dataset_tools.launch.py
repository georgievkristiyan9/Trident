"""
dataset_tools.launch.py
Launch dataset recorder and domain randomizer together.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('namespace',         default_value='bluerov2'),
        DeclareLaunchArgument('output_dir',        default_value='/tmp/robosub_dataset'),
        DeclareLaunchArgument('max_frame_rate_hz', default_value='10.0'),
        DeclareLaunchArgument('randomize',         default_value='false'),
        DeclareLaunchArgument('use_sim_time',      default_value='true'),

        Node(
            package='robosub_dataset_tools',
            executable='dataset_recorder',
            name='dataset_recorder',
            output='screen',
            parameters=[{
                'namespace':         LaunchConfiguration('namespace'),
                'output_dir':        LaunchConfiguration('output_dir'),
                'max_frame_rate_hz': LaunchConfiguration('max_frame_rate_hz'),
                'record_on_start':   True,
                'use_sim_time':      LaunchConfiguration('use_sim_time'),
            }],
        ),

        Node(
            package='robosub_dataset_tools',
            executable='domain_randomizer',
            name='domain_randomizer',
            output='screen',
            parameters=[{
                'randomize_on_start': LaunchConfiguration('randomize'),
                'use_sim_time':       LaunchConfiguration('use_sim_time'),
            }],
        ),
    ])
