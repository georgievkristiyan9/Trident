"""
control.launch.py
Launch the complete AUV control stack.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node, PushRosNamespace
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('namespace',     default_value='bluerov2'),
        DeclareLaunchArgument('use_sim_time',  default_value='true'),
        DeclareLaunchArgument('vehicle',       default_value='bluerov2'),

        GroupAction(actions=[
            PushRosNamespace(LaunchConfiguration('namespace')),

            # Stabilization controller
            Node(
                package='robosub_control',
                executable='depth_heading_controller',
                name='depth_heading_controller',
                output='screen',
                parameters=[
                    PathJoinSubstitution([
                        FindPackageShare('robosub_control'),
                        'config', 'control_params.yaml'
                    ]),
                    {'use_sim_time': LaunchConfiguration('use_sim_time')},
                ],
            ),

            # Thruster manager
            Node(
                package='robosub_control',
                executable='thruster_manager',
                name='thruster_manager',
                output='screen',
                parameters=[
                    PathJoinSubstitution([
                        FindPackageShare('robosub_control'),
                        'config', 'control_params.yaml'
                    ]),
                    {
                        'use_sim_time':      LaunchConfiguration('use_sim_time'),
                        'vehicle_namespace': LaunchConfiguration('vehicle'),
                    },
                ],
            ),
        ]),
    ])
