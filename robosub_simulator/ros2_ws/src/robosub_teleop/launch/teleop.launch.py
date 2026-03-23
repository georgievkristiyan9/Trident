"""
teleop.launch.py
Launch keyboard OR joystick teleoperation for the BlueROV2 simulator.

Usage:
  ros2 launch robosub_teleop teleop.launch.py
  ros2 launch robosub_teleop teleop.launch.py mode:=joystick
  ros2 launch robosub_teleop teleop.launch.py mode:=keyboard namespace:=my_auv
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_teleop_node(context, *args, **kwargs):
    mode      = context.launch_configurations['mode']
    namespace = context.launch_configurations['namespace']
    scale     = context.launch_configurations['speed_scale']

    if mode == 'joystick':
        # Also start joy node
        joy_node = Node(
            package='joy',
            executable='joy_node',
            name='joy_node',
            parameters=[{
                'dev': '/dev/input/js0',
                'deadzone': 0.05,
                'autorepeat_rate': 20.0,
            }],
            output='screen',
        )
        teleop_node = Node(
            package='robosub_teleop',
            executable='joystick_teleop',
            name='joystick_teleop',
            parameters=[{
                'namespace':      namespace,
                'max_speed_scale': float(scale),
            }],
            output='screen',
        )
        return [joy_node, teleop_node]
    else:
        teleop_node = Node(
            package='robosub_teleop',
            executable='keyboard_teleop',
            name='keyboard_teleop',
            parameters=[{
                'namespace':    namespace,
                'speed_scale':  float(scale),
            }],
            output='screen',
            prefix='xterm -e',  # Open in separate terminal for keyboard input
        )
        return [teleop_node]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mode',        default_value='keyboard',
                              description='Teleop mode: keyboard or joystick'),
        DeclareLaunchArgument('namespace',   default_value='bluerov2',
                              description='Vehicle namespace'),
        DeclareLaunchArgument('speed_scale', default_value='0.5',
                              description='Speed scaling factor (0.1 - 1.0)'),
        OpaqueFunction(function=launch_teleop_node),
    ])
