"""
start_simulation.launch.py
Top-level launcher that brings up the complete RoboSub simulation:
  1. Stonefish simulator (via stonefish_ros2)
  2. Robot State Publisher
  3. Mission Manager
  4. Scoring node
  5. Control stack (thruster manager + stabilization controller)
  6. TF2 static transforms

Usage:
  ros2 launch robosub_simulator start_simulation.launch.py
  ros2 launch robosub_simulator start_simulation.launch.py vehicle:=bluerov2
  ros2 launch robosub_simulator start_simulation.launch.py \
      world:=competition_pool mission:=robosub_2026
"""

import os
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    GroupAction,
    OpaqueFunction,
    TimerAction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node, PushRosNamespace
from launch_ros.substitutions import FindPackageShare
from launch.conditions import IfCondition

# In Docker: ROBOSUB_ROOT=/ros_ws (set by docker-compose)
# Native WSL2: falls back to the Windows mount path
ROBOSUB_ROOT = os.environ.get(
    'ROBOSUB_ROOT',
    '/mnt/c/Users/georg/Documents/Ros2/robosub_simulator'
)


def generate_launch_description():
    # -----------------------------------------------------------------------
    # Arguments
    # -----------------------------------------------------------------------
    args = [
        DeclareLaunchArgument('vehicle',       default_value='bluerov2',
            description='Vehicle package name'),
        DeclareLaunchArgument('namespace',     default_value='bluerov2',
            description='ROS2 namespace for vehicle topics'),
        DeclareLaunchArgument('world',         default_value='competition_pool',
            description='Stonefish world name (without .scn)'),
        DeclareLaunchArgument('mission',       default_value='robosub_2026',
            description='Mission config name (without .yaml)'),
        DeclareLaunchArgument('use_sim_time',  default_value='false'),
        DeclareLaunchArgument('enable_dvl',    default_value='false'),
        DeclareLaunchArgument('enable_sonar',  default_value='false'),
        DeclareLaunchArgument('auto_start_mission', default_value='false',
            description='Automatically start mission on launch'),
        DeclareLaunchArgument('rviz',          default_value='true',
            description='Launch RViz2 visualizer'),
    ]

    # -----------------------------------------------------------------------
    # Stonefish Simulator
    # -----------------------------------------------------------------------
    # Use nogpu executable in Docker (no display); graphical outside Docker
    _in_docker = os.path.exists('/.dockerenv')
    stonefish_node = Node(
        package='stonefish_ros2',
        executable='stonefish_simulator_nogpu' if _in_docker else 'stonefish_simulator',
        name='stonefish_simulator',
        output='screen',
        arguments=(
            [
                '/usr/local/share/Stonefish',
                PathJoinSubstitution([
                    ROBOSUB_ROOT, 'stonefish_worlds',
                    [LaunchConfiguration('world'), '.scn']
                ]),
                '300.0',
            ] if _in_docker else [
                '/usr/local/share/Stonefish',
                PathJoinSubstitution([
                    ROBOSUB_ROOT, 'stonefish_worlds',
                    [LaunchConfiguration('world'), '.scn']
                ]),
                '300.0',
                '1280', '720',
                'high',
            ]
        ),
    )

    # -----------------------------------------------------------------------
    # Mission Manager
    # -----------------------------------------------------------------------
    mission_manager_node = Node(
        package='robosub_simulation',
        executable='mission_manager',
        name='mission_manager',
        output='screen',
        parameters=[{
            'use_sim_time':   LaunchConfiguration('use_sim_time'),
            'auto_start_mission': LaunchConfiguration('auto_start_mission'),
            'default_mission_config': PathJoinSubstitution([
                ROBOSUB_ROOT, 'mission_configs',
                [LaunchConfiguration('mission'), '.yaml']
            ]),
        }],
    )

    # -----------------------------------------------------------------------
    # Control Stack (under vehicle namespace)
    # -----------------------------------------------------------------------
    control_nodes = GroupAction(actions=[
        PushRosNamespace(LaunchConfiguration('namespace')),

        # Depth + Heading stabilization controller
        Node(
            package='robosub_control',
            executable='depth_heading_controller',
            name='depth_heading_controller',
            output='screen',
            parameters=[
                PathJoinSubstitution([
                    FindPackageShare('robosub_control'), 'config', 'control_params.yaml'
                ]),
                {'use_sim_time': LaunchConfiguration('use_sim_time')},
            ],
        ),

        # Thruster allocation
        Node(
            package='robosub_control',
            executable='thruster_manager',
            name='thruster_manager',
            output='screen',
            parameters=[
                PathJoinSubstitution([
                    FindPackageShare('robosub_control'), 'config', 'control_params.yaml'
                ]),
                {
                    'use_sim_time':       LaunchConfiguration('use_sim_time'),
                    'vehicle_namespace':  LaunchConfiguration('namespace'),
                },
            ],
        ),
    ])

    # -----------------------------------------------------------------------
    # RViz2
    # -----------------------------------------------------------------------
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        condition=IfCondition(LaunchConfiguration('rviz')),
        arguments=['-d', PathJoinSubstitution([
            ROBOSUB_ROOT, 'docs', 'rviz', 'robosub.rviz'
        ])],
    )

    # -----------------------------------------------------------------------
    # Static TF: world -> odom (flat pool, no drift)
    # -----------------------------------------------------------------------
    world_odom_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='world_odom_tf',
        arguments=['0', '0', '0', '0', '0', '0', 'world', 'odom'],
        parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time')}],
    )

    # -----------------------------------------------------------------------
    # Static TF: world -> world_ned (Stonefish publishes poses in world_ned)
    # -----------------------------------------------------------------------
    world_ned_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='world_ned_tf',
        arguments=['0', '0', '0', '0', '0', '0', 'world', 'world_ned'],
        parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time')}],
    )


    # -----------------------------------------------------------------------
    # Robot State Publisher (publishes URDF + joint TFs for RViz)
    # -----------------------------------------------------------------------
    import xacro
    from ament_index_python.packages import get_package_share_directory
    xacro_file = os.path.join(get_package_share_directory('bluerov2'), 'urdf', 'bluerov2.urdf.xacro')
    robot_description = xacro.process_file(xacro_file).toxml()

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        namespace='bluerov2',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'frame_prefix': 'bluerov2/',
        }],
    )

    return LaunchDescription(
        args + [
            stonefish_node,
            world_odom_tf,
            world_ned_tf,
            robot_state_publisher,
            # Delay control stack by 3s to let simulator initialise
            TimerAction(period=3.0, actions=[control_nodes]),
            # Delay mission manager by 5s
            TimerAction(period=5.0, actions=[mission_manager_node]),
            rviz_node,
        ]
    )
