"""
spawn_bluerov2.launch.py
Spawns the BlueROV2 in the active simulation and starts robot_state_publisher.
"""

import os
from ament_python import Parameter
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
import xacro


def generate_urdf(context, *args, **kwargs):
    pkg_share = FindPackageShare("bluerov2").find("bluerov2")
    xacro_file = os.path.join(pkg_share, "urdf", "bluerov2.urdf.xacro")

    namespace = context.launch_configurations["namespace"]
    enable_dvl = context.launch_configurations["enable_dvl"]
    enable_sonar = context.launch_configurations["enable_sonar"]

    doc = xacro.process_file(
        xacro_file,
        mappings={
            "robot_namespace": namespace,
            "enable_dvl": enable_dvl,
            "enable_sonar": enable_sonar,
        },
    )
    robot_desc = doc.toxml()

    rsp_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        namespace=namespace,
        name="robot_state_publisher",
        output="screen",
        parameters=[{"robot_description": robot_desc, "use_sim_time": True}],
    )
    return [rsp_node]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("namespace",    default_value="bluerov2"),
            DeclareLaunchArgument("enable_dvl",   default_value="false"),
            DeclareLaunchArgument("enable_sonar", default_value="false"),
            DeclareLaunchArgument("spawn_x",      default_value="0.0"),
            DeclareLaunchArgument("spawn_y",      default_value="0.0"),
            DeclareLaunchArgument("spawn_z",      default_value="-1.0"),
            DeclareLaunchArgument("spawn_yaw",    default_value="0.0"),
            OpaqueFunction(function=generate_urdf),
        ]
    )
