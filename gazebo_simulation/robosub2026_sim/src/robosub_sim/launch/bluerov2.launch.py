"""
bluerov2.launch.py — Spawn BlueROV2 into a running Gazebo instance
===================================================================
Assumes Gazebo is already running (e.g. started by pool.launch.py).
Spawns the BlueROV2 model and starts the supporting ROS 2 nodes:
  - Robot State Publisher (publishes /tf from URDF)
  - ros_gz_bridge (bridges Gazebo sensors → ROS 2 topics)
  - MAVROS (MAVLink ↔ ROS 2 bridge)

Launch arguments
----------------
  vehicle    : Which vehicle to spawn         [default: bluerov2]
  namespace  : ROS 2 namespace override       [default: auv]
  x,y,z      : Spawn position overrides       [default: from vehicle_config]
  yaw        : Heading override (radians)     [default: from vehicle_config]
  sitl_host  : ArduSub SITL hostname          [default: ardupilot_sitl]
  sitl_port  : ArduSub SITL TCP port          [default: 5760]
  log_level  : ROS 2 logger level             [default: info]
"""

from __future__ import annotations

import os
from pathlib import Path
from typing import Any

import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    LogInfo,
    OpaqueFunction,
    TimerAction,
)
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _load_vehicle_config(pkg_share: str) -> dict[str, Any]:
    """Load vehicle_config.yaml."""
    config_path = Path(pkg_share) / "config" / "vehicle_config.yaml"
    with open(config_path, "r") as fh:
        return yaml.safe_load(fh)


def _launch_setup(context, *args, **kwargs) -> list:  # noqa: ANN001
    """Resolve substitutions and build actions."""

    pkg_share   = get_package_share_directory("robosub_sim")
    vehicle_arg = LaunchConfiguration("vehicle").perform(context)
    ns_arg      = LaunchConfiguration("namespace").perform(context)
    x_arg       = LaunchConfiguration("x").perform(context)
    y_arg       = LaunchConfiguration("y").perform(context)
    z_arg       = LaunchConfiguration("z").perform(context)
    yaw_arg     = LaunchConfiguration("yaw").perform(context)
    sitl_host   = LaunchConfiguration("sitl_host").perform(context)
    sitl_port   = LaunchConfiguration("sitl_port").perform(context)
    log_level   = LaunchConfiguration("log_level").perform(context)

    cfg         = _load_vehicle_config(pkg_share)
    active_veh  = vehicle_arg if vehicle_arg != "auto" else cfg["active_vehicle"]
    veh_cfg     = cfg["vehicles"][active_veh]

    vehicle_ns  = ns_arg if ns_arg != "auto" else veh_cfg["ros_namespace"]
    model_name  = veh_cfg["model_name"]
    urdf_rel    = veh_cfg["urdf"]
    pose        = veh_cfg["spawn_pose"]
    urdf_path   = str(Path(pkg_share) / urdf_rel)

    # Override pose from arguments (keep config defaults if arg is "auto")
    spawn_x   = x_arg   if x_arg   != "auto" else str(pose["x"])
    spawn_y   = y_arg   if y_arg   != "auto" else str(pose["y"])
    spawn_z   = z_arg   if z_arg   != "auto" else str(pose["z"])
    spawn_yaw = yaw_arg if yaw_arg != "auto" else str(pose["yaw"])

    # ── Robot State Publisher ──────────────────────────────────────────────
    robot_state_pub = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        namespace=vehicle_ns,
        output="screen",
        parameters=[{
            "use_sim_time": True,
            "robot_description":
                f"$(xacro {urdf_path} namespace:={vehicle_ns})",
        }],
        arguments=["--ros-args", "--log-level", log_level],
    )

    # ── Spawn vehicle into running Gazebo ──────────────────────────────────
    spawn_vehicle = Node(
        package="robosub_sim",
        executable="spawn_vehicle.py",
        name="spawn_vehicle",
        output="screen",
        arguments=[
            "--ros-args",
            "-p", f"active_vehicle:={active_veh}",
            "-p", f"namespace:={vehicle_ns}",
            "-p", f"model_name:={model_name}",
            "-p", f"urdf_path:={urdf_path}",
            "-p", f"spawn_x:={spawn_x}",
            "-p", f"spawn_y:={spawn_y}",
            "-p", f"spawn_z:={spawn_z}",
            "-p", f"spawn_yaw:={spawn_yaw}",
            "--log-level", log_level,
        ],
    )

    # ── ros_gz_bridge ─────────────────────────────────────────────────────
    gz_bridge = TimerAction(
        period=2.0,
        actions=[
            Node(
                package="ros_gz_bridge",
                executable="parameter_bridge",
                name="gz_bridge",
                output="screen",
                parameters=[{"use_sim_time": True}],
                arguments=[
                    # Clock
                    "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
                    # IMU
                    f"/model/{vehicle_ns}/sensor/imu_sensor/imu"
                    f"@sensor_msgs/msg/Imu[gz.msgs.IMU",
                    # Odometry
                    f"/model/{vehicle_ns}/odometry"
                    f"@nav_msgs/msg/Odometry[gz.msgs.Odometry",
                    # TF
                    f"/model/{vehicle_ns}/pose"
                    f"@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V",
                    "--ros-args", "--log-level", log_level,
                ],
            )
        ],
    )

    # ── MAVROS ────────────────────────────────────────────────────────────
    mavros = TimerAction(
        period=3.0,
        actions=[
            Node(
                package="mavros",
                executable="mavros_node",
                name="mavros",
                namespace=vehicle_ns,
                output="screen",
                parameters=[{
                    "use_sim_time": True,
                    "fcu_url": f"tcp://{sitl_host}:{sitl_port}",
                    "gcs_url": "udp://@localhost:14550",
                    "target_system_id": 1,
                    "target_component_id": 1,
                }],
                arguments=["--ros-args", "--log-level", log_level],
            )
        ],
    )

    info = LogInfo(msg=[
        f"\n  Spawning     : {active_veh}\n",
        f"  Namespace    : /{vehicle_ns}\n",
        f"  Pose         : x={spawn_x} y={spawn_y} z={spawn_z} yaw={spawn_yaw}\n",
        f"  SITL         : tcp://{sitl_host}:{sitl_port}\n",
    ])

    return [info, robot_state_pub, spawn_vehicle, gz_bridge, mavros]


def generate_launch_description() -> LaunchDescription:
    """Launch description for spawning BlueROV2 into existing Gazebo."""

    return LaunchDescription([
        DeclareLaunchArgument("vehicle",   default_value="auto"),
        DeclareLaunchArgument("namespace", default_value="auto"),
        DeclareLaunchArgument("x",         default_value="auto"),
        DeclareLaunchArgument("y",         default_value="auto"),
        DeclareLaunchArgument("z",         default_value="auto"),
        DeclareLaunchArgument("yaw",       default_value="auto"),
        DeclareLaunchArgument(
            "sitl_host", default_value="ardupilot_sitl",
            description="Hostname of the ArduSub SITL container/process.",
        ),
        DeclareLaunchArgument(
            "sitl_port", default_value="5760",
            description="TCP port of the ArduSub SITL.",
        ),
        DeclareLaunchArgument("log_level", default_value="info"),
        OpaqueFunction(function=_launch_setup),
    ])
