"""
sim.launch.py — Master RoboSub 2026 Simulation Launch File
===========================================================
Starts the full simulation stack:
  1. Gazebo Garden with the competition pool world
  2. AUV model spawner (reads vehicle_config.yaml → active_vehicle)
  3. Robot State Publisher (URDF → /tf)
  4. MAVROS (ROS 2 ↔ MAVLink ↔ ArduSub SITL)
  5. ros_gz_bridge  (Gazebo topics → ROS 2 topics)

Launch arguments
----------------
  task       : Task to include in the world  [default: none]
               Possible values: none, gate, slalom, bin, torpedoes, octagon, all
  vehicle    : Override active vehicle       [default: from vehicle_config.yaml]
               Possible values: bluerov2, custom_auv
  world      : World SDF file name           [default: robosub_pool.world]
  gz_headless: Run Gazebo without GUI        [default: false]
  rviz       : Launch RViz2 alongside        [default: false]
  log_level  : ROS 2 logger level            [default: info]
"""

from __future__ import annotations

import os
import subprocess
from pathlib import Path
from typing import Any

import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    GroupAction,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    SetEnvironmentVariable,
    TimerAction,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    EnvironmentVariable,
    LaunchConfiguration,
    PathJoinSubstitution,
    PythonExpression,
)
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


# ---------------------------------------------------------------------------
# Helpers
# ---------------------------------------------------------------------------

def _load_vehicle_config(pkg_share: str) -> dict[str, Any]:
    """Load and return the vehicle_config.yaml as a dictionary."""
    config_path = Path(pkg_share) / "config" / "vehicle_config.yaml"
    with open(config_path, "r") as fh:
        return yaml.safe_load(fh)


def _build_bridge_config(vehicle_ns: str, model_name: str = "") -> list[dict[str, str]]:
    """Return the list of Gazebo ↔ ROS 2 topic bridge mappings."""
    return [
        # IMU
        {
            "gz_topic_name": f"/model/{vehicle_ns}/sensor/imu_sensor/imu",
            "ros_topic_name": f"/{vehicle_ns}/imu",
            "ros_type_name": "sensor_msgs/msg/Imu",
            "gz_type_name": "gz.msgs.IMU",
            "direction": "GZ_TO_ROS",
        },
        # Front camera image
        {
            "gz_topic_name": f"/model/{vehicle_ns}/link/camera_front_link/sensor/camera_front/image",
            "ros_topic_name": f"/{vehicle_ns}/camera/front/image_raw",
            "ros_type_name": "sensor_msgs/msg/Image",
            "gz_type_name": "gz.msgs.Image",
            "direction": "GZ_TO_ROS",
        },
        # Front camera info
        {
            "gz_topic_name": f"/model/{vehicle_ns}/link/camera_front_link/sensor/camera_front/camera_info",
            "ros_topic_name": f"/{vehicle_ns}/camera/front/camera_info",
            "ros_type_name": "sensor_msgs/msg/CameraInfo",
            "gz_type_name": "gz.msgs.CameraInfo",
            "direction": "GZ_TO_ROS",
        },
        # Downward camera
        {
            "gz_topic_name": f"/model/{vehicle_ns}/link/camera_down_link/sensor/camera_down/image",
            "ros_topic_name": f"/{vehicle_ns}/camera/down/image_raw",
            "ros_type_name": "sensor_msgs/msg/Image",
            "gz_type_name": "gz.msgs.Image",
            "direction": "GZ_TO_ROS",
        },
        # Sonar range
        {
            "gz_topic_name": f"/model/{vehicle_ns}/link/sonar_link/sensor/sonar_sensor/scan",
            "ros_topic_name": f"/{vehicle_ns}/sonar/range",
            "ros_type_name": "sensor_msgs/msg/Range",
            "gz_type_name": "gz.msgs.LaserScan",
            "direction": "GZ_TO_ROS",
        },
        # Odometry
        {
            "gz_topic_name": f"/model/{vehicle_ns}/odometry",
            "ros_topic_name": f"/{vehicle_ns}/odom",
            "ros_type_name": "nav_msgs/msg/Odometry",
            "gz_type_name": "gz.msgs.Odometry",
            "direction": "GZ_TO_ROS",
        },
        # TF (Gazebo pose → ROS TF)
        {
            "gz_topic_name": f"/model/{vehicle_ns}/pose",
            "ros_topic_name": "/tf",
            "ros_type_name": "tf2_msgs/msg/TFMessage",
            "gz_type_name": "gz.msgs.Pose_V",
            "direction": "GZ_TO_ROS",
        },
        # Clock
        {
            "gz_topic_name": "/clock",
            "ros_topic_name": "/clock",
            "ros_type_name": "rosgraph_msgs/msg/Clock",
            "gz_type_name": "gz.msgs.Clock",
            "direction": "GZ_TO_ROS",
        },
        # ── Thruster commands (ROS 2 → Gazebo) ──────────────────────────
        *[
            {
                "gz_topic_name": f"/model/{model_name or vehicle_ns}/joint/thruster{i}_joint/cmd_thrust",
                "ros_topic_name": f"/{model_name or vehicle_ns}/thruster{i}/cmd_thrust",
                "ros_type_name": "std_msgs/msg/Float64",
                "gz_type_name": "gz.msgs.Double",
                "direction": "ROS_TO_GZ",
            }
            for i in range(1, 7)
        ],
    ]


# ---------------------------------------------------------------------------
# OpaqueFunction — resolves config at launch time when substitutions are ready
# ---------------------------------------------------------------------------

def _launch_setup(context, *args, **kwargs) -> list:  # noqa: ANN001
    """Resolve substitutions and build the full list of launch actions."""

    pkg_share = get_package_share_directory("robosub_sim")

    # ── Resolve launch arguments ───────────────────────────────────────────
    gz_headless = LaunchConfiguration("gz_headless").perform(context)
    show_rviz   = LaunchConfiguration("rviz").perform(context)
    world_file  = LaunchConfiguration("world").perform(context)
    vehicle_arg = LaunchConfiguration("vehicle").perform(context)
    task_arg    = LaunchConfiguration("task").perform(context)
    log_level   = LaunchConfiguration("log_level").perform(context)

    # ── Load vehicle config ────────────────────────────────────────────────
    cfg         = _load_vehicle_config(pkg_share)
    active_veh  = vehicle_arg if vehicle_arg != "auto" else cfg["active_vehicle"]
    veh_cfg     = cfg["vehicles"][active_veh]

    vehicle_ns  = veh_cfg["ros_namespace"]          # e.g. "auv"
    model_name  = veh_cfg["model_name"]             # e.g. "bluerov2"
    urdf_rel    = veh_cfg["urdf"]                   # relative to pkg share
    spawn_pose  = veh_cfg["spawn_pose"]
    fcu_port    = veh_cfg.get("mavlink_port", 5760)
    urdf_path   = str(Path(pkg_share) / urdf_rel)
    # Prefer world file from mounted src/ (always up-to-date), fall back to install/
    src_world = Path("/workspace/src/robosub_sim/worlds") / world_file
    install_world = Path(pkg_share) / "worlds" / world_file
    world_path = str(src_world if src_world.exists() else install_world)

    # ── Environment variables ──────────────────────────────────────────────
    # bluerov2_gz MUST come first so model://bluerov2 resolves to the proper
    # model with model.config, not our placeholder directory in robosub_sim/models/
    bluerov2_gz_models = "/workspace/install/bluerov2_gz/share/bluerov2_gz/models"
    src_models = "/workspace/src/robosub_sim/models"
    env_actions = [
        SetEnvironmentVariable("GZ_SIM_RESOURCE_PATH",
            f"{bluerov2_gz_models}:{src_models}:{pkg_share}/models:/opt/ardupilot_gazebo/models"),
        SetEnvironmentVariable("GZ_SIM_SYSTEM_PLUGIN_PATH",
            "/usr/lib/x86_64-linux-gnu/gz-sim-8/plugins:/opt/ardupilot_gazebo/build"),
        SetEnvironmentVariable("ROS_DOMAIN_ID", "42"),
    ]

    # ── Gazebo Harmonic ────────────────────────────────────────────────────
    gz_cmd = ["gz", "sim", "-r", world_path]
    if gz_headless == "true":
        gz_cmd = ["gz", "sim", "-s", "-r", world_path]  # -s = server only (no GUI)

    gazebo = ExecuteProcess(
        cmd=gz_cmd,
        output="screen",
        additional_env={
            "GZ_SIM_RESOURCE_PATH": f"{bluerov2_gz_models}:{src_models}:{pkg_share}/models:/opt/ardupilot_gazebo/models",
        },
    )

    # ── Robot State Publisher (URDF → TF) ──────────────────────────────────
    # SDF models: RSP is skipped — TF comes from gz_bridge pose topic instead.
    # URDF/xacro models: run xacro and start RSP as normal.
    is_sdf = urdf_path.endswith(".sdf")
    robot_state_pub_actions: list = []

    if not is_sdf:
        if urdf_path.endswith(".urdf"):
            robot_description_xml = Path(urdf_path).read_text()
        else:
            xacro_result = subprocess.run(
                ["xacro", urdf_path,
                 f"namespace:={vehicle_ns}",
                 f"mavlink_tcp_port:={fcu_port}"],
                capture_output=True,
                text=True,
                check=True,
            )
            robot_description_xml = xacro_result.stdout

        robot_state_pub_actions = [Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            name="robot_state_publisher",
            namespace=vehicle_ns,
            output="screen",
            parameters=[{
                "use_sim_time": True,
                "robot_description": robot_description_xml,
            }],
            arguments=["--ros-args", "--log-level", log_level],
        )]

    # ── Vehicle spawner ────────────────────────────────────────────────────
    spawn_args = [
        "--ros-args",
        "-p", f"vehicle_config:={pkg_share}/config/vehicle_config.yaml",
        "-p", f"active_vehicle:={active_veh}",
        "-p", f"namespace:={vehicle_ns}",
        "-p", f"model_name:={model_name}",
        "-p", f"urdf_path:={urdf_path}",
        "-p", f"spawn_x:={spawn_pose['x']}",
        "-p", f"spawn_y:={spawn_pose['y']}",
        "-p", f"spawn_z:={spawn_pose['z']}",
        "-p", f"spawn_roll:={spawn_pose['roll']}",
        "-p", f"spawn_pitch:={spawn_pose['pitch']}",
        "-p", f"spawn_yaw:={spawn_pose['yaw']}",
        "--log-level", log_level,
    ]

    # Vehicle is included directly in the world SDF — no dynamic spawning needed.
    spawn_vehicle = TimerAction(
        period=6.0,   # kept for future dynamic-spawn use; currently no-op
        actions=[
            Node(
                package="robosub_sim",
                executable="spawn_vehicle.py",
                name="spawn_vehicle",
                output="screen",
                arguments=spawn_args,
            )
        ],
    )

    # ── MAVROS (only when SITL host is explicitly configured) ────────────
    ardusub_sitl_host = os.environ.get("ARDUSUB_SITL_HOST", "")
    ardusub_sitl_port = os.environ.get("ARDUSUB_SITL_PORT", str(fcu_port))
    sitl_enabled = bool(ardusub_sitl_host)

    mavros_actions: list = []
    if sitl_enabled:
        mavros_actions = [
            TimerAction(
                period=5.0,
                actions=[
                    Node(
                        package="mavros",
                        executable="mavros_node",
                        name="mavros",
                        namespace=vehicle_ns,
                        output="screen",
                        parameters=[{
                            "use_sim_time": True,
                            "fcu_url": f"tcp://{ardusub_sitl_host}:{ardusub_sitl_port}",
                            "gcs_url": "udp://@localhost:14550",
                            "target_system_id": 1,
                            "target_component_id": 1,
                            "fcu_protocol": "v2.0",
                        }],
                        arguments=["--ros-args", "--log-level", log_level],
                    )
                ],
            )
        ]

    # ── ros_gz_bridge ────────────────────────────────────────────────────
    bridge_mappings = _build_bridge_config(vehicle_ns, model_name)
    bridge_args = []
    for m in bridge_mappings:
        bridge_args.append(
            f"{m['gz_topic_name']}@{m['ros_type_name']}[{m['gz_type_name']}"
            if m["direction"] == "GZ_TO_ROS"
            else f"{m['gz_topic_name']}@{m['ros_type_name']}]{m['gz_type_name']}"
        )

    gz_bridge = TimerAction(
        period=4.0,
        actions=[
            Node(
                package="ros_gz_bridge",
                executable="parameter_bridge",
                name="gz_bridge",
                output="screen",
                arguments=bridge_args + ["--ros-args", "--log-level", log_level],
                parameters=[{"use_sim_time": True}],
            )
        ],
    )

    # ── Optional RViz2 ────────────────────────────────────────────────────
    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        condition=IfCondition(show_rviz),
        arguments=["--ros-args", "--log-level", log_level],
    )

    # ── Status messages ────────────────────────────────────────────────────
    sitl_status = f"tcp://{ardusub_sitl_host}:{ardusub_sitl_port}" if sitl_enabled else "disabled (no ARDUSUB_SITL_HOST)"
    status_msg = LogInfo(msg=[
        "\n",
        "=" * 60, "\n",
        "  RoboSub 2026 Simulation Starting\n",
        f"  Vehicle   : {active_veh}  (namespace: /{vehicle_ns})\n",
        f"  World     : {world_file}\n",
        f"  Task      : {task_arg}\n",
        f"  SITL      : {sitl_status}\n",
        "=" * 60, "\n",
    ])

    return [
        *env_actions,
        status_msg,
        gazebo,
        *robot_state_pub_actions,
        gz_bridge,
        *mavros_actions,
        rviz_node,
    ]


# ---------------------------------------------------------------------------
# Launch description entry point
# ---------------------------------------------------------------------------

def generate_launch_description() -> LaunchDescription:
    """Build and return the LaunchDescription for the full simulation."""

    return LaunchDescription([
        # ── Declare launch arguments ───────────────────────────────────
        DeclareLaunchArgument(
            "task",
            default_value="none",
            description=(
                "Competition task to add to the world. "
                "Options: none | gate | slalom | bin | torpedoes | octagon | all"
            ),
        ),
        DeclareLaunchArgument(
            "vehicle",
            default_value="auto",
            description=(
                "AUV model to spawn.  'auto' reads active_vehicle from "
                "vehicle_config.yaml.  Options: auto | bluerov2 | custom_auv"
            ),
        ),
        DeclareLaunchArgument(
            "world",
            default_value="robosub_pool.world",
            description="World SDF file name (must be in the worlds/ directory).",
        ),
        DeclareLaunchArgument(
            "gz_headless",
            default_value="false",
            description="Run Gazebo in headless (server-only) mode — no GUI.",
        ),
        DeclareLaunchArgument(
            "rviz",
            default_value="false",
            description="Launch RViz2 alongside the simulation.",
        ),
        DeclareLaunchArgument(
            "log_level",
            default_value="info",
            description="ROS 2 logger verbosity: debug | info | warn | error | fatal",
        ),

        # ── Deferred resolution via OpaqueFunction ────────────────────
        OpaqueFunction(function=_launch_setup),
    ])
