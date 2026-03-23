"""
pool.launch.py — Gazebo + Competition Pool World (no vehicle)
=============================================================
Starts only Gazebo Garden with the competition pool world loaded.
Useful for:
  - Inspecting the world geometry before spawning a vehicle
  - Running task development without an AUV

Launch arguments
----------------
  world      : World SDF file name        [default: robosub_pool.world]
  gz_headless: Run Gazebo without GUI     [default: false]
  log_level  : ROS 2 logger level         [default: info]
"""

from __future__ import annotations

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    LogInfo,
    OpaqueFunction,
    SetEnvironmentVariable,
)
from launch.substitutions import LaunchConfiguration


def _launch_setup(context, *args, **kwargs) -> list:  # noqa: ANN001
    """Resolve substitutions and return launch actions."""

    pkg_share   = get_package_share_directory("robosub_sim")
    gz_headless = LaunchConfiguration("gz_headless").perform(context)
    world_file  = LaunchConfiguration("world").perform(context)
    world_path  = str(Path(pkg_share) / "worlds" / world_file)

    env_resource = SetEnvironmentVariable(
        "GZ_SIM_RESOURCE_PATH",
        f"{pkg_share}/models:/opt/ardupilot_gazebo/models",
    )
    env_plugin = SetEnvironmentVariable(
        "GZ_SIM_SYSTEM_PLUGIN_PATH",
        "/usr/lib/x86_64-linux-gnu/gz-sim-8/plugins:/opt/ardupilot_gazebo/build",
    )

    gz_cmd = ["gz", "sim", "-r", world_path]
    if gz_headless == "true":
        gz_cmd = ["gz", "sim", "-s", "-r", world_path]

    gazebo = ExecuteProcess(
        cmd=gz_cmd,
        output="screen",
        additional_env={
            "GZ_SIM_RESOURCE_PATH":
                f"{pkg_share}/models:/opt/ardupilot_gazebo/models",
        },
    )

    info = LogInfo(msg=[
        f"\n  Pool world    : {world_file}\n",
        f"  Full path     : {world_path}\n",
        "  No vehicle spawned.  Use sim.launch.py to spawn an AUV.\n",
    ])

    return [env_resource, env_plugin, info, gazebo]


def generate_launch_description() -> LaunchDescription:
    """Launch description for pool-only world."""

    return LaunchDescription([
        DeclareLaunchArgument(
            "world",
            default_value="robosub_pool.world",
            description="World SDF file (relative to worlds/).",
        ),
        DeclareLaunchArgument(
            "gz_headless",
            default_value="false",
            description="Start Gazebo in headless/server-only mode.",
        ),
        DeclareLaunchArgument(
            "log_level",
            default_value="info",
            description="ROS 2 logger level.",
        ),
        OpaqueFunction(function=_launch_setup),
    ])
