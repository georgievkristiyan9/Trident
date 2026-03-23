#!/bin/bash
# =============================================================================
#  Docker entrypoint for RoboSub Simulator
# =============================================================================
set -e

# Source ROS2 and workspace
source /opt/ros/humble/setup.bash
source /ros_ws/install/setup.bash 2>/dev/null || true

# Set display for GUI (X11 forwarding)
export DISPLAY="${DISPLAY:-:0}"

echo "=============================================="
echo "  RoboSub Simulator Container"
echo "  ROS2 Humble + Stonefish"
echo "=============================================="
echo ""
echo "Quick Start:"
echo "  Full simulation:    ros2 launch robosub_simulator start_simulation.launch.py"
echo "  Teleoperation:      ros2 launch robosub_teleop teleop.launch.py"
echo "  Run mission:        ros2 launch robosub_simulator run_mission.launch.py"
echo "  Record dataset:     ros2 launch robosub_simulator dataset_record.launch.py"
echo ""

exec "$@"
