#!/bin/bash
# =============================================================================
# RoboSub 2026 Simulation — Container Entrypoint
# =============================================================================
# This script runs every time the container starts.  It:
#   1. Sources all ROS 2 / Gazebo / workspace overlays in the correct order
#   2. Sets GPU and display environment variables
#   3. Optionally starts the SITL MAVLink bridge if ARDUSUB_SITL_HOST is set
#   4. Executes whatever CMD was passed (default: bash)
# =============================================================================

set -e

# ── 1. Source ROS 2 and workspace overlays ───────────────────────────────────
source /opt/ros/humble/setup.bash

# dave not built — buoyancy handled by Gazebo Harmonic built-in plugin

# Rebuild robosub_sim to pick up any new/changed files from mounted src/
echo "[entrypoint] Rebuilding robosub_sim (symlink-install) ..."
cd /workspace && colcon build --symlink-install --packages-select robosub_sim 2>&1 | tail -1
cd /workspace

# Source the user workspace if built
if [ -f "/workspace/install/setup.bash" ]; then
    source "/workspace/install/setup.bash"
else
    echo "[entrypoint] WARNING: /workspace/install/setup.bash not found." \
         "Run colcon build first." >&2
fi

# ── 2. GPU & display environment ─────────────────────────────────────────────
# DISPLAY is passed in from the host via -e DISPLAY in run.sh.
# If not set, attempt WSLg socket path.
if [ -z "${DISPLAY}" ]; then
    if [ -S /tmp/.X11-unix/X0 ]; then
        export DISPLAY=:0
        echo "[entrypoint] DISPLAY not set — defaulting to :0 (WSLg)"
    else
        echo "[entrypoint] WARNING: DISPLAY is not set. Gazebo GUI will not open." >&2
    fi
fi

# Force direct (hardware) OpenGL rendering — do NOT use Mesa software rasterizer.
# LIBGL_ALWAYS_INDIRECT=0 is critical for NVIDIA GPU inside containers.
export LIBGL_ALWAYS_INDIRECT=0

# Expose the full NVIDIA driver capabilities inside the container
# (value 'all' enables compute, graphics, utility, video, display)
export NVIDIA_DRIVER_CAPABILITIES=${NVIDIA_DRIVER_CAPABILITIES:-all}
export NVIDIA_VISIBLE_DEVICES=${NVIDIA_VISIBLE_DEVICES:-all}

# ── 3. Gazebo resource paths ──────────────────────────────────────────────────
export GZ_SIM_RESOURCE_PATH="/workspace/src/robosub_sim/models:/opt/ardupilot_gazebo/models:${GZ_SIM_RESOURCE_PATH}"
export GZ_SIM_SYSTEM_PLUGIN_PATH="/usr/lib/x86_64-linux-gnu/gz-sim-8/plugins:/opt/ardupilot_gazebo/build:${GZ_SIM_SYSTEM_PLUGIN_PATH}"

# ── 4. ROS 2 domain isolation ────────────────────────────────────────────────
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-42}
export RMW_IMPLEMENTATION=${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}

# ── 5. Optional: wait for ArduSub SITL if running in a multi-container setup ─
# When docker-compose starts, the ardupilot_sitl container may not be ready.
# ARDUSUB_SITL_HOST is injected by docker-compose via environment.
if [ -n "${ARDUSUB_SITL_HOST}" ]; then
    echo "[entrypoint] Waiting for ArduSub SITL at ${ARDUSUB_SITL_HOST}:5760 ..."
    RETRIES=30
    until nc -z "${ARDUSUB_SITL_HOST}" 5760 2>/dev/null || [ "${RETRIES}" -eq 0 ]; do
        sleep 1
        RETRIES=$((RETRIES - 1))
    done
    if [ "${RETRIES}" -eq 0 ]; then
        echo "[entrypoint] WARNING: SITL not reachable after 30 s. Continuing anyway." >&2
    else
        echo "[entrypoint] SITL is reachable."
    fi
fi

# ── 6. Print helpful status ───────────────────────────────────────────────────
echo "============================================================"
echo "  RoboSub 2026 Simulation Container"
echo "------------------------------------------------------------"
echo "  ROS_DISTRO          : ${ROS_DISTRO}"
echo "  ROS_DOMAIN_ID       : ${ROS_DOMAIN_ID}"
echo "  DISPLAY             : ${DISPLAY}"
echo "  GZ_SIM_RESOURCE_PATH: ${GZ_SIM_RESOURCE_PATH}"
echo "------------------------------------------------------------"
echo "  Quick-start:"
echo "    ros2 launch robosub_sim sim.launch.py"
echo "    ros2 launch robosub_sim pool.launch.py   (world only)"
echo "============================================================"

# ── 7. Hand off to CMD ────────────────────────────────────────────────────────
exec "$@"
