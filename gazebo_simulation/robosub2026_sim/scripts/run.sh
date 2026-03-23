#!/usr/bin/env bash
# =============================================================================
# run.sh — Single command to launch RoboSub 2026 Simulation on WSL2 + NVIDIA
# =============================================================================
# This script:
#   1. Auto-detects WSLg vs VcXsrv for display forwarding
#   2. Sets all NVIDIA GPU passthrough environment variables
#   3. Starts docker-compose with the correct GPU and display flags
#
# Usage:
#   ./scripts/run.sh                   # launch full simulation
#   ./scripts/run.sh --headless        # no Gazebo GUI (server-only)
#   ./scripts/run.sh --prequal         # pre-qualification course only
#   ./scripts/run.sh --pool-only       # just the pool world, no vehicle
#   ./scripts/run.sh --shell           # open an interactive shell only
#   ./scripts/run.sh --stop            # stop and remove containers
#   ./scripts/run.sh --logs            # tail container logs
#
# Prerequisites:
#   - Docker Engine + NVIDIA Container Toolkit (see wsl2_gpu_setup.md)
#   - NVIDIA GPU visible: `nvidia-smi` must work in WSL2
#   - For Gazebo GUI: either WSLg active OR VcXsrv / X410 running on Windows
# =============================================================================

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"

# ── Parse arguments ───────────────────────────────────────────────────────────
HEADLESS=false
POOL_ONLY=false
PREQUAL=false
OPEN_SHELL=false
STOP_CMD=false
SHOW_LOGS=false
TASK="none"

while [[ $# -gt 0 ]]; do
    case "$1" in
        --headless)       HEADLESS=true;    shift ;;
        --prequal)        PREQUAL=true;     shift ;;
        --pool-only)      POOL_ONLY=true;   shift ;;
        --shell)          OPEN_SHELL=true;  shift ;;
        --stop)           STOP_CMD=true;    shift ;;
        --logs)           SHOW_LOGS=true;   shift ;;
        --task=*)         TASK="${1#--task=}"; shift ;;
        --task)           TASK="$2";        shift 2 ;;
        -h|--help)
            sed -n '2,30p' "$0"   # print header comment
            exit 0
            ;;
        *)
            echo "[run.sh] Unknown argument: $1" >&2
            exit 1
            ;;
    esac
done

# ── Helper: stop containers ───────────────────────────────────────────────────
if [[ "${STOP_CMD}" == "true" ]]; then
    echo "[run.sh] Stopping simulation containers ..."
    cd "${PROJECT_ROOT}"
    docker-compose down
    echo "[run.sh] Containers stopped."
    exit 0
fi

# ── Helper: show logs ─────────────────────────────────────────────────────────
if [[ "${SHOW_LOGS}" == "true" ]]; then
    cd "${PROJECT_ROOT}"
    docker-compose logs -f
    exit 0
fi

# ── Pre-flight: Docker ────────────────────────────────────────────────────────
if ! command -v docker &>/dev/null; then
    echo "[run.sh] ERROR: docker not found."
    echo "         See: scripts/wsl2_gpu_setup.md → Step 3"
    exit 1
fi

# ── Pre-flight: NVIDIA GPU ────────────────────────────────────────────────────
GPU_AVAILABLE=false
if command -v nvidia-smi &>/dev/null && nvidia-smi &>/dev/null; then
    GPU_AVAILABLE=true
    GPU_NAME=$(nvidia-smi --query-gpu=name --format=csv,noheader | head -1)
    echo "[run.sh] GPU detected: ${GPU_NAME}"
else
    echo "[run.sh] WARNING: nvidia-smi not found or failed."
    echo "         GPU passthrough may not work.  Gazebo will use software rendering."
    echo "         See: scripts/wsl2_gpu_setup.md → Step 2"
fi

# ── Display detection (WSLg vs external X server) ─────────────────────────────
# Priority: explicit DISPLAY → WSLg socket → VcXsrv on :0 → headless fallback

if [[ -n "${DISPLAY:-}" ]]; then
    DETECTED_DISPLAY="${DISPLAY}"
    echo "[run.sh] Using existing DISPLAY=${DETECTED_DISPLAY}"

elif [[ -d "/mnt/wslg" ]] && [[ -S "/tmp/.X11-unix/X0" ]]; then
    # WSLg is active (Windows 11 with built-in Wayland/X forwarding)
    DETECTED_DISPLAY=":0"
    echo "[run.sh] WSLg detected — using DISPLAY=:0"

elif [[ -S "/tmp/.X11-unix/X0" ]]; then
    # External X server (VcXsrv / X410) is running
    DETECTED_DISPLAY=":0"
    echo "[run.sh] X11 socket /tmp/.X11-unix/X0 found — using DISPLAY=:0"

else
    if [[ "${HEADLESS}" == "false" ]]; then
        echo "[run.sh] WARNING: No X11 display found."
        echo "         Gazebo GUI will not open."
        echo "         Options:"
        echo "           A) Install WSLg (Windows 11) or enable VcXsrv on Windows"
        echo "           B) Run with --headless flag to skip the GUI"
        echo "         Continuing in headless mode ..."
        HEADLESS=true
    fi
    DETECTED_DISPLAY=":0"
fi

export DISPLAY="${DETECTED_DISPLAY}"

# Allow X connections from Docker container
if command -v xhost &>/dev/null; then
    xhost +local:docker &>/dev/null || true
fi

# ── Build compose overrides ────────────────────────────────────────────────────
GZ_HEADLESS="false"
if [[ "${HEADLESS}" == "true" ]]; then
    GZ_HEADLESS="true"
fi

LAUNCH_COMMAND="ros2 launch robosub_sim sim.launch.py task:=${TASK} gz_headless:=${GZ_HEADLESS}"
if [[ "${PREQUAL}" == "true" ]]; then
    LAUNCH_COMMAND="ros2 launch robosub_sim sim.launch.py world:=prequal.world gz_headless:=${GZ_HEADLESS}"
fi
if [[ "${POOL_ONLY}" == "true" ]]; then
    LAUNCH_COMMAND="ros2 launch robosub_sim pool.launch.py gz_headless:=${GZ_HEADLESS}"
fi
if [[ "${OPEN_SHELL}" == "true" ]]; then
    LAUNCH_COMMAND="bash"
fi

# ── Print launch summary ───────────────────────────────────────────────────────
echo ""
echo "============================================================"
echo "  RoboSub 2026 Simulation Launcher"
echo "------------------------------------------------------------"
echo "  DISPLAY             : ${DISPLAY}"
echo "  GPU                 : ${GPU_NAME:-not detected}"
echo "  Headless            : ${GZ_HEADLESS}"
echo "  Task                : ${TASK}"
echo "  Launch command      : ${LAUNCH_COMMAND}"
echo "============================================================"
echo ""

# ── Export variables for docker-compose ───────────────────────────────────────
export DISPLAY
export NVIDIA_VISIBLE_DEVICES=all
export NVIDIA_DRIVER_CAPABILITIES=all
export LIBGL_ALWAYS_INDIRECT=0
export ROS_DOMAIN_ID=42
export GZ_HEADLESS
export SIM_LAUNCH_COMMAND="${LAUNCH_COMMAND}"

# ── Launch ────────────────────────────────────────────────────────────────────
cd "${PROJECT_ROOT}"

if [[ "${OPEN_SHELL}" == "true" ]]; then
    # Interactive shell into the sim container
    docker-compose run --rm \
        -e DISPLAY="${DISPLAY}" \
        -e NVIDIA_VISIBLE_DEVICES=all \
        -e NVIDIA_DRIVER_CAPABILITIES=all \
        -e LIBGL_ALWAYS_INDIRECT=0 \
        sim \
        bash
else
    # Full simulation stack
    docker-compose up \
        --abort-on-container-exit \
        2>&1 | tee /tmp/robosub_sim.log
fi
