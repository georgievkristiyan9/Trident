#!/bin/bash
# =============================================================================
#  build.sh — Build the RoboSub Simulator ROS2 workspace
# =============================================================================
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(dirname "$SCRIPT_DIR")"
WS_DIR="$REPO_ROOT/ros2_ws"

# ─── Color output ─────────────────────────────────────────────────────────────
RED='\033[0;31m'; GREEN='\033[0;32m'; YELLOW='\033[1;33m'; NC='\033[0m'
info()  { echo -e "${GREEN}[build.sh]${NC} $*"; }
warn()  { echo -e "${YELLOW}[build.sh]${NC} $*"; }
error() { echo -e "${RED}[build.sh]${NC} $*"; exit 1; }

# ─── Check ROS2 ───────────────────────────────────────────────────────────────
if [ -z "${ROS_DISTRO:-}" ]; then
    if [ -f /opt/ros/humble/setup.bash ]; then
        info "Sourcing ROS2 Humble..."
        source /opt/ros/humble/setup.bash
    else
        error "ROS2 not found. Install ROS2 Humble first or source your setup.bash."
    fi
fi

info "ROS distro: $ROS_DISTRO"
info "Workspace:  $WS_DIR"

# ─── Parse arguments ──────────────────────────────────────────────────────────
BUILD_TYPE="${1:-Release}"
CLEAN="${2:-false}"
PACKAGES="${3:-}"   # empty = build all

cd "$WS_DIR"

if [ "$CLEAN" = "clean" ] || [ "$CLEAN" = "true" ]; then
    warn "Cleaning build artifacts..."
    rm -rf build/ install/ log/
fi

# ─── Install dependencies ─────────────────────────────────────────────────────
info "Installing ROS2 dependencies via rosdep..."
if ! command -v rosdep &>/dev/null; then
    warn "rosdep not found, skipping dependency installation"
else
    rosdep install \
        --from-paths src \
        --ignore-src \
        --rosdistro "${ROS_DISTRO}" \
        -r -y 2>/dev/null || warn "rosdep had some warnings (may be OK)"
fi

# ─── Build ────────────────────────────────────────────────────────────────────
info "Building workspace (CMAKE_BUILD_TYPE=$BUILD_TYPE)..."

BUILD_CMD="colcon build \
    --symlink-install \
    --cmake-args -DCMAKE_BUILD_TYPE=$BUILD_TYPE \
    --event-handlers console_cohesion+ \
    --parallel-workers $(nproc)"

if [ -n "$PACKAGES" ]; then
    BUILD_CMD="$BUILD_CMD --packages-select $PACKAGES"
fi

eval "$BUILD_CMD"

# ─── Source install ───────────────────────────────────────────────────────────
info "Build complete!"
info "To use the workspace, run:"
echo ""
echo "    source $WS_DIR/install/setup.bash"
echo ""
