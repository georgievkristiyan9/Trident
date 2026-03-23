#!/bin/bash
# =============================================================================
#  install_dependencies.sh
#  Install all system dependencies for the RoboSub Simulator on Ubuntu 22.04
# =============================================================================
set -euo pipefail

RED='\033[0;31m'; GREEN='\033[0;32m'; YELLOW='\033[1;33m'; NC='\033[0m'
info()  { echo -e "${GREEN}[install]${NC} $*"; }
warn()  { echo -e "${YELLOW}[install]${NC} $*"; }
error() { echo -e "${RED}[install]${NC} $*"; exit 1; }

# Require Ubuntu 22.04
if ! grep -q "22.04" /etc/os-release 2>/dev/null; then
    warn "This script is designed for Ubuntu 22.04. Proceed with caution."
fi

# ─── ROS2 Humble ──────────────────────────────────────────────────────────────
info "Installing ROS2 Humble..."

sudo apt-get update
sudo apt-get install -y curl gnupg lsb-release

sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
    -o /usr/share/keyrings/ros-archive-keyring.gpg

echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] \
    http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo $UBUNTU_CODENAME) main" \
    | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null

sudo apt-get update
sudo apt-get install -y \
    ros-humble-desktop \
    ros-humble-ros2-control \
    ros-humble-ros2-controllers \
    ros-humble-xacro \
    ros-humble-robot-state-publisher \
    ros-humble-joint-state-publisher \
    ros-humble-cv-bridge \
    ros-humble-image-transport \
    ros-humble-joy \
    ros-humble-teleop-twist-joy \
    ros-humble-tf2-ros \
    ros-humble-tf2-tools \
    ros-humble-rviz2 \
    ros-humble-rclcpp-components \
    ros-humble-rclcpp-action \
    python3-rosdep \
    python3-colcon-common-extensions \
    python3-vcstool

# ─── Stonefish Build Dependencies ─────────────────────────────────────────────
info "Installing Stonefish dependencies..."

sudo apt-get install -y \
    build-essential \
    cmake \
    git \
    libgl1-mesa-dev \
    libglu1-mesa-dev \
    libglew-dev \
    libsdl2-dev \
    libglfw3-dev \
    libeigen3-dev \
    libyaml-cpp-dev \
    libopencv-dev \
    python3-opencv

# ─── Build Stonefish ──────────────────────────────────────────────────────────
if [ ! -d "/opt/stonefish" ]; then
    info "Cloning and building Stonefish..."
    sudo git clone --depth=1 https://github.com/patrykcieslak/stonefish.git /opt/stonefish
    cd /opt/stonefish
    sudo mkdir -p build && cd build
    sudo cmake .. -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX=/usr/local
    sudo make -j$(nproc)
    sudo make install
    info "Stonefish installed to /usr/local"
else
    info "Stonefish already installed at /opt/stonefish"
fi

# ─── Install stonefish_ros2 ───────────────────────────────────────────────────
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_DIR="$(dirname "$SCRIPT_DIR")/ros2_ws"

if [ ! -d "$WS_DIR/src/stonefish_ros2" ]; then
    info "Cloning stonefish_ros2..."
    git clone --depth=1 --branch humble \
        https://github.com/patrykcieslak/stonefish_ros2.git \
        "$WS_DIR/src/stonefish_ros2"
fi

# ─── Python dependencies ──────────────────────────────────────────────────────
info "Installing Python dependencies..."
pip3 install --user numpy scipy matplotlib Pillow pyyaml

# ─── Initialize rosdep ────────────────────────────────────────────────────────
if [ ! -f "/etc/ros/rosdep/sources.list.d/20-default.list" ]; then
    sudo rosdep init
fi
rosdep update

info "All dependencies installed!"
info ""
info "Next steps:"
echo "  1. source /opt/ros/humble/setup.bash"
echo "  2. cd $(dirname "$SCRIPT_DIR")"
echo "  3. ./scripts/build.sh"
echo "  4. source ros2_ws/install/setup.bash"
echo "  5. ros2 launch robosub_simulator start_simulation.launch.py"
