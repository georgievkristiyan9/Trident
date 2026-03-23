# =============================================================================
#  RoboSub Simulator Docker Image
#  Base: Ubuntu 22.04 + ROS2 Humble + Stonefish
# =============================================================================
# nvidia/opengl base gives us proper libGL/EGL runtime for Stonefish rendering.
# On WSL2, docker-compose mounts /usr/lib/wsl/lib which overrides these with
# the D3D12-backed Mesa driver — so this works on any GPU (Intel/AMD/NVIDIA).
FROM nvidia/opengl:1.2-glvnd-runtime-ubuntu22.04

LABEL maintainer="RoboSub Simulator Team"
LABEL description="Complete RoboSub simulation environment with ROS2 Humble and Stonefish"

# Prevent interactive prompts during apt
ENV DEBIAN_FRONTEND=noninteractive
ENV TZ=America/Los_Angeles

# =============================================================================
#  System dependencies
# =============================================================================
RUN apt-get update && apt-get install -y --no-install-recommends \
    # Build tools
    build-essential \
    cmake \
    git \
    wget \
    curl \
    gnupg2 \
    lsb-release \
    software-properties-common \
    ca-certificates \
    # Python
    python3 \
    python3-pip \
    python3-dev \
    # OpenGL for Stonefish rendering
    libgl1-mesa-dev \
    libglu1-mesa-dev \
    libglew-dev \
    libsdl2-dev \
    mesa-utils \
    # GLFW for Stonefish
    libglfw3-dev \
    # GLM — required by Stonefish (missing from original)
    libglm-dev \
    # OpenCV dependencies
    libopencv-dev \
    python3-opencv \
    # Linear algebra
    libeigen3-dev \
    # YAML
    libyaml-cpp-dev \
    # X11 forwarding for GUI
    x11-apps \
    xterm \
    # Network utilities
    net-tools \
    iputils-ping \
    # Text editors
    nano \
    vim \
    && rm -rf /var/lib/apt/lists/*

# =============================================================================
#  ROS2 Humble
# =============================================================================
RUN curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
    -o /usr/share/keyrings/ros-archive-keyring.gpg \
    && echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] \
    http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo $UBUNTU_CODENAME) main" \
    > /etc/apt/sources.list.d/ros2.list

RUN apt-get update && apt-get install -y --no-install-recommends \
    ros-humble-desktop \
    ros-humble-ros2-control \
    ros-humble-ros2-controllers \
    ros-humble-xacro \
    ros-humble-robot-state-publisher \
    ros-humble-joint-state-publisher \
    ros-humble-joint-state-publisher-gui \
    ros-humble-gazebo-ros-pkgs \
    ros-humble-tf2-ros \
    ros-humble-tf2-tools \
    ros-humble-rviz2 \
    ros-humble-cv-bridge \
    ros-humble-image-transport \
    ros-humble-joy \
    ros-humble-teleop-twist-joy \
    ros-humble-nav2-msgs \
    ros-humble-action-msgs \
    ros-humble-rclcpp-action \
    ros-humble-rclcpp-components \
    ros-humble-rmw-cyclonedds-cpp \
    python3-rosdep \
    python3-colcon-common-extensions \
    python3-colcon-mixin \
    python3-vcstool \
    && rm -rf /var/lib/apt/lists/*

# =============================================================================
#  GCC-13 (needed for C++20 <format> used by latest stonefish)
# =============================================================================
RUN add-apt-repository -y ppa:ubuntu-toolchain-r/test && \
    apt-get update && \
    apt-get install -y --no-install-recommends gcc-13 g++-13 && \
    update-alternatives --install /usr/bin/gcc gcc /usr/bin/gcc-13 130 \
                        --slave /usr/bin/g++ g++ /usr/bin/g++-13 && \
    rm -rf /var/lib/apt/lists/*

# =============================================================================
#  Stonefish Underwater Simulator
# =============================================================================
WORKDIR /opt

# Install Stonefish from source
RUN git clone --depth=1 https://github.com/patrykcieslak/stonefish.git /opt/stonefish

WORKDIR /opt/stonefish/build
RUN cmake .. \
    -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_INSTALL_PREFIX=/usr/local \
    -DCMAKE_CXX_STANDARD=20 \
    && make -j$(nproc) \
    && make install

# stonefish_ros2 ROS2 wrapper is already in ros2_ws/src — copied below via
# "COPY ros2_ws/src/ /ros_ws/src/". No need to clone a second copy.

# =============================================================================
#  Python Dependencies
# =============================================================================
RUN pip3 install --no-cache-dir \
    numpy \
    scipy \
    matplotlib \
    opencv-python-headless \
    Pillow \
    pyyaml \
    setuptools \
    wheel

# =============================================================================
#  Workspace setup
# =============================================================================
RUN mkdir -p /ros_ws/src

# Copy simulator source
COPY ros2_ws/src/ /ros_ws/src/

WORKDIR /ros_ws

# Initialize rosdep
RUN rosdep init || true && rosdep update

# Install workspace dependencies
RUN /bin/bash -c "source /opt/ros/humble/setup.bash && \
    rosdep install --from-paths src --ignore-src -r -y --rosdistro humble"

# Build workspace (no --symlink-install: install contains real binaries, not symlinks)
RUN /bin/bash -c "source /opt/ros/humble/setup.bash && \
    colcon build \
    --cmake-args -DCMAKE_BUILD_TYPE=Release \
    --parallel-workers $(nproc)"

# =============================================================================
#  Environment Setup
# =============================================================================
RUN echo "source /opt/ros/humble/setup.bash" >> /root/.bashrc && \
    echo "source /ros_ws/install/setup.bash" >> /root/.bashrc && \
    echo "export ROS_DOMAIN_ID=42" >> /root/.bashrc && \
    echo "export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp" >> /root/.bashrc

# Copy mission configs, stonefish worlds, and top-level launch files
COPY mission_configs/ /ros_ws/mission_configs/
COPY stonefish_worlds/ /ros_ws/stonefish_worlds/
COPY launch/ /ros_ws/launch/
COPY docs/ /ros_ws/docs/

# ROBOSUB_ROOT: used by launch files to locate worlds/configs/rviz.
# Native WSL2 users can override with the Windows mount path.
ENV ROBOSUB_ROOT=/ros_ws

# Stonefish data path (installed by stonefish cmake build)
ENV STONEFISH_DATA=/ros_ws/stonefish_worlds

WORKDIR /ros_ws

# =============================================================================
#  Entry point
# =============================================================================
COPY docker/entrypoint.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh
ENTRYPOINT ["/entrypoint.sh"]
CMD ["bash"]
