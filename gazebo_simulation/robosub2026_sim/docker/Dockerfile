# =============================================================================
# RoboSub 2026 Simulation — Docker Build File
# =============================================================================
#
# STAGE OVERVIEW
# --------------
# Stage 1 (base): NVIDIA CUDA 12.3 on Ubuntu 22.04
#                 — installs all OS-level apt dependencies in one layer so
#                   the cache is reused on re-builds.
# Stage 2 (ros):  Adds ROS 2 Humble desktop-full + Gazebo Garden + ros-gz
#                 bridge.  Kept separate so a ROS upgrade doesn't bust the
#                 CUDA layer.
# Stage 3 (deps): Builds third-party source packages (ardupilot_gazebo,
#                 dave) that are not yet in apt.
# Stage 4 (ws):   Copies in the user workspace, runs rosdep install, and
#                 does the colcon build.  This is the only layer that changes
#                 on every `build.sh` invocation during development.
#
# =============================================================================

# --------------- Stage 1 : OS base with CUDA --------------------------------
FROM nvidia/cuda:12.3.0-runtime-ubuntu22.04 AS base

# Prevent interactive prompts during package install
ARG DEBIAN_FRONTEND=noninteractive
ENV DEBIAN_FRONTEND=noninteractive
ENV TZ=UTC

# Core utilities, build tools, and display libraries required before ROS
RUN apt-get update && apt-get install -y --no-install-recommends \
    # ---------- system & build utilities ----------
    bash \
    curl \
    wget \
    gnupg2 \
    lsb-release \
    ca-certificates \
    software-properties-common \
    apt-utils \
    build-essential \
    cmake \
    ninja-build \
    git \
    git-lfs \
    unzip \
    python3-pip \
    python3-dev \
    python3-setuptools \
    python3-wheel \
    # ---------- networking ----------
    net-tools \
    iproute2 \
    # ---------- OpenGL / display (needed for Gazebo GUI) ----------
    libgl1-mesa-glx \
    libgl1-mesa-dri \
    libgles2-mesa \
    libglu1-mesa \
    mesa-utils \
    libx11-6 \
    libxext6 \
    libxrender1 \
    libxkbcommon-x11-0 \
    libxcb1 \
    libxcb-glx0 \
    libxcb-xkb1 \
    libxcb-icccm4 \
    libxcb-image0 \
    libxcb-keysyms1 \
    libxcb-randr0 \
    libxcb-render-util0 \
    libxcb-shape0 \
    libxcb-xinerama0 \
    libxcb-xinput0 \
    libxcb-xfixes0 \
    x11-utils \
    # ---------- Eigen & math (needed by ardupilot_gazebo / dave) ----------
    libeigen3-dev \
    libboost-all-dev \
    libopencv-dev \
    # ---------- GStreamer (required by ardupilot_gazebo camera plugin) ----------
    libgstreamer1.0-dev \
    libgstreamer-plugins-base1.0-dev \
    # ---------- misc ----------
    locales \
    tzdata \
    && rm -rf /var/lib/apt/lists/*

# Set locale to UTF-8
RUN locale-gen en_US en_US.UTF-8 && \
    update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
ENV LANG=en_US.UTF-8

# --------------- Stage 2 : ROS 2 Humble + Gazebo Garden --------------------
FROM base AS ros

ARG DEBIAN_FRONTEND=noninteractive

# ---- ROS 2 Humble ----
# Add OSRF apt key + repo
RUN curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
        -o /usr/share/keyrings/ros-archive-keyring.gpg && \
    echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] \
        http://packages.ros.org/ros2/ubuntu $(lsb_release -cs) main" \
        > /etc/apt/sources.list.d/ros2.list

# ---- Gazebo Harmonic ----
# Add OSRF Gazebo apt key + repo
RUN curl -sSL https://packages.osrfoundation.org/gazebo.gpg \
        -o /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg && \
    echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] \
        http://packages.osrfoundation.org/gazebo/ubuntu-stable $(lsb_release -cs) main" \
        > /etc/apt/sources.list.d/gazebo-stable.list

RUN apt-get update && apt-get install -y --no-install-recommends \
    # ---- ROS 2 Humble desktop (NO -full: desktop-full pulls in Gazebo Classic
    #      which conflicts with Gazebo Harmonic) ----
    ros-humble-desktop \
    # ---- Gazebo Harmonic (ardupilot_gazebo main branch requires gz-sim8 = Harmonic) ----
    gz-harmonic \
    # ---- ROS ↔ Gazebo Harmonic bridge ----
    ros-humble-ros-gzharmonic \
    # ---- RapidJSON (required by ardupilot_gazebo) ----
    rapidjson-dev \
    # ---- MAVROS ----
    ros-humble-mavros \
    ros-humble-mavros-extras \
    ros-humble-mavros-msgs \
    # ---- Geographic libs (required by mavros) ----
    geographiclib-tools \
    libgeographic-dev \
    ros-humble-geographic-msgs \
    # ---- Additional ROS 2 utilities ----
    ros-humble-xacro \
    ros-humble-joint-state-publisher \
    ros-humble-joint-state-publisher-gui \
    ros-humble-robot-state-publisher \
    ros-humble-tf2-tools \
    ros-humble-tf2-ros \
    ros-humble-tf2-geometry-msgs \
    ros-humble-image-transport \
    ros-humble-image-transport-plugins \
    ros-humble-compressed-image-transport \
    ros-humble-cv-bridge \
    ros-humble-sensor-msgs \
    ros-humble-geometry-msgs \
    ros-humble-nav-msgs \
    ros-humble-std-msgs \
    ros-humble-std-srvs \
    ros-humble-diagnostic-msgs \
    ros-humble-ros2-control \
    ros-humble-ros2-controllers \
    # ---- colcon build system ----
    python3-colcon-common-extensions \
    python3-rosdep \
    python3-vcstool \
    python3-catkin-pkg \
    python3-empy \
    python3-lark \
    # ---- Python extras ----
    python3-yaml \
    python3-jinja2 \
    && rm -rf /var/lib/apt/lists/*

# Install GeographicLib datasets (required by mavros GPS transforms)
RUN wget -q https://raw.githubusercontent.com/mavlink/mavros/ros2/mavros/scripts/install_geographiclib_datasets.sh \
        -O /tmp/install_geographiclib_datasets.sh && \
    chmod +x /tmp/install_geographiclib_datasets.sh && \
    /tmp/install_geographiclib_datasets.sh && \
    rm /tmp/install_geographiclib_datasets.sh

# --------------- Stage 3 : Third-party source packages --------------------
FROM ros AS deps

ARG DEBIAN_FRONTEND=noninteractive

# ---- Python simulation dependencies ----
RUN pip3 install --no-cache-dir \
    numpy==1.24.4 \
    scipy==1.11.4 \
    transforms3d==0.4.1 \
    pymavlink==2.4.41 \
    pyyaml==6.0.1 \
    lxml==5.1.0 \
    Jinja2==3.1.3 \
    packaging==23.2

# ---- ardupilot_gazebo plugin (ros2 branch) ----
# Provides: BuoyancyPlugin, HydrodynamicsPlugin, ArduPilotPlugin
ENV ARDUPILOT_GZ_DIR=/opt/ardupilot_gazebo
RUN git clone --depth 1 --branch main \
        https://github.com/ArduPilot/ardupilot_gazebo.git \
        ${ARDUPILOT_GZ_DIR}

RUN /bin/bash -c "source /opt/ros/humble/setup.bash && \
    mkdir -p ${ARDUPILOT_GZ_DIR}/build && \
    cd ${ARDUPILOT_GZ_DIR}/build && \
    cmake .. \
        -DCMAKE_BUILD_TYPE=Release \
        -GNinja && \
    ninja -j$(nproc) && \
    ninja install"

# ---- dave skipped ----
# dave (Field-Robotics-Lab/dave) does not have a ROS 2 / Gazebo Harmonic branch.
# Buoyancy is handled by Gazebo Harmonic's built-in gz::sim::systems::Buoyancy plugin
# (already configured in worlds/robosub_pool.world).
# Water current can be added via a custom plugin later.
ENV DAVE_WS=/opt/dave_ws
RUN mkdir -p ${DAVE_WS}/install

# --------------- Stage 4 : User workspace build ---------------------------
FROM deps AS workspace

ARG DEBIAN_FRONTEND=noninteractive

# Set up workspace directory
WORKDIR /workspace

# Copy the ROS 2 workspace into the container
# (only the src/ tree — built artifacts live inside the container)
COPY src/ /workspace/src/

# bluerov2_gz — official BlueROV2 SDF model with COLLADA meshes for Gazebo Harmonic
# (same repo used by clydemcqueen/orca4)
# It is expected to be cloned into src/bluerov2_gz on the host BEFORE building.
# The COPY src/ above brings it in; at runtime the volume mount provides it too.

# Run rosdep to catch any remaining dependencies declared in package.xml files
RUN /bin/bash -c "source /opt/ros/humble/setup.bash && \
    rosdep init 2>/dev/null || true && \
    rosdep update --rosdistro humble && \
    rosdep install --from-paths /workspace/src --ignore-src -r -y \
        --rosdistro humble 2>/dev/null || true"

# Build the workspace
RUN /bin/bash -c "source /opt/ros/humble/setup.bash && \
    cd /workspace && \
    colcon build \
        --symlink-install \
        --cmake-args -DCMAKE_BUILD_TYPE=Release \
        --parallel-workers $(nproc)"

# ---- Environment variables ----
# GZ_SIM_RESOURCE_PATH  : where Gazebo looks for models/meshes
# GZ_SIM_SYSTEM_PLUGIN_PATH : where Gazebo loads system plugins (ardupilot_gazebo)
# ROS_DOMAIN_ID         : isolate DDS traffic from other ROS instances on LAN
ENV GZ_SIM_RESOURCE_PATH=/workspace/install/bluerov2_gz/share/bluerov2_gz/models:/workspace/src/robosub_sim/models:/opt/ardupilot_gazebo/models
ENV GZ_SIM_SYSTEM_PLUGIN_PATH=/usr/lib/x86_64-linux-gnu/gz-sim-8/plugins:/opt/ardupilot_gazebo/build
ENV ROS_DOMAIN_ID=42
ENV RMW_IMPLEMENTATION=rmw_fastrtps_cpp

# Make sure sourcing happens on every interactive shell
RUN echo "source /opt/ros/humble/setup.bash" >> /root/.bashrc && \
    echo "source ${DAVE_WS}/install/setup.bash" >> /root/.bashrc && \
    echo "source /workspace/install/setup.bash" >> /root/.bashrc && \
    echo "export GZ_SIM_RESOURCE_PATH=${GZ_SIM_RESOURCE_PATH}" >> /root/.bashrc && \
    echo "export GZ_SIM_SYSTEM_PLUGIN_PATH=${GZ_SIM_SYSTEM_PLUGIN_PATH}" >> /root/.bashrc && \
    echo "export ROS_DOMAIN_ID=${ROS_DOMAIN_ID}" >> /root/.bashrc

# Ports:
#   5760  — ArduSub SITL TCP (MAVLink connection point)
#   14550 — MAVLink UDP (GCS / MAVROS)
#   14555 — MAVLink UDP secondary (additional GCS or onboard)
#   11311 — legacy roscore port (not used in ROS 2, kept for tooling compat)
EXPOSE 5760 14550 14555 11311

# Copy entrypoint and mark executable
COPY docker/entrypoint.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh

ENTRYPOINT ["/entrypoint.sh"]
CMD ["bash"]
