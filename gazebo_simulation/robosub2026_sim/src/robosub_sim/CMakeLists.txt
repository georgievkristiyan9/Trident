cmake_minimum_required(VERSION 3.16)
project(robosub_sim VERSION 1.0.0 LANGUAGES CXX)

# Require C++17 throughout
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# ── ament & ROS 2 dependencies ─────────────────────────────────────────────
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclpy REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(xacro REQUIRED)

# ── Install Python scripts ──────────────────────────────────────────────────
ament_python_install_package(${PROJECT_NAME})

install(
  PROGRAMS
    scripts/spawn_vehicle.py
    scripts/teleop_keyboard.py
  DESTINATION lib/${PROJECT_NAME}
)

# ── Install launch files ────────────────────────────────────────────────────
install(
  DIRECTORY launch/
  DESTINATION share/${PROJECT_NAME}/launch
)

# ── Install world files ─────────────────────────────────────────────────────
install(
  DIRECTORY worlds/
  DESTINATION share/${PROJECT_NAME}/worlds
)

# ── Install model files ─────────────────────────────────────────────────────
install(
  DIRECTORY models/
  DESTINATION share/${PROJECT_NAME}/models
)

# ── Install config files ────────────────────────────────────────────────────
install(
  DIRECTORY config/
  DESTINATION share/${PROJECT_NAME}/config
)

# ── Linting (only in test mode) ─────────────────────────────────────────────
if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
