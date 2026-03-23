cmake_minimum_required(VERSION 3.8)
project(robosub_control)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -O2)
endif()

set(CMAKE_CXX_STANDARD 17)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(robosub_interfaces REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(ament_index_cpp REQUIRED)

set(DEPS
  rclcpp rclcpp_components
  geometry_msgs sensor_msgs std_msgs nav_msgs
  tf2 tf2_ros tf2_geometry_msgs
  robosub_interfaces ament_index_cpp
)

# -----------------------------------------------------------------------
# Thruster Manager shared library (component + standalone)
# -----------------------------------------------------------------------
add_library(thruster_manager_component SHARED
  src/thruster_manager.cpp
)
target_include_directories(thruster_manager_component PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${EIGEN3_INCLUDE_DIRS}
)
target_link_libraries(thruster_manager_component yaml-cpp)
ament_target_dependencies(thruster_manager_component ${DEPS})
rclcpp_components_register_node(thruster_manager_component
  PLUGIN "robosub_control::ThrusterManager"
  EXECUTABLE thruster_manager
)

# -----------------------------------------------------------------------
# Depth Heading Controller
# -----------------------------------------------------------------------
add_library(depth_heading_controller_component SHARED
  src/depth_heading_controller.cpp
)
target_include_directories(depth_heading_controller_component PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(depth_heading_controller_component ${DEPS})
rclcpp_components_register_node(depth_heading_controller_component
  PLUGIN "robosub_control::DepthHeadingController"
  EXECUTABLE depth_heading_controller
)

# -----------------------------------------------------------------------
# Install
# -----------------------------------------------------------------------
install(TARGETS
  thruster_manager_component
  depth_heading_controller_component
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  find_package(ament_cmake_gtest REQUIRED)
  ament_lint_auto_find_test_dependencies()

  ament_add_gtest(test_pid_controller test/test_pid_controller.cpp)
  target_include_directories(test_pid_controller PRIVATE include)
  target_link_libraries(test_pid_controller)
endif()

ament_package()
