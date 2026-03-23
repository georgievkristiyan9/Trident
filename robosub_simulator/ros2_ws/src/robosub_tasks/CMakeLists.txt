cmake_minimum_required(VERSION 3.8)
project(robosub_tasks)

set(CMAKE_CXX_STANDARD 17)
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -O2)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(robosub_interfaces REQUIRED)

set(DEPS
  rclcpp
  geometry_msgs visualization_msgs nav_msgs sensor_msgs std_msgs
  tf2 tf2_ros
  robosub_interfaces
)

# Shared library containing all task implementations
add_library(robosub_tasks SHARED
  src/task_base.cpp
  src/gate_task/gate_task.cpp
  src/slalom_task/slalom_task.cpp
  src/pinger_task/pinger_task.cpp
  src/octagon_task/octagon_task.cpp
  src/waypoint_task/waypoint_task.cpp
)
target_include_directories(robosub_tasks PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(robosub_tasks ${DEPS})

install(TARGETS robosub_tasks
  EXPORT robosub_tasks_targets
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

ament_export_targets(robosub_tasks_targets HAS_LIBRARY_TARGET)
ament_export_dependencies(${DEPS})

ament_package()
