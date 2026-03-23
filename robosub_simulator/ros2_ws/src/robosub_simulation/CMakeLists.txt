cmake_minimum_required(VERSION 3.8)
project(robosub_simulation)

set(CMAKE_CXX_STANDARD 17)
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -O2)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(robosub_interfaces REQUIRED)
find_package(robosub_tasks REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(ament_index_cpp REQUIRED)

set(DEPS
  rclcpp rclcpp_components rclcpp_action
  geometry_msgs visualization_msgs nav_msgs sensor_msgs std_msgs
  tf2 tf2_ros
  robosub_interfaces robosub_tasks
  ament_index_cpp
)

# Mission Manager component
add_library(mission_manager_component SHARED
  src/mission_manager.cpp
)
target_include_directories(mission_manager_component PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(mission_manager_component yaml-cpp)
ament_target_dependencies(mission_manager_component ${DEPS})
rclcpp_components_register_node(mission_manager_component
  PLUGIN "robosub_simulation::MissionManager"
  EXECUTABLE mission_manager
)

install(TARGETS mission_manager_component
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

ament_package()
