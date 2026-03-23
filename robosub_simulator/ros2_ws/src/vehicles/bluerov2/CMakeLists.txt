cmake_minimum_required(VERSION 3.8)
project(bluerov2)

find_package(ament_cmake REQUIRED)
find_package(robot_state_publisher REQUIRED)
find_package(xacro REQUIRED)

# Install all directories
install(DIRECTORY
  urdf
  config
  meshes
  launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
