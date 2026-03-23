cmake_minimum_required(VERSION 3.8)
project(example_custom_auv)

find_package(ament_cmake REQUIRED)

install(DIRECTORY urdf config meshes launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
