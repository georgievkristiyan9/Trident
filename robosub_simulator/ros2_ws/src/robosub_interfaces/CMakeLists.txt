cmake_minimum_required(VERSION 3.8)
project(robosub_interfaces)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(action_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  # Messages
  "msg/TaskStatus.msg"
  "msg/Score.msg"
  "msg/PingerDirection.msg"
  "msg/MissionState.msg"
  "msg/ThrusterCommand.msg"
  "msg/VehicleState.msg"

  # Services
  "srv/SpawnTask.srv"
  "srv/SetMission.srv"
  "srv/GetScore.srv"

  # Actions
  "action/RunMission.action"

  DEPENDENCIES
    std_msgs
    geometry_msgs
    sensor_msgs
    action_msgs
)

ament_package()
