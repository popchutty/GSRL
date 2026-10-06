cmake_minimum_required(VERSION 3.8)
project(gary_msgs)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/AutoAIM.msg"
  "msg/ShootData.msg"
  "msg/RobotStatus.msg"
  "msg/RobotHP.msg"
  "msg/GameStatus.msg"
  "msg/GameResult.msg"
  "msg/FieldEvents.msg"
  "msg/RobotBuff.msg"
  "msg/RobotPosition.msg"
  DEPENDENCIES std_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
