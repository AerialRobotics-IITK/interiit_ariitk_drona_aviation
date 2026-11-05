cmake_minimum_required(VERSION 3.5)
project(magisros_msgs)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/State.msg"
  "msg/RCIn.msg"
  "msg/OverrideRCIn.msg"
  "msg/Rpty.msg"
  "msg/Altitude.msg"
  "srv/CommandBool.srv"
  "srv/CommandTOL.srv"
  "srv/SetMode.srv"
  "srv/TakeOff.srv"
  DEPENDENCIES std_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
