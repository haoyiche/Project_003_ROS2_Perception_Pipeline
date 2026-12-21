cmake_minimum_required(VERSION 3.8)
project(l3_interfaces)

find_package(ament_cmake REQUIRED)
find_package(action_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(
  ${PROJECT_NAME}
  "action/LocateObject.action"
  "msg/RGBDFrame.msg"
  "msg/LocalizationDiagnostic.msg"
  DEPENDENCIES sensor_msgs std_msgs geometry_msgs
)

ament_export_dependencies(rosidl_default_runtime)

ament_package()
