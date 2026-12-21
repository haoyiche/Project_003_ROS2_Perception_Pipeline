cmake_minimum_required(VERSION 3.8)
project(l3_r1_cpp)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(l3_interfaces REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(rcl_interfaces REQUIRED)

# Project 003: custom ROS2 C++ Publisher
add_executable(l3_talker src/l3_talker.cpp)

ament_target_dependencies(l3_talker rclcpp std_msgs)

install(TARGETS l3_talker
  DESTINATION lib/${PROJECT_NAME})
# Project 003: custom ROS2 C++ Subscriber
add_executable(l3_listener src/l3_listener.cpp)

ament_target_dependencies(l3_listener rclcpp std_msgs)


install(TARGETS l3_listener
  DESTINATION lib/${PROJECT_NAME})
if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

add_executable(
  l3_talker_param
  src/l3_talker_param.cpp
)

ament_target_dependencies(
  l3_talker_param
  rclcpp
  std_msgs
  rcl_interfaces
)

install(
  TARGETS l3_talker_param
  DESTINATION lib/${PROJECT_NAME}
)


add_executable(
  l3_service_server
  src/l3_service_server.cpp
)
ament_target_dependencies(
  l3_service_server rclcpp std_srvs
)

add_executable(
  l3_service_client
  src/l3_service_client.cpp
)
ament_target_dependencies(
  l3_service_client rclcpp std_srvs
)

install(
  TARGETS l3_service_server l3_service_client
  DESTINATION lib/${PROJECT_NAME}
)

add_executable(l3_action_server src/l3_action_server.cpp)
ament_target_dependencies(
  l3_action_server rclcpp rclcpp_action l3_interfaces
)

add_executable(l3_action_client src/l3_action_client.cpp)
ament_target_dependencies(
  l3_action_client rclcpp rclcpp_action l3_interfaces
)

install(
  TARGETS l3_action_server l3_action_client
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
