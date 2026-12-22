cmake_minimum_required(VERSION 3.16)
project(l3_perception_cpp)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(l3_interfaces REQUIRED)
find_package(Eigen3 REQUIRED NO_MODULE)

add_executable(
    coordinate_transformer_cpp
    src/coordinate_transformer_cpp.cpp
)

target_compile_features(
    coordinate_transformer_cpp PRIVATE cxx_std_17
)

target_compile_options(
    coordinate_transformer_cpp
    PRIVATE -Wall -Wextra -Wpedantic
)

ament_target_dependencies(
    coordinate_transformer_cpp
    rclcpp tf2 tf2_ros
    geometry_msgs l3_interfaces
)

target_link_libraries(
    coordinate_transformer_cpp Eigen3::Eigen
)

install(
    TARGETS coordinate_transformer_cpp
    DESTINATION lib/${PROJECT_NAME}
)

ament_package()
