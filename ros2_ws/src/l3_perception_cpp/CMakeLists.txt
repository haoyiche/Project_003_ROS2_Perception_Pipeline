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

if(BUILD_TESTING)
    find_package(ament_cmake_gtest REQUIRED)

    ament_add_gtest(
        test_transform_math
        test/test_transform_math.cpp
    )

    if(NOT TARGET test_transform_math)
        message(FATAL_ERROR "GoogleTest target missing")
    endif()

    target_compile_features(
        test_transform_math PRIVATE cxx_std_17
    )

    target_include_directories(
        test_transform_math PRIVATE src
    )

    target_link_libraries(
        test_transform_math Eigen3::Eigen
    )
endif()

ament_package()
