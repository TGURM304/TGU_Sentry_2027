cmake_minimum_required(VERSION 3.16)
project(motion_control LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(interfaces REQUIRED)

add_library(motion_control_core STATIC
        src/dual_yaw_coordinator.cpp
        src/motion_control.cpp)
target_compile_features(motion_control_core PUBLIC cxx_std_20)
target_compile_options(motion_control_core PRIVATE -Wall -Wextra -Wpedantic)
target_include_directories(motion_control_core PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
$<INSTALL_INTERFACE:include>)
install(DIRECTORY include/ DESTINATION include)
install(TARGETS motion_control_core EXPORT export_motion_control_core
        ARCHIVE DESTINATION lib LIBRARY DESTINATION lib)
ament_export_targets(export_motion_control_core HAS_LIBRARY_TARGET)

add_executable(motion_control_node src/motion_control_node.cpp)
target_compile_options(motion_control_node PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(motion_control_node motion_control_core)
ament_target_dependencies(motion_control_node
        rclcpp rcl_interfaces builtin_interfaces geometry_msgs sensor_msgs diagnostic_msgs interfaces)
install(TARGETS motion_control_node DESTINATION lib/${PROJECT_NAME})

if (BUILD_TESTING)
    find_package(ament_cmake_gtest REQUIRED)
    ament_add_gtest(motion_control_test test/motion_control_test.cpp)
    target_link_libraries(motion_control_test motion_control_core)
endif ()

ament_package()
