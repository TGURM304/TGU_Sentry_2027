cmake_minimum_required(VERSION 3.16)
project(motion_control LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(interfaces REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(urdf REQUIRED)

add_library(motion_control_core src/motion_control.cpp)
target_compile_options(motion_control_core PRIVATE -Wall -Wextra -Wpedantic)
ament_target_dependencies(motion_control_core urdf)
target_include_directories(motion_control_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
install(DIRECTORY include/ DESTINATION include)
install(TARGETS motion_control_core EXPORT export_motion_control_core
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib)
ament_export_targets(export_motion_control_core HAS_LIBRARY_TARGET)
ament_export_dependencies(urdf)

add_executable(motion_control_node src/motion_control_node.cpp)
target_compile_options(motion_control_node PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(motion_control_node motion_control_core)
ament_target_dependencies(motion_control_node
  rclcpp rcl_interfaces builtin_interfaces geometry_msgs diagnostic_msgs interfaces sensor_msgs trajectory_msgs std_srvs)
install(TARGETS motion_control_node DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(motion_control_test test/motion_control_test.cpp)
  target_link_libraries(motion_control_test motion_control_core)
  ament_target_dependencies(motion_control_test urdf)
endif()

ament_package()
