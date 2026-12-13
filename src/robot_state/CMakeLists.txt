cmake_minimum_required(VERSION 3.16)
project(robot_state LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(interfaces REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)

add_library(robot_state_buffer INTERFACE)
target_compile_features(robot_state_buffer INTERFACE cxx_std_20)
target_include_directories(robot_state_buffer INTERFACE
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:include>)
install(TARGETS robot_state_buffer EXPORT export_robot_state_buffer)
install(DIRECTORY include/ DESTINATION include)
ament_export_targets(export_robot_state_buffer HAS_LIBRARY_TARGET)

add_library(robot_state_imu_transform STATIC src/imu_transform.cpp)
target_compile_features(robot_state_imu_transform PUBLIC cxx_std_20)
target_compile_options(robot_state_imu_transform PRIVATE -Wall -Wextra -Wpedantic)
target_include_directories(robot_state_imu_transform PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:include>)
ament_target_dependencies(robot_state_imu_transform sensor_msgs tf2)
install(TARGETS robot_state_imu_transform EXPORT export_robot_state_imu_transform
        ARCHIVE DESTINATION lib LIBRARY DESTINATION lib)
ament_export_targets(export_robot_state_imu_transform HAS_LIBRARY_TARGET)
ament_export_dependencies(sensor_msgs tf2)

add_executable(robot_state_node src/robot_state_node.cpp)
target_compile_features(robot_state_node PRIVATE cxx_std_20)
target_compile_options(robot_state_node PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(robot_state_node robot_state_buffer robot_state_imu_transform)
ament_target_dependencies(robot_state_node rclcpp rcl_interfaces sensor_msgs diagnostic_msgs
        interfaces nav_msgs geometry_msgs std_msgs)
install(TARGETS robot_state_node DESTINATION lib/${PROJECT_NAME})

if (BUILD_TESTING)
    find_package(ament_cmake_gtest REQUIRED)
    find_package(ament_cmake_pytest REQUIRED)
    ament_add_gtest(state_buffer_test test/state_buffer_test.cpp)
    target_link_libraries(state_buffer_test robot_state_buffer)
    ament_add_gtest(imu_transform_test test/imu_transform_test.cpp)
    target_link_libraries(imu_transform_test robot_state_imu_transform)
    ament_add_pytest_test(robot_state_node_test test/robot_state_node_test.py
            ENV ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_DOMAIN_ID=173
            ROBOT_STATE_TEST_EXECUTABLE=$<TARGET_FILE:robot_state_node>
            TIMEOUT 60)
endif ()

ament_package()
