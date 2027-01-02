
cmake_minimum_required(VERSION 3.16)
project(host_comm LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(interfaces REQUIRED)
find_package(builtin_interfaces REQUIRED)
add_library(host_comm STATIC src/host_comm.cpp src/host_serial.cpp)
target_compile_features(host_comm PUBLIC cxx_std_20)
target_compile_options(host_comm PRIVATE -Wall -Wextra -Wpedantic)
target_include_directories(host_comm PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:include>)
install(DIRECTORY include/ DESTINATION include)
install(TARGETS host_comm EXPORT export_host_comm
        ARCHIVE DESTINATION lib LIBRARY DESTINATION lib)
ament_export_targets(export_host_comm HAS_LIBRARY_TARGET)

add_library(imu_transform STATIC src/imu_transform.cpp)
target_compile_features(imu_transform PUBLIC cxx_std_20)
target_include_directories(imu_transform PUBLIC src)
ament_target_dependencies(imu_transform sensor_msgs tf2)

add_executable(host_comm_node src/host_comm_node.cpp)
target_link_libraries(host_comm_node host_comm imu_transform)
target_compile_options(host_comm_node PRIVATE -Wall -Wextra -Wpedantic)
ament_target_dependencies(host_comm_node rclcpp rcl_interfaces sensor_msgs diagnostic_msgs interfaces builtin_interfaces)
install(TARGETS host_comm_node DESTINATION lib/${PROJECT_NAME})

if (BUILD_TESTING)
    find_package(ament_cmake_pytest REQUIRED)
    find_package(ament_cmake_gtest REQUIRED)
    ament_add_gtest(imu_transform_test test/imu_transform_test.cpp)
    target_link_libraries(imu_transform_test imu_transform)
    ament_add_gtest(receiver_test test/receiver_test.cpp)
    target_link_libraries(receiver_test host_comm)
    ament_add_pytest_test(host_comm_node_test test/host_comm_node_test.py
            ENV ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_DOMAIN_ID=172
            HOST_COMM_TEST_EXECUTABLE=$<TARGET_FILE:host_comm_node>
            TIMEOUT 60)
endif ()
ament_package()
