
cmake_minimum_required(VERSION 3.16)
project(host_comm LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(interfaces REQUIRED)
find_package(builtin_interfaces REQUIRED)
add_library(host_comm src/host_comm.cc src/host_serial.cc)
target_compile_features(host_comm PUBLIC cxx_std_20)
target_compile_options(host_comm PRIVATE -Wall -Wextra -Wpedantic)
target_include_directories(host_comm PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(TARGETS host_comm EXPORT export_host_comm
        ARCHIVE DESTINATION lib LIBRARY DESTINATION lib)
ament_export_targets(export_host_comm HAS_LIBRARY_TARGET)

add_executable(host_comm_node src/host_comm_node.cc)
target_link_libraries(host_comm_node host_comm)
target_compile_options(host_comm_node PRIVATE -Wall -Wextra -Wpedantic)
ament_target_dependencies(host_comm_node rclcpp rcl_interfaces sensor_msgs diagnostic_msgs interfaces builtin_interfaces)
install(TARGETS host_comm_node DESTINATION lib/${PROJECT_NAME})

if (BUILD_TESTING)
    find_package(ament_cmake_pytest REQUIRED)
    find_package(ament_cmake_gtest REQUIRED)
    ament_add_gtest(receiver_test test/receiver_test.cc)
    target_link_libraries(receiver_test host_comm)
    ament_add_pytest_test(host_comm_node_test test/host_comm_node_test.py
            ENV ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_DOMAIN_ID=172
            HOST_COMM_TEST_EXECUTABLE=$<TARGET_FILE:host_comm_node>
            TIMEOUT 60)
endif ()
ament_package()
