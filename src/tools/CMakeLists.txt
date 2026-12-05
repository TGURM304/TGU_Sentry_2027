cmake_minimum_required(VERSION 3.16)
project(tools LANGUAGES CXX)

if (NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif ()

find_package(ament_cmake REQUIRED)
find_package(auto_aim REQUIRED)
find_package(Threads REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs calib3d features2d)

add_library(tools_calibration STATIC
        src/camera_calibration/calibration.cpp
        src/camera_calibration/coverage.cpp)
target_compile_features(tools_calibration PUBLIC cxx_std_20)
target_compile_options(tools_calibration PRIVATE -Wall -Wextra -Wpedantic)
target_include_directories(tools_calibration PUBLIC include ${OpenCV_INCLUDE_DIRS})
target_link_libraries(tools_calibration PUBLIC ${OpenCV_LIBS})

add_executable(camera_calibration_node src/camera_calibration_node.cpp)
target_compile_features(camera_calibration_node PRIVATE cxx_std_20)
target_compile_options(camera_calibration_node PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(camera_calibration_node tools_calibration auto_aim::auto_aim_camera Threads::Threads)
ament_target_dependencies(camera_calibration_node rclcpp rcl_interfaces sensor_msgs std_msgs diagnostic_msgs std_srvs)
install(TARGETS camera_calibration_node DESTINATION lib/${PROJECT_NAME})

ament_package()
