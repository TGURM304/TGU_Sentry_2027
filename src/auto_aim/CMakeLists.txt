cmake_minimum_required(VERSION 3.16)
project(auto_aim LANGUAGES CXX)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(Threads REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgcodecs imgproc dnn)
find_package(OpenVINO REQUIRED COMPONENTS Runtime)
if(NOT OpenVINO_GLIBCXX_USE_CXX11_ABI STREQUAL "1")
    message(FATAL_ERROR "Use the OpenVINO C++ runtime for Ubuntu 24, compatible with ROS 2 and OpenCV")
endif()
find_package(yaml-cpp REQUIRED)
if (NOT CMAKE_SYSTEM_PROCESSOR MATCHES "^(x86_64|AMD64|amd64)$")
    message(FATAL_ERROR "The bundled camera SDK currently supports x86_64 only")
endif ()

set(camera_sdk_dir "${CMAKE_CURRENT_SOURCE_DIR}/vendor/hikrobot")
add_library(auto_aim_camera SHARED src/camera/camera.cpp)
target_compile_features(auto_aim_camera PUBLIC cxx_std_20)
target_compile_options(auto_aim_camera PRIVATE -Wall -Wextra -Wpedantic)
target_include_directories(auto_aim_camera PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:include>
        ${OpenCV_INCLUDE_DIRS}
        PRIVATE "${camera_sdk_dir}/include")
target_link_libraries(auto_aim_camera PUBLIC ${OpenCV_LIBS}
        PRIVATE "${camera_sdk_dir}/lib/x86_64/libMvCameraControl.so")
set_target_properties(auto_aim_camera PROPERTIES
        INSTALL_RPATH "$ORIGIN/auto_aim/hikrobot")

install(TARGETS auto_aim_camera EXPORT export_auto_aim_camera
        ARCHIVE DESTINATION lib LIBRARY DESTINATION lib)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY "${camera_sdk_dir}/lib/x86_64/"
        DESTINATION lib/auto_aim/hikrobot)
install(DIRECTORY "${camera_sdk_dir}/license/"
        DESTINATION share/${PROJECT_NAME}/vendor/hikrobot/license)

# SDK 动态加载传输库和图像转换库
file(WRITE "${CMAKE_CURRENT_BINARY_DIR}/camera_sdk.dsv"
        "prepend-non-duplicate;LD_LIBRARY_PATH;lib/auto_aim/hikrobot\n")
ament_environment_hooks("${CMAKE_CURRENT_BINARY_DIR}/camera_sdk.dsv")
ament_export_targets(export_auto_aim_camera HAS_LIBRARY_TARGET)
add_library(auto_aim_detector SHARED
        src/detector/detector.cpp
        src/detector/neural_detector.cpp)
target_compile_features(auto_aim_detector PUBLIC cxx_std_20)
target_compile_options(auto_aim_detector PRIVATE -Wall -Wextra -Wpedantic)
target_include_directories(auto_aim_detector PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:include>
        ${OpenCV_INCLUDE_DIRS})
target_link_libraries(auto_aim_detector PUBLIC ${OpenCV_LIBS} openvino::runtime
        PRIVATE yaml-cpp::yaml-cpp)
set_target_properties(auto_aim_detector PROPERTIES INSTALL_RPATH_USE_LINK_PATH TRUE)
install(TARGETS auto_aim_detector EXPORT export_auto_aim_detector
        ARCHIVE DESTINATION lib LIBRARY DESTINATION lib)
ament_export_targets(export_auto_aim_detector HAS_LIBRARY_TARGET)
ament_export_dependencies(OpenCV OpenVINO)
add_executable(camera_node src/camera_node.cpp)
target_compile_features(camera_node PRIVATE cxx_std_20)
target_compile_options(camera_node PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(camera_node auto_aim_camera Threads::Threads)
ament_target_dependencies(camera_node rclcpp rcl_interfaces sensor_msgs diagnostic_msgs std_msgs)
install(TARGETS camera_node DESTINATION lib/${PROJECT_NAME})

add_executable(auto_aim_node src/auto_aim_node.cpp)
target_compile_features(auto_aim_node PRIVATE cxx_std_20)
target_compile_options(auto_aim_node PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(auto_aim_node auto_aim_camera auto_aim_detector Threads::Threads)
ament_target_dependencies(auto_aim_node rclcpp rcl_interfaces sensor_msgs diagnostic_msgs std_msgs)
install(TARGETS auto_aim_node DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
    find_package(ament_cmake_gtest REQUIRED)
    ament_add_gtest(detector_test test/detector_test.cpp)
    target_link_libraries(detector_test auto_aim_detector)
endif()

ament_package()
