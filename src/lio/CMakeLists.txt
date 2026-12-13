cmake_minimum_required(VERSION 3.16)
project(lio LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(OpenMP REQUIRED)
find_path(NANOFLANN_INCLUDE_DIR nanoflann.hpp HINTS "$ENV{HOME}/.local/zlio/include" REQUIRED)

# 算法提取自东北大学 T-DT 的 mozihe/Z-Localization
# 上游版本 76e126328b670adc92981d9b4900cc059a6f2343，许可证见 LICENSE
file(GLOB zlio_sources CONFIGURE_DEPENDS src/zlio/*.cpp)
add_library(zlio STATIC ${zlio_sources})
target_compile_features(zlio PUBLIC cxx_std_20)
target_include_directories(zlio PUBLIC include PRIVATE ${NANOFLANN_INCLUDE_DIR})
target_link_libraries(zlio PUBLIC Eigen3::Eigen PRIVATE yaml-cpp OpenMP::OpenMP_CXX)
target_compile_options(zlio PRIVATE $<$<NOT:$<CONFIG:Debug>>:-O3>)

add_executable(lio_node src/lio_node.cpp src/ros/conversion.cpp)
target_link_libraries(lio_node zlio)
ament_target_dependencies(lio_node rclcpp sensor_msgs std_msgs nav_msgs geometry_msgs
        builtin_interfaces tf2_ros)
install(TARGETS lio_node DESTINATION lib/${PROJECT_NAME})
install(FILES LICENSE DESTINATION share/${PROJECT_NAME})
ament_package()
