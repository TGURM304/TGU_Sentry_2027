cmake_minimum_required(VERSION 3.16)
project(world_model)

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
set(deps geometry_msgs grid_map_core grid_map_msgs grid_map_ros message_filters
         nav_msgs rclcpp sensor_msgs std_msgs urdf)
foreach(dep IN LISTS deps)
    find_package(${dep} REQUIRED)
endforeach()

add_library(occupancy STATIC src/observation.cpp src/occupancy.cpp src/world_model.cpp)
target_compile_features(occupancy PUBLIC cxx_std_20)
target_include_directories(occupancy PUBLIC include)
target_link_libraries(occupancy PUBLIC Eigen3::Eigen)
ament_target_dependencies(occupancy PUBLIC grid_map_core)

add_executable(world_model_node src/world_model_node.cpp)
target_link_libraries(world_model_node PRIVATE occupancy)
ament_target_dependencies(world_model_node PUBLIC ${deps})
install(TARGETS world_model_node DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
    find_package(ament_cmake_gtest REQUIRED)
    ament_add_gtest(test_occupancy test/test_occupancy.cpp)
    target_link_libraries(test_occupancy occupancy)
    ament_target_dependencies(test_occupancy grid_map_ros)
endif()

ament_package()
