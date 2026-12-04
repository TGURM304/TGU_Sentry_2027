
cmake_minimum_required(VERSION 3.16)
project(host_comm LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(ament_cmake REQUIRED)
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

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(receiver_test test/receiver_test.cc)
  target_link_libraries(receiver_test host_comm)
endif()
ament_package()
