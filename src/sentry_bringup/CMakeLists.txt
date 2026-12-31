cmake_minimum_required(VERSION 3.16)
project(sentry_bringup LANGUAGES NONE)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch/ DESTINATION share/${PROJECT_NAME}/launch
        FILES_MATCHING PATTERN "*.py")
install(FILES config/sentry.yaml config/lio.yaml config/camera_calibration.yaml
        DESTINATION share/${PROJECT_NAME}/config)
install(DIRECTORY models DESTINATION share/${PROJECT_NAME})
install(DIRECTORY urdf DESTINATION share/${PROJECT_NAME})
install(DIRECTORY maps DESTINATION share/${PROJECT_NAME} OPTIONAL)

if (BUILD_TESTING)
    find_package(Python3 REQUIRED COMPONENTS Interpreter)
    enable_testing()
    add_test(NAME launch_utils_test
            COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_launch_utils.py)
endif ()

ament_package()
