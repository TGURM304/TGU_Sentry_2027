cmake_minimum_required(VERSION 3.8)
project(interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
        "msg/ConnectionState.msg"
        "msg/LioStatus.msg"
        "msg/GimbalAngleRequest.msg"
        "msg/MotionRequest.msg"
        "msg/ArmorPose.msg"
        "msg/ArmorPoseArray.msg"
        "msg/TrackedTarget.msg"
        "msg/TrackedTargetArray.msg"
        "msg/AimSolution.msg"
        "srv/SaveMap.srv"
        DEPENDENCIES std_msgs geometry_msgs builtin_interfaces)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
