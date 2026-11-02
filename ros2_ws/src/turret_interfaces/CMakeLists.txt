cmake_minimum_required(VERSION 3.8)
project(turret_interfaces)

# Message packages must be ament_cmake: rosidl generates the C++ and Python
# bindings for each .msg at build time. All our node packages are ament_python.

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/TargetLocation.msg"
  "msg/AimCommand.msg"
  "msg/TurretCommand.msg"
  "srv/Fire.srv"
  DEPENDENCIES std_msgs geometry_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
