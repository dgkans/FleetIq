cmake_minimum_required(VERSION 3.22)
project(warehouse_msgs)
find_package(ament_cmake REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(rosidl_default_generators REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  msg/Heartbeat.msg msg/ZoneState.msg msg/FleetEvent.msg srv/ZoneCommand.srv srv/AssignJob.srv
  srv/ExecuteLeg.srv srv/Mission.srv msg/Schedule.msg
  DEPENDENCIES builtin_interfaces)
ament_export_dependencies(rosidl_default_runtime)
ament_package()
