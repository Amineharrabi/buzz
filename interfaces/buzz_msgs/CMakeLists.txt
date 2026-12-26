cmake_minimum_required(VERSION 3.22)
project(buzz_msgs)
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/FlightStatus.msg" "msg/VisionStatus.msg" "msg/PilotRequest.msg" "msg/Scan.msg"
  "msg/Operator.msg" "msg/Marker.msg")
ament_export_dependencies(rosidl_default_runtime)
ament_package()
