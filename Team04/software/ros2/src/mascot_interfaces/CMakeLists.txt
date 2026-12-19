cmake_minimum_required(VERSION 3.8)
project(mascot_interfaces)
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME} "msg/Object.msg" "msg/Objects.msg" "msg/TrainPlan.msg" "msg/TrainStatus.msg" "action/Dock.action" "action/Undock.action" "action/LoadBox.action" "action/Unload.action"
  "msg/SkillCode.msg"
  DEPENDENCIES action_msgs std_msgs builtin_interfaces geometry_msgs)
ament_export_dependencies(rosidl_default_runtime)
ament_package()
