cmake_minimum_required(VERSION 3.8)
project(petoi_nav_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(action_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/GridCell.msg"
  "msg/GridPoint.msg"
  "msg/GridState.msg"
  "msg/FieldCalibration.msg"
  "msg/RobotPose2D.msg"
  "msg/NavigationStatus.msg"
  "srv/Calibrate.srv"
  "srv/PlanPath.srv"
  "srv/SetCellState.srv"
  "srv/SetWalls.srv"
  "srv/SetFront.srv"
  "srv/SetRobotPosition.srv"
  "srv/MotionStep.srv"
  "action/NavigateToCell.action"
  "action/MoveToWaypoint.action"
  DEPENDENCIES std_msgs action_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
