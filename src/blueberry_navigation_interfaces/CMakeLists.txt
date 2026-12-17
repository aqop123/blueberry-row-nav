cmake_minimum_required(VERSION 3.8)
project(blueberry_navigation_interfaces)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(action_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/LocalizationStatus.msg"
  "msg/RtkFix.msg"
  "msg/MotionCommand.msg"
  "msg/PathSegment.msg"
  "srv/SelectMotionSource.srv"
  "srv/SetInitialHeading.srv"
  "srv/GetGreenhouseMap.srv"
  "srv/PlanPath.srv"
  "action/FollowSegment.action"
  "action/TraverseRow.action"
  "action/GreenhouseNavigate.action"
  DEPENDENCIES std_msgs geometry_msgs action_msgs builtin_interfaces
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
