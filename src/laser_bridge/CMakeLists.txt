cmake_minimum_required(VERSION 3.8)
project(laser_bridge)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -O3)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(laser_geometry REQUIRED)
find_package(message_filters REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_sensor_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(PCL REQUIRED COMPONENTS common)
find_package(nlohmann_json REQUIRED)
find_package(Threads REQUIRED)

add_executable(laser_bridge_node src/laser_bridge_node.cpp)
ament_target_dependencies(laser_bridge_node
  rclcpp
  sensor_msgs
  nlohmann_json
)
target_link_libraries(laser_bridge_node Threads::Threads)

add_executable(dual_lidar_fusion_node src/dual_lidar_fusion_node.cpp)
ament_target_dependencies(dual_lidar_fusion_node
  rclcpp
  sensor_msgs
  std_msgs
  geometry_msgs
  laser_geometry
  message_filters
  tf2
  tf2_ros
  tf2_sensor_msgs
  pcl_conversions
)
target_include_directories(dual_lidar_fusion_node PRIVATE ${PCL_INCLUDE_DIRS})
target_link_libraries(dual_lidar_fusion_node ${PCL_LIBRARIES})

install(TARGETS
  laser_bridge_node
  dual_lidar_fusion_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  config
  launch
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_fusion_smoke test/test_fusion_smoke.py)
  ament_add_pytest_test(test_bridge_protocol test/test_bridge_protocol.py)
endif()

ament_package()