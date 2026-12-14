cmake_minimum_required(VERSION 3.16)
project(sparrow_traverse_ros LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(action_msgs REQUIRED)  # needed by rosidl for .action files (ships with ROS core)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(nav2_core REQUIRED)
find_package(nav2_util REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(pluginlib REQUIRED)
find_package(sparrow_traverse_core REQUIRED)  # header-only, no ROS, no GDAL

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/PlanningStats.msg"
  "msg/TraverseGoal.msg"
  "action/Traverse.action"
  DEPENDENCIES std_msgs action_msgs)

add_library(sparrow_traverse_planner SHARED src/traverse_planner_plugin.cpp)
target_include_directories(sparrow_traverse_planner PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(sparrow_traverse_planner PUBLIC sparrow_traverse::core)
ament_target_dependencies(sparrow_traverse_planner
  rclcpp rclcpp_lifecycle nav2_core nav2_util nav2_costmap_2d nav_msgs geometry_msgs std_msgs tf2_ros pluginlib)
rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} rosidl_typesupport_cpp)
target_link_libraries(sparrow_traverse_planner PUBLIC "${cpp_typesupport_target}")

pluginlib_export_plugin_description_file(nav2_core sparrow_traverse_plugin.xml)

install(TARGETS sparrow_traverse_planner LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY params DESTINATION share/${PROJECT_NAME})

ament_export_include_directories(include)
ament_export_libraries(sparrow_traverse_planner)
ament_export_dependencies(rosidl_default_runtime nav2_core)
ament_package()
