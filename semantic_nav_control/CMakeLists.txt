cmake_minimum_required(VERSION 3.8)
project(semantic_nav_control)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(pluginlib REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(semantic_nav_interfaces REQUIRED)

add_library(semantic_costmap_layer SHARED src/semantic_costmap_layer.cpp)
ament_target_dependencies(semantic_costmap_layer
  rclcpp
  nav2_costmap_2d
  pluginlib
  semantic_nav_interfaces
)

add_executable(semantic_safety_supervisor src/semantic_safety_supervisor.cpp)
ament_target_dependencies(semantic_safety_supervisor
  rclcpp
  geometry_msgs
  std_msgs
  semantic_nav_interfaces
)

pluginlib_export_plugin_description_file(nav2_costmap_2d costmap_plugins.xml)

install(TARGETS semantic_costmap_layer
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(TARGETS semantic_safety_supervisor
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY config behavior_trees rviz launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
