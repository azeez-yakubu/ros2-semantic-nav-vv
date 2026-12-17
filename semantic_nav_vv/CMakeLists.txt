cmake_minimum_required(VERSION 3.8)
project(semantic_nav_vv)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(semantic_nav_interfaces REQUIRED)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(launch_testing_ament_cmake REQUIRED)

  ament_add_gtest(test_semantic_safety test/test_semantic_safety.cpp)
  ament_target_dependencies(test_semantic_safety
    rclcpp
    geometry_msgs
    std_msgs
    semantic_nav_interfaces
  )

  add_launch_test(test/test_integration_launch.py)
endif()

install(DIRECTORY worlds launch DESTINATION share/${PROJECT_NAME})

ament_package()
