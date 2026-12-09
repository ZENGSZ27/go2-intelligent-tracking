cmake_minimum_required(VERSION 3.8)
project(go2_navigation)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(go2_interfaces REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)

add_executable(local_planner_node
  src/local_planner_node.cpp
)
target_compile_features(local_planner_node PRIVATE cxx_std_17)
target_include_directories(local_planner_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(local_planner_node
  rclcpp
  geometry_msgs
  nav_msgs
  sensor_msgs
  std_msgs
  go2_interfaces
  tf2
  tf2_ros
)

install(TARGETS
  local_planner_node
  DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/dynamic_obstacle_costmap_bridge.py
  scripts/nav2_goal_bridge.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  behavior_trees
  config
  include
  launch
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_go2_navigation test/test_go2_navigation.cpp)
  target_include_directories(test_go2_navigation PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  )

  ament_add_gtest(test_sealed_corridor test/test_sealed_corridor.cpp)
  target_include_directories(test_sealed_corridor PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include
  )

  ament_add_gtest(test_barrier_cloud_witness test/test_barrier_cloud_witness.cpp)
  target_include_directories(test_barrier_cloud_witness PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include
  )

  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_nav2_configs_and_bridges test/test_nav2_configs_and_bridges.py)
endif()

ament_package()
