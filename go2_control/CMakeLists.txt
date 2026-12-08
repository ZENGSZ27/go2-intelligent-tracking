cmake_minimum_required(VERSION 3.8)
project(go2_control)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(go2_interfaces REQUIRED)

add_executable(tracking_controller_node
  src/tracking_controller_node.cpp
)
target_include_directories(tracking_controller_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(tracking_controller_node
  rclcpp
  geometry_msgs
  nav_msgs
  go2_interfaces
)

add_executable(velocity_smoother_node
  src/velocity_smoother_node.cpp
)
target_include_directories(velocity_smoother_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(velocity_smoother_node
  rclcpp
  geometry_msgs
  go2_interfaces
)

install(TARGETS
  tracking_controller_node
  velocity_smoother_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  config
  include
  launch
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(test_tracking_controller test/test_tracking_controller.cpp)
  target_include_directories(test_tracking_controller PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  )

  ament_add_gtest(test_velocity_smoother test/test_velocity_smoother.cpp)
  target_include_directories(test_velocity_smoother PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  )
endif()

ament_package()
