cmake_minimum_required(VERSION 3.8)
project(go2_simulation)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(go2_interfaces REQUIRED)
find_package(gazebo REQUIRED)
find_package(gazebo_ros REQUIRED)

include_directories(include)

add_library(go2_gazebo_monotonic_clock SHARED src/gazebo_monotonic_clock.cpp)
target_include_directories(go2_gazebo_monotonic_clock SYSTEM PRIVATE ${GAZEBO_INCLUDE_DIRS})
target_link_libraries(go2_gazebo_monotonic_clock gazebo_common)
install(TARGETS go2_gazebo_monotonic_clock LIBRARY DESTINATION lib)

add_library(go2_gazebo_v2_model_evidence SHARED src/gazebo_v2_model_evidence.cpp)
target_compile_features(go2_gazebo_v2_model_evidence PRIVATE cxx_std_17)
target_include_directories(go2_gazebo_v2_model_evidence SYSTEM PRIVATE ${GAZEBO_INCLUDE_DIRS})
target_link_libraries(go2_gazebo_v2_model_evidence gazebo_physics gazebo_common)
ament_target_dependencies(go2_gazebo_v2_model_evidence gazebo_ros rclcpp go2_interfaces geometry_msgs)
install(TARGETS go2_gazebo_v2_model_evidence LIBRARY DESTINATION lib)

add_executable(sim_motion_adapter
  src/sim_motion_adapter_node.cpp
)
target_include_directories(sim_motion_adapter PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(sim_motion_adapter
  rclcpp
  geometry_msgs
  nav_msgs
  std_msgs
  go2_interfaces
)

install(TARGETS
  sim_motion_adapter
  DESTINATION lib/${PROJECT_NAME}
)

ament_python_install_package(${PROJECT_NAME})

install(PROGRAMS scripts/v2_scenario_controller.py
  DESTINATION lib/${PROJECT_NAME} RENAME v2_scenario_controller)

install(PROGRAMS
  scripts/sim_state_adapter.py
  scripts/target_actor_controller.py
  scripts/dynamic_obstacle_manager.py
  scripts/mujoco_adapter_node.py
  DESTINATION lib/${PROJECT_NAME}
)

# Install extension-less symlinks/wrappers? No, install clean aliases too if invoked without .py
install(PROGRAMS
  scripts/sim_state_adapter.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME sim_state_adapter
)
install(PROGRAMS
  scripts/target_actor_controller.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME target_actor_controller
)
install(PROGRAMS
  scripts/dynamic_obstacle_manager.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME dynamic_obstacle_manager
)
install(PROGRAMS
  scripts/mujoco_adapter_node.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME mujoco_adapter_node
)

install(DIRECTORY
  config
  launch
  worlds
  include
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_motion_smoother test/test_motion_smoother.cpp)
  ament_add_gtest(test_gazebo_clock test/test_gazebo_clock.cpp
    ENV "LD_PRELOAD=$<TARGET_FILE:go2_gazebo_monotonic_clock>")
  target_include_directories(test_gazebo_clock SYSTEM PRIVATE ${GAZEBO_INCLUDE_DIRS})
  target_link_libraries(test_gazebo_clock gazebo_common)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_simulation_math test/test_simulation_math.py)
endif()

ament_package()
