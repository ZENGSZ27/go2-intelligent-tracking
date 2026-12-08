cmake_minimum_required(VERSION 3.8)
project(go2_bringup)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY
    config
    launch
    rviz
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  set(ENV{PYTEST_ADDOPTS} "-p no:anyio")
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_bringup_bindings test/test_bringup_bindings.py)
endif()

ament_package()
