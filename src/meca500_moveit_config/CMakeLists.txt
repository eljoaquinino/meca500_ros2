cmake_minimum_required(VERSION 3.10)
project(meca500_moveit_config)

find_package(ament_cmake REQUIRED)

# Phase 1 skeleton: no installed content yet.

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
