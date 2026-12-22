cmake_minimum_required(VERSION 3.10)
project(meca500_bringup)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_launch_settings test/test_launch_settings.py)

  find_package(launch_testing_ament_cmake REQUIRED)
  add_launch_test(test/test_mock_pipeline.py TIMEOUT 120)
  add_launch_test(test/test_simulation_launch.py TIMEOUT 120)
  add_launch_test(test/test_simulation_feedback.py TIMEOUT 120)
endif()

ament_package()
