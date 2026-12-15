cmake_minimum_required(VERSION 3.10)
project(nmsi_lab)

find_package(ament_cmake REQUIRED)

install(PROGRAMS
  src/record.py
  src/run_cnn.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  launch
  world
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
