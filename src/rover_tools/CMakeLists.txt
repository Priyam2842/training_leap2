cmake_minimum_required(VERSION 3.8)
project(rover_tools)
find_package(ament_cmake REQUIRED)
install(DIRECTORY config DESTINATION share/${PROJECT_NAME}/)
install(PROGRAMS
  scripts/trajectory_evaluator.py
  scripts/drive_pattern.py
  scripts/drive_route.py
  scripts/plot_trajectory.py
  DESTINATION lib/${PROJECT_NAME})
ament_package()
