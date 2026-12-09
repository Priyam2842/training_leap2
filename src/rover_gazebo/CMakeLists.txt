cmake_minimum_required(VERSION 3.8)
project(rover_gazebo)
find_package(ament_cmake REQUIRED)
install(DIRECTORY config launch models worlds DESTINATION share/${PROJECT_NAME}/)
install(PROGRAMS
  scripts/wheel_encoder_sim.py
  scripts/rocker_differential.py
  DESTINATION lib/${PROJECT_NAME})
ament_package()
