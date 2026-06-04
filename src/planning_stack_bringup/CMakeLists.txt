cmake_minimum_required(VERSION 3.8)
project(planning_stack_bringup)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY launch rviz config
  DESTINATION share/${PROJECT_NAME}
)

install(
  PROGRAMS scripts/carla_world.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()