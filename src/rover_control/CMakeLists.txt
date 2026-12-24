cmake_minimum_required(VERSION 3.10)
project(rover_control)

find_package(ament_cmake REQUIRED)

install(DIRECTORY
  config
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/controller_relay.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
