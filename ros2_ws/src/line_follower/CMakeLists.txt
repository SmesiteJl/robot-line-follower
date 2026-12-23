cmake_minimum_required(VERSION 3.8)
project(line_follower)

find_package(ament_cmake REQUIRED)

install(PROGRAMS scripts/line_follower.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
