cmake_minimum_required(VERSION 3.8)
project(line_follower_sim)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch worlds config
  DESTINATION share/${PROJECT_NAME}
)

install(FILES scripts/track.py
  DESTINATION share/${PROJECT_NAME}/scripts
)

install(PROGRAMS scripts/make_track.py scripts/run_tests.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
