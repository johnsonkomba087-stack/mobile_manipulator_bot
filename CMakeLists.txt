cmake_minimum_required(VERSION 3.8)
project(mobile_manipulator_bot)

find_package(ament_cmake REQUIRED)

install(DIRECTORY urdf config launch worlds models results
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/mobile_pick_deliver.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
