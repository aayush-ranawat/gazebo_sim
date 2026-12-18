cmake_minimum_required(VERSION 3.10)
project(quick_sim)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch worlds urdf meshes config
  DESTINATION share/${PROJECT_NAME})

install(PROGRAMS scripts/ackermann_to_twist.py
  DESTINATION lib/${PROJECT_NAME})

ament_package()
