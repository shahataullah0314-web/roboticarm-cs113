cmake_minimum_required(VERSION 3.8)
project(cs113_arm_description)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY config launch meshes rviz urdf worlds
  DESTINATION share/${PROJECT_NAME}
)

install(
  PROGRAMS scripts/arm_demo.py scripts/cube_task.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
