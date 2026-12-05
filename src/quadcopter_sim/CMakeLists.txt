cmake_minimum_required(VERSION 3.16)
project(quadcopter_sim)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY config launch models worlds
  DESTINATION share/${PROJECT_NAME}
)

install(
  PROGRAMS scripts/quad_teleop.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME quad_teleop
)

ament_environment_hooks("env_hooks/${PROJECT_NAME}.dsv.in")
ament_environment_hooks("env_hooks/${PROJECT_NAME}.sh.in")

ament_package()
