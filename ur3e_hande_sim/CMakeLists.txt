cmake_minimum_required(VERSION 3.8)
project(ur3e_hande_sim)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch models urdf worlds
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS scripts/hande_gripper_server.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
