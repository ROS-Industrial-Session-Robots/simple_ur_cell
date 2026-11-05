cmake_minimum_required(VERSION 3.16)
project(simple_ur_cell_gazebo)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY config launch models rviz urdf worlds
  DESTINATION share/${PROJECT_NAME}
)

install(
  PROGRAMS
    scripts/egu50_gripper_server.py
    scripts/vacuum_gripper_server.py
    scripts/spawn_fruits.py
    scripts/test_pick_and_place.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
