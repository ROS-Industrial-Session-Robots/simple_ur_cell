cmake_minimum_required(VERSION 3.16)
project(simple_ur_cell_description)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY launch rviz urdf
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
