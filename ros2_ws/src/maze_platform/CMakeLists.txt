cmake_minimum_required(VERSION 3.8)
project(maze_platform)
find_package(ament_cmake REQUIRED)
install(
  DIRECTORY urdf launch worlds rviz materials scripts config
  DESTINATION share/${PROJECT_NAME}
)
ament_package()
