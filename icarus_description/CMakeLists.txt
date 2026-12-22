cmake_minimum_required(VERSION 3.16)
project(icarus_description)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY config launch meshes mujoco ros2_control rviz spec urdf
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
