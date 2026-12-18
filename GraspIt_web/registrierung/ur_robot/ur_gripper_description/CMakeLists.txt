cmake_minimum_required(VERSION 3.8)
project(ur_gripper_description)

find_package(ament_cmake REQUIRED)
install(DIRECTORY
  urdf
  config
  launch
  srdf
  rviz
  DESTINATION share/${PROJECT_NAME}
)
ament_package()
