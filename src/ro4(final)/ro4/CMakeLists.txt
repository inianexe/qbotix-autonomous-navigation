cmake_minimum_required(VERSION 3.8)
project(irc_rover_final_description)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY rover_final_assembly_urdf
  DESTINATION share/${PROJECT_NAME}
)

install(
  FILES rover.rviz rover_teleop.rviz
  DESTINATION share/${PROJECT_NAME}
)

install(
  FILES display_rover.launch.py display_rover_teleop.launch.py
  DESTINATION share/${PROJECT_NAME}/launch
)

ament_package()
