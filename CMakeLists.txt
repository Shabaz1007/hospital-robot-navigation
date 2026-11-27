cmake_minimum_required(VERSION 3.8)
project(hospital_robot_gazebo)
find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch maps urdf worlds docs tools
  DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/moving_visitor.py scripts/hospital_mission.py
  DESTINATION lib/${PROJECT_NAME})

ament_package()
