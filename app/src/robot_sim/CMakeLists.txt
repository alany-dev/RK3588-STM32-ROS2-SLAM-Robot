cmake_minimum_required(VERSION 3.8)
project(robot_sim)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch config worlds rviz DESTINATION share/${PROJECT_NAME})
install(FILES urdf/robot_sim.xacro urdf/robot.gazebo
  DESTINATION share/${PROJECT_NAME}/urdf)

ament_package()
