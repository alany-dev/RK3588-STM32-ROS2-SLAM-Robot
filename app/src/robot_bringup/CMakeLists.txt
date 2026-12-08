cmake_minimum_required(VERSION 3.8)
project(robot_bringup)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch config urdf maps
	DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS scripts/wait_for_sensors.py
	DESTINATION lib/${PROJECT_NAME}
)

ament_package()
