cmake_minimum_required(VERSION 3.8)
project(robot_observability)

if(NOT CMAKE_CXX_STANDARD)
	set(CMAKE_CXX_STANDARD 17)
	set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
	add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(diagnostic_updater REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rosgraph_msgs REQUIRED)

add_executable(diagnostics_node src/diagnostics_node.cpp)
target_include_directories(diagnostics_node PUBLIC
	$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
	$<INSTALL_INTERFACE:include>)
ament_target_dependencies(diagnostics_node
	rclcpp
	diagnostic_msgs
	diagnostic_updater
	sensor_msgs
	nav_msgs
	geometry_msgs
	rosgraph_msgs)

install(TARGETS diagnostics_node
	DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config
	DESTINATION share/${PROJECT_NAME})
install(DIRECTORY include/
	DESTINATION include)

ament_export_include_directories(include)
ament_export_dependencies(rclcpp diagnostic_updater)

if(BUILD_TESTING)
	find_package(ament_cmake_pytest REQUIRED)
	ament_add_pytest_test(test_observability_contract test/test_observability_contract.py)
endif()

ament_package()
