cmake_minimum_required(VERSION 3.8)
project(robot_can_gateway)

if(NOT CMAKE_CXX_STANDARD)
	set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
	add_compile_options(-Wall -Wextra)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(Threads REQUIRED)
# tf2/tf2_ros removed — TF now published by EKF (robot_localization)

# ---- Service interfaces (calibration command) ---------------------
rosidl_generate_interfaces(${PROJECT_NAME}
	"srv/CalibCommand.srv"
	"srv/MotionTestLease.srv"
)

# ---- Library: can_gateway_core ------------------------------------
add_library(can_gateway_core SHARED
	src/can_interface.cpp
	src/can_protocol.cpp
	src/kinematics.cpp
)
target_include_directories(can_gateway_core
	PUBLIC
		$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
		$<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)
target_link_libraries(can_gateway_core
	rclcpp::rclcpp
	Threads::Threads
)

# ---- Executable: can_gateway_node ---------------------------------
add_executable(can_gateway_node
	src/can_gateway_node.cpp
)
ament_target_dependencies(can_gateway_node
	rclcpp
	geometry_msgs
	sensor_msgs
	nav_msgs
	diagnostic_msgs
	std_msgs
	rcl_interfaces
)
rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} rosidl_typesupport_cpp)
target_link_libraries(can_gateway_node
	can_gateway_core
	"${cpp_typesupport_target}"
	Threads::Threads
)

# ---- Install rules -------------------------------------------------
install(TARGETS
	can_gateway_core
	can_gateway_node
	ARCHIVE DESTINATION lib
	LIBRARY DESTINATION lib
	RUNTIME DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY include/
	DESTINATION include/${PROJECT_NAME}
)

if(BUILD_TESTING)
	find_package(ament_lint_auto REQUIRED)
	ament_lint_auto_find_test_dependencies()

	add_executable(test_can_protocol test/test_can_protocol.cpp)
	target_link_libraries(test_can_protocol can_gateway_core)
	add_test(NAME can_protocol COMMAND test_can_protocol)
	add_executable(test_motion_test_lease test/test_motion_test_lease.cpp)
	target_link_libraries(test_motion_test_lease can_gateway_core)
	add_test(NAME motion_test_lease COMMAND test_motion_test_lease)
endif()

ament_export_dependencies(rosidl_default_runtime)
ament_package()
