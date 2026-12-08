cmake_minimum_required(VERSION 3.8)
project(robot_sim)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

# 云台指令节点：ROS2 话题 -> 限幅/平滑 -> 桥接到 Gazebo
add_executable(gimbal_cmd_node src/gimbal_cmd_node.cpp)
ament_target_dependencies(gimbal_cmd_node rclcpp std_msgs)

# 里程计整理节点：修正 frame_id 并广播 odom -> base_footprint
add_executable(odom_tf_node src/odom_tf_node.cpp)
ament_target_dependencies(odom_tf_node rclcpp nav_msgs geometry_msgs tf2_ros)

install(TARGETS gimbal_cmd_node odom_tf_node
	DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY urdf launch config worlds
	DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
	find_package(ament_cmake_pytest REQUIRED)
	ament_add_pytest_test(test_sim_contract test/test_sim_contract.py)
endif()

ament_package()
