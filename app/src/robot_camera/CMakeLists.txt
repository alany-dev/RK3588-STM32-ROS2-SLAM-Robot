cmake_minimum_required(VERSION 3.8)
project(robot_camera)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(camera_info_manager REQUIRED)
find_package(yaml-cpp REQUIRED)

add_executable(camera_node src/camera_node.cpp)
target_include_directories(camera_node PRIVATE /usr/include/rga)
target_link_libraries(camera_node rclcpp::rclcpp ${sensor_msgs_TARGETS}
  camera_info_manager::camera_info_manager rga)

add_executable(mpu6050_node src/mpu6050_node.cpp)
target_link_libraries(mpu6050_node rclcpp::rclcpp ${sensor_msgs_TARGETS} yaml-cpp)

install(TARGETS camera_node mpu6050_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})
install(PROGRAMS tools/calibrate_camera.py tools/calibrate_imu.py
  tools/calibrate_camera_imu.py tools/make_checkerboard.py
  DESTINATION lib/${PROJECT_NAME})
ament_package()
