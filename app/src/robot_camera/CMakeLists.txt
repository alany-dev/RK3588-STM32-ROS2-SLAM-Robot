cmake_minimum_required(VERSION 3.10)
project(robot_camera)
include(CTest)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)

# MJPG 解码可选：有 libjpeg 才启用，缺了只影响 MJPG，YUYV 不受影响。
find_package(JPEG QUIET)
if(JPEG_FOUND)
  message(STATUS "robot_camera: 启用 MJPG 解码 (libjpeg ${JPEG_VERSION_STRING})")
else()
  message(STATUS "robot_camera: 未找到 libjpeg，MJPG 不支持，仅 YUYV/UYVY/RGB/GREY")
endif()

add_library(v4l2_capture STATIC
  src/v4l2_capture.cpp
  src/convert.cpp
)
# 静态库只在本包内部使用，不对外导出头文件。
target_include_directories(v4l2_capture PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)
if(JPEG_FOUND)
  target_compile_definitions(v4l2_capture PRIVATE ROBOT_CAMERA_WITH_JPEG)
  target_link_libraries(v4l2_capture PUBLIC ${JPEG_LIBRARIES})
  target_include_directories(v4l2_capture PRIVATE ${JPEG_INCLUDE_DIRS})
endif()

add_executable(camera_node src/camera_node.cpp)
target_link_libraries(camera_node v4l2_capture)
ament_target_dependencies(camera_node rclcpp sensor_msgs)

install(TARGETS camera_node
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

# 纯 C++17 测试：不依赖 ROS、相机设备或 libjpeg。
if(BUILD_TESTING)
  add_executable(convert_test test/convert_test.cpp)
  target_link_libraries(convert_test v4l2_capture)
  add_test(NAME robot_camera_convert_test COMMAND convert_test)
endif()

ament_package()
