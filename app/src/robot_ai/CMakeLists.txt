cmake_minimum_required(VERSION 3.10)
project(robot_ai)
include(CTest)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(vision_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(OpenCV REQUIRED)

find_library(RKNN_LIB rknnrt /usr/lib REQUIRED)
message(STATUS "RKNN: ${RKNN_LIB}")

add_library(rknn_engine STATIC src/rknn_engine.cpp)
target_include_directories(rknn_engine PUBLIC include ${OpenCV_INCLUDE_DIRS})

add_library(yolo_postprocess STATIC src/yolo_postprocess.cpp)
target_include_directories(yolo_postprocess PUBLIC include)

add_executable(object_detector_node src/object_detector_node.cpp)
target_link_libraries(object_detector_node rknn_engine yolo_postprocess ${RKNN_LIB}
  ${OpenCV_LIBRARIES})
target_include_directories(object_detector_node PRIVATE include ${OpenCV_INCLUDE_DIRS})
ament_target_dependencies(object_detector_node ament_index_cpp rclcpp sensor_msgs vision_msgs cv_bridge)

install(DIRECTORY model DESTINATION share/${PROJECT_NAME})
install(TARGETS object_detector_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

# 纯 C++17 测试：只编译后处理，不链接 ROS、OpenCV 或 RKNN。
if(BUILD_TESTING)
  add_executable(yolo_postprocess_test test/yolo_postprocess_test.cpp)
  target_link_libraries(yolo_postprocess_test yolo_postprocess)
  add_test(NAME robot_ai_yolo_postprocess_test COMMAND yolo_postprocess_test)
endif()

ament_package()
