# robot_ydlidar — YDLIDAR ROS2 驱动
#
# 与上游 ydlidar_ros2_driver 的区别：
#   1. 包名遵循本项目 robot_* 命名规范；
#   2. YDLidar-SDK 以源码形式内联在 sdk/ 下，不需要系统预装 ydlidar_sdk；
#   3. 不启动 static_transform_publisher —— base_link -> laser 由
#      robot_state_publisher 按 URDF 发布，避免同一段 TF 被两处重复发布。
cmake_minimum_required(VERSION 3.10)
project(robot_ydlidar C CXX)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

####################find package#####################################
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rmw REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(Threads REQUIRED)

############## YDLIDAR SDK (内联源码) START##########################
set(YDLIDAR_SDK_PATH "${PROJECT_SOURCE_DIR}/sdk")

# 上游用 CMake 宏拼装源文件列表，这里显式列出，避免依赖其构建系统。
set(YDLIDAR_SDK_SRC
  ${YDLIDAR_SDK_PATH}/core/base/timer.cpp
  ${YDLIDAR_SDK_PATH}/core/common/YdDataStream.cpp
  ${YDLIDAR_SDK_PATH}/core/common/ydlidar_def.cpp
  ${YDLIDAR_SDK_PATH}/core/json/cJSON.c
  ${YDLIDAR_SDK_PATH}/core/network/ActiveSocket.cpp
  ${YDLIDAR_SDK_PATH}/core/network/PassiveSocket.cpp
  ${YDLIDAR_SDK_PATH}/core/network/SimpleSocket.cpp
  ${YDLIDAR_SDK_PATH}/core/serial/serial.cpp
  ${YDLIDAR_SDK_PATH}/core/serial/impl/unix/unix_serial.cpp
  ${YDLIDAR_SDK_PATH}/core/serial/impl/unix/list_ports_linux.cpp
  ${YDLIDAR_SDK_PATH}/core/serial/impl/unix/lock.c
  ${YDLIDAR_SDK_PATH}/src/CYdLidar.cpp
  ${YDLIDAR_SDK_PATH}/src/DTSLidarDriver.cpp
  ${YDLIDAR_SDK_PATH}/src/ETLidarDriver.cpp
  ${YDLIDAR_SDK_PATH}/src/GSLidarDriver.cpp
  ${YDLIDAR_SDK_PATH}/src/SDMLidarDriver.cpp
  ${YDLIDAR_SDK_PATH}/src/TiaLidarDriver.cpp
  ${YDLIDAR_SDK_PATH}/src/YDlidarDriver.cpp
  ${YDLIDAR_SDK_PATH}/src/ydlidar_sdk.cpp
  ${YDLIDAR_SDK_PATH}/src/filters/NoiseFilter.cpp
  ${YDLIDAR_SDK_PATH}/src/filters/StrongLightFilter.cpp
)

include_directories(
  ${PROJECT_SOURCE_DIR}
  ${PROJECT_SOURCE_DIR}/src
  ${YDLIDAR_SDK_PATH}
  ${YDLIDAR_SDK_PATH}/core
  ${YDLIDAR_SDK_PATH}/src
)
############## YDLIDAR SDK END#####################################

#---------------------------------------------------------------------------------------
# 雷达驱动节点
#---------------------------------------------------------------------------------------
add_executable(ydlidar_node
    src/ydlidar_node.cpp
    ${YDLIDAR_SDK_SRC})
target_link_libraries(ydlidar_node ${CMAKE_THREAD_LIBS_INIT})
ament_target_dependencies(ydlidar_node
    "rclcpp"
    "rmw"
    "sensor_msgs"
    "visualization_msgs"
    "geometry_msgs"
    "std_srvs"
    )

#---------------------------------------------------------------------------------------
# 简易客户端（打印 /scan 摘要，用于现场排查）
#---------------------------------------------------------------------------------------
add_executable(ydlidar_client
    src/ydlidar_client.cpp)
target_link_libraries(ydlidar_client ${CMAKE_THREAD_LIBS_INIT})
ament_target_dependencies(ydlidar_client
    "rclcpp"
    "sensor_msgs"
    "visualization_msgs"
    "geometry_msgs"
    "std_srvs"
    )

#---------------------------------------------------------------------------------------
# Install
#---------------------------------------------------------------------------------------
install(TARGETS
    ydlidar_node ydlidar_client
    DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch params config startup
    DESTINATION share/${PROJECT_NAME}
    PATTERN "__pycache__" EXCLUDE
    PATTERN "*.pyc" EXCLUDE)

if(BUILD_TESTING)
    find_package(ament_lint_auto REQUIRED)
    find_package(ament_cmake_pytest REQUIRED)
    ament_lint_auto_find_test_dependencies()
    ament_add_pytest_test(test_driver_contract test/test_driver_contract.py)
endif()

ament_package()
