cmake_minimum_required(VERSION 3.8)
project(astra_camera)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_C_STANDARD 11)

if (CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif ()

find_package(ament_cmake REQUIRED)

# The driver requires an Orbbec-compatible OpenNI2 redistributable and camera
# system dependencies. Keep it optional for generic workspace builds.
if (NOT "$ENV{ASTRA_CAMERA_BUILD_DRIVER}" STREQUAL "1")
  message(STATUS
    "Skipping Astra camera driver. Set ASTRA_CAMERA_BUILD_DRIVER=1 to build it.")
  ament_package()
  return()
endif ()

set(OPENNI2_ROOT "" CACHE PATH "Orbbec-compatible OpenNI2 redistributable root")
if (NOT OPENNI2_LIBRARY)
  if (NOT OPENNI2_ROOT)
    message(FATAL_ERROR
      "Astra camera driver requires the external Orbbec OpenNI2 redistributable. "
      "Set -DOPENNI2_ROOT to its root; this package does not bundle the runtime.")
  endif ()
  find_library(OPENNI2_LIBRARY
    NAMES OpenNI2
    HINTS
      "${OPENNI2_ROOT}"
      "${OPENNI2_ROOT}/lib"
      "${OPENNI2_ROOT}/lib64"
      "${OPENNI2_ROOT}/lib/${CMAKE_LIBRARY_ARCHITECTURE}"
      "${OPENNI2_ROOT}/libs"
      "${OPENNI2_ROOT}/sdk/libs"
      "${OPENNI2_ROOT}/Lib"
      "${OPENNI2_ROOT}/Lib64"
      "${OPENNI2_ROOT}/Redist"
      "${OPENNI2_ROOT}/x64"
    NO_DEFAULT_PATH
  )
endif ()
if (NOT OPENNI2_LIBRARY OR NOT EXISTS "${OPENNI2_LIBRARY}")
  message(FATAL_ERROR
    "No libOpenNI2.so was found in OPENNI2_ROOT or at OPENNI2_LIBRARY. "
    "Provide the vendor redistributable explicitly; the system OpenNI2 ABI "
    "is not assumed to provide Orbbec device support.")
endif ()
get_filename_component(OPENNI2_LIBRARY_DIR "${OPENNI2_LIBRARY}" DIRECTORY)
message(STATUS "Using external OpenNI2 library: ${OPENNI2_LIBRARY}")
message(STATUS
  "At runtime, set OPENNI2_REDIST to the external directory containing OpenNI2/Drivers.")

find_package(astra_camera_msgs REQUIRED)
find_package(camera_info_manager REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(image_geometry REQUIRED)
find_package(image_transport REQUIRED)
find_package(message_filters REQUIRED)
find_package(OpenCV REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(PkgConfig REQUIRED)

pkg_check_modules(LIBUVC REQUIRED IMPORTED_TARGET libuvc)
pkg_check_modules(GLOG REQUIRED IMPORTED_TARGET libglog)

add_library(OpenNI2::OpenNI2 UNKNOWN IMPORTED)
set_target_properties(OpenNI2::OpenNI2 PROPERTIES
  IMPORTED_LOCATION "${OPENNI2_LIBRARY}"
)

set(ROS_DEPENDENCIES
  astra_camera_msgs
  geometry_msgs
  camera_info_manager
  cv_bridge
  image_geometry
  image_transport
  message_filters
  rclcpp
  rclcpp_components
  sensor_msgs
  std_msgs
  std_srvs
  tf2
  tf2_ros
)

set(ASTRA_CAMERA_LINK_LIBRARIES
  Eigen3::Eigen
  ${OpenCV_LIBS}
  OpenNI2::OpenNI2
  PkgConfig::GLOG
  PkgConfig::LIBUVC
)

add_library(${PROJECT_NAME} SHARED
  src/point_cloud_proc/point_cloud_xyz.cpp
  src/point_cloud_proc/point_cloud_xyzrgb.cpp
  src/ob_context.cpp
  src/dynamic_params.cpp
  src/ob_camera_info.cpp
  src/ob_timer_filter.cpp
  src/ob_camera_node_factory.cpp
  src/ob_camera_node.cpp
  src/ros_param_backend.cpp
  src/ros_service.cpp
  src/utils.cpp
  src/uvc_camera_driver.cpp
)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_BINARY_DIR}/include>
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${OpenCV_INCLUDE_DIRS}
)
ament_target_dependencies(${PROJECT_NAME} ${ROS_DEPENDENCIES})
target_link_libraries(${PROJECT_NAME} ${ASTRA_CAMERA_LINK_LIBRARIES})

add_executable(${PROJECT_NAME}_node src/main.cpp)
target_include_directories(${PROJECT_NAME}_node PRIVATE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_BINARY_DIR}/include>
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)
ament_target_dependencies(${PROJECT_NAME}_node ${ROS_DEPENDENCIES})
target_link_libraries(${PROJECT_NAME}_node
  ${ASTRA_CAMERA_LINK_LIBRARIES}
  ${PROJECT_NAME}
)

add_executable(list_devices_node src/list_devices_node.cpp)
target_include_directories(list_devices_node PRIVATE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_BINARY_DIR}/include>
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)
ament_target_dependencies(list_devices_node ${ROS_DEPENDENCIES})
target_link_libraries(list_devices_node
  ${ASTRA_CAMERA_LINK_LIBRARIES}
  ${PROJECT_NAME}
)

add_executable(clean_shm_node src/clean_up_shm_node.cpp)
target_include_directories(clean_shm_node PRIVATE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_BINARY_DIR}/include>
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)
set_target_properties(
  ${PROJECT_NAME}
  ${PROJECT_NAME}_node
  list_devices_node
  PROPERTIES
    BUILD_RPATH "${OPENNI2_LIBRARY_DIR}"
    INSTALL_RPATH "${OPENNI2_LIBRARY_DIR}"
)

install(TARGETS
  ${PROJECT_NAME}
  ${PROJECT_NAME}_node
  list_devices_node
  clean_shm_node
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY launch rviz DESTINATION share/${PROJECT_NAME})
install(PROGRAMS
  scripts/depth_to_color.py
  scripts/format_output_camera_params.py
  scripts/format_output_supported_video_modes.py
  DESTINATION lib/${PROJECT_NAME}
)

if (BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif ()

ament_export_include_directories(
  include
  ${OpenCV_INCLUDE_DIRS}
  ${LIBUVC_INCLUDE_DIRS}
  ${GLOG_INCLUDE_DIRS}
)
ament_export_libraries(${PROJECT_NAME})
ament_export_dependencies(${ROS_DEPENDENCIES} Eigen3 OpenCV)
ament_package()
