cmake_minimum_required(VERSION 3.8)
project(robot_webrtc)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(camera_info_manager REQUIRED)
find_package(PkgConfig QUIET)

# Optional media/acceleration dependencies.  The package must build on x86 dev
# hosts without the RK3588 vendor stack, so each probe is independent and only
# feeds the compile-time capability table.
find_path(RKNN_API_INCLUDE_DIR rknn_api.h)
find_library(RKNN_LIBRARY rknnrt)
if(RKNN_API_INCLUDE_DIR AND RKNN_LIBRARY)
  set(ROBOT_WEBRTC_HAVE_RKNN 1)
else()
  set(ROBOT_WEBRTC_HAVE_RKNN 0)
endif()

find_path(MPP_INCLUDE_DIR rk_mpi.h)
find_library(MPP_LIBRARY rockchip_mpp)
if(MPP_INCLUDE_DIR AND MPP_LIBRARY)
  set(ROBOT_WEBRTC_HAVE_MPP 1)
else()
  set(ROBOT_WEBRTC_HAVE_MPP 0)
endif()

find_path(RGA_INCLUDE_DIR im2d.h)
find_library(RGA_LIBRARY rga)
if(RGA_INCLUDE_DIR AND RGA_LIBRARY)
  set(ROBOT_WEBRTC_HAVE_RGA 1)
else()
  set(ROBOT_WEBRTC_HAVE_RGA 0)
endif()

find_package(ALSA QUIET)
if(ALSA_FOUND)
  set(ROBOT_WEBRTC_HAVE_ALSA 1)
else()
  set(ROBOT_WEBRTC_HAVE_ALSA 0)
endif()

find_path(OPUS_INCLUDE_DIR opus/opus.h)
find_library(OPUS_LIBRARY opus)
if(OPUS_INCLUDE_DIR AND OPUS_LIBRARY)
  set(ROBOT_WEBRTC_HAVE_OPUS 1)
else()
  set(ROBOT_WEBRTC_HAVE_OPUS 0)
endif()

find_path(LIBDATACHANNEL_INCLUDE_DIR rtc/rtc.hpp)
find_library(LIBDATACHANNEL_LIBRARY datachannel)
if(LIBDATACHANNEL_INCLUDE_DIR AND LIBDATACHANNEL_LIBRARY)
  set(ROBOT_WEBRTC_HAVE_LIBDATACHANNEL 1)
else()
  set(ROBOT_WEBRTC_HAVE_LIBDATACHANNEL 0)
endif()

find_package(OpenCV QUIET)
if(OpenCV_FOUND)
  set(ROBOT_WEBRTC_HAVE_OPENCV 1)
else()
  set(ROBOT_WEBRTC_HAVE_OPENCV 0)
endif()

if(PkgConfig_FOUND)
  pkg_check_modules(AVCODEC QUIET libavcodec)
endif()
if(AVCODEC_FOUND)
  set(ROBOT_WEBRTC_HAVE_FFMPEG 1)
else()
  set(ROBOT_WEBRTC_HAVE_FFMPEG 0)
endif()

configure_file(
  cmake/features.hpp.in
  "${CMAKE_CURRENT_BINARY_DIR}/include/robot_webrtc/features.hpp"
  @ONLY
)

add_library(robot_webrtc_capabilities STATIC src/capabilities.cpp)
target_include_directories(robot_webrtc_capabilities PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<BUILD_INTERFACE:${CMAKE_CURRENT_BINARY_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

add_library(robot_webrtc_core STATIC
  src/frame_meta.cpp
  src/frame_pool.cpp
  src/capture_pipeline.cpp
  src/image_convert.cpp
  src/debug_tap.cpp
  src/clock_offset.cpp
  src/dma_buffer.cpp
  src/v4l2_capture.cpp
)
target_include_directories(robot_webrtc_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

add_executable(robot_webrtc_av src/robot_webrtc_av.cpp)
target_link_libraries(robot_webrtc_av robot_webrtc_capabilities robot_webrtc_core)
ament_target_dependencies(robot_webrtc_av rclcpp sensor_msgs diagnostic_msgs)
target_link_libraries(robot_webrtc_av camera_info_manager::camera_info_manager)

add_executable(robot_webrtc_data src/robot_webrtc_data.cpp)
target_link_libraries(robot_webrtc_data robot_webrtc_capabilities rclcpp::rclcpp)

install(TARGETS robot_webrtc_av robot_webrtc_data
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY include/ DESTINATION include)
install(FILES "${CMAKE_CURRENT_BINARY_DIR}/include/robot_webrtc/features.hpp"
  DESTINATION include/robot_webrtc
)
install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE
  PATTERN "*.pyc" EXCLUDE
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest QUIET)
  if(ament_cmake_gtest_FOUND)
    ament_add_gtest(test_capabilities test/test_capabilities.cpp)
    target_link_libraries(test_capabilities robot_webrtc_capabilities)
    ament_add_gtest(test_frame_meta test/test_frame_meta.cpp)
    target_link_libraries(test_frame_meta robot_webrtc_core)
    ament_add_gtest(test_frame_pool test/test_frame_pool.cpp)
    target_link_libraries(test_frame_pool robot_webrtc_core)
    ament_add_gtest(test_capture_pipeline test/test_capture_pipeline.cpp)
    target_link_libraries(test_capture_pipeline robot_webrtc_core)
    ament_add_gtest(test_debug_tap test/test_debug_tap.cpp)
    target_link_libraries(test_debug_tap robot_webrtc_core)
  endif()
  find_package(ament_lint_auto QUIET)
  if(ament_lint_auto_FOUND)
    find_package(ament_lint_common QUIET)
    if(ament_lint_common_FOUND)
      ament_lint_auto_find_test_dependencies()
    endif()
  endif()
endif()

ament_package()
