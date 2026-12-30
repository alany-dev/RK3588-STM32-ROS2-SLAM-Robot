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
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(action_msgs REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(std_msgs REQUIRED)
find_package(camera_info_manager REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_msgs REQUIRED)
find_package(ZLIB REQUIRED)
find_package(PkgConfig QUIET)

# Optional media/acceleration dependencies.  The package must build on x86 dev
# hosts without the RK3588 vendor stack, so each probe is independent and only
# feeds the compile-time capability table.
set(ROBOT_WEBRTC_RKNN_PREFIX "" CACHE PATH "Optional RKNN 2.3.2+ runtime prefix")
find_path(RKNN_API_INCLUDE_DIR rknn_api.h
  HINTS ${ROBOT_WEBRTC_RKNN_PREFIX}/include $ENV{ROBOT_WEBRTC_RKNN_PREFIX}/include
    $ENV{HOME}/.local/include /home/cat/local/include $ENV{HOME}/local/include)
find_library(RKNN_LIBRARY rknnrt
  HINTS ${ROBOT_WEBRTC_RKNN_PREFIX}/lib $ENV{ROBOT_WEBRTC_RKNN_PREFIX}/lib
    $ENV{HOME}/.local/lib /home/cat/local/lib $ENV{HOME}/local/lib)
if(RKNN_API_INCLUDE_DIR AND RKNN_LIBRARY)
  set(ROBOT_WEBRTC_HAVE_RKNN 1)
else()
  set(ROBOT_WEBRTC_HAVE_RKNN 0)
endif()

find_path(MPP_INCLUDE_DIR rockchip/rk_mpi.h
  HINTS /home/cat/local/include $ENV{HOME}/local/include)
find_library(MPP_LIBRARY rockchip_mpp
  HINTS /home/cat/local/lib $ENV{HOME}/local/lib)
if(MPP_INCLUDE_DIR AND MPP_LIBRARY)
  set(ROBOT_WEBRTC_HAVE_MPP 1)
else()
  set(ROBOT_WEBRTC_HAVE_MPP 0)
endif()

find_path(RGA_INCLUDE_DIR im2d.h HINTS /usr/include/rga /usr/include)
find_library(RGA_LIBRARY rga)
if(RGA_INCLUDE_DIR AND RGA_LIBRARY)
  set(ROBOT_WEBRTC_HAVE_RGA 1)
else()
  set(ROBOT_WEBRTC_HAVE_RGA 0)
endif()

if(CMAKE_SYSTEM_PROCESSOR MATCHES "^(aarch64|arm64)$")
  set(_robot_webrtc_deps_arch aarch64)
else()
  set(_robot_webrtc_deps_arch x86_64)
endif()

find_package(ALSA QUIET)
if(ALSA_FOUND)
  set(ROBOT_WEBRTC_HAVE_ALSA 1)
else()
  set(ROBOT_WEBRTC_HAVE_ALSA 0)
endif()

# Audio dev headers (Opus, WebRTC APM) are not part of the board runtime
# image. Use a project-local prefix (deps/audio/<arch>/usr, unpacked .deb
# headers and dev symlinks) or an explicit -DROBOT_WEBRTC_AUDIO_DEPS_DIR=...
set(ROBOT_WEBRTC_AUDIO_DEPS_DIR
  "${CMAKE_CURRENT_SOURCE_DIR}/../../../deps/audio/${_robot_webrtc_deps_arch}"
  CACHE PATH "Project-local audio dependency prefix (Opus/WebRTC APM)")
set(_robot_webrtc_audio_include_hints
  "${ROBOT_WEBRTC_AUDIO_DEPS_DIR}/usr/include"
  "/home/cat/local/include"
  "$ENV{HOME}/local/include"
)
set(_robot_webrtc_audio_library_hints
  "${ROBOT_WEBRTC_AUDIO_DEPS_DIR}/usr/lib/${CMAKE_LIBRARY_ARCHITECTURE}"
  "${ROBOT_WEBRTC_AUDIO_DEPS_DIR}/usr/lib/aarch64-linux-gnu"
  "${ROBOT_WEBRTC_AUDIO_DEPS_DIR}/usr/lib/x86_64-linux-gnu"
  "/home/cat/local/lib"
  "$ENV{HOME}/local/lib"
)

find_path(OPUS_INCLUDE_DIR opus/opus.h
  HINTS ${_robot_webrtc_audio_include_hints})
find_library(OPUS_LIBRARY opus
  HINTS ${_robot_webrtc_audio_library_hints})
if(OPUS_INCLUDE_DIR AND OPUS_LIBRARY)
  set(ROBOT_WEBRTC_HAVE_OPUS 1)
else()
  set(ROBOT_WEBRTC_HAVE_OPUS 0)
endif()

# libwebrtc-audio-processing 0.3.1 headers live under
# include/webrtc_audio_processing/webrtc/... in the Debian dev package.
find_path(WEBRTC_APM_INCLUDE_DIR
  webrtc/modules/audio_processing/include/audio_processing.h
  HINTS
    "${ROBOT_WEBRTC_AUDIO_DEPS_DIR}/usr/include/webrtc_audio_processing"
    ${_robot_webrtc_audio_include_hints}
)
find_library(WEBRTC_APM_LIBRARY webrtc_audio_processing
  HINTS ${_robot_webrtc_audio_library_hints})
if(WEBRTC_APM_INCLUDE_DIR AND WEBRTC_APM_LIBRARY)
  set(ROBOT_WEBRTC_HAVE_WEBRTC_APM 1)
else()
  set(ROBOT_WEBRTC_HAVE_WEBRTC_APM 0)
endif()
set(ROBOT_WEBRTC_DEPS_DIR
  "${CMAKE_CURRENT_SOURCE_DIR}/../../../deps/libdatachannel/${_robot_webrtc_deps_arch}"
  CACHE PATH "Project-local dependency prefix (libdatachannel)")
if(LIBDATACHANNEL_INCLUDE_DIR AND NOT EXISTS "${LIBDATACHANNEL_INCLUDE_DIR}/rtc/rtc.hpp")
  unset(LIBDATACHANNEL_INCLUDE_DIR CACHE)
endif()
if(LIBDATACHANNEL_LIBRARY AND NOT EXISTS "${LIBDATACHANNEL_LIBRARY}")
  unset(LIBDATACHANNEL_LIBRARY CACHE)
endif()
find_path(LIBDATACHANNEL_INCLUDE_DIR rtc/rtc.hpp
  HINTS "${ROBOT_WEBRTC_DEPS_DIR}/include" "$ENV{HOME}/local/include" /home/cat/local/include
)
find_library(LIBDATACHANNEL_LIBRARY datachannel
  HINTS "${ROBOT_WEBRTC_DEPS_DIR}/lib" "$ENV{HOME}/local/lib" /home/cat/local/lib
)
if(LIBDATACHANNEL_INCLUDE_DIR AND LIBDATACHANNEL_LIBRARY)
  set(ROBOT_WEBRTC_HAVE_LIBDATACHANNEL 1)
else()
  set(ROBOT_WEBRTC_HAVE_LIBDATACHANNEL 0)
endif()
# Session JWTs use OpenSSL HMAC regardless of the WebRTC stack.
find_package(OpenSSL REQUIRED)

find_package(OpenCV QUIET)
if(OpenCV_FOUND)
  set(ROBOT_WEBRTC_HAVE_OPENCV 1)
else()
  set(ROBOT_WEBRTC_HAVE_OPENCV 0)
endif()

if(PkgConfig_FOUND)
  pkg_check_modules(AVCODEC QUIET libavcodec libavutil)
endif()
if(AVCODEC_FOUND)
  set(ROBOT_WEBRTC_HAVE_FFMPEG 1)
else()
  set(ROBOT_WEBRTC_HAVE_FFMPEG 0)
endif()

# EIS GPU warp (EGL/GLES3 + GBM DMA-BUF import).  Optional so x86 dev hosts
# without the Mali stack still build the EIS logic and bypass cleanly.
find_path(EGL_INCLUDE_DIR EGL/egl.h)
find_library(EGL_LIBRARY EGL)
find_path(GLES3_INCLUDE_DIR GLES3/gl32.h)
find_library(GLES_LIBRARY GLESv2)
find_path(GBM_INCLUDE_DIR gbm.h)
find_library(GBM_LIBRARY gbm)
find_path(DRM_INCLUDE_DIR libdrm/drm_fourcc.h)
find_library(DRM_LIBRARY drm)
if(EGL_INCLUDE_DIR AND EGL_LIBRARY AND GLES3_INCLUDE_DIR AND GLES_LIBRARY AND
  GBM_INCLUDE_DIR AND GBM_LIBRARY AND DRM_INCLUDE_DIR AND DRM_LIBRARY)
  set(ROBOT_WEBRTC_HAVE_EIS_GPU 1)
else()
  set(ROBOT_WEBRTC_HAVE_EIS_GPU 0)
endif()

configure_file(
  cmake/features.hpp.in
  "${CMAKE_CURRENT_BINARY_DIR}/include/robot_webrtc/features.hpp"
  @ONLY
)

# ---------------------------------------------------------------------------
# Layer libraries.  common, av_core and control_core are ROS-free; ROS types
# live only in the node targets and executables.
# ---------------------------------------------------------------------------
add_library(robot_webrtc_common STATIC
  src/common/capabilities/capabilities.cpp
  src/common/auth/session_token.cpp
  src/common/fallback/degradation.cpp
  src/common/fallback/system_service.cpp
  src/common/json/json_object.cpp
  src/common/metrics/latency_stats.cpp
  src/common/time/clock.cpp
  src/common/time/frame_pacer.cpp
)
target_include_directories(robot_webrtc_common PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<BUILD_INTERFACE:${CMAKE_CURRENT_BINARY_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(robot_webrtc_common PUBLIC OpenSSL::Crypto)

add_library(robot_webrtc_transport STATIC
  src/common/transport/signaling_client.cpp
)
target_include_directories(robot_webrtc_transport PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<BUILD_INTERFACE:${CMAKE_CURRENT_BINARY_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(robot_webrtc_transport PUBLIC robot_webrtc_common)
if(ROBOT_WEBRTC_HAVE_LIBDATACHANNEL)
  target_include_directories(robot_webrtc_transport PUBLIC ${LIBDATACHANNEL_INCLUDE_DIR})
  target_link_libraries(robot_webrtc_transport PUBLIC ${LIBDATACHANNEL_LIBRARY})
endif()

add_library(robot_webrtc_av_core STATIC
  src/av/audio/audio_io.cpp
  src/av/audio/audio_config.cpp
  src/av/audio/audio_diagnostics.cpp
  src/av/audio/audio_factory.cpp
  src/av/audio/audio_pipeline.cpp
  src/av/audio/audio_policy.cpp
  src/av/audio/audio_codec.cpp
  src/av/audio/echo_canceller.cpp
  src/av/capture/capture_pipeline.cpp
  src/av/capture/v4l2_capture.cpp
  src/av/frame/dma_buffer.cpp
  src/av/frame/frame_meta.cpp
  src/av/frame/frame_pool.cpp
  src/av/image/debug_tap.cpp
  src/av/image/image_convert.cpp
  src/av/eis/eis_calibration.cpp
  src/av/eis/eis_controller.cpp
  src/av/eis/eis_diagnostics.cpp
  src/av/eis/eis_math.cpp
  src/av/eis/eis_stabilizer.cpp
  src/av/eis/eis_stage.cpp
  src/av/eis/eis_warp_backend.cpp
  src/av/encode/encoded_frame_queue.cpp
  src/av/encode/encode_diagnostics.cpp
  src/av/encode/encode_stage.cpp
  src/av/encode/mpp_video_encoder.cpp
  src/av/encode/x264_video_encoder.cpp
  src/av/encode/video_scaler.cpp
  src/av/eis/imu.cpp
  src/av/eis/imu_reader.cpp
  src/av/perception/model_output.cpp
  src/av/perception/model_executor.cpp
  src/av/perception/frame_ring.cpp
  src/av/perception/degradation_ladder.cpp
  src/av/perception/perception_stage.cpp
  src/av/perception/perception_diagnostics.cpp
  src/av/perception/rknn_model.cpp
  src/av/perception/seg_decode.cpp
  src/av/perception/depth_decode.cpp
  src/av/perception/perception_postprocess.cpp
  src/av/perception/perception_compensation.cpp
  src/av/perception/byte_track.cpp
  src/av/perception/av_perception_codec.cpp
  src/av/perception/perception_processor.cpp
)
if(CMAKE_SYSTEM_PROCESSOR MATCHES "^(aarch64|arm64)$")
  set_source_files_properties(src/av/perception/seg_decode.cpp PROPERTIES
    COMPILE_OPTIONS "-march=armv8.2-a+fp16")
endif()
target_include_directories(robot_webrtc_av_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(robot_webrtc_av_core PUBLIC robot_webrtc_common)
if(TARGET yaml-cpp::yaml-cpp)
  target_link_libraries(robot_webrtc_av_core PUBLIC yaml-cpp::yaml-cpp)
else()
  target_link_libraries(robot_webrtc_av_core PUBLIC yaml-cpp)
endif()
if(ROBOT_WEBRTC_HAVE_ALSA)
  target_include_directories(robot_webrtc_av_core PRIVATE ${ALSA_INCLUDE_DIRS})
  target_link_libraries(robot_webrtc_av_core PRIVATE ${ALSA_LIBRARIES})
endif()
if(ROBOT_WEBRTC_HAVE_OPUS)
  target_include_directories(robot_webrtc_av_core SYSTEM PRIVATE ${OPUS_INCLUDE_DIR})
  target_link_libraries(robot_webrtc_av_core PRIVATE ${OPUS_LIBRARY})
endif()
if(ROBOT_WEBRTC_HAVE_WEBRTC_APM)
  target_include_directories(robot_webrtc_av_core SYSTEM PRIVATE
    ${WEBRTC_APM_INCLUDE_DIR})
  target_link_libraries(robot_webrtc_av_core PRIVATE ${WEBRTC_APM_LIBRARY})
  # libwebrtc-audio-processing 0.3.1 headers require the POSIX platform define.
  target_compile_definitions(robot_webrtc_av_core PRIVATE WEBRTC_POSIX)
endif()
if(ROBOT_WEBRTC_HAVE_EIS_GPU)
  target_include_directories(robot_webrtc_av_core PRIVATE
    ${EGL_INCLUDE_DIR} ${GLES3_INCLUDE_DIR} ${GBM_INCLUDE_DIR} ${DRM_INCLUDE_DIR})
  target_link_libraries(robot_webrtc_av_core PRIVATE
    ${EGL_LIBRARY} ${GLES_LIBRARY} ${GBM_LIBRARY} ${DRM_LIBRARY})
endif()
if(ROBOT_WEBRTC_HAVE_MPP)
  target_include_directories(robot_webrtc_av_core PRIVATE ${MPP_INCLUDE_DIR})
  target_link_libraries(robot_webrtc_av_core PRIVATE ${MPP_LIBRARY})
endif()
if(ROBOT_WEBRTC_HAVE_RKNN)
  target_include_directories(robot_webrtc_av_core PRIVATE ${RKNN_API_INCLUDE_DIR})
  target_link_libraries(robot_webrtc_av_core PRIVATE ${RKNN_LIBRARY})
endif()
if(ROBOT_WEBRTC_HAVE_RGA)
  target_include_directories(robot_webrtc_av_core PRIVATE ${RGA_INCLUDE_DIR})
  target_link_libraries(robot_webrtc_av_core PRIVATE ${RGA_LIBRARY})
endif()
if(ROBOT_WEBRTC_HAVE_FFMPEG)
  target_include_directories(robot_webrtc_av_core PRIVATE ${AVCODEC_INCLUDE_DIRS})
  target_link_libraries(robot_webrtc_av_core PRIVATE ${AVCODEC_LIBRARIES})
endif()

# Motion authority, control protocol and the browser transport.  These sources
# are ROS-free so the safety rules are unit tested without a simulator.
# AV video WebRTC session and frame_meta bridge (ROS-free, libdatachannel
# transport).  Kept separate from av_core so x86 hosts without the WebRTC
# stack can still build/test capture/EIS/encoding logic.
add_library(robot_webrtc_av_webrtc STATIC
  src/av/webrtc/frame_meta.cpp
  src/av/webrtc/rtp_sync.cpp
  src/av/webrtc/media_stats.cpp
  src/av/webrtc/ai_branch_metrics.cpp
  src/av/webrtc/adaptive_quality.cpp
  src/av/webrtc/av_control_protocol.cpp
  src/av/webrtc/av_webrtc_session.cpp
  src/av/webrtc/av_webrtc_bridge.cpp
  src/av/webrtc/av_webrtc_runtime.cpp
  src/av/webrtc/av_webrtc_diagnostics.cpp
)
target_include_directories(robot_webrtc_av_webrtc PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(robot_webrtc_av_webrtc PUBLIC
  robot_webrtc_av_core
  robot_webrtc_transport
  robot_webrtc_common
)

add_library(robot_webrtc_control_core STATIC
  src/control/arbiter/control_arbiter.cpp
  src/control/nav2/nav_cancel_tracker.cpp
  src/control/nav2/nav_goal_tracker.cpp
  src/control/protocol/control_protocol.cpp
  src/control/protocol/motion_frame.cpp
  src/control/session/control_session.cpp
  src/control/telemetry/telemetry.cpp
  src/control/telemetry/telemetry_state.cpp
  src/control/telemetry/board_health.cpp
  src/control/telemetry/map_snapshot.cpp
  src/control/transport/webrtc_data_session.cpp
)
target_include_directories(robot_webrtc_control_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(robot_webrtc_control_core PUBLIC
  robot_webrtc_common
  robot_webrtc_transport
  OpenSSL::Crypto
  ZLIB::ZLIB
)
if(ROBOT_WEBRTC_HAVE_LIBDATACHANNEL)
  target_include_directories(robot_webrtc_control_core PUBLIC ${LIBDATACHANNEL_INCLUDE_DIR})
  target_link_libraries(robot_webrtc_control_core PUBLIC ${LIBDATACHANNEL_LIBRARY})
endif()

add_library(robot_webrtc_control_node STATIC
  src/control/node/control_node.cpp
  src/control/node/nav_goal_service.cpp
  src/control/node/telemetry_publisher.cpp
)
target_link_libraries(robot_webrtc_control_node
  robot_webrtc_control_core
  robot_webrtc_common
  robot_webrtc_transport
)
ament_target_dependencies(robot_webrtc_control_node
  rclcpp rclcpp_action action_msgs nav2_msgs geometry_msgs nav_msgs std_msgs
  diagnostic_msgs sensor_msgs tf2 tf2_ros)

# AV node keeps its node class in the executable translation unit for now;
# splitting it into av_node + main is the next migration step in the manual.
add_executable(robot_webrtc_av src/av/node/av_node.cpp)
target_link_libraries(robot_webrtc_av
  robot_webrtc_av_webrtc
  robot_webrtc_av_core
  robot_webrtc_transport
  robot_webrtc_common
)
ament_target_dependencies(robot_webrtc_av rclcpp sensor_msgs diagnostic_msgs geometry_msgs std_msgs tf2_ros tf2_msgs)
target_link_libraries(robot_webrtc_av camera_info_manager::camera_info_manager)

add_executable(robot_webrtc_data src/main/robot_webrtc_data_main.cpp)
target_link_libraries(robot_webrtc_data
  robot_webrtc_control_node
  robot_webrtc_control_core
  robot_webrtc_common
  robot_webrtc_transport
)
ament_target_dependencies(robot_webrtc_data rclcpp)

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
  include(cmake/robot_webrtc.cmake)
  if(ament_cmake_gtest_FOUND)
    ament_add_gtest(test_capabilities test/unit/common/test_capabilities.cpp)
    target_link_libraries(test_capabilities robot_webrtc_common)

    ament_add_gtest(test_session_token test/unit/common/test_session_token.cpp)
    target_link_libraries(test_session_token robot_webrtc_common)

    ament_add_gtest(test_signaling_client test/unit/common/test_signaling_client.cpp)
    target_link_libraries(test_signaling_client robot_webrtc_transport)

    robot_webrtc_add_gtest(
      test_degradation test/unit/common/test_degradation.cpp robot_webrtc_common)

    ament_add_gtest(test_frame_meta test/unit/av/test_frame_meta.cpp)
    target_link_libraries(test_frame_meta robot_webrtc_av_core)

    ament_add_gtest(test_frame_pool test/unit/av/test_frame_pool.cpp)
    target_link_libraries(test_frame_pool robot_webrtc_av_core)

    ament_add_gtest(test_capture_pipeline test/unit/av/test_capture_pipeline.cpp)
    target_link_libraries(test_capture_pipeline robot_webrtc_av_core)

    ament_add_gtest(test_debug_tap test/unit/av/test_debug_tap.cpp)
    target_link_libraries(test_debug_tap robot_webrtc_av_core)

    robot_webrtc_add_gtest(
      test_eis_math test/unit/av/test_eis_math.cpp robot_webrtc_av_core)
    robot_webrtc_add_gtest(
      test_imu test/unit/av/test_imu.cpp robot_webrtc_av_core)
    robot_webrtc_add_gtest(
      test_eis_calibration test/unit/av/test_eis_calibration.cpp robot_webrtc_av_core)
    target_compile_definitions(test_eis_calibration PRIVATE
      ROBOT_WEBRTC_SOURCE_ROOT="${CMAKE_CURRENT_SOURCE_DIR}")
    robot_webrtc_add_gtest(
      test_eis_stabilizer test/unit/av/test_eis_stabilizer.cpp robot_webrtc_av_core)
    robot_webrtc_add_gtest(
      test_eis_controller test/unit/av/test_eis_controller.cpp robot_webrtc_av_core)
    robot_webrtc_add_gtest(
      test_eis_stage test/unit/av/test_eis_stage.cpp robot_webrtc_av_core)
    set_tests_properties(test_eis_stage PROPERTIES TIMEOUT 120)
    robot_webrtc_add_gtest(
      test_encoded_frame_queue test/unit/av/test_encoded_frame_queue.cpp
      robot_webrtc_av_core)
    robot_webrtc_add_gtest(
      test_encode_stage test/unit/av/test_encode_stage.cpp robot_webrtc_av_core)
    set_tests_properties(test_encode_stage PROPERTIES TIMEOUT 120)
    robot_webrtc_add_gtest(
      test_encode_fallback test/unit/av/test_encode_fallback.cpp robot_webrtc_av_core)
    set_tests_properties(test_encode_fallback PROPERTIES TIMEOUT 120)
    if(ROBOT_WEBRTC_HAVE_MPP)
      robot_webrtc_add_gtest(
        test_mpp_encoder test/unit/av/test_mpp_encoder.cpp robot_webrtc_av_core)
      set_tests_properties(test_mpp_encoder PROPERTIES TIMEOUT 1500)
    endif()
    if(ROBOT_WEBRTC_HAVE_FFMPEG)
      robot_webrtc_add_gtest(
        test_x264_encoder test/unit/av/test_x264_encoder.cpp robot_webrtc_av_core)
      set_tests_properties(test_x264_encoder PROPERTIES TIMEOUT 120)
    endif()
    if(ROBOT_WEBRTC_HAVE_ALSA AND ROBOT_WEBRTC_HAVE_OPUS AND
      ROBOT_WEBRTC_HAVE_WEBRTC_APM)
      robot_webrtc_add_gtest(
        test_audio_board test/unit/av/test_audio_board.cpp
        robot_webrtc_av_core)
      set_tests_properties(test_audio_board PROPERTIES TIMEOUT 900)
    endif()
    robot_webrtc_add_gtest(
      test_frame_meta_buffer test/unit/av/test_frame_meta_buffer.cpp
      robot_webrtc_av_webrtc)
    robot_webrtc_add_gtest(
      test_av_control_protocol test/unit/av/test_av_control_protocol.cpp
      robot_webrtc_av_webrtc)
    robot_webrtc_add_gtest(
      test_adaptive_quality test/unit/av/test_adaptive_quality.cpp
      robot_webrtc_av_webrtc)
    robot_webrtc_add_gtest(
      test_media_stats test/unit/av/test_media_stats.cpp
      robot_webrtc_av_webrtc)
    robot_webrtc_add_gtest(
      test_rtp_sync test/unit/av/test_rtp_sync.cpp
      robot_webrtc_av_webrtc)
    robot_webrtc_add_gtest(
      test_video_scaler test/unit/av/test_video_scaler.cpp
      robot_webrtc_av_core)
    robot_webrtc_add_gtest(
      test_av_webrtc_runtime test/unit/av/test_av_webrtc_runtime.cpp
      robot_webrtc_av_webrtc)
    robot_webrtc_add_gtest(
      test_frame_ring test/unit/av/test_frame_ring.cpp robot_webrtc_av_core)
    robot_webrtc_add_gtest(
      test_degradation_ladder test/unit/av/test_degradation_ladder.cpp
      robot_webrtc_av_core)
    robot_webrtc_add_gtest(
      test_perception_stage test/unit/av/test_perception_stage.cpp
      robot_webrtc_av_core)
    robot_webrtc_add_gtest(
      test_perception_processor test/unit/av/test_perception_processor.cpp
      robot_webrtc_av_core)
    set_tests_properties(test_perception_stage PROPERTIES TIMEOUT 120)

    robot_webrtc_add_gtest(
      test_audio_policy test/unit/av/test_audio_policy.cpp robot_webrtc_av_core)
    robot_webrtc_add_gtest(
      test_audio_pipeline test/unit/av/test_audio_pipeline.cpp robot_webrtc_av_core)
    set_tests_properties(test_audio_pipeline PROPERTIES TIMEOUT 60)
    robot_webrtc_add_gtest(
      test_audio_backends test/unit/av/test_audio_backends.cpp robot_webrtc_av_core)
    set_tests_properties(test_audio_backends PROPERTIES TIMEOUT 60)

    ament_add_gtest(test_control_arbiter test/unit/control/test_control_arbiter.cpp)
    target_link_libraries(test_control_arbiter robot_webrtc_control_core)

    ament_add_gtest(test_control_protocol test/unit/control/test_control_protocol.cpp)
    target_link_libraries(test_control_protocol robot_webrtc_control_core)

    ament_add_gtest(test_control_session test/unit/control/test_control_session.cpp)
    target_link_libraries(test_control_session robot_webrtc_control_core)

    ament_add_gtest(test_motion_frame test/unit/control/test_motion_frame.cpp)
    target_link_libraries(test_motion_frame robot_webrtc_control_core)

    ament_add_gtest(test_nav_cancel_tracker test/unit/control/test_nav_cancel_tracker.cpp)
    target_link_libraries(test_nav_cancel_tracker robot_webrtc_control_core)

    ament_add_gtest(test_nav_goal_protocol test/unit/control/test_nav_goal_protocol.cpp)
    target_link_libraries(test_nav_goal_protocol robot_webrtc_control_core)

    ament_add_gtest(test_nav_goal_tracker test/unit/control/test_nav_goal_tracker.cpp)
    target_link_libraries(test_nav_goal_tracker robot_webrtc_control_core)

    ament_add_gtest(test_nav_goal_session test/unit/control/test_nav_goal_session.cpp)
    target_link_libraries(test_nav_goal_session robot_webrtc_control_core)

    ament_add_gtest(test_webrtc_data_session test/unit/control/test_webrtc_data_session.cpp)
    target_link_libraries(test_webrtc_data_session robot_webrtc_control_core)

    ament_add_gtest(test_telemetry_state test/unit/control/test_telemetry_state.cpp)
    target_link_libraries(test_telemetry_state robot_webrtc_control_core)

    ament_add_gtest(test_map_snapshot test/unit/control/test_map_snapshot.cpp)
    target_link_libraries(test_map_snapshot robot_webrtc_control_core)

    ament_add_gtest(test_board_health test/unit/control/test_board_health.cpp)
    target_link_libraries(test_board_health robot_webrtc_control_core)

    ament_add_gtest(test_telemetry_publisher
      test/unit/control/test_telemetry_publisher.cpp)
    target_link_libraries(test_telemetry_publisher
      robot_webrtc_control_node
      robot_webrtc_control_core
      robot_webrtc_common)
    ament_target_dependencies(test_telemetry_publisher
      rclcpp action_msgs geometry_msgs nav_msgs sensor_msgs diagnostic_msgs std_msgs)
    set_tests_properties(test_telemetry_publisher PROPERTIES TIMEOUT 60)

    # Web/RViz Nav2 goal dispatch against a real action server pair.
    ament_add_gtest(test_nav_goal_service
      test/integration/data_node/test_nav_goal_service.cpp)
    target_link_libraries(test_nav_goal_service
      robot_webrtc_control_node
      robot_webrtc_control_core
      robot_webrtc_common
      robot_webrtc_transport)
    ament_target_dependencies(test_nav_goal_service
      rclcpp rclcpp_action nav2_msgs action_msgs geometry_msgs std_msgs)
    set_tests_properties(test_nav_goal_service PROPERTIES TIMEOUT 60)

    # The node contract: topic names, the E-stop gate and latched telemetry.
    # AV node contract: /robot_webrtc/audio_state, validated audio parameters
    # and the audio.* diagnostics keys (capture/encode/streaming disabled).
    ament_add_gtest(test_av_node_audio
      test/integration/av_node/test_av_node_audio.cpp)
    target_link_libraries(test_av_node_audio robot_webrtc_common)
    ament_target_dependencies(test_av_node_audio
      rclcpp diagnostic_msgs std_msgs)
    set_tests_properties(test_av_node_audio PROPERTIES TIMEOUT 60)

    ament_add_gtest(test_av_node_calibration
      test/integration/av_node/test_av_node_calibration.cpp)
    target_link_libraries(test_av_node_calibration robot_webrtc_common)
    ament_target_dependencies(test_av_node_calibration
      rclcpp diagnostic_msgs)
    set_tests_properties(test_av_node_calibration PROPERTIES TIMEOUT 60)

    ament_add_gtest(test_data_node_topics
      test/integration/data_node/test_data_node_topics.cpp)
    target_link_libraries(test_data_node_topics
      robot_webrtc_control_node
      robot_webrtc_control_core
      robot_webrtc_common
      robot_webrtc_transport)
    ament_target_dependencies(test_data_node_topics
      rclcpp rclcpp_action action_msgs nav2_msgs diagnostic_msgs geometry_msgs nav_msgs
      std_msgs)
    set_tests_properties(test_data_node_topics PROPERTIES TIMEOUT 60)

    if(ROBOT_WEBRTC_HAVE_LIBDATACHANNEL)
      # A real libdatachannel pair over loopback: the wire format and the
      # control-token handshake are only proven end to end here.
      ament_add_gtest(test_data_channel_loopback
        test/integration/data_node/test_data_channel_loopback.cpp)
      target_link_libraries(test_data_channel_loopback robot_webrtc_control_core)
      set_tests_properties(test_data_channel_loopback PROPERTIES TIMEOUT 60)
      ament_add_gtest(test_av_webrtc_loopback
        test/unit/av/test_av_webrtc_loopback.cpp)
      target_link_libraries(test_av_webrtc_loopback robot_webrtc_av_webrtc)
      set_tests_properties(test_av_webrtc_loopback PROPERTIES TIMEOUT 120)
    endif()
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
