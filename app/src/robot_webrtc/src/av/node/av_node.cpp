// Copyright 2026 alany-dev
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in
// all copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
// AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
// THE SOFTWARE.

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <exception>
#include <fcntl.h>
#include <iomanip>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <sys/file.h>
#include <thread>
#include <unistd.h>
#include <utility>
#include <vector>

#include <camera_info_manager/camera_info_manager.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <diagnostic_msgs/msg/diagnostic_status.hpp>
#include <diagnostic_msgs/msg/key_value.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2_msgs/msg/tf_message.hpp>
#include <tf2_ros/buffer.hpp>

#include "robot_webrtc/common/capabilities/capabilities.hpp"
#include "robot_webrtc/common/fallback/degradation.hpp"
#include "robot_webrtc/common/fallback/system_service.hpp"
#include "robot_webrtc/common/json/json_object.hpp"
#include "robot_webrtc/av/audio/audio_config.hpp"
#include "robot_webrtc/av/audio/audio_diagnostics.hpp"
#include "robot_webrtc/av/audio/audio_pipeline.hpp"
#include "robot_webrtc/av/webrtc/av_webrtc_diagnostics.hpp"
#include "robot_webrtc/av/webrtc/av_webrtc_runtime.hpp"
#include "robot_webrtc/av/capture/capture_pipeline.hpp"
#include "robot_webrtc/common/time/clock.hpp"
#include "robot_webrtc/av/image/debug_tap.hpp"
#include "robot_webrtc/av/capture/v4l2_capture.hpp"
#include "robot_webrtc/av/encode/encode_diagnostics.hpp"
#include "robot_webrtc/av/encode/encode_stage.hpp"
#include "robot_webrtc/av/eis/eis_diagnostics.hpp"
#include "robot_webrtc/av/eis/eis_stage.hpp"
#include "robot_webrtc/av/perception/perception_diagnostics.hpp"
#include "robot_webrtc/av/perception/perception_processor.hpp"
#include "robot_webrtc/av/perception/perception_stage.hpp"
#include "robot_webrtc/av/webrtc/ai_branch_metrics.hpp"

namespace robot_webrtc::av
{
using common::ClockOffsetEstimator;
using common::monotonic_now_ns;
using common::realtime_now_ns;

namespace
{
builtin_interfaces::msg::Time to_stamp(int64_t ns)
{
  builtin_interfaces::msg::Time stamp;
  stamp.sec = static_cast<int32_t>(ns / 1'000'000'000LL);
  stamp.nanosec = static_cast<uint32_t>(ns % 1'000'000'000LL);
  return stamp;
}

RigidTransform to_rigid_transform(const PoseStamped & pose)
{
  RigidTransform out;
  out.valid = pose.valid;
  if (pose.valid) {
    out.translation = Vec3d{
      pose.translation[0], pose.translation[1], pose.translation[2]};
    out.rotation = Quatd{
      pose.rotation[0], pose.rotation[1], pose.rotation[2], pose.rotation[3]};
  }
  return out;
}

std::string seconds_to_string(int64_t ns)
{
  std::ostringstream out;
  out << std::fixed << std::setprecision(3) <<
    static_cast<double>(ns) / 1'000'000'000.0;
  return out.str();
}

std::string fps_to_string(double fps)
{
  std::ostringstream out;
  out << std::fixed << std::setprecision(3) << fps;
  return out.str();
}

}  // namespace

class AvNode : public rclcpp::Node
{
public:
  AvNode()
  : rclcpp::Node("robot_webrtc_av")
  {
    robot_id_ = declare_parameter<std::string>("robot_id", "robot");
    calibration_file_ = declare_parameter<std::string>("calibration_file", "");
    calibration_mode_ = declare_parameter<bool>("calibration_mode", false);
    imu_debug_topic_ = declare_parameter<std::string>(
      "imu_debug_topic", "/robot_webrtc/av/imu_debug");
    imu_frame_id_ = declare_parameter<std::string>(
      "imu_frame_id", "camera_imu_link");
    const int imu_debug_hz = declare_parameter<int>("imu_debug_publish_hz", 200);
    const std::string device_lock_file = declare_parameter<std::string>(
      "device_lock_file", "/tmp/robot_webrtc_av.lock");
    const std::string video_device =
      declare_parameter<std::string>("video_device", "/dev/video11");
    const std::string dma_heap =
      declare_parameter<std::string>("dma_heap", "/dev/dma_heap/cma");
    const int width = declare_parameter<int>("width", 1920);
    const int height = declare_parameter<int>("height", 1080);
    const int max_fps = declare_parameter<int>("max_fps", 30);
    // Capture pool headroom for the perception inbox + EIS + encode holds.
    const int num_buffers = declare_parameter<int>("num_buffers", 8);
    const int watchdog_timeout_ms = declare_parameter<int>("watchdog_timeout_ms", 500);
    const double image_publish_fps = declare_parameter<double>("image_publish_fps", 5.0);
    const bool capture_enabled = declare_parameter<bool>("capture_enabled", true);
    capture_fallback_enabled_ = declare_parameter<bool>(
      "capture_fallback_enabled", true);
    fault_injection_enabled_ = declare_parameter<bool>(
      "fault_injection_enabled", false);
    isp_process_name_ = declare_parameter<std::string>(
      "isp_process_name", "rkaiq_3A_server");
    isp_service_name_ = declare_parameter<std::string>(
      "isp_service_name", "rkaiq_3A.service");
    const int isp_check_interval_ms =
      declare_parameter<int>("isp_check_interval_ms", 1000);
    isp_check_interval_ns_ =
      static_cast<int64_t>(std::max(100, isp_check_interval_ms)) * 1'000'000LL;
    const std::string frame_id =
      declare_parameter<std::string>("frame_id", "mix415_optical_frame");
    const std::string camera_name =
      declare_parameter<std::string>("camera_name", "imx415_cam0");
    const std::string camera_model =
      declare_parameter<std::string>("camera_model", "imx415_cam0");
    const std::string camera_info_url =
      declare_parameter<std::string>("camera_info_url", "");
    std::string calibration_version =
      declare_parameter<std::string>("calibration_version", "uncalibrated");
    if (!calibration_file_.empty()) {
      calibration_load_ = load_eis_calibration_file(calibration_file_);
      if (!calibration_load_.error.empty()) {
        RCLCPP_WARN(
          get_logger(), "calibration file %s: %s", calibration_file_.c_str(),
          calibration_load_.error.c_str());
      }
      if (!calibration_load_.version.empty()) {
        calibration_version = calibration_load_.version;
      }
    }
    calibration_version_ = calibration_version;
    acquire_device_lock(device_lock_file);
    const std::string image_topic =
      declare_parameter<std::string>("image_topic", "/robot_webrtc/av/image_raw");
    const std::string camera_info_topic =
      declare_parameter<std::string>("camera_info_topic", "/robot_webrtc/av/camera_info");
    const double fx_param = declare_parameter<double>("fx", 0.0);
    const double fy_param = declare_parameter<double>("fy", 0.0);
    const double cx_param = declare_parameter<double>("cx", 0.0);
    const double cy_param = declare_parameter<double>("cy", 0.0);
    const EisStageConfig eis_defaults;
    const bool eis_enabled =
      declare_parameter<bool>("eis_enabled", eis_defaults.enabled);
    const std::string eis_calibration_file =
      declare_parameter<std::string>("eis_calibration_file", eis_defaults.calibration_file);
    const std::string eis_imu_device =
      declare_parameter<std::string>("eis_imu_device", eis_defaults.imu_device);
    const int eis_imu_address =
      declare_parameter<int>("eis_imu_address", eis_defaults.imu_address);
    const int eis_imu_gyro_fsr =
      declare_parameter<int>("eis_imu_gyro_fsr", eis_defaults.imu_gyro_fsr);
    const int eis_imu_dlpf =
      declare_parameter<int>("eis_imu_dlpf", eis_defaults.imu_dlpf);
    const int eis_imu_rate_div =
      declare_parameter<int>("eis_imu_rate_div", eis_defaults.imu_rate_div);
    const double eis_min_imu_rate_hz =
      declare_parameter<double>("eis_min_imu_rate_hz", eis_defaults.min_imu_rate_hz);
    const int eis_imu_timeout_ms = declare_parameter<int>(
      "eis_imu_timeout_ms",
      static_cast<int>(eis_defaults.imu_timeout_ns / 1'000'000LL));
    const int eis_imu_max_gap_ms = declare_parameter<int>(
      "eis_imu_max_gap_ms",
      static_cast<int>(eis_defaults.imu_max_sample_gap_ns / 1'000'000LL));
    const int eis_recovery_stable_ms = declare_parameter<int>(
      "eis_recovery_stable_ms",
      static_cast<int>(eis_defaults.recovery_stable_ns / 1'000'000LL));
    const int eis_lookahead_frames = declare_parameter<int>(
      "eis_lookahead_frames", static_cast<int>(eis_defaults.lookahead_frames));
    const int eis_warp_rows =
      declare_parameter<int>("eis_warp_rows", static_cast<int>(eis_defaults.warp_rows));
    const double eis_stabilization_tau_s = declare_parameter<double>(
      "eis_stabilization_tau_s", eis_defaults.stabilization_tau_s);
    const bool eis_gpu_enabled =
      declare_parameter<bool>("eis_gpu_enabled", eis_defaults.gpu_enabled);
    const std::string eis_gpu_device =
      declare_parameter<std::string>("eis_gpu_device", eis_defaults.gpu_device);
    const int eis_gpu_retry_ms = declare_parameter<int>(
      "eis_gpu_retry_ms", static_cast<int>(eis_defaults.gpu_retry_ns / 1'000'000LL));
    const int eis_calibration_reload_ms = declare_parameter<int>(
      "eis_calibration_reload_ms",
      static_cast<int>(eis_defaults.calibration_reload_ns / 1'000'000LL));
    const int eis_output_buffers = declare_parameter<int>(
      "eis_output_buffers", static_cast<int>(eis_defaults.output_buffers));
    const double eis_warp_budget_ms = declare_parameter<double>(
      "eis_warp_budget_ms",
      static_cast<double>(eis_defaults.warp_budget_ns) / 1'000'000.0);
    const EncodeStageConfig encode_defaults;
    const bool encode_enabled =
      declare_parameter<bool>("encode_enabled", encode_defaults.enabled);
    const int encode_bitrate_bps = declare_parameter<int>(
      "encode_bitrate_bps", encode_defaults.encoder.bitrate_bps);
    const int encode_fps =
      declare_parameter<int>("encode_fps", encode_defaults.encoder.fps);
    const int encode_gop_frames = declare_parameter<int>(
      "encode_gop_frames", encode_defaults.encoder.gop_frames);
    const int encode_level =
      declare_parameter<int>("encode_level", encode_defaults.encoder.level);
    const int encode_width =
      declare_parameter<int>("encode_width", encode_defaults.encoder.width);
    const int encode_height =
      declare_parameter<int>("encode_height", encode_defaults.encoder.height);
    const bool encode_low_delay_split = declare_parameter<bool>(
      "encode_low_delay_split", encode_defaults.encoder.low_delay_split);
    const int encode_split_arg = declare_parameter<int>(
      "encode_split_arg", encode_defaults.encoder.split_arg);
    const int encode_max_pending_frames = declare_parameter<int>(
      "encode_max_pending_frames",
      static_cast<int>(encode_defaults.max_pending_frames));
    const int encode_max_queue_bytes = declare_parameter<int>(
      "encode_max_queue_bytes",
      static_cast<int>(encode_defaults.max_queue_bytes));
    const AvWebRtcRuntimeConfig webrtc_defaults;
    const bool streaming = declare_parameter<bool>("streaming", webrtc_defaults.streaming);
    const std::string signaling_url =
      declare_parameter<std::string>("signaling_url", webrtc_defaults.signaling_url);
    const std::string signaling_device_id = declare_parameter<std::string>(
      "signaling_device_id", webrtc_defaults.signaling_device_id);
    const std::string signaling_secret =
      declare_parameter<std::string>("signaling_secret", webrtc_defaults.signaling_secret);
    const std::string ice_servers =
      declare_parameter<std::string>("ice_servers", webrtc_defaults.ice_servers);
    const int webrtc_max_viewers = declare_parameter<int>(
      "webrtc_max_viewers", static_cast<int>(webrtc_defaults.bridge.max_viewers));
    const int webrtc_max_queue_bytes = declare_parameter<int>(
      "webrtc_max_queue_bytes",
      static_cast<int>(webrtc_defaults.bridge.max_queue_bytes));
    const int webrtc_max_track_buffer_bytes = declare_parameter<int>(
      "webrtc_max_track_buffer_bytes",
      static_cast<int>(webrtc_defaults.bridge.max_track_buffer_bytes));
    const int frame_meta_buffer_ms = declare_parameter<int>(
      "frame_meta_buffer_ms",
      static_cast<int>(webrtc_defaults.bridge.frame_meta_window_ns / 1'000'000LL));
    const bool pose_enabled =
      declare_parameter<bool>("pose_enabled", webrtc_defaults.pose_enabled);
    const AdaptiveQualityConfig adaptive_quality_defaults;
    const bool adaptive_quality_enabled = declare_parameter<bool>(
      "adaptive_quality_enabled", adaptive_quality_defaults.enabled);
    const AudioConfig audio_defaults;
    const bool audio_enabled =
      declare_parameter<bool>("audio_enabled", audio_defaults.enabled);
    const std::string audio_device =
      declare_parameter<std::string>("audio_device", audio_defaults.device);
    const std::string audio_fallback_device = declare_parameter<std::string>(
      "audio_fallback_device", audio_defaults.fallback_device);
    const std::string audio_mixer_device = declare_parameter<std::string>(
      "audio_mixer_device", audio_defaults.mixer_device);
    const int audio_period_frames = declare_parameter<int>(
      "audio_period_frames", audio_defaults.period_frames);
    const int audio_periods = declare_parameter<int>(
      "audio_periods", audio_defaults.periods);
    const int audio_prefill_periods = declare_parameter<int>(
      "audio_prefill_periods", audio_defaults.prefill_periods);

    const int audio_volume_percent = declare_parameter<int>(
      "audio_volume_percent", audio_defaults.volume_percent);
    const int audio_capture_gain_raw = declare_parameter<int>(
      "audio_capture_gain_raw", audio_defaults.capture_gain_raw);
    const bool audio_aec_enabled =
      declare_parameter<bool>("audio_aec_enabled", audio_defaults.aec_enabled);
    const int audio_aec_delay_ms = declare_parameter<int>(
      "audio_aec_delay_ms", audio_defaults.aec_delay_ms);

    const int audio_opus_bitrate_bps = declare_parameter<int>(
      "audio_opus_bitrate_bps", audio_defaults.opus_bitrate_bps);
    const int audio_opus_complexity = declare_parameter<int>(
      "audio_opus_complexity", audio_defaults.opus_complexity);
    const bool audio_opus_fec =
      declare_parameter<bool>("audio_opus_fec", audio_defaults.opus_fec);
    const bool audio_opus_dtx =
      declare_parameter<bool>("audio_opus_dtx", audio_defaults.opus_dtx);
    const bool audio_ptt_mode =
      declare_parameter<bool>("audio_ptt_mode", audio_defaults.ptt_mode);

    const std::string audio_state_topic = declare_parameter<std::string>(
      "audio_state_topic", audio_defaults.state_topic);
    AudioConfig audio_config;
    audio_config.enabled = calibration_mode_ ? false : audio_enabled;
    audio_config.device = audio_device;
    audio_config.fallback_device = audio_fallback_device;
    audio_config.mixer_device = audio_mixer_device;
    audio_config.period_frames = audio_period_frames;
    audio_config.periods = audio_periods;
    audio_config.prefill_periods = audio_prefill_periods;

    audio_config.volume_percent = audio_volume_percent;
    audio_config.capture_gain_raw = audio_capture_gain_raw;
    audio_config.aec_enabled = audio_aec_enabled;
    audio_config.aec_delay_ms = audio_aec_delay_ms;
    audio_config.opus_bitrate_bps = audio_opus_bitrate_bps;
    audio_config.opus_complexity = audio_opus_complexity;
    audio_config.opus_fec = audio_opus_fec;
    audio_config.opus_dtx = audio_opus_dtx;
    audio_config.ptt_mode = audio_ptt_mode;

    audio_config.state_topic = audio_state_topic;
    const AudioConfigValidation audio_validated =
      validate_audio_config(audio_config);
    for (const std::string & warning : audio_validated.warnings) {
      RCLCPP_WARN(get_logger(), "%s", warning.c_str());
    }
    audio_config_ = audio_validated.config;

    auto validated_int = [this](
      const char * name, int value, int minimum, int maximum, int fallback) {
        if (value < minimum || value > maximum) {
          RCLCPP_WARN(
            get_logger(), "%s=%d outside [%d, %d]; using default %d",
            name, value, minimum, maximum, fallback);
          return fallback;
        }
        return value;
      };
    auto validated_double = [this](
      const char * name, double value, double minimum, double maximum, double fallback) {
        if (!std::isfinite(value) || value < minimum || value > maximum) {
          RCLCPP_WARN(
            get_logger(), "%s=%.4f outside [%.4f, %.4f]; using default %.4f",
            name, value, minimum, maximum, fallback);
          return fallback;
        }
        return value;
      };
    const int safe_address = validated_int(
      "eis_imu_address", eis_imu_address, 0, 127, eis_defaults.imu_address);
    const int safe_gyro_fsr = validated_int(
      "eis_imu_gyro_fsr", eis_imu_gyro_fsr, 0, 3, eis_defaults.imu_gyro_fsr);
    const int safe_dlpf = validated_int(
      "eis_imu_dlpf", eis_imu_dlpf, 0, 6, eis_defaults.imu_dlpf);
    const int safe_rate_div = validated_int(
      "eis_imu_rate_div", eis_imu_rate_div, 0, 255, eis_defaults.imu_rate_div);
    const double safe_min_rate = validated_double(
      "eis_min_imu_rate_hz", eis_min_imu_rate_hz, 1.0, 2000.0,
      eis_defaults.min_imu_rate_hz);
    const int safe_timeout_ms = validated_int(
      "eis_imu_timeout_ms", eis_imu_timeout_ms, 1, 60000,
      static_cast<int>(eis_defaults.imu_timeout_ns / 1'000'000LL));
    const int safe_gap_ms = validated_int(
      "eis_imu_max_gap_ms", eis_imu_max_gap_ms, 1, 1000,
      static_cast<int>(eis_defaults.imu_max_sample_gap_ns / 1'000'000LL));
    const int safe_recovery_ms = validated_int(
      "eis_recovery_stable_ms", eis_recovery_stable_ms, 0, 600000,
      static_cast<int>(eis_defaults.recovery_stable_ns / 1'000'000LL));
    const int safe_warp_rows = validated_int(
      "eis_warp_rows", eis_warp_rows, 1, 16, static_cast<int>(eis_defaults.warp_rows));
    const double safe_tau = validated_double(
      "eis_stabilization_tau_s", eis_stabilization_tau_s, 0.0, 1000.0,
      eis_defaults.stabilization_tau_s);
    const int safe_gpu_retry_ms = validated_int(
      "eis_gpu_retry_ms", eis_gpu_retry_ms, 0, 3600000,
      static_cast<int>(eis_defaults.gpu_retry_ns / 1'000'000LL));
    const int safe_reload_ms = validated_int(
      "eis_calibration_reload_ms", eis_calibration_reload_ms, 0, 3600000,
      static_cast<int>(eis_defaults.calibration_reload_ns / 1'000'000LL));
    const int safe_output_buffers = validated_int(
      "eis_output_buffers", eis_output_buffers, 1, 16,
      static_cast<int>(eis_defaults.output_buffers));
    const double safe_budget_ms = validated_double(
      "eis_warp_budget_ms", eis_warp_budget_ms, 1.0, 1000.0,
      static_cast<double>(eis_defaults.warp_budget_ns) / 1'000'000.0);
    const int safe_encode_bitrate = validated_int(
      "encode_bitrate_bps", encode_bitrate_bps, 100'000, 100'000'000,
      encode_defaults.encoder.bitrate_bps);
    const int safe_encode_fps = validated_int(
      "encode_fps", encode_fps, 1, 60, encode_defaults.encoder.fps);
    const int safe_encode_gop = validated_int(
      "encode_gop_frames", encode_gop_frames, 0, 600,
      encode_defaults.encoder.gop_frames);
    const int safe_encode_level = validated_int(
      "encode_level", encode_level, 1, 62, encode_defaults.encoder.level);
    const int safe_encode_split_arg = validated_int(
      "encode_split_arg", encode_split_arg, 128, 1'048'576,
      encode_defaults.encoder.split_arg);
    const int safe_encode_max_pending = validated_int(
      "encode_max_pending_frames", encode_max_pending_frames, 1, 16,
      static_cast<int>(encode_defaults.max_pending_frames));
    const int safe_encode_max_queue = validated_int(
      "encode_max_queue_bytes", encode_max_queue_bytes, 64 * 1024, 64 * 1024 * 1024,
      static_cast<int>(encode_defaults.max_queue_bytes));
    // RK3588 has four A76 cores (CPUs 4-7) and four A55 cores (0-3).  RKNN
    // runs part of both models on the calling thread (depth has three CPU
    // Resize layers, seg has CPU stages too), and the native output copy is
    // also on that thread: an AI worker that lands on an A55 core measured
    // seg 100 ms / depth 70 ms instead of 59 / 39 ms, which breaks the 100 ms
    // budget.  Pin the model workers to the A76 cores and keep the
    // dispatcher/joiner (light frame copy + join) on the A55 cores.  Ticket 20
    // post-processing should also run on A76 (see perception_board_smoke
    // f7/f8 results in tools/npu/yolo26/results/ablation/perception_stage_smoke.md).
    // The ticket-20 post-processing/fusion/codec runs on the joiner (control
    // thread) after join; moving just that control thread to A76 core 5 keeps
    // model workers on the four A76 cores (4/5/6/7) and avoids the A55
    // post-processing penalty that pushed 10 Hz publish p95 over 100 ms in
    // board smoke.  Workers rotate over the list, so the 4 workers map to
    // CPUs 4,5,6,7.
    PerceptionStageConfig perception_defaults;
    perception_defaults.worker_cpus = {4, 5, 6, 7};
    perception_defaults.control_cpus = {5};
    const bool perception_enabled = declare_parameter<bool>(
      "perception_enabled", perception_defaults.enabled);
    const std::string perception_seg_model = declare_parameter<std::string>(
      "perception_seg_model", perception_defaults.seg_model_path);
    const std::string perception_depth_model = declare_parameter<std::string>(
      "perception_depth_model", perception_defaults.depth_model_path);
    const int perception_seg_input_width = declare_parameter<int>(
      "perception_seg_input_width",
      static_cast<int>(perception_defaults.seg_input_width));
    const int perception_seg_input_height = declare_parameter<int>(
      "perception_seg_input_height",
      static_cast<int>(perception_defaults.seg_input_height));
    const std::string perception_seg_input_mode = declare_parameter<std::string>(
      "perception_seg_input_mode",
      input_mode_name(perception_defaults.seg_input_mode));
    const int perception_depth_input_width = declare_parameter<int>(
      "perception_depth_input_width",
      static_cast<int>(perception_defaults.depth_input_width));
    const int perception_depth_input_height = declare_parameter<int>(
      "perception_depth_input_height",
      static_cast<int>(perception_defaults.depth_input_height));
    const std::string perception_depth_input_mode = declare_parameter<std::string>(
      "perception_depth_input_mode",
      input_mode_name(perception_defaults.depth_input_mode));
    const int perception_letterbox_value = declare_parameter<int>(
      "perception_letterbox_value",
      static_cast<int>(perception_defaults.letterbox_value));
    const std::string perception_seg_cores = declare_parameter<std::string>(
      "perception_seg_cores", perception_defaults.seg_cores);
    const std::string perception_depth_cores = declare_parameter<std::string>(
      "perception_depth_cores", perception_defaults.depth_cores);
    const int perception_seg_workers = declare_parameter<int>(
      "perception_seg_workers",
      static_cast<int>(perception_defaults.seg_workers));
    const int perception_depth_workers = declare_parameter<int>(
      "perception_depth_workers",
      static_cast<int>(perception_defaults.depth_workers));
    const bool perception_depth_enabled = declare_parameter<bool>(
      "perception_depth_enabled", perception_defaults.depth_enabled);
    const bool perception_dup_context = declare_parameter<bool>(
      "perception_dup_context", perception_defaults.dup_context);
    const int perception_ring_capacity = declare_parameter<int>(
      "perception_ring_capacity",
      static_cast<int>(perception_defaults.ring_capacity));
    const int perception_in_flight_window = declare_parameter<int>(
      "perception_in_flight_window",
      static_cast<int>(perception_defaults.in_flight_window));
    const int perception_join_timeout_ms = declare_parameter<int>(
      "perception_join_timeout_ms",
      static_cast<int>(perception_defaults.join_timeout_ns / 1'000'000LL));
    const int perception_result_ttl_ms = declare_parameter<int>(
      "perception_result_ttl_ms",
      static_cast<int>(perception_defaults.result_ttl_ns / 1'000'000LL));
    const int safe_perception_result_ttl_ms = validated_int(
      "perception_result_ttl_ms", perception_result_ttl_ms, 1, 60'000,
      static_cast<int>(perception_defaults.result_ttl_ns / 1'000'000LL));
    const int perception_input_fps = declare_parameter<int>(
      "perception_input_fps",
      static_cast<int>(perception_defaults.ladder.input_fps));
    const int perception_target_fps = declare_parameter<int>(
      "perception_target_fps",
      static_cast<int>(perception_defaults.ladder.target_fps));
    const int perception_min_fps = declare_parameter<int>(
      "perception_min_fps",
      static_cast<int>(perception_defaults.ladder.min_fps));
    const int perception_max_fps = declare_parameter<int>(
      "perception_max_fps",
      static_cast<int>(perception_defaults.ladder.max_fps));
    const bool perception_adaptive = declare_parameter<bool>(
      "perception_adaptive", perception_defaults.adaptive_enabled);
    const int perception_max_rga_concurrency = declare_parameter<int>(
      "perception_max_rga_concurrency",
      static_cast<int>(perception_defaults.max_rga_concurrency));
    const std::string perception_worker_cpus = declare_parameter<std::string>(
      "perception_worker_cpus",
      format_cpu_list(perception_defaults.worker_cpus));
    const std::string perception_control_cpus = declare_parameter<std::string>(
      "perception_control_cpus",
      format_cpu_list(perception_defaults.control_cpus));
    PerceptionProcessorConfig perception_processor_defaults;
    const double perception_fx = declare_parameter<double>(
      "perception_fx", perception_processor_defaults.fallback_fx);
    const double perception_fy = declare_parameter<double>(
      "perception_fy", perception_processor_defaults.fallback_fy);
    const double perception_cx = declare_parameter<double>(
      "perception_cx", perception_processor_defaults.fallback_cx);
    const double perception_cy = declare_parameter<double>(
      "perception_cy", perception_processor_defaults.fallback_cy);
    const int perception_grid_scale = declare_parameter<int>(
      "perception_grid_scale", perception_processor_defaults.grid_scale);
    const bool perception_publish_masks = declare_parameter<bool>(
      "perception_publish_masks", perception_processor_defaults.publish_masks);
    const int perception_max_objects = declare_parameter<int>(
      "perception_max_objects",
      static_cast<int>(perception_processor_defaults.max_publish_objects));
    const double safe_perception_fx = validated_double(
      "perception_fx", perception_fx, 0.0, 20'000.0,
      perception_processor_defaults.fallback_fx);
    const double safe_perception_fy = validated_double(
      "perception_fy", perception_fy, 0.0, 20'000.0,
      perception_processor_defaults.fallback_fy);
    const double safe_perception_cx = validated_double(
      "perception_cx", perception_cx, 0.0, 20'000.0,
      perception_processor_defaults.fallback_cx);
    const double safe_perception_cy = validated_double(
      "perception_cy", perception_cy, 0.0, 20'000.0,
      perception_processor_defaults.fallback_cy);
    const int safe_perception_grid_scale = validated_int(
      "perception_grid_scale", perception_grid_scale, 1, 16,
      perception_processor_defaults.grid_scale);
    const int safe_perception_max_objects = validated_int(
      "perception_max_objects", perception_max_objects, 0, 1024,
      static_cast<int>(perception_processor_defaults.max_publish_objects));
    int safe_encode_width = encode_width;
    int safe_encode_height = encode_height;
    if ((safe_encode_width == 0) != (safe_encode_height == 0) ||
      safe_encode_width < 0 || safe_encode_height < 0 ||
      safe_encode_width > 4096 || safe_encode_height > 4096 ||
      (safe_encode_width > 0 && ((safe_encode_width % 2) != 0 ||
      (safe_encode_height % 2) != 0)))
    {
      RCLCPP_WARN(
        get_logger(),
        "encode_width/encode_height=%d/%d invalid; following input frame geometry",
        encode_width, encode_height);
      safe_encode_width = encode_defaults.encoder.width;
      safe_encode_height = encode_defaults.encoder.height;
    }
    if (eis_lookahead_frames != 0) {
      RCLCPP_WARN(
        get_logger(),
        "eis_lookahead_frames=%d is not supported (default 0); forcing 0",
        eis_lookahead_frames);
    }
    auto parse_input_mode = [this](
      const std::string & text, const char * name, InputMode fallback) {
        if (text == "letterbox") {
          return InputMode::kLetterbox;
        }
        if (text == "stretch") {
          return InputMode::kStretch;
        }
        RCLCPP_WARN(
          get_logger(), "%s=%s unknown; using %s", name, text.c_str(),
          input_mode_name(fallback));
        return fallback;
      };
    const int safe_letterbox_value = validated_int(
      "perception_letterbox_value", perception_letterbox_value, 0, 255,
      static_cast<int>(perception_defaults.letterbox_value));
    PerceptionStageConfig perception_config;
    perception_config.enabled = perception_enabled;
    perception_config.seg_model_path = perception_seg_model;
    perception_config.depth_model_path = perception_depth_model;
    perception_config.seg_input_width = static_cast<uint32_t>(
      std::max(0, perception_seg_input_width));
    perception_config.seg_input_height = static_cast<uint32_t>(
      std::max(0, perception_seg_input_height));
    perception_config.seg_input_mode = parse_input_mode(
      perception_seg_input_mode, "perception_seg_input_mode",
      perception_defaults.seg_input_mode);
    perception_config.depth_input_width = static_cast<uint32_t>(
      std::max(0, perception_depth_input_width));
    perception_config.depth_input_height = static_cast<uint32_t>(
      std::max(0, perception_depth_input_height));
    perception_config.depth_input_mode = parse_input_mode(
      perception_depth_input_mode, "perception_depth_input_mode",
      perception_defaults.depth_input_mode);
    perception_config.letterbox_value =
      static_cast<uint8_t>(safe_letterbox_value);
    perception_config.seg_cores = perception_seg_cores;
    perception_config.depth_cores = perception_depth_cores;
    perception_config.seg_workers = static_cast<size_t>(
      std::max(0, perception_seg_workers));
    perception_config.depth_workers = static_cast<size_t>(
      std::max(0, perception_depth_workers));
    perception_config.depth_enabled = perception_depth_enabled;
    perception_config.dup_context = perception_dup_context;
    perception_config.ring_capacity = static_cast<size_t>(
      std::max(0, perception_ring_capacity));
    perception_config.in_flight_window = static_cast<size_t>(
      std::max(0, perception_in_flight_window));
    perception_config.join_timeout_ns =
      static_cast<int64_t>(std::max(0, perception_join_timeout_ms)) * 1'000'000LL;
    perception_config.result_ttl_ns =
      static_cast<int64_t>(safe_perception_result_ttl_ms) * 1'000'000LL;
    perception_config.ladder.input_fps = static_cast<uint32_t>(
      std::max(0, perception_input_fps));
    perception_config.ladder.target_fps = static_cast<uint32_t>(
      std::max(0, perception_target_fps));
    perception_config.ladder.min_fps = static_cast<uint32_t>(
      std::max(0, perception_min_fps));
    perception_config.ladder.max_fps = static_cast<uint32_t>(
      std::max(0, perception_max_fps));
    perception_config.adaptive_enabled = perception_adaptive;
    perception_config.max_rga_concurrency = static_cast<size_t>(
      std::max(0, perception_max_rga_concurrency));
    std::string cpu_error;
    if (!parse_cpu_list(
        perception_worker_cpus, perception_config.worker_cpus, cpu_error) ||
      !parse_cpu_list(
        perception_control_cpus, perception_config.control_cpus, cpu_error))
    {
      RCLCPP_WARN(
        get_logger(), "invalid perception CPU affinity list (%s); ignoring affinity",
        cpu_error.c_str());
      perception_config.worker_cpus.clear();
      perception_config.control_cpus.clear();
    }
    std::string perception_validation;
    if (!validate_perception_stage_config(perception_config, perception_validation)) {
      RCLCPP_WARN(
        get_logger(), "perception configuration rejected: %s",
        perception_validation.c_str());
      perception_config.enabled = false;
      perception_error_ = perception_validation;
    }
    perception_enabled_ = calibration_mode_ ? false : perception_enabled;

    PerceptionProcessorConfig perception_processor_config;
    perception_processor_config.fallback_fx = safe_perception_fx;
    perception_processor_config.fallback_fy = safe_perception_fy;
    perception_processor_config.fallback_cx = safe_perception_cx;
    perception_processor_config.fallback_cy = safe_perception_cy;
    perception_processor_config.grid_scale = safe_perception_grid_scale;
    perception_processor_config.publish_masks = perception_publish_masks;
    perception_processor_config.max_publish_objects =
      static_cast<size_t>(safe_perception_max_objects);
    perception_processor_config.compensation.ttl_ms =
      static_cast<double>(safe_perception_result_ttl_ms);

    webrtc_config_.streaming = calibration_mode_ ? false : streaming;
    webrtc_config_.signaling_url = signaling_url;
    webrtc_config_.signaling_device_id = signaling_device_id;
    webrtc_config_.signaling_secret = signaling_secret;
    webrtc_config_.ice_servers = ice_servers;
    webrtc_config_.pose_enabled = pose_enabled;
    webrtc_config_.robot_id = robot_id_;
    webrtc_config_.bridge.max_viewers = static_cast<size_t>(webrtc_max_viewers);
    webrtc_config_.bridge.max_queue_bytes =
      static_cast<size_t>(webrtc_max_queue_bytes);
    webrtc_config_.bridge.max_track_buffer_bytes =
      static_cast<size_t>(webrtc_max_track_buffer_bytes);
    webrtc_config_.bridge.frame_meta_window_ns =
      static_cast<int64_t>(frame_meta_buffer_ms) * 1'000'000LL;
    webrtc_config_.bridge.adaptive_quality.enabled = adaptive_quality_enabled;
    const AvWebRtcRuntimeValidation webrtc_validated =
      validate_av_webrtc_runtime_config(webrtc_config_);
    for (const std::string & warning : webrtc_validated.warnings) {
      RCLCPP_WARN(get_logger(), "%s", warning.c_str());
    }
    webrtc_config_ = webrtc_validated.config;
    capture_enabled_ = capture_enabled;
    eis_imu_device_ = eis_imu_device;
    encode_enabled_ = calibration_mode_ ? false : encode_enabled;
    const double effective_image_publish_fps =
      (calibration_mode_ && image_publish_fps <= 0.0) ? 10.0 : image_publish_fps;
    debug_enabled_ = effective_image_publish_fps > 0.0;
    const int64_t watchdog_timeout_ns =
      static_cast<int64_t>(std::max(1, watchdog_timeout_ms)) * 1'000'000LL;
    const int64_t tap_period_ns = debug_enabled_ ?
      static_cast<int64_t>(1'000'000'000.0 / effective_image_publish_fps) :
      1'000'000'000LL;

    image_pub_ = create_publisher<sensor_msgs::msg::Image>(
      image_topic, rclcpp::QoS(rclcpp::KeepLast(1)));
    info_pub_ = create_publisher<sensor_msgs::msg::CameraInfo>(
      camera_info_topic, rclcpp::QoS(rclcpp::KeepLast(1)));
    diag_pub_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
      "/diagnostics", rclcpp::QoS(10));
    audio_state_pub_ = create_publisher<std_msgs::msg::String>(
      audio_config_.state_topic, rclcpp::QoS(10));

    camera_info_template_.width = static_cast<uint32_t>(std::max(1, width));
    camera_info_template_.height = static_cast<uint32_t>(std::max(1, height));
    camera_info_template_.distortion_model = "plumb_bob";
    camera_info_template_.d.assign(5, 0.0);
    const double fx = fx_param > 0.0 ? fx_param : static_cast<double>(width);
    const double fy = fy_param > 0.0 ? fy_param : static_cast<double>(width);
    const double cx = cx_param > 0.0 ? cx_param : width / 2.0;
    const double cy = cy_param > 0.0 ? cy_param : height / 2.0;
    camera_info_template_.k = {fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0};
    camera_info_template_.r = {1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
    camera_info_template_.p = {fx, 0.0, cx, 0.0, 0.0, fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0};
    if (calibration_load_.file_loaded &&
      calibration_load_.calibration.fx > 0.0 &&
      calibration_load_.calibration.fy > 0.0)
    {
      const EisCalibration & calibration = calibration_load_.calibration;
      camera_info_template_.width = calibration.source_width;
      camera_info_template_.height = calibration.source_height;
      camera_info_template_.d.assign(calibration.d, calibration.d + 5);
      camera_info_template_.k = {
        calibration.fx, 0.0, calibration.cx,
        0.0, calibration.fy, calibration.cy,
        0.0, 0.0, 1.0};
      camera_info_template_.p = {
        calibration.fx, 0.0, calibration.cx, 0.0,
        0.0, calibration.fy, calibration.cy, 0.0,
        0.0, 0.0, 1.0, 0.0};
    }
    try {
      info_mgr_ = std::make_unique<camera_info_manager::CameraInfoManager>(
        this, camera_name, camera_info_url);
      if (info_mgr_->isCalibrated()) {
        camera_info_template_ = info_mgr_->getCameraInfo();
        camera_info_template_.width = static_cast<uint32_t>(std::max(1, width));
        camera_info_template_.height = static_cast<uint32_t>(std::max(1, height));
      }
    } catch (const std::exception & e) {
      info_mgr_.reset();
      RCLCPP_WARN(get_logger(), "camera_info_manager unavailable: %s", e.what());
    }

    CaptureDeviceConfig config;
    config.width = static_cast<uint32_t>(std::max(1, width));
    config.height = static_cast<uint32_t>(std::max(1, height));
    config.buffers = static_cast<uint32_t>(std::max(1, num_buffers));
    config.max_fps = static_cast<uint32_t>(std::max(1, max_fps));
    config.video_device = video_device;
    config.dma_heap = dma_heap;
    config.ros_frame_id = frame_id;
    config.camera_model = camera_model;
    config.calibration_version = calibration_version;

    capture_config_ = config;
    device_ = std::make_unique<V4L2CaptureDevice>();
    pool_ = std::make_unique<FramePool>(
      config.buffers, "capture", watchdog_timeout_ns);
    clock_ = std::make_unique<ClockOffsetEstimator>(
      realtime_now_ns, monotonic_now_ns);
    clock_->refresh();
    pipeline_ = std::make_unique<CapturePipeline>(
      *device_, *pool_, *clock_, config, &monotonic_now_ns);
    tap_ = std::make_unique<DebugTap>(
      config.width, config.height, tap_period_ns);

    pool_->set_overdue_callback(
      [this](const std::string & consumer, uint64_t frame_id_value, int64_t age_ns, int64_t) {
        const std::string message =
        "frame lease watchdog: consumer=" + consumer +
        " frame_id=" + std::to_string(frame_id_value) +
        " age_ms=" + std::to_string(age_ns / 1'000'000LL) +
        ", slot quarantined";
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 1000, "%s", message.c_str());
      });

    EisStageConfig eis_config;
    eis_config.enabled = calibration_mode_ ? false : eis_enabled;
    eis_config.calibration_file =
      eis_calibration_file.empty() ? calibration_file_ : eis_calibration_file;
    eis_config.dma_heap = dma_heap;
    eis_config.output_buffers = static_cast<size_t>(safe_output_buffers);
    eis_config.min_imu_rate_hz = safe_min_rate;
    eis_config.imu_timeout_ns =
      static_cast<int64_t>(safe_timeout_ms) * 1'000'000LL;
    eis_config.imu_max_sample_gap_ns =
      static_cast<int64_t>(safe_gap_ms) * 1'000'000LL;
    eis_config.imu_device = eis_imu_device;
    eis_config.imu_address = static_cast<uint8_t>(safe_address);
    eis_config.imu_gyro_fsr = static_cast<uint8_t>(safe_gyro_fsr);
    eis_config.imu_dlpf = static_cast<uint8_t>(safe_dlpf);
    eis_config.imu_rate_div = static_cast<uint8_t>(safe_rate_div);
    eis_config.recovery_stable_ns =
      static_cast<int64_t>(safe_recovery_ms) * 1'000'000LL;
    eis_config.gpu_retry_ns =
      static_cast<int64_t>(safe_gpu_retry_ms) * 1'000'000LL;
    eis_config.calibration_reload_ns =
      static_cast<int64_t>(safe_reload_ms) * 1'000'000LL;
    eis_config.stabilization_tau_s = safe_tau;
    eis_config.warp_rows = static_cast<uint32_t>(safe_warp_rows);
    eis_config.lookahead_frames = 0;
    eis_config.gpu_enabled = eis_gpu_enabled;
    eis_config.gpu_device = eis_gpu_device;
    eis_config.output_watchdog_ns = watchdog_timeout_ns;
    eis_config.warp_budget_ns = static_cast<int64_t>(safe_budget_ms * 1'000'000.0);

    eis_stage_ = std::make_unique<EisStage>(eis_config, &monotonic_now_ns);
    std::string eis_config_error;
    if (!eis_stage_->configure(eis_config_error)) {
      RCLCPP_WARN(
        get_logger(), "EIS configure failed: %s", eis_config_error.c_str());
    }
    if (calibration_mode_) {
      auto imu_source = std::make_unique<Mpu6050I2cSource>(
        Mpu6050I2cSource::Config{
          eis_imu_device, static_cast<uint8_t>(safe_address),
          static_cast<uint8_t>(safe_gyro_fsr), static_cast<uint8_t>(safe_dlpf),
          static_cast<uint8_t>(safe_rate_div)},
        &monotonic_now_ns);
      ImuReader::Config imu_config;
      imu_config.address = static_cast<uint8_t>(safe_address);
      imu_config.gyro_fsr = static_cast<uint8_t>(safe_gyro_fsr);
      imu_config.dlpf = static_cast<uint8_t>(safe_dlpf);
      imu_config.sample_rate_div = static_cast<uint8_t>(safe_rate_div);
      imu_config.min_rate_hz = safe_min_rate;
      imu_config.dropout_timeout_ns =
        static_cast<int64_t>(safe_timeout_ms) * 1'000'000LL;
      calibration_imu_ = std::make_unique<ImuReader>(
        std::move(imu_source), imu_config, &monotonic_now_ns);
      imu_debug_pub_ = create_publisher<sensor_msgs::msg::Imu>(
        imu_debug_topic_, rclcpp::QoS(50));
      const int clamped_hz = std::clamp(imu_debug_hz, 1, 1000);
      const int64_t period_ms = std::max<int64_t>(1, 1000 / clamped_hz);
      calibration_imu_->start();
      imu_debug_timer_ = create_wall_timer(
        std::chrono::milliseconds(period_ms), [this]() {publish_imu_debug();});
      RCLCPP_INFO(
        get_logger(),
        "calibration mode enabled: image_fps=%.1f imu_topic=%s imu_hz=%d",
        effective_image_publish_fps, imu_debug_topic_.c_str(), clamped_hz);
    }
    if (encode_enabled_) {
      EncodeStageConfig encode_config;
      encode_config.enabled = true;
      encode_config.encoder.width = safe_encode_width;
      encode_config.encoder.height = safe_encode_height;
      encode_config.encoder.fps = safe_encode_fps;
      encode_config.encoder.bitrate_bps = safe_encode_bitrate;
      encode_config.encoder.gop_frames = safe_encode_gop;
      encode_config.encoder.level = safe_encode_level;
      encode_config.encoder.low_delay_split = encode_low_delay_split;
      encode_config.encoder.split_arg = safe_encode_split_arg;
      encode_config.max_pending_frames =
        static_cast<size_t>(safe_encode_max_pending);
      encode_config.max_queue_bytes =
        static_cast<size_t>(safe_encode_max_queue);
      encode_config.fallback_enabled = true;
      std::function<std::unique_ptr<VideoEncoder>(std::string &)> primary_factory =
        [](std::string & factory_error) {
          return make_h264_video_encoder(factory_error);
        };
      std::function<std::unique_ptr<VideoEncoder>(std::string &)> fallback_factory =
        [](std::string & factory_error) {
          return make_software_h264_video_encoder(factory_error);
        };
      VideoScalerConfig scaler_config;
      scaler_config.prefer_hardware = true;
      scaler_config.dma_heap = dma_heap;
      scaler_config.now_fn = &monotonic_now_ns;
      std::string scaler_error;
      auto scaler = make_nv12_video_scaler(scaler_config, scaler_error);
      encode_stage_ = std::make_unique<EncodeStage>(
        encode_config, std::move(primary_factory), std::move(fallback_factory),
        &monotonic_now_ns, std::move(scaler));
      if (!scaler_error.empty()) {
        RCLCPP_WARN(
          get_logger(), "video scaler init: %s", scaler_error.c_str());
      }
      std::string start_error;
      if (encode_stage_->start(start_error)) {
        encode_ok_ = true;
        RCLCPP_INFO(
          get_logger(),
          "encode: encoder=%s bitrate=%d fps=%d gop=%d pending=%zu queue_bytes=%zu",
          encode_stage_->status().encoder_name.c_str(),
          safe_encode_bitrate, safe_encode_fps,
          encode_stage_->status().config.resolved_gop_frames(),
          encode_config.max_pending_frames, encode_config.max_queue_bytes);
      } else {
        encode_error_ = start_error;
        RCLCPP_WARN(get_logger(), "encode start failed: %s", encode_error_.c_str());
      }
    }

    if (perception_enabled_) {
      perception_processor_ =
        std::make_unique<PerceptionProcessor>(perception_processor_config);
      perception_stage_ = std::make_unique<PerceptionStage>(perception_config);
      perception_stage_->set_result_sink(
        [this](PerceptionFrameResult && result, int64_t now_ns) {
          if (!perception_processor_) {
            return;
          }
          PerceptionPoseInputs poses;
          if (tf_buffer_) {
            PoseStamped map_from_base;
            PoseStamped base_from_camera;
            lookup_pose(result.meta, map_from_base, base_from_camera);
            poses.map_from_base_capture = to_rigid_transform(map_from_base);
            poses.base_from_camera = to_rigid_transform(base_from_camera);
            PoseStamped latest;
            lookup_latest_ego(latest);
            poses.map_from_base_publish = to_rigid_transform(latest);
          }
          PerceptionProcessorOutput out;
          if (perception_processor_->process(
            std::move(result), poses, now_ns, out) && out.published && webrtc_)
          {
            webrtc_->submit_perception(std::move(out.message));
          }
        });
      std::string perception_start_error;
      if (perception_stage_->start(perception_start_error)) {
        perception_ok_ = perception_stage_->running();
        if (perception_ok_) {
          const PerceptionStageStats perception_stats =
            perception_stage_->status(monotonic_now_ns()).stats;
          RCLCPP_INFO(
            get_logger(),
            "perception: seg=%s depth=%s target_fps=%.1f stride=%u workers=%u+%u "
            "ring=%u window=%u",
            perception_seg_model.c_str(), perception_depth_model.c_str(),
            perception_stats.current_fps, perception_stats.active_stride,
            static_cast<unsigned>(perception_config.seg_workers),
            static_cast<unsigned>(
              perception_config.depth_enabled ? perception_config.depth_workers : 0),
            static_cast<unsigned>(perception_config.ring_capacity),
            static_cast<unsigned>(perception_config.in_flight_window));
        }
      } else {
        perception_error_ = perception_start_error;
        perception_ok_ = false;
        RCLCPP_WARN(
          get_logger(), "perception start failed: %s",
          perception_start_error.c_str());
      }
    }
    eis_stage_->add_consumer(
      [this](const FrameLease & lease, int64_t now_ns) {
        const bool subscribers = debug_enabled_ &&
        (image_pub_->get_subscription_count() > 0 ||
        info_pub_->get_subscription_count() > 0);
        tap_->offer(lease, now_ns, subscribers);
      });
    if (encode_stage_ && encode_ok_) {
      eis_stage_->add_consumer(
        [this](const FrameLease & lease, int64_t now_ns) {
          if (encode_stage_) {
            encode_stage_->offer(lease, now_ns);
          }
        });
    }
    if (perception_stage_ && perception_ok_) {
      eis_stage_->add_consumer(
        [this](const FrameLease & lease, int64_t now_ns) {
          if (perception_stage_) {
            perception_stage_->offer(lease, now_ns);
          }
        });
    }

    if (webrtc_config_.pose_enabled) {
      tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
      tf_subscription_ = create_subscription<tf2_msgs::msg::TFMessage>(
        "/tf", rclcpp::QoS(100),
        [this](const tf2_msgs::msg::TFMessage::SharedPtr message) {
          if (!tf_buffer_) {
            return;
          }
          for (const auto & transform : message->transforms) {
            try {
              tf_buffer_->setTransform(transform, "robot_webrtc_av", false);
            } catch (const std::exception &) {
            }
          }
        });
      tf_static_subscription_ = create_subscription<tf2_msgs::msg::TFMessage>(
        "/tf_static", rclcpp::QoS(100).transient_local(),
        [this](const tf2_msgs::msg::TFMessage::SharedPtr message) {
          if (!tf_buffer_) {
            return;
          }
          for (const auto & transform : message->transforms) {
            try {
              tf_buffer_->setTransform(transform, "robot_webrtc_av", true);
            } catch (const std::exception &) {
            }
          }
        });
    }
    audio_ = std::make_unique<AudioPipeline>(audio_config_);
    if (audio_config_.enabled) {
      std::string audio_open_error;
      const bool audio_opened = audio_->open(audio_open_error);
      if (audio_opened) {
        const AudioStatus audio_status = audio_->status();
        RCLCPP_INFO(
          get_logger(),
          "audio: device=%s fallback=%s aec=%s ptt_mode=%s volume=%d%%",
          audio_status.device.c_str(),
          audio_status.fallback_active ? "active" : "off",
          audio_status.aec_available ? "active" : "half-duplex",
          audio_status.ptt_mode ? "ptt" : "full-duplex",
          audio_config_.volume_percent);
      } else {
        RCLCPP_WARN(
          get_logger(), "audio open failed (retrying in background): %s",
          audio_open_error.c_str());
      }
      // start() also keeps retrying when the device was not available yet.
      audio_->start();
    } else {
      RCLCPP_WARN(get_logger(), "audio disabled by audio_enabled=false");
    }
    if (!calibration_mode_) {
      webrtc_ = std::make_unique<AvWebRtcRuntime>(webrtc_config_, encode_stage_.get());
      webrtc_->set_audio_port(audio_.get());
      webrtc_->set_audio_packet_port(audio_.get());
      control_state_subscription_ =
        create_subscription<std_msgs::msg::String>(
        "/robot_webrtc/control_state", rclcpp::QoS(1).transient_local(),
        [this](std_msgs::msg::String::SharedPtr message) {
          if (!webrtc_ || !message) {
            return;
          }
          webrtc_->set_active_controller(
            active_controller_from_control_state_json(message->data));
        });
    }
    degradation_command_subscription_ =
      create_subscription<std_msgs::msg::String>(
      "/robot_webrtc/av/degradation_command", rclcpp::QoS(10),
      [this](std_msgs::msg::String::SharedPtr message) {
        if (message) {
          handle_degradation_command(message->data);
        }
      });
    if (fault_injection_enabled_) {
      fault_injection_subscription_ =
        create_subscription<std_msgs::msg::String>(
        "/robot_webrtc/av/fault_injection", rclcpp::QoS(10),
        [this](std_msgs::msg::String::SharedPtr message) {
          if (message) {
            handle_fault_injection(message->data);
          }
        });
    }
    if (!calibration_mode_) {
      AvWebRtcLogSink log_sink;
      log_sink.info = [this](const std::string & message) {
          RCLCPP_INFO(get_logger(), "%s", message.c_str());
        };
      log_sink.warn = [this](const std::string & message) {
          RCLCPP_WARN(get_logger(), "%s", message.c_str());
        };
      log_sink.error = [this](const std::string & message) {
          RCLCPP_ERROR(get_logger(), "%s", message.c_str());
        };
      webrtc_->set_log_sink(std::move(log_sink));
      webrtc_->set_pose_lookup(
        [this](
          const FrameMeta & meta, PoseStamped & map_from_base,
          PoseStamped & base_from_camera) {
          lookup_pose(meta, map_from_base, base_from_camera);
        });
      webrtc_->start();
    }
    pipeline_->add_consumer(
      "eis",
      [this](const FrameLease & lease, int64_t now_ns) {
        if (eis_stage_) {
          eis_stage_->offer(lease, now_ns);
        }
      },
      FramePriority::kHigh);
    std::string eis_start_error;
    if (!eis_stage_->start(eis_start_error)) {
      RCLCPP_WARN(
        get_logger(), "EIS stage start failed: %s", eis_start_error.c_str());
    }

    if (capture_enabled_) {
      std::string error;
      if (pipeline_->start(error)) {
        capture_stream_start_ns_ = monotonic_now_ns();
        capture_ok_ = true;
        capture_mmap_active_ = false;
        capture_trial_primary_ = false;
        capture_unavailable_ = false;
      } else if (capture_fallback_enabled_) {
        capture_primary_error_ = error;
        RCLCPP_WARN(
          get_logger(), "capture primary start failed: %s; trying V4L2 MMAP+CPU fallback",
          error.c_str());
        CaptureDeviceConfig fallback_config = capture_config_;
        fallback_config.mmap_copy = true;
        std::string fallback_error;
        if (pipeline_->restart_with_config(fallback_config, fallback_error)) {
          capture_stream_start_ns_ = monotonic_now_ns();
          capture_ok_ = true;
          capture_mmap_active_ = true;
          capture_unavailable_ = false;
          capture_last_error_ = error;
          capture_error_ = error;
          RCLCPP_WARN(
            get_logger(), "capture running in V4L2 MMAP+CPU fallback (primary: %s)",
            error.c_str());
        } else {
          capture_error_ = error + "; mmap fallback: " + fallback_error;
          capture_last_error_ = capture_error_;
          capture_ok_ = false;
          capture_unavailable_ = true;
          capture_mmap_active_ = false;
          RCLCPP_ERROR(
            get_logger(), "capture start failed: %s", capture_error_.c_str());
        }
      } else {
        capture_error_ = error;
        capture_primary_error_ = error;
        capture_last_error_ = error;
        capture_ok_ = false;
        capture_unavailable_ = true;
        RCLCPP_ERROR(get_logger(), "capture start failed: %s", error.c_str());
      }
    } else {
      RCLCPP_WARN(get_logger(), "capture disabled by capture_enabled=false");
    }

    RCLCPP_INFO(
      get_logger(),
      "robot_webrtc_av: robot_id=%s device=%s %dx%d max_fps=%d buffers=%d frame_id=%s "
      "camera_model=%s debug_fps=%.1f capture=%s",
      robot_id_.c_str(), video_device.c_str(), width, height, max_fps, num_buffers,
      frame_id.c_str(), camera_model.c_str(), effective_image_publish_fps,
      capture_ok_ ? "running" : "unavailable");
    RCLCPP_INFO(
      get_logger(), "optional dependencies: %s",
      common::capability_summary().c_str());

    diag_start_ns_ = monotonic_now_ns();
    running_.store(true);
    publish_thread_ = std::thread([this]() {publish_loop();});
    if (capture_enabled_) {
      capture_thread_ = std::thread([this]() {capture_loop();});
    }
    diag_timer_ = create_wall_timer(
      std::chrono::seconds(1), [this]() {publish_diagnostics();});
  }

  ~AvNode() override
  {
    running_.store(false);
    if (imu_debug_timer_) {
      imu_debug_timer_.reset();
    }
    if (calibration_imu_) {
      calibration_imu_->stop();
    }
    if (capture_thread_.joinable()) {
      capture_thread_.join();
    }
    if (pipeline_) {
      pipeline_->stop();
    }
    if (eis_stage_) {
      eis_stage_->stop();
    }
    if (perception_stage_) {
      perception_stage_->stop();
    }
    if (publish_thread_.joinable()) {
      publish_thread_.join();
    }
    if (webrtc_) {
      webrtc_->stop();
      webrtc_.reset();
    }
    if (encode_stage_) {
      encode_stage_->stop();
    }
    if (audio_) {
      audio_->close();
      audio_.reset();
    }
    if (lock_fd_ >= 0) {
      ::close(lock_fd_);
      lock_fd_ = -1;
    }
  }

private:
  void acquire_device_lock(const std::string & path)
  {
    if (path.empty()) {
      return;
    }
    const int fd = ::open(path.c_str(), O_CREAT | O_RDWR | O_CLOEXEC, 0666);
    if (fd < 0) {
      RCLCPP_WARN(
        get_logger(), "cannot open device lock file %s: %s",
        path.c_str(), std::strerror(errno));
      return;
    }
    if (flock(fd, LOCK_EX | LOCK_NB) != 0) {
      ::close(fd);
      throw std::runtime_error(
              "robot_webrtc_av device lock is held by another process: " + path);
    }
    if (ftruncate(fd, 0) == 0) {
      const std::string pid = std::to_string(static_cast<long>(getpid()));
      const ssize_t ignored = ::write(fd, pid.data(), pid.size());
      (void)ignored;
    }
    lock_fd_ = fd;
  }

  void publish_imu_debug()
  {
    if (!calibration_imu_ || !imu_debug_pub_ ||
      imu_debug_pub_->get_subscription_count() == 0)
    {
      return;
    }
    ImuSample sample;
    if (!calibration_imu_->latest(sample) || sample.ts_mono_ns <= last_imu_debug_ts_) {
      return;
    }
    last_imu_debug_ts_ = sample.ts_mono_ns;
    constexpr double kDegToRad = 3.14159265358979323846 / 180.0;
    constexpr double kStandardGravity = 9.80665;
    sensor_msgs::msg::Imu message;
    const int64_t ros_stamp_ns =
      sample.ts_mono_ns + (clock_ ? clock_->offset_ns() : 0);
    message.header.stamp = to_stamp(ros_stamp_ns);
    message.header.frame_id = imu_frame_id_;
    message.orientation.w = 1.0;
    message.orientation_covariance[0] = -1.0;
    message.angular_velocity.x = sample.gyro_dps[0] * kDegToRad;
    message.angular_velocity.y = sample.gyro_dps[1] * kDegToRad;
    message.angular_velocity.z = sample.gyro_dps[2] * kDegToRad;
    message.linear_acceleration.x = sample.accel_g[0] * kStandardGravity;
    message.linear_acceleration.y = sample.accel_g[1] * kStandardGravity;
    message.linear_acceleration.z = sample.accel_g[2] * kStandardGravity;
    imu_debug_pub_->publish(message);
    imu_debug_published_++;
  }

  int64_t epoch_ms() const
  {
    return realtime_now_ns() / 1'000'000LL;
  }

  bool switch_capture_mode(bool mmap_copy, std::string & error)
  {
    error.clear();
    if (!pipeline_ || !pool_) {
      error = "capture pipeline unavailable";
      return false;
    }
    pipeline_->stop();
    const int64_t deadline = monotonic_now_ns() + 800'000'000LL;
    while (pool_->stats().slots_leased > 0 && monotonic_now_ns() < deadline) {
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    if (pool_->stats().slots_leased > 0) {
      error = "capture pool leases still active during mode switch";
      return false;
    }
    CaptureDeviceConfig config = capture_config_;
    config.mmap_copy = mmap_copy;
    const bool restarted = pipeline_->restart_with_config(config, error);
    if (restarted) {
      capture_stream_start_ns_ = monotonic_now_ns();
    }
    return restarted;
  }

  void poll_isp(int64_t now_ns)
  {
    std::lock_guard<std::mutex> degradation_lock(degradation_mutex_);
    if (!capture_enabled_ || isp_process_name_.empty()) {
      return;
    }
    if (now_ns < isp_next_check_ns_) {
      return;
    }
    isp_next_check_ns_ = now_ns + isp_check_interval_ns_;
    const bool alive = common::process_running_by_name(isp_process_name_);
    if (alive) {
      isp_process_ok_.store(true);
      isp_restart_attempt_.store(0);
      isp_restart_exhausted_.store(false);
      isp_next_restart_ns_.store(0);
      {
        std::lock_guard<std::mutex> lock(state_error_mutex_);
        isp_last_error_.clear();
      }
      return;
    }
    isp_process_ok_.store(false);
    {
      std::lock_guard<std::mutex> lock(state_error_mutex_);
      isp_last_error_ = "process " + isp_process_name_ + " not running";
    }
    auto & isp_service = degradation_.service(common::ServiceId::kIsp);
    const bool held = isp_service.manual_hold();
    const bool forced = isp_force_retry_.exchange(false);
    if (held && !forced) {
      return;
    }
    if (isp_restart_exhausted_.load()) {
      return;
    }
    int64_t next_restart = isp_next_restart_ns_.load();
    if (next_restart == 0) {
      if (forced) {
        next_restart = now_ns;
      } else {
        next_restart = now_ns + 2'000'000'000LL;
        isp_next_restart_ns_.store(next_restart);
      }
    }
    if (now_ns < next_restart) {
      return;
    }
    common::restart_system_service_async(isp_service_name_);
    const int attempt = isp_restart_attempt_.fetch_add(1) + 1;
    if (attempt >= 3) {
      isp_restart_exhausted_.store(true);
      isp_next_restart_ns_.store(0);
    } else {
      static constexpr int64_t kDelaysNs[] = {
        2000000000LL, 5000000000LL, 10000000000LL};
      const size_t index = static_cast<size_t>(std::min(attempt, 2));
      isp_next_restart_ns_.store(now_ns + kDelaysNs[index]);
    }
  }

  void handle_capture_health(int64_t now_ns, bool dequeued)
  {
    std::lock_guard<std::mutex> degradation_lock(degradation_mutex_);
    if (!capture_enabled_ || !pipeline_ || !capture_fallback_enabled_) {
      return;
    }
    const bool pipeline_running = pipeline_->running();
    const int err = device_ ? device_->last_dequeue_errno() : 0;
    if (dequeued) {
      capture_error_streak_ = 0;
    } else if (err != 0) {
      capture_error_streak_++;
    }
    const bool fatal = err == ENOENT || err == ENODEV;
    // Give the sensor a short startup grace after every (re)start before the
    // 1.0 s no-frame rule applies, so warm-up is not mistaken for a stall.
    constexpr int64_t kStartupGraceNs = 2'000'000'000LL;
    const int64_t reference_ns = std::max(
      pipeline_->last_frame_mono_ns(),
      capture_stream_start_ns_ + kStartupGraceNs);
    const bool no_frames = pipeline_running &&
      now_ns - reference_ns >= 1'000'000'000LL;
    bool injected_failure = false;
    if (!capture_mmap_active_.load() && capture_fault_primary_.load()) {
      capture_fault_primary_.store(false);
      injected_failure = true;
    }
    const bool primary_failed = fatal || capture_error_streak_ >= 3 ||
      no_frames || injected_failure;
    const std::string error_text = injected_failure ?
      "fault injection: capture primary failure" :
      (err != 0 ? std::strerror(err) :
      (no_frames ? "no frames for 1.0 s" : "capture failure"));
    auto & capture_service = degradation_.service(common::ServiceId::kCapture);
    if (pipeline_running) {
      if (!capture_mmap_active_.load() && !capture_trial_primary_.load()) {
        if (primary_failed) {
          std::string switch_error;
          if (switch_capture_mode(true, switch_error)) {
            capture_mmap_active_.store(true);
            capture_trial_primary_.store(false);
            capture_unavailable_.store(false);
            capture_ok_ = true;
            {
              std::lock_guard<std::mutex> lock(state_error_mutex_);
              capture_last_error_ = error_text;
            }
            const auto capture_stats = pipeline_->stats();
            capture_service.mark_degraded(
              "capture_v4l2_mmap", error_text, "probe V4L2 DMABUF primary",
              now_ns, epoch_ms());
            const std::string switch_stats = "dequeued=" +
              std::to_string(capture_stats.dequeued) + " accepted=" +
              std::to_string(capture_stats.accepted) + " paced_drop=" +
              std::to_string(capture_stats.paced_dropped);
            RCLCPP_WARN(
              get_logger(),
              "capture switched to V4L2 MMAP+CPU fallback: %s (%s)",
              error_text.c_str(), switch_stats.c_str());
          } else {
            capture_mmap_active_.store(false);
            capture_trial_primary_.store(false);
            capture_unavailable_.store(true);
            capture_ok_ = false;
            const std::string combined = error_text +
              "; mmap fallback: " + switch_error;
            {
              std::lock_guard<std::mutex> lock(state_error_mutex_);
              capture_last_error_ = combined;
            }
            capture_service.mark_degraded(
              "capture_v4l2_mmap", combined, "probe capture primary",
              common::ServiceStatus::kDisabled, now_ns, epoch_ms());
            RCLCPP_ERROR(
              get_logger(), "capture unavailable: %s", combined.c_str());
          }
          capture_error_streak_ = 0;
        }
      } else if (capture_trial_primary_.load()) {
        if (primary_failed) {
          capture_trial_primary_.store(false);
          capture_service.record_probe_failed(now_ns, error_text);
          std::string switch_error;
          if (switch_capture_mode(true, switch_error)) {
            capture_mmap_active_.store(true);
            capture_unavailable_.store(false);
            capture_ok_ = true;
            std::lock_guard<std::mutex> lock(state_error_mutex_);
            capture_last_error_ = error_text;
          } else {
            capture_mmap_active_.store(false);
            capture_unavailable_.store(true);
            capture_ok_ = false;
            const std::string combined = error_text + "; mmap: " + switch_error;
            {
              std::lock_guard<std::mutex> lock(state_error_mutex_);
              capture_last_error_ = combined;
            }
            capture_service.mark_degraded(
              "capture_v4l2_mmap", combined, "probe capture primary",
              common::ServiceStatus::kDisabled, now_ns, epoch_ms());
          }
          capture_error_streak_ = 0;
        } else if (capture_service.probe_due(now_ns)) {
          if (capture_service.record_primary_healthy(now_ns)) {
            capture_trial_primary_.store(false);
            capture_mmap_active_.store(false);
            capture_unavailable_.store(false);
            capture_ok_ = true;
            std::lock_guard<std::mutex> lock(state_error_mutex_);
            capture_last_error_.clear();
            RCLCPP_INFO(
              get_logger(), "capture recovered to V4L2 DMABUF primary");
          }
        }
      } else if (capture_mmap_active_.load()) {
        if (primary_failed) {
          pipeline_->stop();
          capture_mmap_active_.store(false);
          capture_trial_primary_.store(false);
          capture_unavailable_.store(true);
          capture_ok_ = false;
          {
            std::lock_guard<std::mutex> lock(state_error_mutex_);
            capture_last_error_ = error_text;
          }
          capture_service.mark_degraded(
            "capture_v4l2_mmap", error_text, "probe capture primary",
            common::ServiceStatus::kDisabled, now_ns, epoch_ms());
          RCLCPP_ERROR(
            get_logger(), "capture unavailable (MMAP fallback failed): %s",
            error_text.c_str());
          capture_error_streak_ = 0;
        } else if (capture_service.probe_due(now_ns)) {
          std::string primary_error;
          if (switch_capture_mode(false, primary_error)) {
            capture_mmap_active_.store(false);
            capture_trial_primary_.store(true);
            capture_unavailable_.store(false);
            capture_ok_ = true;
            capture_service.mark_degraded(
              "capture_v4l2_mmap", "probing V4L2 DMABUF primary",
              "probe V4L2 DMABUF primary", now_ns, epoch_ms());
            if (capture_service.record_primary_healthy(now_ns)) {
              capture_trial_primary_.store(false);
            }
            RCLCPP_INFO(
              get_logger(), "capture probing V4L2 DMABUF primary");
          } else {
            capture_service.record_probe_failed(now_ns, primary_error);
            std::string fallback_error;
            if (switch_capture_mode(true, fallback_error)) {
              capture_mmap_active_.store(true);
              capture_unavailable_.store(false);
              capture_ok_ = true;
              std::lock_guard<std::mutex> lock(state_error_mutex_);
              capture_last_error_ = primary_error;
            } else {
              capture_mmap_active_.store(false);
              capture_unavailable_.store(true);
              capture_ok_ = false;
              const std::string combined = primary_error +
                "; mmap: " + fallback_error;
              {
                std::lock_guard<std::mutex> lock(state_error_mutex_);
                capture_last_error_ = combined;
              }
              capture_service.mark_degraded(
                "capture_v4l2_mmap", combined, "probe capture primary",
                common::ServiceStatus::kDisabled, now_ns, epoch_ms());
            }
          }
          capture_error_streak_ = 0;
        }
      }
    } else if (capture_service.probe_due(now_ns)) {
      std::string primary_error;
      if (switch_capture_mode(false, primary_error)) {
        capture_unavailable_.store(false);
        capture_mmap_active_.store(false);
        capture_trial_primary_.store(true);
        capture_ok_ = true;
        capture_service.mark_degraded(
          "capture_v4l2_mmap", "probing V4L2 DMABUF primary",
          "probe V4L2 DMABUF primary", now_ns, epoch_ms());
        if (capture_service.record_primary_healthy(now_ns)) {
          capture_trial_primary_.store(false);
        }
        capture_error_streak_ = 0;
      } else {
        std::string mmap_error;
        if (switch_capture_mode(true, mmap_error)) {
          capture_unavailable_.store(false);
          capture_mmap_active_.store(true);
          capture_trial_primary_.store(false);
          capture_ok_ = true;
          {
            std::lock_guard<std::mutex> lock(state_error_mutex_);
            capture_last_error_ = primary_error;
          }
          capture_service.record_probe_failed(now_ns, primary_error);
          capture_service.mark_degraded(
            "capture_v4l2_mmap", primary_error, "probe V4L2 DMABUF primary",
            common::ServiceStatus::kDegraded, now_ns, epoch_ms());
          RCLCPP_WARN(
            get_logger(), "capture back in V4L2 MMAP+CPU fallback: %s",
            primary_error.c_str());
        } else {
          const std::string combined = primary_error + "; mmap: " + mmap_error;
          capture_service.record_probe_failed(now_ns, combined);
          capture_service.mark_degraded(
            "capture_v4l2_mmap", combined, "probe capture primary",
            common::ServiceStatus::kDisabled, now_ns, epoch_ms());
          std::lock_guard<std::mutex> lock(state_error_mutex_);
          capture_last_error_ = combined;
        }
        capture_error_streak_ = 0;
      }
    }
  }

  void refresh_degradation(int64_t now_ns)
  {
    std::lock_guard<std::mutex> degradation_lock(degradation_mutex_);
    const int64_t epoch = epoch_ms();
    auto & capture_service = degradation_.service(common::ServiceId::kCapture);
    std::string capture_error;
    {
      std::lock_guard<std::mutex> lock(state_error_mutex_);
      capture_error = capture_last_error_;
    }
    if (!capture_enabled_ || !pipeline_) {
      capture_service.mark_disabled_clean();
    } else if (!capture_fallback_enabled_) {
      capture_service.mark_ok(now_ns);
    } else if (capture_unavailable_.load() || !capture_ok_) {
      capture_service.mark_degraded(
        "capture_v4l2_mmap", capture_error.empty() ? "capture unavailable" : capture_error,
        "probe capture primary", common::ServiceStatus::kDisabled, now_ns, epoch);
    } else if (capture_mmap_active_.load() || capture_trial_primary_.load()) {
      capture_service.mark_degraded(
        "capture_v4l2_mmap", capture_error.empty() ? "V4L2 MMAP+CPU fallback" :
        capture_error, "probe V4L2 DMABUF primary", now_ns, epoch);
    } else {
      capture_service.mark_ok(now_ns);
    }

    auto & isp_service = degradation_.service(common::ServiceId::kIsp);
    if (!capture_enabled_ || isp_process_name_.empty()) {
      isp_service.mark_disabled_clean();
    } else if (isp_process_ok_.load()) {
      isp_service.mark_ok(now_ns);
    } else {
      std::string isp_error;
      {
        std::lock_guard<std::mutex> lock(state_error_mutex_);
        isp_error = isp_last_error_;
      }
      if (isp_error.empty()) {
        isp_error = "rkaiq 3A service unavailable";
      }
      isp_service.mark_degraded(
        "isp_3a_unavailable", isp_error,
        isp_restart_exhausted_.load() ? "manual retry rkaiq service" :
        "restart rkaiq_3A service", now_ns, epoch);
    }

    const EncodeStageStatus encode_status =
      encode_stage_ ? encode_stage_->status() : EncodeStageStatus{};
    auto & rga_service = degradation_.service(common::ServiceId::kRga);
    if (encode_stage_ && encode_status.scaler_available) {
      if (encode_status.scaler_fallback) {
        rga_service.mark_degraded(
          "rga_cpu_fallback",
          encode_status.scaler_error.empty() ? "RGA unavailable" : encode_status.scaler_error,
          "probe RGA primary", now_ns, epoch);
      } else if (encode_status.scaler_name == "rga") {
        rga_service.mark_ok(now_ns);
      } else {
        rga_service.mark_disabled_clean();
      }
    } else {
      rga_service.mark_disabled_clean();
    }

    const EisStageStatus eis_status =
      eis_stage_ ? eis_stage_->status(now_ns) : EisStageStatus{};
    auto & eis_service = degradation_.service(common::ServiceId::kEis);
    if (!eis_status.controller.requested) {
      eis_service.mark_disabled_clean();
    } else if (eis_status.controller.active) {
      eis_service.mark_ok(now_ns);
    } else {
      std::string eis_error = eis_bypass_reason_name(eis_status.controller.reason);
      if (eis_status.manual_hold) {
        eis_error = "manual_hold";
      }
      eis_service.mark_degraded(
        "eis_bypassed", eis_error, "probe EIS primary", now_ns, epoch);
    }

    auto & mpp_service = degradation_.service(common::ServiceId::kMpp);
    if (!encode_enabled_) {
      mpp_service.mark_disabled_clean();
    } else if (!encode_stage_) {
      mpp_service.mark_degraded(
        "encode_sw_fallback", encode_error_.empty() ? "encoder unavailable" : encode_error_,
        "probe MPP primary", common::ServiceStatus::kDisabled, now_ns, epoch);
    } else if (encode_status.fallback_active) {
      std::string mpp_error = encode_status.primary_error;
      if (mpp_error.empty()) {
        mpp_error = encode_status.error;
      }
      if (mpp_error.empty()) {
        mpp_error = "MPP unavailable; x264 fallback active";
      }
      mpp_service.mark_degraded(
        "encode_sw_fallback", mpp_error, "probe MPP primary", now_ns, epoch);
    } else if (encode_status.available) {
      mpp_service.mark_ok(now_ns);
    } else {
      std::string err = encode_status.error.empty() ? encode_error_ : encode_status.error;
      mpp_service.mark_degraded(
        "encode_sw_fallback", err.empty() ? "encoder unavailable" : err,
        "probe MPP primary", common::ServiceStatus::kDisabled, now_ns, epoch);
    }

    const PerceptionStageStatus perception_status =
      perception_stage_ ? perception_stage_->status(now_ns) : PerceptionStageStatus{};
    auto & rknn_service = degradation_.service(common::ServiceId::kRknn);
    const bool ai_stopped = !perception_ok_ || !perception_status.available ||
      perception_status.stats.degrade_level >=
      static_cast<uint64_t>(PerceptionDegradeLevel::kStopped);
    if (!perception_enabled_ || !perception_stage_) {
      rknn_service.mark_disabled_clean();
    } else if (ai_stopped) {
      std::string err = perception_error_.empty() ? perception_status.error : perception_error_;
      if (err.empty()) {
        err = "AI stopped by degradation ladder";
      }
      rknn_service.mark_degraded(
        "ai_disabled", err, "probe RKNN primary",
        common::ServiceStatus::kDisabled, now_ns, epoch);
    } else if (perception_status.stats.degrade_level > 0) {
      const PerceptionDegradeLevel level =
        static_cast<PerceptionDegradeLevel>(perception_status.stats.degrade_level);
      const std::string action = perception_status.manual_hold ?
        "manual hold" : "wait for calm window or retry";
      rknn_service.mark_degraded(
        "ai_degraded", degrade_level_name(level), action, now_ns, epoch);
    } else {
      rknn_service.mark_ok(now_ns);
    }

    const AudioStatus audio_status = audio_ ? audio_->status() : AudioStatus{};
    auto & audio_service = degradation_.service(common::ServiceId::kAudio);
    if (!audio_config_.enabled || !audio_) {
      audio_service.mark_disabled_clean();
    } else if (!audio_status.available) {
      audio_service.mark_degraded(
        "audio_disabled",
        audio_status.last_error.empty() ? "audio unavailable" : audio_status.last_error,
        "reopen audio", common::ServiceStatus::kDisabled, now_ns, epoch);
    } else if (audio_status.fallback_active) {
      audio_service.mark_degraded(
        "audio_plughw",
        audio_status.last_error.empty() ? "plughw fallback active" : audio_status.last_error,
        "probe hw primary", now_ns, epoch);
    } else if (!audio_status.aec_available) {
      audio_service.mark_degraded(
        "audio_half_duplex",
        audio_status.aec_error.empty() ? "AEC unavailable" : audio_status.aec_error,
        "retry AEC", now_ns, epoch);
    } else {
      audio_service.mark_ok(now_ns);
    }

    const AvWebRtcRuntimeStatus webrtc_status =
      webrtc_ ? webrtc_->status() : AvWebRtcRuntimeStatus{};
    auto & webrtc_service = degradation_.service(common::ServiceId::kWebrtc);
    const bool signaling_rejected =
      webrtc_status.signaling_state.rfind("rejected", 0) == 0;
    const bool signaling_failed = signaling_rejected ||
      !webrtc_status.signaling_error.empty();
    if (!webrtc_status.streaming || !webrtc_) {
      webrtc_service.mark_disabled_clean();
    } else if (signaling_failed) {
      webrtc_service.mark_degraded(
        "webrtc_degraded",
        !webrtc_status.signaling_error.empty() ?
        webrtc_status.signaling_error : webrtc_status.signaling_state,
        "retry signaling", now_ns, epoch);
    } else {
      webrtc_service.mark_ok(now_ns);
    }
  }

  void handle_degradation_command(const std::string & payload)
  {
    std::lock_guard<std::mutex> degradation_lock(degradation_mutex_);
    common::DegradationActionCommand command;
    if (!common::parse_degradation_command(payload, command)) {
      return;
    }
    const std::string & action = command.action;
    const std::string & target = command.target;
    common::ServiceId target_id = common::ServiceId::kCount;
    if (target != "all") {
      common::parse_service_id(target, target_id);
    }
    const int64_t now_ns = monotonic_now_ns();
    std::string action_error;
    const bool supervisor_ok = degradation_.apply_action(
      action, target_id, now_ns, action_error);
    auto apply_stage = [&](const std::string & name) {
        std::string stage_error;
        bool stage_ok = true;
        if (name == "rga" && encode_stage_) {
          stage_ok = encode_stage_->apply_manual_action(action, "rga", stage_error);
        } else if (name == "mpp" && encode_stage_) {
          stage_ok = encode_stage_->apply_manual_action(action, "mpp", stage_error);
        } else if (name == "eis" && eis_stage_) {
          stage_ok = eis_stage_->apply_manual_action(action, stage_error);
        } else if (name == "rknn" && perception_stage_) {
          stage_ok = perception_stage_->apply_manual_action(action, stage_error);
        } else if (name == "audio" && audio_) {
          stage_ok = audio_->apply_manual_action(action, stage_error);
        } else if (name == "isp") {
          if (action == "retry") {
            isp_restart_attempt_.store(0);
            isp_restart_exhausted_.store(false);
            isp_next_restart_ns_.store(0);
            isp_force_retry_.store(true);
          } else if (action == "auto") {
            isp_restart_attempt_.store(0);
            isp_restart_exhausted_.store(false);
            isp_next_restart_ns_.store(now_ns + 2'000'000'000LL);
            isp_force_retry_.store(false);
          }
        }
        if (!stage_ok && !stage_error.empty()) {
          RCLCPP_WARN(
            get_logger(), "media action %s on %s ignored: %s",
            action.c_str(), name.c_str(), stage_error.c_str());
        }
      };
    if (target == "all") {
      for (const char * name : {"capture", "isp", "rga", "eis", "mpp", "rknn", "audio", "webrtc"}) {
        apply_stage(name);
      }
    } else {
      apply_stage(target);
    }
    if (!supervisor_ok && !action_error.empty()) {
      RCLCPP_WARN(
        get_logger(), "media action %s target %s rejected: %s",
        action.c_str(), target.c_str(), action_error.c_str());
    } else {
      RCLCPP_INFO(
        get_logger(), "media action %s target %s applied", action.c_str(), target.c_str());
    }
  }

  void handle_fault_injection(const std::string & payload)
  {
    if (!fault_injection_enabled_) {
      return;
    }
    common::JsonObject object;
    std::string parse_error;
    if (!object.parse(payload.data(), payload.size(), parse_error)) {
      return;
    }
    common::JsonValue value;
    if (!object.get("target", value) || !value.is_string()) {
      return;
    }
    if (value.text == "mpp" && encode_stage_) {
      encode_stage_->force_primary_failure("fault injection: mpp failure");
      RCLCPP_WARN(get_logger(), "fault injection: forced MPP primary failure");
    } else if (value.text == "capture") {
      capture_fault_primary_.store(true);
      RCLCPP_WARN(get_logger(), "fault injection: forced capture DMABUF failure");
    } else if (value.text == "rga" && encode_stage_) {
      encode_stage_->force_scaler_failure("fault injection: rga failure");
      RCLCPP_WARN(get_logger(), "fault injection: forced RGA scaler failure");
    }
  }

  void capture_loop()
  {
    int64_t last_watchdog_ns = monotonic_now_ns();
    int64_t last_log_ns = last_watchdog_ns;
    while (running_.load() && rclcpp::ok()) {
      const bool pipeline_running = pipeline_ && pipeline_->running();
      bool dequeued = false;
      if (pipeline_running) {
        dequeued = pipeline_->poll(20);
      } else {
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
      }
      const int64_t now_ns = monotonic_now_ns();
      poll_isp(now_ns);
      handle_capture_health(now_ns, dequeued);
      if (pipeline_running && now_ns - last_watchdog_ns >= 50'000'000LL) {
        pipeline_->poll_watchdog(now_ns);
        last_watchdog_ns = now_ns;
      }
      if (now_ns - last_log_ns >= 5'000'000'000LL) {
        const auto st = pipeline_->stats();
        const auto ps = pool_->stats();
        const auto ts = tap_->stats();
        const auto es = eis_stage_->stats();
        const auto eis_status = eis_stage_->status(now_ns);
        const EncodeStageStatus enc =
          encode_stage_ ? encode_stage_->status() : EncodeStageStatus{};
        const std::string message =
          "capture: accepted=" + std::to_string(st.accepted) +
          " paced_drop=" + std::to_string(st.paced_dropped) +
          " requeue_fail=" + std::to_string(st.requeue_failures) +
          " mode=" + (capture_mmap_active_.load() ? "mmap" :
          (capture_unavailable_.load() ? "unavailable" : "dmabuf")) +
          " | pool driver=" + std::to_string(ps.slots_driver_owned) +
          " leased=" + std::to_string(ps.slots_leased) +
          " quarantined=" + std::to_string(ps.slots_quarantined) +
          " overdue=" + std::to_string(ps.overdue_leases) +
          " | eis active=" + (eis_status.controller.active ? "true" : "false") +
          " reason=" + std::string(
          eis_bypass_reason_name(eis_status.controller.reason)) +
          " active_frames=" + std::to_string(es.frames_active) +
          " bypass_frames=" + std::to_string(es.frames_bypass) +
          " imu_hz=" + fps_to_string(eis_status.imu.rate_hz) +
          " | tap published=" + std::to_string(ts.published) +
          " copied_bytes=" + std::to_string(ts.rgb_bytes_copied) +
          " | encode=" + (enc.available ? enc.encoder_name : std::string("unavailable")) +
          (enc.fallback_active ? "(fallback)" : "") +
          " frames=" + std::to_string(enc.stats.frames_encoded) +
          " key=" + std::to_string(enc.stats.keyframes) +
          " drop_in=" + std::to_string(enc.stats.frames_dropped_input) +
          " drop_put=" + std::to_string(enc.stats.put_failures) +
          " p50_ms=" + fps_to_string(enc.stats.latency_ms_p50) +
          " p95_ms=" + fps_to_string(enc.stats.latency_ms_p95);
        RCLCPP_INFO(get_logger(), "%s", message.c_str());
        last_log_ns = now_ns;
      }
    }
  }

  void publish_loop()
  {
    while (running_.load() && rclcpp::ok()) {
      const int64_t now_ns = monotonic_now_ns();
      if (webrtc_) {
        webrtc_->poll(now_ns);
      }
      FrameLease lease = tap_->take();
      if (!lease.valid()) {
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
        continue;
      }
      const bool want_image = image_pub_->get_subscription_count() > 0;
      const bool want_info = info_pub_->get_subscription_count() > 0;
      if (!want_image && !want_info) {
        continue;
      }
      const FrameMeta & meta = lease.meta();
      bool ok = true;
      if (want_image) {
        std::vector<uint8_t> rgb;
        std::string error;
        if (!tap_->convert_to_rgb8(lease, rgb, error)) {
          RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 2000,
            "debug image convert failed: %s", error.c_str());
          ok = false;
        } else {
          sensor_msgs::msg::Image image;
          image.header.stamp = to_stamp(meta.ros_stamp_ns);
          image.header.frame_id = meta.ros_frame_id;
          image.height = meta.height;
          image.width = meta.width;
          image.encoding = "rgb8";
          image.is_bigendian = 0;
          image.step = meta.width * 3;
          image.data = std::move(rgb);
          image_pub_->publish(image);
        }
      }
      if (want_info) {
        sensor_msgs::msg::CameraInfo info = camera_info_template_;
        info.header.stamp = to_stamp(meta.ros_stamp_ns);
        info.header.frame_id = meta.ros_frame_id;
        info.width = meta.width;
        info.height = meta.height;
        if (meta.eis.valid) {
          const float * ks = meta.eis.k_stab;
          info.distortion_model = "plumb_bob";
          info.d.assign(5, 0.0);
          info.k = {ks[0], ks[1], ks[2], ks[3], ks[4], ks[5], ks[6], ks[7], ks[8]};
          info.p = {
            ks[0], ks[1], ks[2], 0.0,
            ks[3], ks[4], ks[5], 0.0,
            ks[6], ks[7], ks[8], 0.0};
          info.r = {1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
        }
        info_pub_->publish(info);
      }
      tap_->note_publish(ok);
    }
  }

  void lookup_pose(
    const FrameMeta & meta, PoseStamped & map_from_base,
    PoseStamped & base_from_camera)
  {
    map_from_base = PoseStamped{};
    base_from_camera = PoseStamped{};
    if (!tf_buffer_ || meta.ros_stamp_ns <= 0) {
      return;
    }
    const tf2::TimePoint stamp(std::chrono::nanoseconds(meta.ros_stamp_ns));
    auto fill = [](
      const geometry_msgs::msg::TransformStamped & transform,
      PoseStamped & out, const std::string & target, const std::string & source,
      int64_t fallback_stamp_ns) {
        out.valid = true;
        out.target_frame = target;
        out.source_frame = source;
        out.stamp_ns = static_cast<int64_t>(transform.header.stamp.sec) *
          1'000'000'000LL + static_cast<int64_t>(transform.header.stamp.nanosec);
        if (out.stamp_ns == 0) {
          out.stamp_ns = fallback_stamp_ns;
        }
        out.translation[0] = transform.transform.translation.x;
        out.translation[1] = transform.transform.translation.y;
        out.translation[2] = transform.transform.translation.z;
        out.rotation[0] = transform.transform.rotation.x;
        out.rotation[1] = transform.transform.rotation.y;
        out.rotation[2] = transform.transform.rotation.z;
        out.rotation[3] = transform.transform.rotation.w;
      };
    try {
      const auto transform = tf_buffer_->lookupTransform(
        "map", "base_link", stamp);
      fill(transform, map_from_base, "map", "base_link", meta.ros_stamp_ns);
    } catch (const std::exception &) {
    }
    if (!meta.ros_frame_id.empty()) {
      try {
        const auto transform = tf_buffer_->lookupTransform(
          "base_link", meta.ros_frame_id, stamp);
        fill(
          transform, base_from_camera, "base_link", meta.ros_frame_id,
          meta.ros_stamp_ns);
      } catch (const std::exception &) {
      }
    }
  }

  void lookup_latest_ego(PoseStamped & map_from_base)
  {
    map_from_base = PoseStamped{};
    if (!tf_buffer_) {
      return;
    }
    try {
      const auto transform = tf_buffer_->lookupTransform(
        "map", "base_link", tf2::TimePointZero);
      map_from_base.valid = true;
      map_from_base.target_frame = "map";
      map_from_base.source_frame = "base_link";
      map_from_base.stamp_ns =
        static_cast<int64_t>(transform.header.stamp.sec) * 1'000'000'000LL +
        static_cast<int64_t>(transform.header.stamp.nanosec);
      map_from_base.translation[0] = transform.transform.translation.x;
      map_from_base.translation[1] = transform.transform.translation.y;
      map_from_base.translation[2] = transform.transform.translation.z;
      map_from_base.rotation[0] = transform.transform.rotation.x;
      map_from_base.rotation[1] = transform.transform.rotation.y;
      map_from_base.rotation[2] = transform.transform.rotation.z;
      map_from_base.rotation[3] = transform.transform.rotation.w;
    } catch (const std::exception &) {
    }
  }

  void publish_diagnostics()
  {
    const int64_t now_ns = monotonic_now_ns();
    refresh_degradation(now_ns);
    const auto st = pipeline_->stats();
    const auto ps = pool_->stats();
    const auto hs = pool_->consumer_health();
    const auto ts = tap_->stats();
    const EisStageStatus eis_status = eis_stage_ ? eis_stage_->status(now_ns) : EisStageStatus{};
    const EisStageStats eis_stats = eis_stage_ ? eis_stage_->stats() : EisStageStats{};
    const FramePoolStats eis_pool =
      eis_stage_ ? eis_stage_->output_pool_stats() : FramePoolStats{};
    const EncodeStageStatus encode_status =
      encode_stage_ ? encode_stage_->status() : EncodeStageStatus{};
    const AvWebRtcRuntimeStatus webrtc_status =
      webrtc_ ? webrtc_->status() : AvWebRtcRuntimeStatus{};
    const PerceptionStageStatus perception_status =
      perception_stage_ ? perception_stage_->status(now_ns) : PerceptionStageStatus{};
    FrameMeta meta = pipeline_->last_meta();
    if (eis_status.last_meta.frame_id != 0) {
      meta = eis_status.last_meta;
    }
    const double elapsed_s =
      static_cast<double>(std::max<int64_t>(1, now_ns - diag_start_ns_)) / 1'000'000'000.0;
    const double capture_fps = static_cast<double>(st.accepted) / elapsed_s;

    diagnostic_msgs::msg::DiagnosticStatus status;
    status.name = "robot_webrtc_av";
    status.hardware_id = robot_id_;
    status.level = diagnostic_msgs::msg::DiagnosticStatus::OK;
    status.message = "capture running";
    if (!capture_enabled_) {
      status.level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
      status.message = "capture disabled by parameter";
    } else if (!capture_ok_) {
      status.level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
      status.message = "capture unavailable: " + capture_error_;
    } else {
      const bool warn = ps.overdue_leases > 0 || ps.slots_quarantined > 0 ||
        st.requeue_failures > 0 || st.busy_slot_drops > 0;
      if (warn) {
        status.level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
        status.message = "capture running with lease/buffer warnings";
      } else {
        status.level = diagnostic_msgs::msg::DiagnosticStatus::OK;
      }
    }
    if (capture_ok_ && eis_status.controller.requested &&
      !eis_status.controller.active)
    {
      status.level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
      status.message = "capture running; EIS bypassed: " +
        std::string(eis_bypass_reason_name(eis_status.controller.reason));
    }
    const bool encode_drops =
      encode_ok_ &&
      (encode_status.stats.put_failures > 0 ||
      encode_status.stats.frames_dropped_input > 0);
    if (encode_enabled_ && !encode_ok_) {
      if (status.level == diagnostic_msgs::msg::DiagnosticStatus::OK) {
        status.level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
      }
      const std::string reason =
        encode_error_.empty() ? encode_status.error : encode_error_;
      status.message += "; encode unavailable" +
        (reason.empty() ? std::string() : ": " + reason);
    } else if (encode_drops) {
      if (status.level == diagnostic_msgs::msg::DiagnosticStatus::OK) {
        status.level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
      }
      status.message += "; encode drops observed";
    }
    if (webrtc_status.signaling_state.rfind("rejected", 0) == 0) {
      if (status.level == diagnostic_msgs::msg::DiagnosticStatus::OK) {
        status.level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
      }
      status.message += "; AV signaling rejected: " + webrtc_status.signaling_state;
    }
    if (perception_enabled_ && !perception_ok_) {
      if (status.level == diagnostic_msgs::msg::DiagnosticStatus::OK) {
        status.level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
      }
      const std::string reason =
        perception_error_.empty() ? perception_status.error : perception_error_;
      status.message += "; perception unavailable" +
        (reason.empty() ? std::string() : ": " + reason);
    } else if (perception_ok_ && perception_status.stats.degrade_level > 0) {
      if (status.level == diagnostic_msgs::msg::DiagnosticStatus::OK) {
        status.level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
      }
      status.message += "; perception degraded: ";
      status.message += degrade_level_name(
        static_cast<PerceptionDegradeLevel>(perception_status.stats.degrade_level));
    }
    const AudioStatus audio_status = audio_ ? audio_->status() : AudioStatus{};
    if (audio_config_.enabled && !audio_status.available) {
      if (status.level == diagnostic_msgs::msg::DiagnosticStatus::OK) {
        status.level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
      }
      status.message += "; audio unavailable";
      if (!audio_status.last_error.empty()) {
        status.message += ": " + audio_status.last_error;
      }
    } else if (audio_config_.enabled && audio_status.degraded) {
      if (status.level == diagnostic_msgs::msg::DiagnosticStatus::OK) {
        status.level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
      }
      status.message += "; audio degraded: half-duplex";
    }
    bool has_degraded_reasons = false;
    std::vector<std::pair<std::string, std::string>> degradation_fields;
    {
      std::lock_guard<std::mutex> lock(degradation_mutex_);
      has_degraded_reasons = !degradation_.degraded_reasons().empty();
      degradation_fields = degradation_.diagnostic_fields();
    }
    if (has_degraded_reasons &&
      status.level == diagnostic_msgs::msg::DiagnosticStatus::OK)
    {
      status.level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
      status.message += "; media degraded";
    }

    auto add = [&status](const std::string & key, const std::string & value) {
        diagnostic_msgs::msg::KeyValue kv;
        kv.key = key;
        kv.value = value;
        status.values.push_back(std::move(kv));
      };
    add("capture.enabled", capture_enabled_ ? "true" : "false");
    add("calibration.mode", calibration_mode_ ? "true" : "false");
    add("calibration.file", calibration_file_);
    add("calibration.loaded", calibration_load_.file_loaded ? "true" : "false");
    add("calibration.complete", calibration_load_.complete ? "true" : "false");
    add("calibration.version", calibration_version_);
    std::string calibration_missing;
    for (const std::string & field : calibration_load_.missing_fields) {
      if (!calibration_missing.empty()) {
        calibration_missing += ",";
      }
      calibration_missing += field;
    }
    add("calibration.missing_fields", calibration_missing);
    add("calibration.error", calibration_load_.error);
    add("calibration.imu_debug_topic", imu_debug_topic_);
    add("calibration.imu_debug_published", std::to_string(imu_debug_published_));
    add("capture.running", pipeline_->running() ? "true" : "false");
    add("capture.fps", fps_to_string(capture_fps));
    add("capture.elapsed_s", seconds_to_string(now_ns - diag_start_ns_));
    add("capture.frames_dequeued", std::to_string(st.dequeued));
    add("capture.frames_accepted", std::to_string(st.accepted));
    add("capture.paced_dropped", std::to_string(st.paced_dropped));
    add("capture.metadata_invalid", std::to_string(st.metadata_invalid));
    add("capture.busy_slot_drops", std::to_string(st.busy_slot_drops));
    add("capture.quarantined_drops", std::to_string(st.quarantined_drops));
    add("capture.recycled_slots", std::to_string(st.recycled_slots));
    add("capture.requeue_failures", std::to_string(st.requeue_failures));
    add("capture.high_priority_dropped", std::to_string(st.high_priority_dropped));
    add("capture.low_priority_dropped", std::to_string(st.low_priority_dropped));
    add("pool.capacity", std::to_string(pool_->capacity()));
    add("pool.frames_started", std::to_string(ps.frames_started));
    add("pool.acquire_ok", std::to_string(ps.acquire_ok));
    add("pool.acquire_exhausted", std::to_string(ps.acquire_exhausted));
    add(
      "pool.acquire_dropped_low_priority",
      std::to_string(ps.acquire_dropped_low_priority));
    add("pool.begin_busy", std::to_string(ps.begin_busy));
    add("pool.leases_created", std::to_string(ps.leases_created));
    add("pool.leases_released", std::to_string(ps.leases_released));
    add("pool.overdue_leases", std::to_string(ps.overdue_leases));
    add("pool.skipped_unhealthy", std::to_string(ps.skipped_unhealthy));
    add("pool.watchdog_polls", std::to_string(ps.watchdog_polls));
    add("pool.slots_free", std::to_string(ps.slots_free));
    add("pool.slots_leased", std::to_string(ps.slots_leased));
    add("pool.slots_driver_owned", std::to_string(ps.slots_driver_owned));
    add("pool.slots_capture_owned", std::to_string(ps.slots_capture_owned));
    add("pool.slots_releasing", std::to_string(ps.slots_releasing));
    add("pool.slots_quarantined", std::to_string(ps.slots_quarantined));
    for (const auto & health : hs) {
      const std::string prefix = "consumer." + health.name + ".";
      add(prefix + "outstanding", std::to_string(health.outstanding));
      add(prefix + "overdue", std::to_string(health.overdue));
      add(prefix + "unhealthy", health.unhealthy ? "true" : "false");
      add(
        prefix + "oldest_hold_ms",
        std::to_string(health.oldest_hold_ns / 1'000'000LL));
    }
    add("debug.offers", std::to_string(ts.offers));
    add("debug.accepted", std::to_string(ts.accepted));
    add("debug.replaced_latest", std::to_string(ts.replaced_latest));
    add("debug.dropped_no_subscriber", std::to_string(ts.dropped_no_subscriber));
    add("debug.dropped_rate_limited", std::to_string(ts.dropped_rate_limited));
    add("debug.taken", std::to_string(ts.taken));
    add("debug.published", std::to_string(ts.published));
    add("debug.publish_failed", std::to_string(ts.publish_failed));
    add("debug.rgb_bytes_copied", std::to_string(ts.rgb_bytes_copied));

    for (const auto & field : eis_diagnostics_fields(
        eis_status, eis_stats, eis_pool, eis_imu_device_))
    {
      add(field.key, field.value);
    }
    for (const auto & field : encode_diagnostics_fields(encode_status, encode_error_)) {
      add(field.key, field.value);
    }
    for (const auto & field : av_webrtc_diagnostics_fields(webrtc_status)) {
      add(field.key, field.value);
    }
    for (const auto & field : perception_diagnostics_fields(
        perception_status, perception_error_))
    {
      add(field.key, field.value);
    }
    if (perception_processor_) {
      for (const auto & field : perception_processor_diagnostics_fields(
          perception_processor_->stats()))
      {
        add(field.key, field.value);
      }
    }
    if (webrtc_ && perception_processor_) {
      webrtc_->set_ai_branch_metrics(ai_branch_metrics_from_stats(
          perception_processor_->stats(), perception_status.stats));
    }
    for (const AudioDiagnosticField & field : audio_diagnostics_fields(audio_status)) {
      add(field.key, field.value);
    }
    for (const auto & field : degradation_fields) {
      add(field.first, field.second);
    }
    add(
      "capture.mode",
      capture_unavailable_.load() ? "unavailable" :
      (capture_mmap_active_.load() ? "mmap" :
      (capture_trial_primary_.load() ? "dmabuf_probe" : "dmabuf")));
    add("capture.dequeued", std::to_string(st.dequeued));
    add("capture.paced_dropped", std::to_string(st.paced_dropped));
    add("capture.metadata_invalid", std::to_string(st.metadata_invalid));
    add("capture.busy_slot_drops", std::to_string(st.busy_slot_drops));
    add("capture.requeue_failures", std::to_string(st.requeue_failures));
    add("isp.process_ok", isp_process_ok_.load() ? "true" : "false");
    add(
      "isp.restart_attempts",
      std::to_string(isp_restart_attempt_.load()));
    add(
      "isp.restart_exhausted",
      isp_restart_exhausted_.load() ? "true" : "false");
    if (meta.frame_id != 0) {
      add("frame.frame_id", std::to_string(meta.frame_id));
      add("frame.sequence", std::to_string(meta.sequence));
      add("frame.capture_ts_mono_ns", std::to_string(meta.capture_ts_mono_ns));
      add("frame.ros_stamp_ns", std::to_string(meta.ros_stamp_ns));
      add("frame.width", std::to_string(meta.width));
      add("frame.height", std::to_string(meta.height));
      add("frame.stride", std::to_string(meta.stride));
      add("frame.aligned_height", std::to_string(meta.aligned_height));
      add("frame.uv_offset", std::to_string(meta.uv_offset));
      add("frame.buffer_bytes", std::to_string(meta.buffer_bytes));
      add("frame.format", pixel_format_name(meta.format));
      add("frame.ros_frame_id", meta.ros_frame_id);
      add("frame.camera_model", meta.camera_model);
      add("frame.calibration_version", meta.calibration_version);
      add(
        "frame.crop",
        std::to_string(meta.crop.x) + "," + std::to_string(meta.crop.y) + "," +
        std::to_string(meta.crop.width) + "," + std::to_string(meta.crop.height));
      add("frame.eis_valid", meta.eis.valid ? "true" : "false");
      for (const auto & field : eis_frame_diagnostics_fields(meta)) {
        add(field.key, field.value);
      }
    }
    diagnostic_msgs::msg::DiagnosticArray array;
    array.header.stamp = now();
    array.status.push_back(std::move(status));
    diag_pub_->publish(array);
    std_msgs::msg::String audio_state;
    audio_state.data = audio_state_json(audio_status);
    audio_state_pub_->publish(audio_state);
  }

  std::string robot_id_;
  bool calibration_mode_ = false;
  std::string calibration_file_;
  std::string calibration_version_ = "uncalibrated";
  EisCalibrationLoad calibration_load_;
  std::string imu_debug_topic_;
  std::string imu_frame_id_;
  std::unique_ptr<ImuReader> calibration_imu_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_debug_pub_;
  rclcpp::TimerBase::SharedPtr imu_debug_timer_;
  int64_t last_imu_debug_ts_ = 0;
  uint64_t imu_debug_published_ = 0;
  int lock_fd_ = -1;
  bool capture_enabled_ = true;
  bool encode_enabled_ = true;
  AvWebRtcRuntimeConfig webrtc_config_;
  bool encode_ok_ = false;
  std::string encode_error_;
  bool debug_enabled_ = true;
  std::atomic<bool> capture_ok_{false};
  std::string capture_error_;
  int64_t diag_start_ns_ = 0;
  std::atomic<bool> running_{false};

  sensor_msgs::msg::CameraInfo camera_info_template_;
  std::unique_ptr<camera_info_manager::CameraInfoManager> info_mgr_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr image_pub_;
  rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr info_pub_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diag_pub_;
  rclcpp::TimerBase::SharedPtr diag_timer_;

  std::unique_ptr<V4L2CaptureDevice> device_;
  std::unique_ptr<FramePool> pool_;
  std::unique_ptr<ClockOffsetEstimator> clock_;
  std::unique_ptr<CapturePipeline> pipeline_;
  std::unique_ptr<DebugTap> tap_;
  std::unique_ptr<EisStage> eis_stage_;
  std::unique_ptr<EncodeStage> encode_stage_;
  std::unique_ptr<PerceptionStage> perception_stage_;
  std::unique_ptr<PerceptionProcessor> perception_processor_;
  bool perception_enabled_ = false;
  bool perception_ok_ = false;
  std::string perception_error_;
  AudioConfig audio_config_;
  std::unique_ptr<AudioPipeline> audio_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr audio_state_pub_;
  std::string eis_imu_device_;
  std::unique_ptr<AvWebRtcRuntime> webrtc_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr tf_subscription_;
  rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr tf_static_subscription_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr control_state_subscription_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr degradation_command_subscription_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr fault_injection_subscription_;
  bool fault_injection_enabled_ = false;
  std::atomic<bool> capture_fault_primary_{false};
  bool capture_fallback_enabled_ = true;
  common::DegradationSupervisor degradation_;
  mutable std::mutex degradation_mutex_;
  CaptureDeviceConfig capture_config_;
  std::atomic<bool> capture_mmap_active_{false};
  std::atomic<bool> capture_trial_primary_{false};
  std::atomic<bool> capture_unavailable_{false};
  int capture_error_streak_ = 0;
  std::string capture_primary_error_;
  mutable std::mutex state_error_mutex_;
  std::string capture_last_error_;
  std::atomic<bool> isp_process_ok_{true};
  std::atomic<int> isp_restart_attempt_{0};
  std::atomic<bool> isp_restart_exhausted_{false};
  std::atomic<int64_t> isp_next_restart_ns_{0};
  std::atomic<bool> isp_force_retry_{false};
  std::string isp_process_name_ = "rkaiq_3A_server";
  std::string isp_service_name_ = "rkaiq_3A.service";
  int64_t isp_check_interval_ns_ = 1'000'000'000LL;
  int64_t isp_next_check_ns_ = 0;
  std::string isp_last_error_;
  int64_t capture_stream_start_ns_ = 0;
  std::thread capture_thread_;
  std::thread publish_thread_;
};
}  // namespace robot_webrtc::av

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    auto node = std::make_shared<robot_webrtc::av::AvNode>();
    rclcpp::spin(node);
    node.reset();
    rclcpp::shutdown();
    return 0;
  } catch (const std::exception & error) {
    RCLCPP_ERROR(
      rclcpp::get_logger("robot_webrtc_av"), "startup failed: %s", error.what());
    rclcpp::shutdown();
    return 1;
  }
}
