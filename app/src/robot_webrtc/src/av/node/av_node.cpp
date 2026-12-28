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
#include <chrono>
#include <cmath>
#include <cstdint>
#include <exception>
#include <iomanip>
#include <memory>
#include <sstream>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <camera_info_manager/camera_info_manager.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <diagnostic_msgs/msg/diagnostic_status.hpp>
#include <diagnostic_msgs/msg/key_value.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2_msgs/msg/tf_message.hpp>
#include <tf2_ros/buffer.hpp>

#include "robot_webrtc/common/capabilities/capabilities.hpp"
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
#include "robot_webrtc/av/webrtc/media_stats.hpp"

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
    const std::string frame_id =
      declare_parameter<std::string>("frame_id", "mix415_optical_frame");
    const std::string camera_name =
      declare_parameter<std::string>("camera_name", "imx415_cam0");
    const std::string camera_model =
      declare_parameter<std::string>("camera_model", "imx415_cam0");
    const std::string camera_info_url =
      declare_parameter<std::string>("camera_info_url", "");
    const std::string calibration_version =
      declare_parameter<std::string>("calibration_version", "uncalibrated");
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
    audio_config.enabled = audio_enabled;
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
    perception_enabled_ = perception_enabled;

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

    webrtc_config_.streaming = streaming;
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
    encode_enabled_ = encode_enabled;
    debug_enabled_ = image_publish_fps > 0.0;
    const int64_t watchdog_timeout_ns =
      static_cast<int64_t>(std::max(1, watchdog_timeout_ms)) * 1'000'000LL;
    const int64_t tap_period_ns = debug_enabled_ ?
      static_cast<int64_t>(1'000'000'000.0 / image_publish_fps) : 1'000'000'000LL;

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
    eis_config.enabled = eis_enabled;
    eis_config.calibration_file = eis_calibration_file;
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
      std::string factory_error;
      auto encoder = make_h264_video_encoder(factory_error);
      VideoScalerConfig scaler_config;
      scaler_config.prefer_hardware = true;
      scaler_config.dma_heap = dma_heap;
      scaler_config.now_fn = &monotonic_now_ns;
      std::string scaler_error;
      auto scaler = make_nv12_video_scaler(scaler_config, scaler_error);
      encode_stage_ = std::make_unique<EncodeStage>(
        encode_config, std::move(encoder), &monotonic_now_ns,
        std::move(scaler));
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
        if (!factory_error.empty()) {
          encode_error_ += " (" + factory_error + ")";
        }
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
        capture_ok_ = true;
      } else {
        capture_error_ = error;
        capture_ok_ = false;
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
      frame_id.c_str(), camera_model.c_str(), image_publish_fps,
      capture_ok_ ? "running" : "unavailable");
    RCLCPP_INFO(
      get_logger(), "optional dependencies: %s",
      common::capability_summary().c_str());

    diag_start_ns_ = monotonic_now_ns();
    running_.store(true);
    publish_thread_ = std::thread([this]() {publish_loop();});
    if (capture_ok_) {
      capture_thread_ = std::thread([this]() {capture_loop();});
    }
    diag_timer_ = create_wall_timer(
      std::chrono::seconds(1), [this]() {publish_diagnostics();});
  }

  ~AvNode() override
  {
    running_.store(false);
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
  }

private:
  void capture_loop()
  {
    int64_t last_watchdog_ns = monotonic_now_ns();
    int64_t last_log_ns = last_watchdog_ns;
    while (running_.load() && rclcpp::ok()) {
      pipeline_->poll(20);
      const int64_t now_ns = monotonic_now_ns();
      if (now_ns - last_watchdog_ns >= 50'000'000LL) {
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

    auto add = [&status](const std::string & key, const std::string & value) {
        diagnostic_msgs::msg::KeyValue kv;
        kv.key = key;
        kv.value = value;
        status.values.push_back(std::move(kv));
      };
    add("capture.enabled", capture_enabled_ ? "true" : "false");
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
      const PerceptionProcessorStats pps = perception_processor_->stats();
      const PerceptionStageStats & stage = perception_status.stats;
      auto summary = [](
        uint64_t count, double p50, double p95, double p99) {
          StageLatencySummary out;
          out.count = count;
          out.last_ms = p50;
          out.mean_ms = p50;
          out.p50_ms = p50;
          out.p95_ms = p95;
          out.p99_ms = p99;
          return out;
        };
      AiBranchMetrics ai;
      ai.available = true;
      ai.frames = pps.frames_published;
      ai.frames_dropped_ttl = pps.frames_dropped_ttl;
      const uint64_t ai_frames = stage.frames_joined;
      ai.dispatch_wait = summary(
        pps.frames_in, pps.dispatch_wait_ms_p50, pps.dispatch_wait_ms_p95,
        pps.dispatch_wait_ms_p99);
      ai.seg_prepare = summary(
        ai_frames, stage.seg_prepare_ms_p50, stage.seg_prepare_ms_p95,
        stage.seg_prepare_ms_p99);
      ai.seg = summary(
        ai_frames, stage.seg_run_ms_p50, stage.seg_run_ms_p95,
        stage.seg_run_ms_p99);
      ai.depth_prepare = summary(
        ai_frames, stage.depth_prepare_ms_p50, stage.depth_prepare_ms_p95,
        stage.depth_prepare_ms_p99);
      ai.depth = summary(
        ai_frames, stage.depth_run_ms_p50, stage.depth_run_ms_p95,
        stage.depth_run_ms_p99);
      ai.join_wait = summary(
        ai_frames, stage.join_ms_p50, stage.join_ms_p95, stage.join_ms_p99);
      ai.postprocess = summary(
        pps.frames_published, pps.postprocess_ms_p50, pps.postprocess_ms_p95,
        pps.postprocess_ms_p99);
      ai.tracking = summary(
        pps.frames_published, pps.track_ms_p50, pps.track_ms_p95,
        pps.track_ms_p99);
      ai.fusion = summary(
        pps.frames_published, pps.fusion_ms_p50, pps.fusion_ms_p95,
        pps.fusion_ms_p99);
      ai.compensation = summary(
        pps.frames_published, pps.compensation_ms_p50,
        pps.compensation_ms_p95, pps.compensation_ms_p99);
      ai.publish = summary(
        pps.frames_published, pps.codec_ms_p50, pps.codec_ms_p95,
        pps.codec_ms_p99);
      ai.total = summary(
        pps.frames_published, pps.publish_ms_p50, pps.publish_ms_p95,
        pps.publish_ms_p99);
      webrtc_->set_ai_branch_metrics(ai);
    }
    for (const AudioDiagnosticField & field : audio_diagnostics_fields(audio_status)) {
      add(field.key, field.value);
    }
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
  bool capture_enabled_ = true;
  bool encode_enabled_ = true;
  AvWebRtcRuntimeConfig webrtc_config_;
  bool encode_ok_ = false;
  std::string encode_error_;
  bool debug_enabled_ = true;
  bool capture_ok_ = false;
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
  std::thread capture_thread_;
  std::thread publish_thread_;
};
}  // namespace robot_webrtc::av

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<robot_webrtc::av::AvNode>();
  rclcpp::spin(node);
  node.reset();
  rclcpp::shutdown();
  return 0;
}
