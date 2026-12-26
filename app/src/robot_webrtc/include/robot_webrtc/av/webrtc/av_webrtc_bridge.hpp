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
#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "robot_webrtc/av/audio/audio_types.hpp"
#include "robot_webrtc/av/encode/encode_stage.hpp"
#include "robot_webrtc/av/webrtc/adaptive_quality.hpp"
#include "robot_webrtc/av/webrtc/av_webrtc_session.hpp"
#include "robot_webrtc/av/webrtc/media_stats.hpp"
#include "robot_webrtc/common/time/clock.hpp"

namespace robot_webrtc::av
{
struct AvWebRtcBridgeConfig
{
  size_t max_viewers = 4;
  size_t max_queue_bytes = 4 * 1024 * 1024;
  size_t max_track_buffer_bytes = 4 * 1024 * 1024;
  int64_t frame_meta_window_ns = 1'500'000'000LL;
  bool audio_enabled = true;
  AdaptiveQualityConfig adaptive_quality;
  int64_t media_stats_period_ns = 1'000'000'000LL;
  common::NowFn now_fn = common::monotonic_now_ns;
  common::NowFn realtime_fn = common::realtime_now_ns;
};

struct AvWebRtcBridgeStatus
{
  AvWebRtcSessionStatus session;
  size_t frame_meta_buffer_size = 0;
  uint64_t frame_meta_records = 0;
  uint64_t frame_meta_broadcasts = 0;
  uint64_t e2e_reports_received = 0;
  uint64_t e2e_reports_primary = 0;
  uint64_t media_stats_messages_sent = 0;
  uint64_t primary_changes = 0;
  int quality_level = -1;
  uint64_t quality_events = 0;
  std::string primary_session_id;
  std::string active_controller_id;
  bool quality_controller_enabled = false;
  bool scaler_available = false;
  std::string scaler_name;
  uint64_t audio_packets_sent = 0;
  uint64_t audio_bytes_sent = 0;
  uint64_t audio_packets_received = 0;
  uint64_t audio_bytes_received = 0;
  uint64_t audio_controls_accepted = 0;
  uint64_t audio_controls_rejected = 0;
  uint64_t media_configs_accepted = 0;
  uint64_t media_configs_rejected = 0;
  uint64_t media_configs_failed = 0;
  uint64_t keyframe_requests = 0;
  uint64_t viewers_closed = 0;
  std::string last_closed_session;
  std::string last_closed_reason;
  bool meta_output_registered = false;
  bool encode_running = false;
  std::string last_encode_error;
};

// ROS-free glue between the encode stage and the AV WebRTC session: registers
// the metadata drain output, turns encoded access units into frame_meta, fans
// media configuration to the encoder, and pumps per-viewer send queues.
class AvWebRtcBridge
{
public:
  using PoseLookup = std::function<void (
        const FrameMeta & meta, PoseStamped & map_from_base,
        PoseStamped & base_from_camera)>;

  explicit AvWebRtcBridge(
    AvWebRtcBridgeConfig config, EncodeStage * encode_stage = nullptr);
  ~AvWebRtcBridge();
  AvWebRtcBridge(const AvWebRtcBridge &) = delete;
  AvWebRtcBridge & operator=(const AvWebRtcBridge &) = delete;

  // Registers the frame_meta drain output on the encode stage.  Safe to call
  // when the encoder is unavailable: the bridge then accepts viewers and
  // serves av-control but sends no video until frames exist.
  void start();
  void stop();

  void set_pose_lookup(PoseLookup lookup);
  // Audio state/control seam; nullptr reports unavailable audio.
  void set_audio_port(AudioControlPort * port);
  // Encoded packet seam for the Opus track; nullptr drops audio packets.
  void set_audio_packet_port(AudioPacketPort * port);
  // Session id currently holding motion authority from /robot_webrtc/control_state
  // (Data node). Empty when no controller is active.
  void set_active_controller(const std::string & session_id);
  void set_ai_branch_metrics(const AiBranchMetrics & metrics);
  // Latest-only av-perception payload; thread-safe (perception sink thread).
  bool submit_perception(std::vector<uint8_t> payload);
  MediaStatsSnapshot media_stats(int64_t now_ns = 0) const;
  void set_ice_servers(const std::vector<common::IceServerEntry> & servers);
  AvOfferOutcome handle_offer(
    const std::string & session_id, const std::string & sdp,
    const std::string & role, bool ice_restart = false);
  void apply_candidate(
    const std::string & session_id, const std::string & candidate,
    const std::string & mid);
  void close_session(
    const std::string & session_id, const std::string & reason = "closed");
  void close_all();
  bool poll_relay(std::string & type, common::SignalingRelay & out);

  // Drains the metadata output, broadcasts frame_meta, refreshes media_state
  // (immediately on discrete changes, otherwise at 1 Hz for counters) and
  // pumps per-viewer video queues. Called from the node publish loop; now_ns
  // defaults to the monotonic clock for tests that call poll() directly.
  void poll(int64_t now_ns = 0);

  const FrameMetaRingBuffer & frame_meta_ring() const {return ring_;}
  size_t viewer_count() const;
  AvWebRtcBridgeStatus status() const;

private:
  std::string handle_control(
    const std::string & session_id, const std::string & role,
    const AvControlCommand & command);
  struct PendingMediaConfig
  {
    std::string session_id;
    AvMediaConfig requested;
    std::string initial_error;
  };

  struct ViewerE2eState
  {
    bool has_last_dropped = false;
    uint64_t last_frames_dropped = 0;
    bool has_last_report_count = false;
    uint64_t last_report_count = 0;
    uint64_t reports = 0;
  };

  AvMediaState current_media_state() const;
  void update_media_state(int64_t now_ns = 0);
  void process_pending_media_configs();
  void refresh_primary(int64_t now_ns);
  void ensure_quality_controller();
  void handle_remote_audio(
    const std::string & session_id, const std::string & role,
    const uint8_t * data, size_t size);
  void broadcast_quality_if_changed();
  void broadcast_media_stats_if_due(int64_t now_ns);
  int64_t now_ns_or_default(int64_t now_ns) const;

  AvWebRtcBridgeConfig config_;
  EncodeStage * encode_stage_ = nullptr;
  std::unique_ptr<AvWebRtcSession> session_;
  FrameMetaRingBuffer ring_;
  PoseLookup pose_lookup_;
  AudioControlPort * audio_port_ = nullptr;
  AudioPacketPort * audio_packet_port_ = nullptr;
  std::string ptt_session_id_;
  std::string primary_session_id_;
  std::string active_controller_id_;
  std::map<std::string, ViewerE2eState> viewer_e2e_;
  std::unique_ptr<AdaptiveQualityController> quality_controller_;
  VideoEncoderConfig quality_base_config_;
  bool quality_controller_initialized_ = false;
  bool primary_refresh_pending_ = false;
  bool has_last_quality_level_ = false;
  int last_quality_level_ = 0;
  uint64_t quality_events_ = 0;
  uint64_t e2e_reports_primary_ = 0;
  uint64_t primary_changes_ = 0;
  uint64_t media_stats_sequence_ = 0;
  uint64_t media_stats_messages_sent_ = 0;
  int64_t last_media_stats_ns_ = 0;
  MediaStatsCollector media_stats_;
  AvMediaState last_media_state_;
  bool has_last_media_state_ = false;
  int64_t last_media_state_ns_ = 0;
  mutable std::mutex mutex_;
  uint64_t meta_output_id_ = 0;
  std::shared_ptr<EncodedFrameQueue> meta_queue_;
  bool meta_output_registered_ = false;
  uint64_t frame_meta_records_ = 0;
  uint64_t frame_meta_broadcasts_ = 0;
  uint64_t e2e_reports_received_ = 0;
  uint64_t audio_controls_accepted_ = 0;
  uint64_t audio_controls_rejected_ = 0;
  uint64_t media_configs_accepted_ = 0;
  uint64_t media_configs_rejected_ = 0;
  uint64_t media_configs_failed_ = 0;
  uint64_t keyframe_requests_ = 0;
  uint64_t viewers_closed_ = 0;
  std::string last_closed_session_;
  std::string last_closed_reason_;
  std::vector<PendingMediaConfig> pending_media_configs_;
  std::string last_encode_error_;
};
}  // namespace robot_webrtc::av
