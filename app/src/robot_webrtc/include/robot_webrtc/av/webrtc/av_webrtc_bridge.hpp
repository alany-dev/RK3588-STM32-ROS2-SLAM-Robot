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
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "robot_webrtc/av/audio/audio_types.hpp"
#include "robot_webrtc/av/encode/encode_stage.hpp"
#include "robot_webrtc/av/webrtc/av_webrtc_session.hpp"

namespace robot_webrtc::av
{
struct AvWebRtcBridgeConfig
{
  size_t max_viewers = 4;
  size_t max_queue_bytes = 4 * 1024 * 1024;
  size_t max_track_buffer_bytes = 4 * 1024 * 1024;
  int64_t frame_meta_window_ns = 1'500'000'000LL;
};

struct AvWebRtcBridgeStatus
{
  AvWebRtcSessionStatus session;
  size_t frame_meta_buffer_size = 0;
  uint64_t frame_meta_records = 0;
  uint64_t frame_meta_broadcasts = 0;
  uint64_t e2e_reports_received = 0;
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

  AvMediaState current_media_state() const;
  void update_media_state(int64_t now_ns = 0);
  void process_pending_media_configs();

  AvWebRtcBridgeConfig config_;
  EncodeStage * encode_stage_ = nullptr;
  std::unique_ptr<AvWebRtcSession> session_;
  FrameMetaRingBuffer ring_;
  PoseLookup pose_lookup_;
  AudioControlPort * audio_port_ = nullptr;
  std::string ptt_session_id_;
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
