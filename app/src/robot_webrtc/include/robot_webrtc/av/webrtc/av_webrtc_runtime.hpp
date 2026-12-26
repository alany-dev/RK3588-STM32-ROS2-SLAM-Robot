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

#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "robot_webrtc/av/webrtc/av_webrtc_bridge.hpp"
#include "robot_webrtc/common/time/clock.hpp"

namespace robot_webrtc::av
{
// Node parameter defaults live here (single source for the AV WebRTC runtime
// parameters; the node's declare_parameter calls start from these values).
struct AvWebRtcRuntimeConfig
{
  bool streaming = true;
  std::string signaling_url;
  std::string signaling_device_id;
  std::string signaling_secret;
  // Comma-separated fallback STUN/TURN URLs used when `ready` has none.
  std::string ice_servers;
  bool pose_enabled = true;
  std::string robot_id = "robot";
  common::NowFn now_fn = common::monotonic_now_ns;
  AvWebRtcBridgeConfig bridge;
};

struct AvWebRtcRuntimeValidation
{
  AvWebRtcRuntimeConfig config;
  std::vector<std::string> warnings;
};

// Applies range checks and falls back to AvWebRtcRuntimeConfig defaults for
// invalid tuning values; each fallback is reported in warnings for the node's
// startup log.
AvWebRtcRuntimeValidation validate_av_webrtc_runtime_config(
  const AvWebRtcRuntimeConfig & raw);

// Extracts active_controller_id from the Data node's
// /robot_webrtc/control_state JSON; returns an empty string when absent or
// malformed. Used to select the primary operator viewer's AV connection.
std::string active_controller_from_control_state_json(const std::string & payload);

struct AvWebRtcLogSink
{
  std::function<void(const std::string &)> info;
  std::function<void(const std::string &)> warn;
  std::function<void(const std::string &)> error;
};

struct AvWebRtcRuntimeStatus
{
  bool streaming = false;
  bool signaling_configured = false;
  std::string signaling_state = "disabled";
  std::string signaling_error;
  AvWebRtcBridgeStatus bridge;
};

// AV WebRTC composition: owns the signalling client (endpoint "av"), the
// bridge/session, and the socket-thread -> node-thread queue.  WebSocket
// callbacks only enqueue raw frames; every protocol, session and encoder
// interaction happens inside poll() on the owner thread.
class AvWebRtcRuntime
{
public:
  using PoseLookup = AvWebRtcBridge::PoseLookup;

  AvWebRtcRuntime(AvWebRtcRuntimeConfig config, EncodeStage * encode_stage);
  ~AvWebRtcRuntime();
  AvWebRtcRuntime(const AvWebRtcRuntime &) = delete;
  AvWebRtcRuntime & operator=(const AvWebRtcRuntime &) = delete;

  void set_log_sink(AvWebRtcLogSink sink);
  void set_pose_lookup(PoseLookup lookup);
  void set_audio_port(AudioControlPort * port);
  void set_audio_packet_port(AudioPacketPort * port);
  void set_active_controller(const std::string & session_id);
  void set_ai_branch_metrics(const AiBranchMetrics & metrics);
  // Latest-only av-perception payload; thread-safe (perception sink thread).
  bool submit_perception(std::vector<uint8_t> payload);
  MediaStatsSnapshot media_stats() const;
  void start();
  void stop();
  // Must be called from one owner thread (the AV publish loop).
  void poll(int64_t now_ns);

  const FrameMetaRingBuffer & frame_meta_ring() const;
  size_t viewer_count() const;
  AvWebRtcRuntimeStatus status() const;

private:
  class Impl;
  std::unique_ptr<Impl> impl_;
};
}  // namespace robot_webrtc::av
