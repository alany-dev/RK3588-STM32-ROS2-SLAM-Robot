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
#include <string>
#include <vector>

#include "robot_webrtc/av/audio/audio_types.hpp"
#include "robot_webrtc/av/encode/encoded_frame_queue.hpp"
#include "robot_webrtc/av/webrtc/av_control_protocol.hpp"
#include "robot_webrtc/av/webrtc/frame_meta.hpp"
#include "robot_webrtc/av/webrtc/media_stats.hpp"
#include "robot_webrtc/common/time/clock.hpp"
#include "robot_webrtc/common/transport/signaling_client.hpp"
#include "robot_webrtc/common/transport/webrtc_config.hpp"

namespace robot_webrtc::av
{
struct AvWebRtcViewerOutput
{
  uint64_t id = 0;
  std::shared_ptr<EncodedFrameQueue> queue;
};

// Encoder-facing operations injected by the bridge so the session stays
// independent of EncodeStage and remains unit-testable with fake queues.
struct AvWebRtcSink
{
  std::function<AvWebRtcViewerOutput(const std::string & name, size_t max_bytes)>
  add_output;
  std::function<void(uint64_t output_id)> remove_output;
  std::function<void()> request_keyframe;
};

struct AvWebRtcSessionConfig
{
  size_t max_viewers = 4;
  size_t max_queue_bytes = 4 * 1024 * 1024;
  size_t max_track_buffer_bytes = 4 * 1024 * 1024;
  bool audio_enabled = true;
  common::NowFn now_fn = common::monotonic_now_ns;
  common::NowFn realtime_fn = common::realtime_now_ns;
};

// Audio seam between the session and the audio pipeline/bridge. take_packet
// drains robot -> browser Opus packets (called on the session owner thread);
// remote_packet receives browser -> robot Opus payloads from an operator
// session (filtered by the bridge for role and PTT/full-duplex policy).
struct AvWebRtcAudioSource
{
  std::function<bool(EncodedAudioPacket &)> take_packet;
  std::function<void(
      const std::string & session_id, const std::string & role,
      const uint8_t * data, size_t size)> remote_packet;
};

enum class AvOfferOutcome
{
  kAccepted,
  kBusy,
  kInvalid,
  kIceRestartUnsupported,
};

struct AvViewerStatus
{
  std::string session_id;
  std::string role;
  uint64_t join_order = 0;
  bool track_open = false;
  bool control_open = false;
  bool perception_open = false;
  bool audio_track_open = false;
  uint64_t frames_sent = 0;
  uint64_t keyframes_sent = 0;
  uint64_t bytes_sent = 0;
  uint64_t pli_count = 0;
  uint64_t reconnects = 0;
  uint64_t audio_packets_sent = 0;
  uint64_t audio_bytes_sent = 0;
  uint64_t audio_packets_received = 0;
  uint64_t audio_bytes_received = 0;
};

struct AvWebRtcSessionStatus
{
  size_t viewers = 0;
  size_t max_viewers = 0;
  uint64_t offers_received = 0;
  uint64_t offers_accepted = 0;
  uint64_t offers_rejected_busy = 0;
  uint64_t offers_rejected_invalid = 0;
  uint64_t ice_restart_requests = 0;
  uint64_t ice_restart_fallbacks = 0;
  uint64_t reconnects = 0;
  uint64_t pli_requests = 0;
  uint64_t keyframe_requests = 0;
  uint64_t keyframes_sent = 0;
  uint64_t frames_sent = 0;
  uint64_t bytes_sent = 0;
  uint64_t frames_dropped_waiting_keyframe = 0;
  uint64_t frames_dropped_track_buffer = 0;
  uint64_t send_failures = 0;
  uint64_t control_messages_received = 0;
  uint64_t control_messages_sent = 0;
  uint64_t perception_channels_open = 0;
  uint64_t perception_messages_sent = 0;
  uint64_t perception_bytes_sent = 0;
  uint64_t perception_messages_replaced = 0;
  uint64_t perception_messages_dropped = 0;
  uint64_t frame_meta_messages_sent = 0;
  uint64_t media_stats_messages_sent = 0;
  uint64_t connections_established = 0;
  uint64_t audio_tracks_open = 0;
  uint64_t audio_packets_sent = 0;
  uint64_t audio_bytes_sent = 0;
  uint64_t audio_packets_received = 0;
  uint64_t audio_bytes_received = 0;
  uint64_t ping_requests = 0;
  uint64_t pongs_sent = 0;
  uint64_t pong_failures = 0;
  std::vector<AvViewerStatus> viewer_list;
};

using AvControlHandler = std::function<std::string(
      const std::string & session_id, const std::string & role,
      const AvControlCommand & command)>;

// Robot side of the AV PeerConnection: an H.264 SendOnly video track with
// RTP packetizer/SR/NACK/PLI handling and the reliable av-control DataChannel.
// One encoder feeds every viewer; a new viewer or PLI only asks the shared
// encoder for an IDR.  libdatachannel types stay behind the pimpl seam.
class AvWebRtcSession
{
public:
  explicit AvWebRtcSession(
    AvWebRtcSessionConfig config, AvWebRtcSink sink = AvWebRtcSink{});
  ~AvWebRtcSession();
  AvWebRtcSession(const AvWebRtcSession &) = delete;
  AvWebRtcSession & operator=(const AvWebRtcSession &) = delete;

  void set_ice_servers(const std::vector<common::IceServerEntry> & servers);
  void set_control_handler(AvControlHandler handler);
  void set_audio_source(AvWebRtcAudioSource source);
  void set_media_stats(MediaStatsCollector * stats);

  // Creates (or rebuilds) the PeerConnection for a browser offer.  A new
  // offer beyond max_viewers returns kBusy without creating a connection; an
  // ICE-restart offer is reported as unsupported so the browser performs the
  // full rebuild + IDR fallback.
  AvOfferOutcome apply_offer(
    const std::string & session_id, const std::string & sdp,
    const std::string & role, bool ice_restart = false);
  void apply_candidate(
    const std::string & session_id, const std::string & candidate,
    const std::string & mid);
  void close_session(const std::string & session_id, const std::string & reason = "closed");
  void close_all();

  // Video-rate metadata and media state broadcasts on every open av-control.
  void set_media_state(const AvMediaState & state);
  void broadcast_frame_meta(const FrameMetaRecord & record);
  // Sends an av-control JSON payload to every open control channel.
  void broadcast_control(const std::string & payload);
  bool send_control(const std::string & session_id, const std::string & payload);
  // Latest-only av-perception binary payload (thread-safe; called from the
  // perception sink).  The payload is sent to every open av-perception channel
  // on the next pump(); if another payload arrives before that, the older one
  // is replaced and counted.  Returns false only for empty input.
  bool submit_perception(std::vector<uint8_t> payload);

  // Drains per-viewer queues and sends complete access units.  Never blocks
  // the capture thread; called from the node's publish loop.
  void pump();

  // Answer/candidate/rejection relays queued by libdatachannel or the session.
  bool poll_relay(std::string & type, common::SignalingRelay & out);
  bool session_open(const std::string & session_id) const;
  size_t open_sessions() const;
  // Session ids that ended on their own (PC closed/failed, control or track
  // closed) since the last call; reasons are stable tokens for diagnostics.
  void take_closed_sessions(
    std::vector<std::string> & out, std::vector<std::string> * reasons = nullptr);
  AvWebRtcSessionStatus status() const;

private:
  class Impl;
  std::unique_ptr<Impl> impl_;
};
}  // namespace robot_webrtc::av
