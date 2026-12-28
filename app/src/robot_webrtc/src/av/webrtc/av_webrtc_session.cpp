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
#include "robot_webrtc/av/webrtc/av_webrtc_session.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <map>
#include <memory>
#include <mutex>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <rtc/rtc.hpp>

#include "av_media_handlers.hpp"
#include "robot_webrtc/av/webrtc/rtp_sync.hpp"

namespace robot_webrtc::av
{
namespace
{
constexpr const char * kControlLabel = "av-control";
constexpr const char * kPerceptionLabel = "av-perception";
constexpr size_t kMaxRemoteCandidatesPerViewer = 64;
constexpr size_t kMaxQueuedRelays = 1024;
constexpr size_t kMaxQueuedEvents = 1024;
constexpr int kMaxFramesPerPump = 8;
constexpr int kMaxEventsPerPump = 256;

std::string find_video_mid(const std::string & sdp)
{
  std::istringstream iss(sdp);
  std::string line;
  bool in_video = false;
  std::string current_mid;
  while (std::getline(iss, line)) {
    if (!line.empty() && line.back() == '\r') {
      line.pop_back();
    }
    if (line.rfind("m=", 0) == 0) {
      if (in_video && !current_mid.empty()) {
        return current_mid;
      }
      in_video = line.rfind("m=video", 0) == 0;
      current_mid.clear();
    } else if (in_video && line.rfind("a=mid:", 0) == 0) {
      current_mid = line.substr(6);
    }
  }
  return (in_video && !current_mid.empty()) ? current_mid : std::string();
}

int pick_h264_payload_type(const std::string & sdp)
{
  std::istringstream iss(sdp);
  std::string line;
  int fallback = -1;
  while (std::getline(iss, line)) {
    if (!line.empty() && line.back() == '\r') {
      line.pop_back();
    }
    if (line.rfind("a=rtpmap:", 0) != 0) {
      continue;
    }
    const size_t space = line.find(' ');
    if (space == std::string::npos) {
      continue;
    }
    const int payload_type = std::atoi(line.substr(9, space - 9).c_str());
    if (line.find(" H264/90000", space) == std::string::npos) {
      continue;
    }
    if (fallback < 0) {
      fallback = payload_type;
    }
    std::istringstream fmtp_stream(sdp);
    std::string fmtp_line;
    const std::string prefix = "a=fmtp:" + std::to_string(payload_type) + " ";
    while (std::getline(fmtp_stream, fmtp_line)) {
      if (!fmtp_line.empty() && fmtp_line.back() == '\r') {
        fmtp_line.pop_back();
      }
      if (fmtp_line.rfind(prefix, 0) == 0 &&
        fmtp_line.find("packetization-mode=1") != std::string::npos &&
        fmtp_line.find("profile-level-id=42e01f") != std::string::npos)
      {
        return payload_type;
      }
    }
  }
  return fallback;
}

bool parse_video_offer(
  const std::string & sdp, std::string & video_mid, int & payload_type,
  std::string & error)
{
  video_mid = find_video_mid(sdp);
  if (video_mid.empty()) {
    error = "no video m-line in offer";
    return false;
  }
  payload_type = pick_h264_payload_type(sdp);
  if (payload_type < 0) {
    error = "no H.264 payload type in offer";
    return false;
  }
  return true;
}

std::string find_audio_mid(const std::string & sdp)
{
  std::istringstream iss(sdp);
  std::string line;
  bool in_audio = false;
  std::string current_mid;
  while (std::getline(iss, line)) {
    if (!line.empty() && line.back() == '\r') {
      line.pop_back();
    }
    if (line.rfind("m=", 0) == 0) {
      if (in_audio && !current_mid.empty()) {
        return current_mid;
      }
      in_audio = line.rfind("m=audio", 0) == 0;
      current_mid.clear();
    } else if (in_audio && line.rfind("a=mid:", 0) == 0) {
      current_mid = line.substr(6);
    }
  }
  return (in_audio && !current_mid.empty()) ? current_mid : std::string();
}

int pick_opus_payload_type(const std::string & sdp)
{
  std::istringstream iss(sdp);
  std::string line;
  while (std::getline(iss, line)) {
    if (!line.empty() && line.back() == '\r') {
      line.pop_back();
    }
    if (line.rfind("a=rtpmap:", 0) != 0) {
      continue;
    }
    const size_t space = line.find(' ');
    if (space == std::string::npos) {
      continue;
    }
    if (line.find(" opus/48000", space) == std::string::npos) {
      continue;
    }
    return std::atoi(line.substr(9, space - 9).c_str());
  }
  return -1;
}

// Direction of the browser's audio m-line. SDP defaults to sendrecv.
std::string find_audio_direction(const std::string & sdp)
{
  std::istringstream iss(sdp);
  std::string line;
  bool in_audio = false;
  std::string direction;
  while (std::getline(iss, line)) {
    if (!line.empty() && line.back() == '\r') {
      line.pop_back();
    }
    if (line.rfind("m=", 0) == 0) {
      if (in_audio && !direction.empty()) {
        return direction;
      }
      in_audio = line.rfind("m=audio", 0) == 0;
      direction.clear();
    } else if (in_audio) {
      if (line == "a=sendrecv" || line == "a=sendonly" ||
        line == "a=recvonly" || line == "a=inactive")
      {
        direction = line.substr(2);
      }
    }
  }
  if (in_audio && !direction.empty()) {
    return direction;
  }
  return "sendrecv";
}
}  // namespace

class AvWebRtcSession::Impl
{
public:
  struct Viewer
  {
    std::string session_id;
    std::string role;
    uint64_t join_order = 0;
    std::shared_ptr<rtc::PeerConnection> pc;
    std::shared_ptr<rtc::Track> track;
    std::shared_ptr<AvRtcpReporter> video_reporter;
    std::shared_ptr<rtc::DataChannel> control;
    std::shared_ptr<rtc::DataChannel> perception;
    std::shared_ptr<rtc::Track> audio_track;
    std::shared_ptr<AvRtcpReporter> audio_reporter;
    bool audio_open = false;
    bool audio_send = false;
    bool audio_recv = false;
    uint64_t output_id = 0;
    std::shared_ptr<EncodedFrameQueue> queue;
    bool track_open = false;
    bool control_open = false;
    bool perception_open = false;
    bool waiting_first_keyframe = true;
    size_t remote_candidates = 0;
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

  struct Retired
  {
    std::shared_ptr<rtc::DataChannel> control;
    std::shared_ptr<rtc::DataChannel> perception;
    std::shared_ptr<rtc::Track> audio_track;
    std::shared_ptr<rtc::Track> track;
    std::shared_ptr<rtc::PeerConnection> pc;
  };

  struct ClosedEvent
  {
    std::string session_id;
    std::string reason;
  };

  // libdatachannel callbacks only enqueue these events; pump() applies them on
  // the owner (node publish) thread, so encoder/viewer state has one owner.
  struct PendingEvent
  {
    enum class Type
    {
      kPli,
      kTrackOpen,
      kTrackClosed,
      kPcFailed,
      kPcClosed,
      kControlOpen,
      kControlClosed,
      kControlMessage,
      kPerceptionOpen,
      kPerceptionClosed,
      kAudioOpen,
      kAudioClosed,
      kRemoteAudio,
    };
    Type type = Type::kControlMessage;
    std::string session_id;
    std::shared_ptr<rtc::PeerConnection> pc;
    std::shared_ptr<rtc::DataChannel> channel;
    std::shared_ptr<rtc::Track> track;
    std::string text;
    std::vector<uint8_t> binary;
  };

  Impl(AvWebRtcSessionConfig config, AvWebRtcSink sink)
  : config_(std::move(config)), sink_(std::move(sink))
  {
    config_.max_viewers = std::max<size_t>(config_.max_viewers, 1);
    config_.max_queue_bytes = std::max<size_t>(config_.max_queue_bytes, 1);
    config_.max_track_buffer_bytes = std::max<size_t>(config_.max_track_buffer_bytes, 1);
    if (!config_.now_fn) {
      config_.now_fn = common::monotonic_now_ns;
    }
    if (!config_.realtime_fn) {
      config_.realtime_fn = common::realtime_now_ns;
    }
    media_state_.max_viewers = config_.max_viewers;
  }

  ~Impl()
  {
    close_all();
    reap_retired();
  }

  void set_ice_servers(const std::vector<common::IceServerEntry> & servers)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    ice_servers_ = servers;
  }

  void set_control_handler(AvControlHandler handler)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    control_handler_ = std::move(handler);
  }

  void set_audio_source(AvWebRtcAudioSource source)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    audio_source_ = std::move(source);
  }

  void set_media_stats(MediaStatsCollector * stats)
  {
    media_stats_.store(stats);
  }

  rtc::Configuration make_configuration(const std::vector<common::IceServerEntry> & servers)
  {
    rtc::Configuration configuration;
    for (const common::IceServerEntry & entry : servers) {
      if (entry.uri.empty()) {
        continue;
      }
      rtc::IceServer server(entry.uri);
      if (!entry.username.empty()) {
        server.username = entry.username;
        server.password = entry.password;
      }
      configuration.iceServers.emplace_back(std::move(server));
    }
    configuration.disableAutoNegotiation = false;
    return configuration;
  }

  void queue_relay(const std::string & type, common::SignalingRelay relay)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (relays_.size() >= kMaxQueuedRelays) {
      relays_.pop_front();
    }
    relays_.emplace_back(type, std::move(relay));
  }

  void enqueue_event(PendingEvent event)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (events_.size() >= kMaxQueuedEvents) {
      events_.pop_front();
    }
    events_.push_back(std::move(event));
  }

  void retire(
    std::shared_ptr<rtc::PeerConnection> pc,
    std::shared_ptr<rtc::Track> track,
    std::shared_ptr<rtc::DataChannel> control,
    std::shared_ptr<rtc::Track> audio_track = nullptr,
    std::shared_ptr<rtc::DataChannel> perception = nullptr)
  {
    Retired item;
    item.control = std::move(control);
    item.perception = std::move(perception);
    item.audio_track = std::move(audio_track);
    item.track = std::move(track);
    item.pc = std::move(pc);
    if (!item.control && !item.perception && !item.audio_track && !item.track && !item.pc) {
      return;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    retired_.push_back(std::move(item));
  }

  void reap_retired()
  {
    std::vector<Retired> retired;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      retired.swap(retired_);
    }
    for (Retired & item : retired) {
      try {
        if (item.control) {
          item.control->close();
        }
      } catch (const std::exception &) {
      }
      try {
        if (item.perception) {
          item.perception->close();
        }
      } catch (const std::exception &) {
      }
      try {
        if (item.audio_track) {
          item.audio_track->close();
        }
      } catch (const std::exception &) {
      }
      try {
        if (item.track) {
          item.track->close();
        }
      } catch (const std::exception &) {
      }
      try {
        if (item.pc) {
          item.pc->close();
        }
      } catch (const std::exception &) {
      }
    }
  }

  void request_keyframe()
  {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      stats_.keyframe_requests++;
    }
    if (sink_.request_keyframe) {
      sink_.request_keyframe();
    }
  }

  void close_viewer(
    const std::string & session_id, const std::shared_ptr<Viewer> & viewer,
    const std::string & reason)
  {
    std::shared_ptr<rtc::PeerConnection> pc;
    std::shared_ptr<rtc::Track> track;
    std::shared_ptr<rtc::Track> audio_track;
    std::shared_ptr<rtc::DataChannel> control;
    std::shared_ptr<rtc::DataChannel> perception;
    uint64_t output_id = 0;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      const auto it = viewers_.find(session_id);
      if (it == viewers_.end() || it->second != viewer) {
        return;
      }
      viewers_.erase(it);
      output_id = viewer->output_id;
      viewer->output_id = 0;
      viewer->queue.reset();
      pc = std::move(viewer->pc);
      track = std::move(viewer->track);
      audio_track = std::move(viewer->audio_track);
      control = std::move(viewer->control);
      perception = std::move(viewer->perception);
      viewer->track_open = false;
      viewer->control_open = false;
      viewer->perception_open = false;
      viewer->audio_open = false;
      viewer->audio_reporter.reset();
      viewer->video_reporter.reset();
      closed_.push_back(ClosedEvent{session_id, reason});
    }
    if (output_id != 0 && sink_.remove_output) {
      sink_.remove_output(output_id);
    }
    retire(
      std::move(pc), std::move(track), std::move(control),
      std::move(audio_track), std::move(perception));
  }

  AvOfferOutcome apply_offer(
    const std::string & session_id, const std::string & sdp,
    const std::string & role, bool ice_restart)
  {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      stats_.offers_received++;
      if (session_id.empty()) {
        stats_.offers_rejected_invalid++;
        return AvOfferOutcome::kInvalid;
      }
      const bool existing = viewers_.find(session_id) != viewers_.end();
      if (!existing && viewers_.size() >= config_.max_viewers) {
        stats_.offers_rejected_busy++;
        return AvOfferOutcome::kBusy;
      }
      if (ice_restart) {
        stats_.ice_restart_requests++;
        if (existing) {
          // libdatachannel 0.24.1 / libjuice rejects a new remote ice-ufrag on
          // an existing PeerConnection.  Tell the browser to rebuild instead
          // of failing with an opaque SDP error.
          stats_.ice_restart_fallbacks++;
          return AvOfferOutcome::kIceRestartUnsupported;
        }
      }
    }
    std::string video_mid;
    int payload_type = 0;
    std::string parse_error;
    if (!parse_video_offer(sdp, video_mid, payload_type, parse_error)) {
      std::lock_guard<std::mutex> lock(mutex_);
      stats_.offers_rejected_invalid++;
      return AvOfferOutcome::kInvalid;
    }
    std::string audio_mid;
    int audio_payload_type = -1;
    std::string audio_direction = "sendrecv";
    bool has_audio = false;
    if (config_.audio_enabled) {
      audio_mid = find_audio_mid(sdp);
      if (!audio_mid.empty()) {
        audio_payload_type = pick_opus_payload_type(sdp);
        audio_direction = find_audio_direction(sdp);
        has_audio = audio_payload_type >= 0 && audio_direction != "inactive";
      }
    }

    std::shared_ptr<Viewer> viewer;
    bool new_viewer = false;
    std::shared_ptr<rtc::PeerConnection> old_pc;
    std::shared_ptr<rtc::Track> old_track;
    std::shared_ptr<rtc::Track> old_audio_track;
    std::shared_ptr<rtc::DataChannel> old_control;
    std::shared_ptr<rtc::DataChannel> old_perception;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      const auto it = viewers_.find(session_id);
      if (it != viewers_.end()) {
        viewer = it->second;
        if (!role.empty()) {
          viewer->role = role;
        }
        old_pc = std::move(viewer->pc);
        old_track = std::move(viewer->track);
        old_audio_track = std::move(viewer->audio_track);
        old_control = std::move(viewer->control);
        old_perception = std::move(viewer->perception);
        if (viewer->queue) {
          viewer->queue->clear();
        }
        viewer->track_open = false;
        viewer->control_open = false;
        viewer->perception_open = false;
        viewer->audio_open = false;
        viewer->audio_send = false;
        viewer->audio_recv = false;
        viewer->audio_reporter.reset();
        viewer->video_reporter.reset();
        viewer->waiting_first_keyframe = true;
        viewer->remote_candidates = 0;
        viewer->reconnects++;
        stats_.reconnects++;
      } else {
        if (viewers_.size() >= config_.max_viewers) {
          stats_.offers_rejected_busy++;
          return AvOfferOutcome::kBusy;
        }
        viewer = std::make_shared<Viewer>();
        viewer->session_id = session_id;
        viewer->role = role;
        viewer->join_order = next_join_order_.fetch_add(1);
        new_viewer = true;
      }
    }
    if (old_pc || old_track || old_control || old_audio_track || old_perception) {
      retire(
        std::move(old_pc), std::move(old_track), std::move(old_control),
        std::move(old_audio_track), std::move(old_perception));
    }

    if (new_viewer && sink_.add_output) {
      AvWebRtcViewerOutput output =
        sink_.add_output("viewer:" + session_id, config_.max_queue_bytes);
      viewer->output_id = output.id;
      viewer->queue = std::move(output.queue);
    }

    std::vector<common::IceServerEntry> servers;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      servers = ice_servers_;
    }
    std::shared_ptr<rtc::PeerConnection> pc;
    std::shared_ptr<rtc::Track> track;
    std::shared_ptr<rtc::Track> audio_track;
    std::shared_ptr<AvRtcpReporter> video_reporter;
    std::shared_ptr<AvRtcpReporter> audio_reporter;
    bool audio_send = false;
    bool audio_recv = false;
    try {
      const uint32_t ssrc = next_ssrc_.fetch_add(1);
      const std::string cname = "robot_av_" + std::to_string(ssrc);
      const std::string msid = "video_" + session_id;
      pc = std::make_shared<rtc::PeerConnection>(make_configuration(servers));
      rtc::Description::Video media(
        video_mid, rtc::Description::Direction::SendOnly);
      media.addH264Codec(
        payload_type,
        "profile-level-id=42e01f;packetization-mode=1;level-asymmetry-allowed=1");
      media.addSSRC(ssrc, cname, msid, cname);
      track = pc->addTrack(media);
      auto rtp_config = std::make_shared<rtc::RtpPacketizationConfig>(
        ssrc, cname, static_cast<uint8_t>(payload_type),
        rtc::H264RtpPacketizer::ClockRate);
      auto packetizer = std::make_shared<rtc::H264RtpPacketizer>(
        rtc::NalUnit::Separator::StartSequence, rtp_config);
      video_reporter = std::make_shared<AvRtcpReporter>(
        rtp_config, MediaKind::kVideo, media_stats_.load(),
        config_.now_fn, config_.realtime_fn);
      packetizer->addToChain(video_reporter);
      packetizer->addToChain(std::make_shared<rtc::RtcpNackResponder>());
      std::weak_ptr<rtc::PeerConnection> weak_pc = pc;
      packetizer->addToChain(
        std::make_shared<rtc::PliHandler>(
          [this, session_id, weak_pc]() {
            const std::shared_ptr<rtc::PeerConnection> current = weak_pc.lock();
            if (!current) {
              return;
            }
            PendingEvent event;
            event.type = PendingEvent::Type::kPli;
            event.session_id = session_id;
            event.pc = current;
            enqueue_event(std::move(event));
          }));
      packetizer->addToChain(
        std::make_shared<AvMediaStatsHandler>(
          MediaKind::kVideo, kRtpVideoClockRate, media_stats_.load()));
      track->setMediaHandler(packetizer);
      if (has_audio) {
        audio_send = audio_direction == "sendrecv" ||
          audio_direction == "recvonly";
        audio_recv = audio_direction == "sendrecv" ||
          audio_direction == "sendonly";
        rtc::Description::Direction local_direction =
          rtc::Description::Direction::SendRecv;
        if (audio_send && !audio_recv) {
          local_direction = rtc::Description::Direction::SendOnly;
        } else if (!audio_send && audio_recv) {
          local_direction = rtc::Description::Direction::RecvOnly;
        }
        const uint32_t audio_ssrc = next_ssrc_.fetch_add(1);
        const std::string audio_cname =
          "robot_audio_" + std::to_string(audio_ssrc);
        const std::string audio_msid = "audio_" + session_id;
        rtc::Description::Audio audio_media(audio_mid, local_direction);
        audio_media.addOpusCodec(audio_payload_type);
        if (audio_send) {
          audio_media.addSSRC(
            audio_ssrc, audio_cname, audio_msid, audio_cname);
        }
        audio_track = pc->addTrack(audio_media);
        std::shared_ptr<rtc::MediaHandler> audio_chain;
        if (audio_send) {
          auto audio_rtp_config =
            std::make_shared<rtc::RtpPacketizationConfig>(
            audio_ssrc, audio_cname,
            static_cast<uint8_t>(audio_payload_type), kRtpAudioClockRate);
          auto opus_packetizer =
            std::make_shared<rtc::OpusRtpPacketizer>(audio_rtp_config);
          audio_reporter = std::make_shared<AvRtcpReporter>(
            audio_rtp_config, MediaKind::kAudio, media_stats_.load(),
            config_.now_fn, config_.realtime_fn);
          opus_packetizer->addToChain(audio_reporter);
          audio_chain = opus_packetizer;
        }
        if (audio_recv) {
          auto depacketizer =
            std::make_shared<rtc::OpusRtpDepacketizer>(kRtpAudioClockRate);
          auto receiving =
            std::make_shared<rtc::RtcpReceivingSession>();
          if (audio_chain) {
            audio_chain->addToChain(depacketizer);
          } else {
            audio_chain = depacketizer;
          }
          depacketizer->addToChain(receiving);
        }
        auto audio_stats = std::make_shared<AvMediaStatsHandler>(
          MediaKind::kAudio, kRtpAudioClockRate, media_stats_.load());
        audio_chain->addToChain(audio_stats);
        audio_track->setMediaHandler(audio_chain);
        std::weak_ptr<rtc::Track> weak_audio = audio_track;
        audio_track->onOpen(
          [this, session_id, weak_pc, weak_audio]() {
            const auto current = weak_pc.lock();
            const auto audio = weak_audio.lock();
            if (!current || !audio) {
              return;
            }
            PendingEvent event;
            event.type = PendingEvent::Type::kAudioOpen;
            event.session_id = session_id;
            event.pc = current;
            event.track = audio;
            enqueue_event(std::move(event));
          });
        audio_track->onClosed(
          [this, session_id, weak_pc, weak_audio]() {
            const auto current = weak_pc.lock();
            const auto audio = weak_audio.lock();
            if (!current || !audio) {
              return;
            }
            PendingEvent event;
            event.type = PendingEvent::Type::kAudioClosed;
            event.session_id = session_id;
            event.pc = current;
            event.track = audio;
            enqueue_event(std::move(event));
          });
        if (audio_recv) {
          audio_track->onFrame(
            [this, session_id, weak_pc](
              rtc::binary data, rtc::FrameInfo) {
              const auto current = weak_pc.lock();
              if (!current) {
                return;
              }
              PendingEvent event;
              event.type = PendingEvent::Type::kRemoteAudio;
              event.session_id = session_id;
              event.pc = current;
              event.binary.resize(data.size());
              if (!data.empty()) {
                std::memcpy(
                  event.binary.data(), data.data(), data.size());
              }
              enqueue_event(std::move(event));
            });
        }
      }

      pc->onLocalDescription(
        [this, session_id, weak_pc](rtc::Description description) {
          const std::shared_ptr<rtc::PeerConnection> current = weak_pc.lock();
          if (!current) {
            return;
          }
          {
            std::lock_guard<std::mutex> lock(mutex_);
            const auto it = viewers_.find(session_id);
            if (it == viewers_.end() || it->second->pc != current) {
              return;
            }
          }
          common::SignalingRelay relay;
          relay.session_id = session_id;
          relay.sdp = std::string(description);
          queue_relay(description.typeString(), std::move(relay));
        });
      pc->onLocalCandidate(
        [this, session_id, weak_pc](rtc::Candidate candidate) {
          const std::shared_ptr<rtc::PeerConnection> current = weak_pc.lock();
          if (!current) {
            return;
          }
          {
            std::lock_guard<std::mutex> lock(mutex_);
            const auto it = viewers_.find(session_id);
            if (it == viewers_.end() || it->second->pc != current) {
              return;
            }
          }
          common::SignalingRelay relay;
          relay.session_id = session_id;
          relay.candidate = std::string(candidate);
          relay.mid = candidate.mid();
          queue_relay("candidate", std::move(relay));
        });
      pc->onStateChange(
        [this, session_id, weak_pc](rtc::PeerConnection::State state) {
          if (state != rtc::PeerConnection::State::Failed &&
          state != rtc::PeerConnection::State::Closed)
          {
            return;
          }
          const std::shared_ptr<rtc::PeerConnection> current = weak_pc.lock();
          if (!current) {
            return;
          }
          PendingEvent event;
          event.type = state == rtc::PeerConnection::State::Failed ?
          PendingEvent::Type::kPcFailed : PendingEvent::Type::kPcClosed;
          event.session_id = session_id;
          event.pc = current;
          enqueue_event(std::move(event));
        });
      track->onOpen(
        [this, session_id, weak_pc]() {
          const std::shared_ptr<rtc::PeerConnection> current = weak_pc.lock();
          if (!current) {
            return;
          }
          PendingEvent event;
          event.type = PendingEvent::Type::kTrackOpen;
          event.session_id = session_id;
          event.pc = current;
          enqueue_event(std::move(event));
        });
      track->onClosed(
        [this, session_id, weak_pc]() {
          const std::shared_ptr<rtc::PeerConnection> current = weak_pc.lock();
          if (!current) {
            return;
          }
          PendingEvent event;
          event.type = PendingEvent::Type::kTrackClosed;
          event.session_id = session_id;
          event.pc = current;
          enqueue_event(std::move(event));
        });
      pc->onDataChannel(
        [this, session_id, weak_pc](std::shared_ptr<rtc::DataChannel> channel) {
          if (!channel) {
            return;
          }
          const bool is_control = channel->label() == kControlLabel;
          const bool is_perception = channel->label() == kPerceptionLabel;
          if (!is_control && !is_perception) {
            channel->close();
            return;
          }
          const std::shared_ptr<rtc::PeerConnection> current = weak_pc.lock();
          if (!current) {
            channel->close();
            return;
          }
          bool active = false;
          {
            std::lock_guard<std::mutex> lock(mutex_);
            const auto it = viewers_.find(session_id);
            if (it != viewers_.end() && it->second->pc == current) {
              if (is_control) {
                it->second->control = channel;
              } else {
                it->second->perception = channel;
              }
              active = true;
            }
          }
          if (!active) {
            channel->close();
            return;
          }
          if (is_control) {
            attach_control(session_id, weak_pc, channel);
          } else {
            attach_perception(session_id, weak_pc, channel);
          }
        });
      {
        std::lock_guard<std::mutex> lock(mutex_);
        viewer->pc = pc;
        viewer->track = track;
        viewer->video_reporter = video_reporter;
        viewer->audio_track = audio_track;
        viewer->audio_reporter = audio_reporter;
        viewer->audio_send = audio_send;
        viewer->audio_recv = audio_recv;
        viewer->audio_open = false;
        viewer->control.reset();
        viewer->perception.reset();
        viewer->track_open = false;
        viewer->control_open = false;
        viewer->perception_open = false;
        viewer->waiting_first_keyframe = true;
        viewer->remote_candidates = 0;
        viewers_[session_id] = viewer;
      }
      pc->setRemoteDescription(rtc::Description(sdp, "offer"));
      {
        std::lock_guard<std::mutex> lock(mutex_);
        stats_.offers_accepted++;
      }
    } catch (const std::exception &) {
      bool in_map = false;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        const auto it = viewers_.find(session_id);
        in_map = it != viewers_.end() && it->second == viewer;
      }
      if (in_map) {
        close_viewer(session_id, viewer, "offer_failed");
      } else if (viewer->output_id != 0 && sink_.remove_output) {
        sink_.remove_output(viewer->output_id);
        viewer->output_id = 0;
        viewer->queue.reset();
      }
      {
        std::lock_guard<std::mutex> lock(mutex_);
        stats_.offers_rejected_invalid++;
      }
      reap_retired();
      return AvOfferOutcome::kInvalid;
    }
    reap_retired();
    return AvOfferOutcome::kAccepted;
  }

  void attach_control(
    const std::string & session_id,
    const std::weak_ptr<rtc::PeerConnection> & weak_pc,
    const std::shared_ptr<rtc::DataChannel> & channel)
  {
    std::weak_ptr<rtc::DataChannel> weak_channel = channel;
    channel->onOpen(
      [this, session_id, weak_pc, weak_channel]() {
        const std::shared_ptr<rtc::PeerConnection> pc = weak_pc.lock();
        const std::shared_ptr<rtc::DataChannel> dc = weak_channel.lock();
        if (!pc || !dc) {
          return;
        }
        PendingEvent event;
        event.type = PendingEvent::Type::kControlOpen;
        event.session_id = session_id;
        event.pc = pc;
        event.channel = dc;
        enqueue_event(std::move(event));
      });
    channel->onMessage(
      [this, session_id, weak_pc, weak_channel](rtc::message_variant data) {
        if (!std::holds_alternative<rtc::string>(data)) {
          return;
        }
        const std::shared_ptr<rtc::PeerConnection> pc = weak_pc.lock();
        const std::shared_ptr<rtc::DataChannel> dc = weak_channel.lock();
        if (!pc || !dc) {
          return;
        }
        PendingEvent event;
        event.type = PendingEvent::Type::kControlMessage;
        event.session_id = session_id;
        event.pc = pc;
        event.channel = dc;
        event.text = std::get<rtc::string>(data);
        enqueue_event(std::move(event));
      });
    channel->onClosed(
      [this, session_id, weak_pc, weak_channel]() {
        const std::shared_ptr<rtc::PeerConnection> pc = weak_pc.lock();
        if (!pc) {
          return;
        }
        PendingEvent event;
        event.type = PendingEvent::Type::kControlClosed;
        event.session_id = session_id;
        event.pc = pc;
        event.channel = weak_channel.lock();
        enqueue_event(std::move(event));
      });
    if (channel->isOpen()) {
      PendingEvent event;
      event.type = PendingEvent::Type::kControlOpen;
      event.session_id = session_id;
      event.pc = weak_pc.lock();
      event.channel = channel;
      enqueue_event(std::move(event));
    }
  }

  void attach_perception(
    const std::string & session_id,
    const std::weak_ptr<rtc::PeerConnection> & weak_pc,
    const std::shared_ptr<rtc::DataChannel> & channel)
  {
    std::weak_ptr<rtc::DataChannel> weak_channel = channel;
    channel->onOpen(
      [this, session_id, weak_pc, weak_channel]() {
        const std::shared_ptr<rtc::PeerConnection> pc = weak_pc.lock();
        const std::shared_ptr<rtc::DataChannel> dc = weak_channel.lock();
        if (!pc || !dc) {
          return;
        }
        PendingEvent event;
        event.type = PendingEvent::Type::kPerceptionOpen;
        event.session_id = session_id;
        event.pc = pc;
        event.channel = dc;
        enqueue_event(std::move(event));
      });
    channel->onClosed(
      [this, session_id, weak_pc, weak_channel]() {
        const std::shared_ptr<rtc::PeerConnection> pc = weak_pc.lock();
        if (!pc) {
          return;
        }
        PendingEvent event;
        event.type = PendingEvent::Type::kPerceptionClosed;
        event.session_id = session_id;
        event.pc = pc;
        event.channel = weak_channel.lock();
        enqueue_event(std::move(event));
      });
    if (channel->isOpen()) {
      PendingEvent event;
      event.type = PendingEvent::Type::kPerceptionOpen;
      event.session_id = session_id;
      event.pc = weak_pc.lock();
      event.channel = channel;
      enqueue_event(std::move(event));
    }
  }

  void process_events()
  {
    for (int processed = 0; processed < kMaxEventsPerPump; ++processed) {
      PendingEvent event;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        if (events_.empty()) {
          return;
        }
        event = std::move(events_.front());
        events_.pop_front();
      }
      if (!event.pc) {
        continue;
      }
      switch (event.type) {
        case PendingEvent::Type::kPli: {
            bool active = false;
            {
              std::lock_guard<std::mutex> lock(mutex_);
              const auto it = viewers_.find(event.session_id);
              if (it != viewers_.end() && it->second->pc == event.pc) {
                it->second->pli_count++;
                stats_.pli_requests++;
                active = true;
              }
            }
            if (active && sink_.request_keyframe) {
              sink_.request_keyframe();
            }
            break;
          }
        case PendingEvent::Type::kTrackOpen: {
            bool active = false;
            {
              std::lock_guard<std::mutex> lock(mutex_);
              const auto it = viewers_.find(event.session_id);
              if (it != viewers_.end() && it->second->pc == event.pc &&
                it->second->track)
              {
                it->second->track_open = true;
                it->second->waiting_first_keyframe = true;
                if (it->second->queue) {
                  it->second->queue->clear();
                }
                stats_.connections_established++;
                active = true;
              }
            }
            if (active) {
              request_keyframe();
            }
            break;
          }
        case PendingEvent::Type::kPcFailed:
        case PendingEvent::Type::kPcClosed:
        case PendingEvent::Type::kTrackClosed:
        case PendingEvent::Type::kControlClosed: {
            std::shared_ptr<Viewer> viewer;
            {
              std::lock_guard<std::mutex> lock(mutex_);
              const auto it = viewers_.find(event.session_id);
              if (it != viewers_.end() && it->second->pc == event.pc &&
                (event.type != PendingEvent::Type::kControlClosed ||
                !event.channel || it->second->control == event.channel))
              {
                viewer = it->second;
              }
            }
            if (viewer) {
              const char * reason = "closed";
              if (event.type == PendingEvent::Type::kPcFailed) {
                reason = "pc_failed";
              } else if (event.type == PendingEvent::Type::kPcClosed) {
                reason = "pc_closed";
              } else if (event.type == PendingEvent::Type::kTrackClosed) {
                reason = "track_closed";
              } else {
                reason = "control_closed";
              }
              close_viewer(event.session_id, viewer, reason);
            }
            break;
          }
        case PendingEvent::Type::kControlOpen: {
            bool active = false;
            {
              std::lock_guard<std::mutex> lock(mutex_);
              const auto it = viewers_.find(event.session_id);
              if (it != viewers_.end() && it->second->pc == event.pc &&
                it->second->control == event.channel &&
                !it->second->control_open)
              {
                it->second->control_open = true;
                active = true;
              }
            }
            if (active) {
              send_media_state_to(event.session_id);
            }
            break;
          }
        case PendingEvent::Type::kControlMessage: {
            std::string role;
            bool active = false;
            {
              std::lock_guard<std::mutex> lock(mutex_);
              const auto it = viewers_.find(event.session_id);
              if (it != viewers_.end() && it->second->pc == event.pc &&
                it->second->control == event.channel)
              {
                stats_.control_messages_received++;
                role = it->second->role;
                active = true;
              }
            }
            if (active) {
              handle_control_text(event.session_id, role, event.text);
            }
            break;
          }
        case PendingEvent::Type::kPerceptionOpen: {
            std::lock_guard<std::mutex> lock(mutex_);
            const auto it = viewers_.find(event.session_id);
            if (it != viewers_.end() && it->second->pc == event.pc &&
              it->second->perception == event.channel)
            {
              it->second->perception_open = true;
            }
            break;
          }
        case PendingEvent::Type::kPerceptionClosed: {
            std::lock_guard<std::mutex> lock(mutex_);
            const auto it = viewers_.find(event.session_id);
            if (it != viewers_.end() && it->second->pc == event.pc &&
              it->second->perception == event.channel)
            {
              it->second->perception_open = false;
            }
            break;
          }
        case PendingEvent::Type::kAudioOpen: {
            std::lock_guard<std::mutex> lock(mutex_);
            const auto it = viewers_.find(event.session_id);
            if (it != viewers_.end() && it->second->pc == event.pc &&
              it->second->audio_track == event.track)
            {
              it->second->audio_open = true;
            }
            break;
          }
        case PendingEvent::Type::kAudioClosed: {
            std::lock_guard<std::mutex> lock(mutex_);
            const auto it = viewers_.find(event.session_id);
            if (it != viewers_.end() && it->second->pc == event.pc &&
              it->second->audio_track == event.track)
            {
              it->second->audio_open = false;
            }
            break;
          }
        case PendingEvent::Type::kRemoteAudio: {
            std::string role;
            bool active = false;
            {
              std::lock_guard<std::mutex> lock(mutex_);
              const auto it = viewers_.find(event.session_id);
              if (it != viewers_.end() && it->second->pc == event.pc &&
                it->second->audio_recv)
              {
                role = it->second->role;
                it->second->audio_packets_received++;
                it->second->audio_bytes_received += event.binary.size();
                stats_.audio_packets_received++;
                stats_.audio_bytes_received += event.binary.size();
                active = true;
              }
            }
            std::function<void(
                const std::string &, const std::string &,
                const uint8_t *, size_t)> remote;
            {
              std::lock_guard<std::mutex> lock(mutex_);
              remote = audio_source_.remote_packet;
            }
            if (active) {
              if (MediaStatsCollector * stats = media_stats_.load()) {
                stats->observe_audio_remote_packet(event.binary.size());
              }
              if (remote) {
                remote(
                  event.session_id, role, event.binary.data(),
                  event.binary.size());
              }
            }
            break;
          }
      }
    }
  }

  void handle_control_text(
    const std::string & session_id, const std::string & role,
    const std::string & text)
  {
    AvControlCommand command;
    std::string error;
    if (!parse_av_control_command(text, command, error)) {
      send_control(
        session_id, control_error_json("invalid_message", error));
      return;
    }
    if (command.type == AvControlCommandType::kUnknown) {
      send_control(
        session_id, control_error_json("unsupported_type", command.raw_type));
      return;
    }
    if (command.type == AvControlCommandType::kKeyframeRequest) {
      if (sink_.request_keyframe) {
        request_keyframe();
        send_control(session_id, keyframe_ack_json(true));
      } else {
        send_control(
          session_id, keyframe_ack_json(false, "encode_unavailable"));
      }
      return;
    }
    if (command.type == AvControlCommandType::kPing) {
      {
        std::lock_guard<std::mutex> lock(mutex_);
        stats_.ping_requests++;
      }
      const double t1_ms =
        static_cast<double>(config_.now_fn()) / 1'000'000.0;
      const bool sent =
        send_control(session_id, pong_json(command.ping_t0_ms, t1_ms));
      std::lock_guard<std::mutex> lock(mutex_);
      if (sent) {
        stats_.pongs_sent++;
      } else {
        stats_.pong_failures++;
      }
      return;
    }
    AvControlHandler handler;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      handler = control_handler_;
    }
    std::string reply;
    if (handler) {
      reply = handler(session_id, role, command);
    } else if (command.type == AvControlCommandType::kMediaConfig) {
      AvMediaState state;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        state = media_state_;
        state.viewers = viewers_.size();
      }
      reply = media_config_ack_json(false, state, "handler_unavailable");
    }
    if (!reply.empty()) {
      send_control(session_id, reply);
    }
  }

  void send_media_state_to(const std::string & session_id)
  {
    std::string payload;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      AvMediaState state = media_state_;
      state.viewers = viewers_.size();
      state.max_viewers = config_.max_viewers;
      payload = media_state_json(state);
    }
    send_control(session_id, payload);
  }

  void set_media_state(const AvMediaState & state)
  {
    std::vector<std::shared_ptr<rtc::DataChannel>> channels;
    std::string payload;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      AvMediaState resolved = state;
      resolved.viewers = viewers_.size();
      resolved.max_viewers = config_.max_viewers;
      const bool changed = !has_media_state_ ||
        resolved.encoder != media_state_.encoder ||
        resolved.width != media_state_.width ||
        resolved.height != media_state_.height ||
        resolved.fps != media_state_.fps ||
        resolved.bitrate_bps != media_state_.bitrate_bps ||
        resolved.gop_frames != media_state_.gop_frames ||
        resolved.viewers != media_state_.viewers ||
        resolved.max_viewers != media_state_.max_viewers ||
        resolved.encoding != media_state_.encoding ||
        resolved.quality_level != media_state_.quality_level ||
        resolved.audio != media_state_.audio;
      if (!changed) {
        return;
      }
      media_state_ = resolved;
      has_media_state_ = true;
      payload = media_state_json(resolved);
      for (const auto & entry : viewers_) {
        if (entry.second->control && entry.second->control_open) {
          channels.push_back(entry.second->control);
        }
      }
    }
    for (const auto & channel : channels) {
      try {
        if (channel->isOpen() && channel->send(payload)) {
          std::lock_guard<std::mutex> lock(mutex_);
          stats_.control_messages_sent++;
        }
      } catch (const std::exception &) {
      }
    }
  }

  void broadcast_frame_meta(const FrameMetaRecord & record)
  {
    std::vector<std::shared_ptr<rtc::DataChannel>> channels;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      for (const auto & entry : viewers_) {
        if (entry.second->control && entry.second->control_open) {
          channels.push_back(entry.second->control);
        }
      }
    }
    if (channels.empty()) {
      return;
    }
    const std::string payload = frame_meta_json(record);
    for (const auto & channel : channels) {
      try {
        if (channel->isOpen() && channel->send(payload)) {
          std::lock_guard<std::mutex> lock(mutex_);
          stats_.frame_meta_messages_sent++;
        }
      } catch (const std::exception &) {
      }
    }
  }

  void broadcast_control(const std::string & payload)
  {
    std::vector<std::shared_ptr<rtc::DataChannel>> channels;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      for (const auto & entry : viewers_) {
        if (entry.second->control && entry.second->control_open) {
          channels.push_back(entry.second->control);
        }
      }
    }
    for (const auto & channel : channels) {
      try {
        if (channel->isOpen() && channel->send(payload)) {
          std::lock_guard<std::mutex> lock(mutex_);
          stats_.control_messages_sent++;
        }
      } catch (const std::exception &) {
      }
    }
  }

  bool send_control(const std::string & session_id, const std::string & payload)
  {
    std::shared_ptr<rtc::DataChannel> channel;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      const auto it = viewers_.find(session_id);
      if (it == viewers_.end() || !it->second->control) {
        return false;
      }
      channel = it->second->control;
    }
    if (!channel->isOpen()) {
      return false;
    }
    try {
      const bool sent = channel->send(payload);
      if (sent) {
        std::lock_guard<std::mutex> lock(mutex_);
        stats_.control_messages_sent++;
      }
      return sent;
    } catch (const std::exception &) {
      return false;
    }
  }

  void apply_candidate(
    const std::string & session_id, const std::string & candidate,
    const std::string & mid)
  {
    if (candidate.empty()) {
      return;
    }
    std::shared_ptr<rtc::PeerConnection> pc;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      const auto it = viewers_.find(session_id);
      if (it == viewers_.end() || !it->second->pc) {
        return;
      }
      if (it->second->remote_candidates >= kMaxRemoteCandidatesPerViewer) {
        return;
      }
      it->second->remote_candidates++;
      pc = it->second->pc;
    }
    try {
      if (mid.empty()) {
        pc->addRemoteCandidate(rtc::Candidate(candidate));
      } else {
        pc->addRemoteCandidate(rtc::Candidate(candidate, mid));
      }
    } catch (const std::exception &) {
    }
  }

  void close_session(const std::string & session_id, const std::string & reason)
  {
    std::shared_ptr<Viewer> viewer;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      const auto it = viewers_.find(session_id);
      if (it != viewers_.end()) {
        viewer = it->second;
      }
    }
    if (viewer) {
      close_viewer(session_id, viewer, reason);
    }
    reap_retired();
  }

  void close_all()
  {
    std::vector<std::shared_ptr<Viewer>> viewers;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      viewers.reserve(viewers_.size());
      for (const auto & entry : viewers_) {
        viewers.push_back(entry.second);
      }
    }
    for (const auto & viewer : viewers) {
      close_viewer(viewer->session_id, viewer, "shutdown");
    }
    reap_retired();
  }

  void pump_audio()
  {
    AvWebRtcAudioSource source;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      source = audio_source_;
    }
    if (!source.take_packet) {
      return;
    }
    MediaStatsCollector * stats = media_stats_.load();
    for (int index = 0; index < 32; ++index) {
      EncodedAudioPacket packet;
      if (!source.take_packet(packet)) {
        break;
      }
      if (packet.data.empty()) {
        continue;
      }
      std::vector<std::shared_ptr<Viewer>> targets;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        for (const auto & entry : viewers_) {
          const std::shared_ptr<Viewer> & viewer = entry.second;
          if (viewer->audio_open && viewer->audio_track &&
            viewer->audio_send)
          {
            targets.push_back(viewer);
          }
        }
      }
      if (targets.empty()) {
        continue;
      }
      const uint32_t rtp_timestamp =
        audio_rtp_timestamp_from_capture_mono_ns(
        packet.capture_ts_mono_ns);
      int sent_count = 0;
      for (const auto & viewer : targets) {
        std::shared_ptr<rtc::Track> track;
        std::shared_ptr<AvRtcpReporter> reporter;
        {
          std::lock_guard<std::mutex> lock(mutex_);
          const auto it = viewers_.find(viewer->session_id);
          if (it == viewers_.end() || it->second != viewer ||
            !viewer->audio_open || !viewer->audio_track)
          {
            continue;
          }
          track = viewer->audio_track;
          reporter = viewer->audio_reporter;
        }
        if (!track) {
          continue;
        }
        if (reporter) {
          reporter->set_clock_reference(
            rtp_timestamp, packet.capture_ts_mono_ns);
        }
        bool sent = false;
        try {
          track->sendFrame(
            reinterpret_cast<const std::byte *>(packet.data.data()),
            packet.data.size(), rtc::FrameInfo(rtp_timestamp));
          sent = true;
        } catch (const std::exception &) {
          sent = false;
        }
        std::lock_guard<std::mutex> lock(mutex_);
        if (sent) {
          sent_count++;
          viewer->audio_packets_sent++;
          viewer->audio_bytes_sent += packet.data.size();
          stats_.audio_packets_sent++;
          stats_.audio_bytes_sent += packet.data.size();
        } else {
          stats_.send_failures++;
        }
      }
      if (sent_count > 0 && stats != nullptr &&
        packet.encoded_ts_mono_ns != 0)
      {
        stats->observe_audio_packet(
          packet.capture_ts_mono_ns, packet.encoded_ts_mono_ns,
          config_.now_fn(), packet.data.size());
      }
    }
  }

  bool submit_perception(std::vector<uint8_t> payload)
  {
    if (payload.empty()) {
      return false;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    if (has_latest_perception_) {
      stats_.perception_messages_replaced++;
    }
    latest_perception_ = std::move(payload);
    has_latest_perception_ = true;
    return true;
  }

  void pump_perception()
  {
    std::vector<uint8_t> payload;
    std::vector<std::shared_ptr<rtc::DataChannel>> channels;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (!has_latest_perception_) {
        return;
      }
      payload.swap(latest_perception_);
      has_latest_perception_ = false;
      for (const auto & entry : viewers_) {
        if (entry.second->perception && entry.second->perception_open) {
          channels.push_back(entry.second->perception);
        }
      }
    }
    if (channels.empty()) {
      std::lock_guard<std::mutex> lock(mutex_);
      stats_.perception_messages_dropped++;
      return;
    }
    rtc::binary binary(payload.size());
    for (size_t i = 0; i < payload.size(); ++i) {
      binary[i] = static_cast<std::byte>(payload[i]);
    }
    bool any_sent = false;
    for (const auto & channel : channels) {
      try {
        if (channel->isOpen() && channel->send(binary)) {
          any_sent = true;
          std::lock_guard<std::mutex> lock(mutex_);
          stats_.perception_messages_sent++;
          stats_.perception_bytes_sent += payload.size();
        }
      } catch (const std::exception &) {
      }
    }
    if (!any_sent) {
      std::lock_guard<std::mutex> lock(mutex_);
      stats_.perception_messages_dropped++;
    }
  }

  void pump()
  {
    reap_retired();
    process_events();
    pump_perception();
    pump_audio();
    std::vector<std::shared_ptr<Viewer>> snapshot;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      snapshot.reserve(viewers_.size());
      for (const auto & entry : viewers_) {
        snapshot.push_back(entry.second);
      }
    }
    for (const auto & viewer : snapshot) {
      std::shared_ptr<rtc::Track> track;
      std::shared_ptr<AvRtcpReporter> reporter;
      std::shared_ptr<EncodedFrameQueue> queue;
      bool waiting = false;
      const std::string session_id = viewer->session_id;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        const auto it = viewers_.find(session_id);
        if (it == viewers_.end() || it->second != viewer ||
          !viewer->track_open || !viewer->track || !viewer->queue)
        {
          continue;
        }
        track = viewer->track;
        reporter = viewer->video_reporter;
        queue = viewer->queue;
        waiting = viewer->waiting_first_keyframe;
      }
      for (int index = 0; index < kMaxFramesPerPump; ++index) {
        const VideoAccessUnitPtr unit = queue->pop();
        if (!unit) {
          break;
        }
        if (waiting) {
          if (!unit->keyframe) {
            std::lock_guard<std::mutex> lock(mutex_);
            stats_.frames_dropped_waiting_keyframe++;
            continue;
          }
          {
            std::lock_guard<std::mutex> lock(mutex_);
            const auto it = viewers_.find(session_id);
            if (it != viewers_.end() && it->second == viewer) {
              viewer->waiting_first_keyframe = false;
            }
          }
          waiting = false;
        }
        size_t buffered = 0;
        try {
          buffered = track->bufferedAmount();
        } catch (const std::exception &) {
        }
        if (buffered > config_.max_track_buffer_bytes && !unit->keyframe) {
          {
            std::lock_guard<std::mutex> lock(mutex_);
            stats_.frames_dropped_track_buffer++;
          }
          if (sink_.request_keyframe) {
            sink_.request_keyframe();
          }
          continue;
        }
        const int64_t capture_ts_ns = unit->meta.capture_ts_mono_ns != 0 ?
          unit->meta.capture_ts_mono_ns : unit->capture_ts_mono_ns;
        const uint32_t rtp_timestamp =
          rtp_timestamp_from_capture_mono_ns(capture_ts_ns);
        if (reporter) {
          reporter->set_clock_reference(rtp_timestamp, capture_ts_ns);
        }
        const int64_t send_ns = config_.now_fn();
        bool sent = false;
        try {
          track->sendFrame(
            reinterpret_cast<const std::byte *>(unit->data.data()),
            unit->data.size(), rtc::FrameInfo(rtp_timestamp));
          sent = true;
        } catch (const std::exception &) {
          sent = false;
        }
        const int64_t send_done_ns = config_.now_fn();
        bool observe = false;
        uint64_t frame_key = unit->frame_id != 0 ?
          unit->frame_id : unit->meta.frame_id;
        {
          std::lock_guard<std::mutex> lock(mutex_);
          if (sent) {
            viewer->frames_sent++;
            viewer->bytes_sent += unit->data.size();
            if (unit->keyframe) {
              viewer->keyframes_sent++;
            }
            stats_.frames_sent++;
            stats_.bytes_sent += unit->data.size();
            if (unit->keyframe) {
              stats_.keyframes_sent++;
            }
            if (frame_key != 0 &&
              observed_video_frames_.insert(frame_key).second)
            {
              observe = true;
              if (observed_video_frames_.size() > 4096) {
                observed_video_frames_.erase(
                  observed_video_frames_.begin());
              }
            }
          } else {
            stats_.send_failures++;
          }
        }
        if (observe) {
          if (MediaStatsCollector * stats = media_stats_.load()) {
            const int64_t encode_done_ns =
              unit->meta.encode_done_ts_mono_ns != 0 ?
              unit->meta.encode_done_ts_mono_ns :
              unit->done_ts_mono_ns;
            VideoFrameDetail frame;
            frame.frame_id = frame_key;
            frame.rtp_timestamp = rtp_timestamp;
            frame.capture_ts_mono_ns = capture_ts_ns;
            frame.eis_done_ts_mono_ns = unit->meta.eis_done_ts_mono_ns;
            frame.encode_submit_ts_mono_ns =
              unit->meta.encode_submit_ts_mono_ns;
            frame.encode_done_ts_mono_ns = encode_done_ns;
            frame.send_ts_mono_ns = send_ns;
            frame.send_done_ts_mono_ns = send_done_ns;
            frame.keyframe = unit->keyframe;
            frame.bytes = unit->data.size();
            stats->observe_video_frame(frame);
          }
        }
        if (!sent) {
          break;
        }
      }
    }
  }

  bool poll_relay(std::string & type, common::SignalingRelay & out)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (relays_.empty()) {
      return false;
    }
    type = relays_.front().first;
    out = std::move(relays_.front().second);
    relays_.pop_front();
    return true;
  }

  bool session_open(const std::string & session_id) const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto it = viewers_.find(session_id);
    return it != viewers_.end() && it->second->pc != nullptr;
  }

  size_t open_sessions() const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return viewers_.size();
  }

  void take_closed_sessions(
    std::vector<std::string> & out, std::vector<std::string> * reasons)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    for (const ClosedEvent & event : closed_) {
      out.push_back(event.session_id);
      if (reasons != nullptr) {
        reasons->push_back(event.reason);
      }
    }
    closed_.clear();
  }

  AvWebRtcSessionStatus status() const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    AvWebRtcSessionStatus out = stats_;
    out.viewers = viewers_.size();
    out.max_viewers = config_.max_viewers;
    out.viewer_list.clear();
    size_t audio_tracks_open = 0;
    size_t perception_channels_open = 0;
    for (const auto & entry : viewers_) {
      const Viewer & viewer = *entry.second;
      AvViewerStatus info;
      info.session_id = viewer.session_id;
      info.role = viewer.role;
      info.join_order = viewer.join_order;
      info.track_open = viewer.track_open;
      info.control_open = viewer.control_open;
      info.perception_open = viewer.perception_open;
      info.audio_track_open = viewer.audio_open;
      if (viewer.perception_open) {
        perception_channels_open++;
      }
      info.frames_sent = viewer.frames_sent;
      info.keyframes_sent = viewer.keyframes_sent;
      info.bytes_sent = viewer.bytes_sent;
      info.pli_count = viewer.pli_count;
      info.reconnects = viewer.reconnects;
      info.audio_packets_sent = viewer.audio_packets_sent;
      info.audio_bytes_sent = viewer.audio_bytes_sent;
      info.audio_packets_received = viewer.audio_packets_received;
      info.audio_bytes_received = viewer.audio_bytes_received;
      if (viewer.audio_open) {
        audio_tracks_open++;
      }
      out.viewer_list.push_back(std::move(info));
    }
    out.audio_tracks_open = audio_tracks_open;
    out.perception_channels_open = perception_channels_open;
    return out;
  }

  AvWebRtcSessionConfig config_;
  AvWebRtcSink sink_;
  AvControlHandler control_handler_;
  AvWebRtcAudioSource audio_source_;
  std::atomic<MediaStatsCollector *> media_stats_{nullptr};
  std::atomic<uint64_t> next_join_order_{1};
  std::set<uint64_t> observed_video_frames_;
  std::vector<common::IceServerEntry> ice_servers_;
  mutable std::mutex mutex_;
  std::map<std::string, std::shared_ptr<Viewer>> viewers_;
  std::deque<std::pair<std::string, common::SignalingRelay>> relays_;
  std::deque<PendingEvent> events_;
  std::vector<ClosedEvent> closed_;
  std::vector<Retired> retired_;
  AvMediaState media_state_;
  bool has_media_state_ = false;
  std::vector<uint8_t> latest_perception_;
  bool has_latest_perception_ = false;
  AvWebRtcSessionStatus stats_;
  std::atomic<uint32_t> next_ssrc_{1000};
};

AvWebRtcSession::AvWebRtcSession(
  AvWebRtcSessionConfig config, AvWebRtcSink sink)
: impl_(std::make_unique<Impl>(config, std::move(sink)))
{
}

AvWebRtcSession::~AvWebRtcSession() = default;

void AvWebRtcSession::set_ice_servers(
  const std::vector<common::IceServerEntry> & servers)
{
  impl_->set_ice_servers(servers);
}

void AvWebRtcSession::set_control_handler(AvControlHandler handler)
{
  impl_->set_control_handler(std::move(handler));
}

void AvWebRtcSession::set_audio_source(AvWebRtcAudioSource source)
{
  impl_->set_audio_source(std::move(source));
}

void AvWebRtcSession::set_media_stats(MediaStatsCollector * stats)
{
  impl_->set_media_stats(stats);
}

AvOfferOutcome AvWebRtcSession::apply_offer(
  const std::string & session_id, const std::string & sdp,
  const std::string & role, bool ice_restart)
{
  return impl_->apply_offer(session_id, sdp, role, ice_restart);
}

void AvWebRtcSession::apply_candidate(
  const std::string & session_id, const std::string & candidate,
  const std::string & mid)
{
  impl_->apply_candidate(session_id, candidate, mid);
}

void AvWebRtcSession::close_session(
  const std::string & session_id, const std::string & reason)
{
  impl_->close_session(session_id, reason);
}

void AvWebRtcSession::close_all()
{
  impl_->close_all();
}

void AvWebRtcSession::set_media_state(const AvMediaState & state)
{
  impl_->set_media_state(state);
}

void AvWebRtcSession::broadcast_frame_meta(const FrameMetaRecord & record)
{
  impl_->broadcast_frame_meta(record);
}

void AvWebRtcSession::broadcast_control(const std::string & payload)
{
  impl_->broadcast_control(payload);
}

bool AvWebRtcSession::submit_perception(std::vector<uint8_t> payload)
{
  return impl_->submit_perception(std::move(payload));
}

bool AvWebRtcSession::send_control(
  const std::string & session_id, const std::string & payload)
{
  return impl_->send_control(session_id, payload);
}

void AvWebRtcSession::pump()
{
  impl_->pump();
}

bool AvWebRtcSession::poll_relay(
  std::string & type, common::SignalingRelay & out)
{
  return impl_->poll_relay(type, out);
}

bool AvWebRtcSession::session_open(const std::string & session_id) const
{
  return impl_->session_open(session_id);
}

size_t AvWebRtcSession::open_sessions() const
{
  return impl_->open_sessions();
}

void AvWebRtcSession::take_closed_sessions(
  std::vector<std::string> & out, std::vector<std::string> * reasons)
{
  impl_->take_closed_sessions(out, reasons);
}

AvWebRtcSessionStatus AvWebRtcSession::status() const
{
  return impl_->status();
}
}  // namespace robot_webrtc::av
