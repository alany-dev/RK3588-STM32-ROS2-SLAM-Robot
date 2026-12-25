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
#include <deque>
#include <map>
#include <memory>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <rtc/rtc.hpp>

namespace robot_webrtc::av
{
namespace
{
constexpr const char * kControlLabel = "av-control";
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
}  // namespace

class AvWebRtcSession::Impl
{
public:
  struct Viewer
  {
    std::string session_id;
    std::string role;
    std::shared_ptr<rtc::PeerConnection> pc;
    std::shared_ptr<rtc::Track> track;
    std::shared_ptr<rtc::DataChannel> control;
    uint64_t output_id = 0;
    std::shared_ptr<EncodedFrameQueue> queue;
    bool track_open = false;
    bool control_open = false;
    bool waiting_first_keyframe = true;
    size_t remote_candidates = 0;
    uint64_t frames_sent = 0;
    uint64_t keyframes_sent = 0;
    uint64_t bytes_sent = 0;
    uint64_t pli_count = 0;
    uint64_t reconnects = 0;
  };

  struct Retired
  {
    std::shared_ptr<rtc::DataChannel> control;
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
    };
    Type type = Type::kControlMessage;
    std::string session_id;
    std::shared_ptr<rtc::PeerConnection> pc;
    std::shared_ptr<rtc::DataChannel> channel;
    std::string text;
  };

  Impl(AvWebRtcSessionConfig config, AvWebRtcSink sink)
  : config_(std::move(config)), sink_(std::move(sink))
  {
    config_.max_viewers = std::max<size_t>(config_.max_viewers, 1);
    config_.max_queue_bytes = std::max<size_t>(config_.max_queue_bytes, 1);
    config_.max_track_buffer_bytes = std::max<size_t>(config_.max_track_buffer_bytes, 1);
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
    std::shared_ptr<rtc::DataChannel> control)
  {
    Retired item;
    item.control = std::move(control);
    item.track = std::move(track);
    item.pc = std::move(pc);
    if (!item.control && !item.track && !item.pc) {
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
    std::shared_ptr<rtc::DataChannel> control;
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
      control = std::move(viewer->control);
      viewer->track_open = false;
      viewer->control_open = false;
      closed_.push_back(ClosedEvent{session_id, reason});
    }
    if (output_id != 0 && sink_.remove_output) {
      sink_.remove_output(output_id);
    }
    retire(std::move(pc), std::move(track), std::move(control));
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

    std::shared_ptr<Viewer> viewer;
    bool new_viewer = false;
    std::shared_ptr<rtc::PeerConnection> old_pc;
    std::shared_ptr<rtc::Track> old_track;
    std::shared_ptr<rtc::DataChannel> old_control;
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
        old_control = std::move(viewer->control);
        if (viewer->queue) {
          viewer->queue->clear();
        }
        viewer->track_open = false;
        viewer->control_open = false;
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
        new_viewer = true;
      }
    }
    if (old_pc || old_track || old_control) {
      retire(std::move(old_pc), std::move(old_track), std::move(old_control));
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
      packetizer->addToChain(std::make_shared<rtc::RtcpSrReporter>(rtp_config));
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
      track->setMediaHandler(packetizer);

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
          if (channel->label() != kControlLabel) {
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
              it->second->control = channel;
              active = true;
            }
          }
          if (!active) {
            channel->close();
            return;
          }
          attach_control(session_id, weak_pc, channel);
        });
      {
        std::lock_guard<std::mutex> lock(mutex_);
        viewer->pc = pc;
        viewer->track = track;
        viewer->control.reset();
        viewer->track_open = false;
        viewer->control_open = false;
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
        resolved.audio.enabled != media_state_.audio.enabled ||
        resolved.audio.available != media_state_.audio.available ||
        resolved.audio.degraded != media_state_.audio.degraded ||
        resolved.audio.aec_available != media_state_.audio.aec_available ||
        resolved.audio.ptt_mode != media_state_.audio.ptt_mode ||
        resolved.audio.ptt_active != media_state_.audio.ptt_active ||
        resolved.audio.mic_muted != media_state_.audio.mic_muted ||
        resolved.audio.speaker_muted != media_state_.audio.speaker_muted ||
        resolved.audio.volume != media_state_.audio.volume ||
        resolved.audio.device != media_state_.audio.device ||
        resolved.audio.fallback_active != media_state_.audio.fallback_active;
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

  void pump()
  {
    reap_retired();
    process_events();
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
        const uint32_t rtp_timestamp =
          rtp_timestamp_from_capture_mono_ns(unit->capture_ts_mono_ns);
        bool sent = false;
        try {
          track->sendFrame(
            reinterpret_cast<const std::byte *>(unit->data.data()),
            unit->data.size(), rtc::FrameInfo(rtp_timestamp));
          sent = true;
        } catch (const std::exception &) {
          sent = false;
        }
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
          } else {
            stats_.send_failures++;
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
    for (const auto & entry : viewers_) {
      const Viewer & viewer = *entry.second;
      AvViewerStatus info;
      info.session_id = viewer.session_id;
      info.role = viewer.role;
      info.track_open = viewer.track_open;
      info.control_open = viewer.control_open;
      info.frames_sent = viewer.frames_sent;
      info.keyframes_sent = viewer.keyframes_sent;
      info.bytes_sent = viewer.bytes_sent;
      info.pli_count = viewer.pli_count;
      info.reconnects = viewer.reconnects;
      out.viewer_list.push_back(std::move(info));
    }
    return out;
  }

  AvWebRtcSessionConfig config_;
  AvWebRtcSink sink_;
  AvControlHandler control_handler_;
  std::vector<common::IceServerEntry> ice_servers_;
  mutable std::mutex mutex_;
  std::map<std::string, std::shared_ptr<Viewer>> viewers_;
  std::deque<std::pair<std::string, common::SignalingRelay>> relays_;
  std::deque<PendingEvent> events_;
  std::vector<ClosedEvent> closed_;
  std::vector<Retired> retired_;
  AvMediaState media_state_;
  bool has_media_state_ = false;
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
