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
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL
// THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
// THE SOFTWARE.

#include "robot_webrtc/control/transport/webrtc_data_session.hpp"

#include <chrono>
#include <utility>

namespace robot_webrtc::control
{
namespace
{
const char * kControlLabel = "control";
const char * kMotionLabel = "motion";
const char * kTelemetryStateLabel = "telemetry-state";
const char * kTelemetryMapLabel = "telemetry-map";
constexpr size_t kMaxQueuedMessages = 2048;

int64_t steady_now_ns()
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}
}  // namespace

WebRtcDataSession::WebRtcDataSession(common::WebRtcConfig config)
: config_(std::move(config))
{
}

WebRtcDataSession::~WebRtcDataSession()
{
  close_all();
}

rtc::Configuration WebRtcDataSession::make_configuration() const
{
  rtc::Configuration configuration;
  for (const common::IceServerEntry & entry : config_.ice_servers) {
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
  // The browser offers, so the robot never starts negotiation itself; the
  // answer is generated automatically once the remote offer is applied.
  configuration.disableAutoNegotiation = false;
  return configuration;
}

std::shared_ptr<rtc::PeerConnection> WebRtcDataSession::find_pc(
  const std::string & session_id) const
{
  const auto it = sessions_.find(session_id);
  return it == sessions_.end() ? nullptr : it->second.pc;
}

bool WebRtcDataSession::prepare_for_offer(const std::string & session_id)
{
  close_session(session_id);
  auto pc = std::make_shared<rtc::PeerConnection>(make_configuration());
  {
    std::lock_guard<std::mutex> lock(mutex_);
    Session session;
    session.pc = pc;
    sessions_[session_id] = std::move(session);
  }
  pc->onLocalCandidate(
    [this, session_id](rtc::Candidate candidate) {
      RelayMessage relay;
      relay.session_id = session_id;
      relay.type = "candidate";
      relay.candidate = std::string(candidate);
      relay.mid = candidate.mid();
      queue_relay(std::move(relay));
    });
  pc->onLocalDescription(
    [this, session_id](rtc::Description description) {
      RelayMessage relay;
      relay.session_id = session_id;
      relay.type = description.typeString();
      relay.sdp = std::string(description);
      queue_relay(std::move(relay));
    });
  // The browser creates the channels; the robot never initiates one, so an
  // unknown label is closed instead of being silently accepted.  The
  // telemetry channels are outbound only and never carry browser input.
  pc->onDataChannel(
    [this, session_id](std::shared_ptr<rtc::DataChannel> channel) {
      if (channel == nullptr) {
        return;
      }
      const std::string label = channel->label();
      if (label != kControlLabel && label != kMotionLabel &&
      label != kTelemetryStateLabel && label != kTelemetryMapLabel)
      {
        channel->close();
        return;
      }
      attach_channel(session_id, channel);
    });
  pc->onStateChange(
    [this, session_id](rtc::PeerConnection::State state) {
      if (state == rtc::PeerConnection::State::Failed ||
      state == rtc::PeerConnection::State::Closed)
      {
        mark_closed(session_id);
      }
    });
  return true;
}

void WebRtcDataSession::attach_channel(
  const std::string & session_id, const std::shared_ptr<rtc::DataChannel> & channel)
{
  const std::string label = channel->label();
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto it = sessions_.find(session_id);
    if (it == sessions_.end()) {
      // The session was torn down between the offer and this callback.
      channel->close();
      return;
    }
    if (label == kControlLabel) {
      it->second.control = channel;
    } else if (label == kMotionLabel) {
      it->second.motion = channel;
    } else if (label == kTelemetryStateLabel) {
      it->second.telemetry_state = channel;
    } else {
      it->second.telemetry_map = channel;
    }
  }
  if (label == kTelemetryStateLabel || label == kTelemetryMapLabel) {
    // Telemetry channels are outbound only; browser data on them must never
    // enter the control/motion ingress path.
    return;
  }
  channel->onMessage(
    [this, session_id, label](rtc::message_variant data) {
      Message message;
      message.received_ns = steady_now_ns();
      message.session_id = session_id;
      message.channel = label;
      if (label == kControlLabel) {
        if (!std::holds_alternative<rtc::string>(data)) {
          return;
        }
        const std::string & text = std::get<rtc::string>(data);
        message.data.assign(text.begin(), text.end());
      } else {
        if (!std::holds_alternative<rtc::binary>(data)) {
          return;
        }
        const rtc::binary & payload = std::get<rtc::binary>(data);
        message.data.assign(
          reinterpret_cast<const uint8_t *>(payload.data()),
          reinterpret_cast<const uint8_t *>(payload.data()) + payload.size());
      }
      std::lock_guard<std::mutex> lock(mutex_);
      if (messages_.size() >= kMaxQueuedMessages) {
        // The node is not draining: drop motion first (it is replaceable at
        // 20 Hz), never a control message that carries a request_id.
        if (message.channel == kMotionLabel) {
          return;
        }
        messages_.pop_front();
      }
      messages_.push_back(std::move(message));
    });
  channel->onClosed(
    [this, session_id, label]() {
      if (label == kTelemetryStateLabel || label == kTelemetryMapLabel) {
        // Losing an outbound telemetry channel must not tear down the control
        // session; the browser can recreate it on reconnect.
        return;
      }
      std::lock_guard<std::mutex> lock(mutex_);
      const auto it = sessions_.find(session_id);
      if (it == sessions_.end()) {
        return;
      }
      // Only losing the `control` channel ends the session: the browser always
      // opens it, and it is the channel that proves who is driving.
      for (const std::string & closed_id : closed_) {
        if (closed_id == session_id) {
          return;
        }
      }
      closed_.push_back(session_id);
    });
}

void WebRtcDataSession::queue_relay(RelayMessage message)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (relays_.size() >= kMaxQueuedMessages) {
    relays_.pop_front();
  }
  relays_.push_back(std::move(message));
}

void WebRtcDataSession::mark_closed(const std::string & session_id)
{
  std::lock_guard<std::mutex> lock(mutex_);
  for (const std::string & closed_id : closed_) {
    if (closed_id == session_id) {
      return;
    }
  }
  closed_.push_back(session_id);
}

void WebRtcDataSession::apply_offer(const std::string & session_id, const std::string & sdp)
{
  const std::shared_ptr<rtc::PeerConnection> pc = find_pc(session_id);
  if (pc == nullptr) {
    return;
  }
  pc->setRemoteDescription(rtc::Description(sdp, "offer"));
  std::lock_guard<std::mutex> lock(mutex_);
  const auto it = sessions_.find(session_id);
  if (it != sessions_.end()) {
    it->second.answered = true;
  }
}

void WebRtcDataSession::apply_candidate(
  const std::string & session_id, const std::string & candidate, const std::string & mid)
{
  const std::shared_ptr<rtc::PeerConnection> pc = find_pc(session_id);
  if (pc == nullptr || candidate.empty()) {
    return;
  }
  if (mid.empty()) {
    pc->addRemoteCandidate(rtc::Candidate(candidate));
  } else {
    pc->addRemoteCandidate(rtc::Candidate(candidate, mid));
  }
}

void WebRtcDataSession::close_session(const std::string & session_id)
{
  Session session;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto it = sessions_.find(session_id);
    if (it == sessions_.end()) {
      return;
    }
    session = it->second;
    sessions_.erase(it);
  }
  if (session.control) {
    session.control->close();
  }
  if (session.motion) {
    session.motion->close();
  }
  if (session.pc) {
    session.pc->close();
  }
}

void WebRtcDataSession::close_all()
{
  std::vector<std::string> ids;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    for (const auto & entry : sessions_) {
      ids.push_back(entry.first);
    }
  }
  for (const std::string & id : ids) {
    close_session(id);
  }
}

bool WebRtcDataSession::session_open(const std::string & session_id) const
{
  std::lock_guard<std::mutex> lock(mutex_);
  const auto it = sessions_.find(session_id);
  return it != sessions_.end() && it->second.answered;
}

size_t WebRtcDataSession::open_sessions() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return sessions_.size();
}

bool WebRtcDataSession::send_control(const std::string & session_id, const std::string & payload)
{
  std::shared_ptr<rtc::DataChannel> channel;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto it = sessions_.find(session_id);
    if (it == sessions_.end() || !it->second.control) {
      return false;
    }
    channel = it->second.control;
  }
  if (!channel->isOpen()) {
    return false;
  }
  try {
    return channel->send(payload);
  } catch (const std::exception &) {
    return false;
  }
}

bool WebRtcDataSession::send_telemetry_state(
  const std::string & session_id, const std::string & payload)
{
  std::shared_ptr<rtc::DataChannel> channel;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto it = sessions_.find(session_id);
    if (it == sessions_.end() || !it->second.telemetry_state) {
      return false;
    }
    channel = it->second.telemetry_state;
  }
  if (!channel->isOpen()) {
    return false;
  }
  try {
    return channel->send(payload);
  } catch (const std::exception &) {
    return false;
  }
}

bool WebRtcDataSession::send_telemetry_map(
  const std::string & session_id, const uint8_t * data, size_t size)
{
  std::shared_ptr<rtc::DataChannel> channel;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto it = sessions_.find(session_id);
    if (it == sessions_.end() || !it->second.telemetry_map) {
      return false;
    }
    channel = it->second.telemetry_map;
  }
  if (!channel->isOpen()) {
    return false;
  }
  try {
    rtc::binary payload(size);
    for (size_t i = 0; i < size; ++i) {
      payload[i] = static_cast<std::byte>(data[i]);
    }
    return channel->send(payload);
  } catch (const std::exception &) {
    return false;
  }
}

bool WebRtcDataSession::channel_open(
  const std::string & session_id, const std::string & channel) const
{
  std::shared_ptr<rtc::DataChannel> handle;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto it = sessions_.find(session_id);
    if (it == sessions_.end()) {
      return false;
    }
    if (channel == kControlLabel) {
      handle = it->second.control;
    } else if (channel == kMotionLabel) {
      handle = it->second.motion;
    } else if (channel == kTelemetryStateLabel) {
      handle = it->second.telemetry_state;
    } else if (channel == kTelemetryMapLabel) {
      handle = it->second.telemetry_map;
    }
  }
  return handle != nullptr && handle->isOpen();
}

bool WebRtcDataSession::send_motion(
  const std::string & session_id, const uint8_t * data, size_t size)
{
  std::shared_ptr<rtc::DataChannel> channel;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto it = sessions_.find(session_id);
    if (it == sessions_.end() || !it->second.motion) {
      return false;
    }
    channel = it->second.motion;
  }
  if (!channel->isOpen()) {
    return false;
  }
  try {
    rtc::binary payload(size);
    for (size_t i = 0; i < size; ++i) {
      payload[i] = static_cast<std::byte>(data[i]);
    }
    return channel->send(payload);
  } catch (const std::exception &) {
    return false;
  }
}

bool WebRtcDataSession::poll_message(Message & out)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (messages_.empty()) {
    return false;
  }
  out = std::move(messages_.front());
  messages_.pop_front();
  return true;
}

bool WebRtcDataSession::poll_relay(RelayMessage & out)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (relays_.empty()) {
    return false;
  }
  out = std::move(relays_.front());
  relays_.pop_front();
  return true;
}

void WebRtcDataSession::take_closed_sessions(std::vector<std::string> & out)
{
  std::lock_guard<std::mutex> lock(mutex_);
  out.insert(out.end(), closed_.begin(), closed_.end());
  closed_.clear();
}
}  // namespace robot_webrtc::control
