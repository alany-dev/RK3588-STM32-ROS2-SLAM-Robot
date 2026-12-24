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

#pragma once

#include <cstddef>
#include <cstdint>
#include <deque>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include <rtc/rtc.hpp>

#include "robot_webrtc/common/transport/webrtc_config.hpp"

namespace robot_webrtc::control
{
// Turns the local peer connection into the robot-side Data node: the SDP offer
// arrives from the signalling relay, the browser creates the `control` and
// `motion` channels, and every message is queued for the node to drain.
//
// The class deliberately owns no ROS state and no control state.  libdatachannel
// calls back on its own threads, so everything a callback produces (messages,
// local candidates, the local answer, dead connections) is queued here and
// handed to the node on the thread that calls `drain()`.  Control decisions
// therefore never run concurrently with the arbiter.
class WebRtcDataSession
{
public:
  struct Message
  {
    std::string session_id;
    // "control" (JSON text) or "motion" (fixed binary frame).
    std::string channel;
    std::vector<uint8_t> data;
    // Steady-clock nanoseconds taken in the DataChannel callback, so the node
    // can time how long the frame waited in the queue for its next tick.
    int64_t received_ns = 0;
  };

  struct RelayMessage
  {
    std::string session_id;
    std::string type;
    std::string sdp;
    std::string candidate;
    std::string mid;
  };

  explicit WebRtcDataSession(common::WebRtcConfig config);
  ~WebRtcDataSession();

  // Creates the peer connection for a browser offer.  The local answer and
  // local candidates that follow are queued for `drain_relays()`.
  bool prepare_for_offer(const std::string & session_id);
  void apply_offer(const std::string & session_id, const std::string & sdp);
  void apply_candidate(
    const std::string & session_id, const std::string & candidate, const std::string & mid);
  void close_session(const std::string & session_id);
  void close_all();

  // False when the channel is closed or the send threw; the caller must treat
  // both as a dead connection, never as a retryable hiccup.
  bool send_control(const std::string & session_id, const std::string & payload);
  bool send_motion(const std::string & session_id, const uint8_t * data, size_t size);
  // Telemetry uses the same DataChannel session: `telemetry-state` carries
  // unreliable JSON snapshots (browser opens it ordered=false, maxRetransmits=0)
  // and `telemetry-map` reliable ordered 32 KB map chunks.
  bool send_telemetry_state(const std::string & session_id, const std::string & payload);
  bool send_telemetry_map(const std::string & session_id, const uint8_t * data, size_t size);
  bool channel_open(const std::string & session_id, const std::string & channel) const;
  bool session_open(const std::string & session_id) const;
  size_t open_sessions() const;

  // Moves queued events out.  Both return false when nothing is pending.
  bool poll_message(Message & out);
  bool poll_relay(RelayMessage & out);
  // Session ids whose peer connection ended on its own (not through close_*).
  void take_closed_sessions(std::vector<std::string> & out);

  // Exposed for tests: the rtc::Configuration built from the ICE servers.
  rtc::Configuration make_configuration() const;

private:
  struct Session
  {
    std::shared_ptr<rtc::PeerConnection> pc;
    // Both handles must outlive the callback: libdatachannel closes a channel
    // whose only owner is the temporary passed to onDataChannel.
    std::shared_ptr<rtc::DataChannel> control;
    std::shared_ptr<rtc::DataChannel> motion;
    std::shared_ptr<rtc::DataChannel> telemetry_state;
    std::shared_ptr<rtc::DataChannel> telemetry_map;
    bool answered = false;
  };

  void attach_channel(
    const std::string & session_id,
    const std::shared_ptr<rtc::DataChannel> & channel);
  void queue_relay(RelayMessage message);
  void mark_closed(const std::string & session_id);
  std::shared_ptr<rtc::PeerConnection> find_pc(const std::string & session_id) const;

  // `sessions_`, `messages_`, `relays_` and `closed_` are guarded by `mutex_`.
  // `config_` never changes (replace the whole object to swap ICE servers).
  common::WebRtcConfig config_;
  mutable std::mutex mutex_;
  std::map<std::string, Session> sessions_;
  std::deque<Message> messages_;
  std::deque<RelayMessage> relays_;
  std::vector<std::string> closed_;
};
}  // namespace robot_webrtc::control
