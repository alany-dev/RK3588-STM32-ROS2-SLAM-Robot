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
#include "robot_webrtc/av/webrtc/av_webrtc_runtime.hpp"

#include <algorithm>
#include <deque>
#include <memory>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

#include "robot_webrtc/common/json/json_object.hpp"
#include "robot_webrtc/common/transport/signaling_client.hpp"
#include "robot_webrtc/common/transport/webrtc_config.hpp"

namespace robot_webrtc::av
{
namespace
{
constexpr size_t kMaxRawEvents = 512;

bool split_urls(const std::string & value, std::vector<std::string> & out)
{
  out.clear();
  size_t start = 0;
  while (start <= value.size()) {
    const size_t comma = value.find(',', start);
    const size_t end = comma == std::string::npos ? value.size() : comma;
    std::string item = value.substr(start, end - start);
    while (!item.empty() && item.front() == ' ') {
      item.erase(item.begin());
    }
    while (!item.empty() && item.back() == ' ') {
      item.pop_back();
    }
    if (!item.empty()) {
      out.push_back(item);
    }
    if (comma == std::string::npos) {
      break;
    }
    start = comma + 1;
  }
  return !out.empty();
}
}  // namespace

class AvWebRtcRuntime::Impl
{
public:
  struct RawEvent
  {
    enum class Type
    {
      kText,
      kTransportClosed,
    };
    Type type = Type::kText;
    std::string payload;
  };

  Impl(AvWebRtcRuntimeConfig config, EncodeStage * encode_stage)
  : config_(std::move(config))
  {
    if (!config_.now_fn) {
      config_.now_fn = common::monotonic_now_ns;
    }
    config_.bridge.now_fn = config_.now_fn;
    std::vector<std::string> uris;
    if (split_urls(config_.ice_servers, uris)) {
      for (const std::string & uri : uris) {
        common::IceServerEntry entry;
        entry.uri = uri;
        fallback_ice_servers_.push_back(std::move(entry));
      }
    }
    bridge_ = std::make_unique<AvWebRtcBridge>(config_.bridge, encode_stage);
  }

  ~Impl()
  {
    stop();
  }

  void info(const std::string & message) const
  {
    if (log_.info) {
      log_.info(message);
    }
  }

  void warn(const std::string & message) const
  {
    if (log_.warn) {
      log_.warn(message);
    }
  }

  void error(const std::string & message) const
  {
    if (log_.error) {
      log_.error(message);
    }
  }

  void set_log_sink(AvWebRtcLogSink sink)
  {
    log_ = std::move(sink);
  }

  void set_pose_lookup(AvWebRtcBridge::PoseLookup lookup)
  {
    bridge_->set_pose_lookup(std::move(lookup));
  }

  void set_audio_port(AudioControlPort * port)
  {
    bridge_->set_audio_port(port);
  }

  void set_audio_packet_port(AudioPacketPort * port)
  {
    bridge_->set_audio_packet_port(port);
  }

  void set_active_controller(const std::string & session_id)
  {
    bridge_->set_active_controller(session_id);
  }

  void set_ai_branch_metrics(const AiBranchMetrics & metrics)
  {
    bridge_->set_ai_branch_metrics(metrics);
  }

  bool submit_perception(std::vector<uint8_t> payload)
  {
    return bridge_->submit_perception(std::move(payload));
  }

  MediaStatsSnapshot media_stats() const
  {
    return bridge_->media_stats();
  }

  void enqueue_raw(RawEvent event)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (raw_events_.size() >= kMaxRawEvents) {
      raw_events_.pop_front();
    }
    raw_events_.push_back(std::move(event));
  }

  void update_signaling_state()
  {
    const std::string state = signaling_ ? signaling_->state() : "disabled";
    std::lock_guard<std::mutex> lock(mutex_);
    signaling_state_ = state;
  }

  void set_signaling_error(const std::string & error)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    signaling_error_ = error;
  }

  void handle_connection(bool connected)
  {
    if (!connected) {
      warn("AV signaling connection lost");
      return;
    }
    info("AV signaling connected");
    set_signaling_error(std::string());
    std::vector<common::IceServerEntry> entries;
    if (signaling_) {
      for (const common::IceServerSpec & spec : signaling_->ice_servers()) {
        for (const std::string & url : spec.urls) {
          common::IceServerEntry entry;
          entry.uri = url;
          entry.username = spec.username;
          entry.password = spec.password;
          entries.push_back(std::move(entry));
        }
      }
    }
    if (entries.empty()) {
      entries = fallback_ice_servers_;
    }
    bridge_->set_ice_servers(entries);
  }

  void send_relay(
    const std::string & type, const common::SignalingRelay & relay)
  {
    if (signaling_) {
      signaling_->send_relay(type, relay);
    }
  }

  bool handle_offer(const common::SignalingMessage & message)
  {
    if (message.session_id.empty() || message.sdp.empty()) {
      warn("ignoring AV offer without session_id or sdp");
      return false;
    }
    const AvOfferOutcome outcome = bridge_->handle_offer(
      message.session_id, message.sdp, message.role, message.ice_restart);
    switch (outcome) {
      case AvOfferOutcome::kAccepted:
        info(
          "browser session " + message.session_id +
          " offered AV video (role " + message.role +
          (message.ice_restart ? ", ice restart)" : ")"));
        return true;
      case AvOfferOutcome::kBusy: {
          info(
            "AV viewer limit reached (" +
            std::to_string(config_.bridge.max_viewers) +
            "); rejecting session " + message.session_id);
          common::SignalingRelay relay;
          relay.session_id = message.session_id;
          relay.reason = "busy";
          relay.max_viewers = static_cast<int>(config_.bridge.max_viewers);
          send_relay("bye", relay);
          return false;
        }
      case AvOfferOutcome::kInvalid: {
          warn(
            "rejecting invalid AV offer from session " + message.session_id);
          common::SignalingRelay relay;
          relay.session_id = message.session_id;
          relay.reason = "invalid_offer";
          send_relay("bye", relay);
          return false;
        }
      case AvOfferOutcome::kIceRestartUnsupported: {
          info(
            "session " + message.session_id +
            " requested ICE restart; libdatachannel 0.24.1 cannot renegotiate "
            "ICE, asking the browser to rebuild the PeerConnection");
          common::SignalingRelay relay;
          relay.session_id = message.session_id;
          relay.reason = "ice_restart_not_supported";
          relay.fallback = "full_rebuild";
          relay.has_ok = true;
          relay.ok = false;
          send_relay("ice_restart_result", relay);
          return false;
        }
    }
    return false;
  }

  void handle_reply(const common::SignalingMessage & message)
  {
    if (message.session_id.empty()) {
      return;
    }
    if (message.type == "candidate" || !message.candidate.empty()) {
      bridge_->apply_candidate(
        message.session_id, message.candidate, message.mid);
    }
  }

  void open_signaling()
  {
    common::SignalingConfig config;
    config.url = config_.signaling_url;
    config.device_id = config_.signaling_device_id;
    config.secret = config_.signaling_secret;
    config.endpoint = "av";
    config.robot_id = config_.robot_id;
    auto transport =
      std::make_shared<common::SignalingWebSocketTransport>(config_.signaling_url);
    auto client = std::make_shared<common::SignalingClient>(
      config, transport, [this]() {return config_.now_fn();});
    transport_ = transport;
    signaling_ = client;
    transport->set_message_handler(
      [this](const std::string & payload) {
        RawEvent event;
        event.type = RawEvent::Type::kText;
        event.payload = payload;
        enqueue_raw(std::move(event));
      });
    transport->set_closed_handler(
      [this]() {
        RawEvent event;
        event.type = RawEvent::Type::kTransportClosed;
        enqueue_raw(std::move(event));
      });
    client->set_offer_handler(
      [this](const common::SignalingMessage & message) {
        return handle_offer(message);
      });
    client->set_answer_handler(
      [this](const common::SignalingMessage & message) {
        handle_reply(message);
      });
    client->set_closed_handler(
      [this](const common::SignalingMessage & message) {
        if (!message.session_id.empty()) {
          info("signalling ended AV session " + message.session_id);
          bridge_->close_session(message.session_id, "signaling_bye");
        }
      });
    client->set_connection_handler(
      [this](bool connected) {handle_connection(connected);});
    if (!client->connect()) {
      error(
        "failed to open the AV signaling socket to " +
        config_.signaling_url);
      set_signaling_error("connect_failed");
    }
    update_signaling_state();
  }

  void drain_bridge_relays()
  {
    std::string type;
    common::SignalingRelay relay;
    while (bridge_->poll_relay(type, relay)) {
      send_relay(type, relay);
    }
  }

  void start()
  {
    if (started_) {
      return;
    }
    started_ = true;
    bridge_->start();
    if (!config_.streaming) {
      info("streaming disabled: AV runs without a browser WebRTC transport");
      update_signaling_state();
      return;
    }
    if (config_.signaling_url.empty()) {
      info("signaling_url not set: AV runs without a browser WebRTC transport");
      update_signaling_state();
      return;
    }
    if (config_.signaling_device_id.empty() || config_.signaling_secret.empty()) {
      error(
        "signaling_device_id/signaling_secret missing: refusing to pair AV endpoint");
      set_signaling_error("signaling_credentials_missing");
      update_signaling_state();
      return;
    }
    open_signaling();
  }

  void stop()
  {
    if (signaling_) {
      signaling_->disconnect();
    }
    if (transport_) {
      transport_->set_message_handler({});
      transport_->set_closed_handler({});
    }
    signaling_.reset();
    transport_.reset();
    {
      std::lock_guard<std::mutex> lock(mutex_);
      raw_events_.clear();
    }
    bridge_->stop();
    started_ = false;
  }

  void poll(int64_t now_ns)
  {
    if (started_ && signaling_) {
      std::deque<RawEvent> incoming;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        incoming.swap(raw_events_);
      }
      for (const RawEvent & event : incoming) {
        if (!signaling_) {
          break;
        }
        if (event.type == RawEvent::Type::kText) {
          signaling_->on_transport_message(event.payload);
        } else {
          signaling_->on_transport_closed();
        }
      }
      if (signaling_) {
        signaling_->poll(now_ns);
        update_signaling_state();
        drain_bridge_relays();
      }
    }
    bridge_->poll(now_ns);
  }

  AvWebRtcRuntimeStatus status() const
  {
    AvWebRtcRuntimeStatus out;
    out.streaming = config_.streaming;
    out.signaling_configured = !config_.signaling_url.empty();
    {
      std::lock_guard<std::mutex> lock(mutex_);
      out.signaling_state = signaling_state_;
      out.signaling_error = signaling_error_;
    }
    out.bridge = bridge_->status();
    return out;
  }

  const FrameMetaRingBuffer & frame_meta_ring() const
  {
    return bridge_->frame_meta_ring();
  }

  size_t viewer_count() const
  {
    return bridge_->viewer_count();
  }

  AvWebRtcRuntimeConfig config_;
  std::unique_ptr<AvWebRtcBridge> bridge_;
  AvWebRtcLogSink log_;
  std::shared_ptr<common::SignalingClient> signaling_;
  std::shared_ptr<common::SignalingWebSocketTransport> transport_;
  std::vector<common::IceServerEntry> fallback_ice_servers_;
  mutable std::mutex mutex_;
  std::deque<RawEvent> raw_events_;
  std::string signaling_state_ = "disabled";
  std::string signaling_error_;
  bool started_ = false;
};

std::string active_controller_from_control_state_json(
  const std::string & payload)
{
  common::JsonObject object;
  std::string error;
  if (!object.parse(payload.data(), payload.size(), error)) {
    return std::string();
  }
  common::JsonValue value;
  if (!object.get("active_controller_id", value) || !value.is_string()) {
    return std::string();
  }
  return value.text;
}

AvWebRtcRuntimeValidation validate_av_webrtc_runtime_config(
  const AvWebRtcRuntimeConfig & raw)
{
  const AvWebRtcRuntimeConfig defaults;
  AvWebRtcRuntimeValidation out;
  out.config = raw;
  const size_t min_bytes = 64 * 1024;
  const size_t max_bytes = 64 * 1024 * 1024;
  if (raw.bridge.max_viewers < 1 || raw.bridge.max_viewers > 4) {
    out.warnings.push_back(
      "webrtc_max_viewers=" + std::to_string(raw.bridge.max_viewers) +
      " outside [1, 4]; using default " +
      std::to_string(defaults.bridge.max_viewers));
    out.config.bridge.max_viewers = defaults.bridge.max_viewers;
  }
  if (raw.bridge.max_queue_bytes < min_bytes ||
    raw.bridge.max_queue_bytes > max_bytes)
  {
    out.warnings.push_back(
      "webrtc_max_queue_bytes=" + std::to_string(raw.bridge.max_queue_bytes) +
      " outside [65536, 67108864]; using default " +
      std::to_string(defaults.bridge.max_queue_bytes));
    out.config.bridge.max_queue_bytes = defaults.bridge.max_queue_bytes;
  }
  if (raw.bridge.max_track_buffer_bytes < min_bytes ||
    raw.bridge.max_track_buffer_bytes > max_bytes)
  {
    out.warnings.push_back(
      "webrtc_max_track_buffer_bytes=" +
      std::to_string(raw.bridge.max_track_buffer_bytes) +
      " outside [65536, 67108864]; using default " +
      std::to_string(defaults.bridge.max_track_buffer_bytes));
    out.config.bridge.max_track_buffer_bytes =
      defaults.bridge.max_track_buffer_bytes;
  }
  if (raw.bridge.frame_meta_window_ns < 1'000'000'000LL ||
    raw.bridge.frame_meta_window_ns > 2'000'000'000LL)
  {
    out.warnings.push_back(
      "frame_meta_buffer_ms=" +
      std::to_string(raw.bridge.frame_meta_window_ns / 1'000'000LL) +
      " outside [1000, 2000]; using default " +
      std::to_string(defaults.bridge.frame_meta_window_ns / 1'000'000LL));
    out.config.bridge.frame_meta_window_ns =
      defaults.bridge.frame_meta_window_ns;
  }
  return out;
}

AvWebRtcRuntime::AvWebRtcRuntime(
  AvWebRtcRuntimeConfig config, EncodeStage * encode_stage)
: impl_(std::make_unique<Impl>(std::move(config), encode_stage))
{
}

AvWebRtcRuntime::~AvWebRtcRuntime() = default;

void AvWebRtcRuntime::set_log_sink(AvWebRtcLogSink sink)
{
  impl_->set_log_sink(std::move(sink));
}

void AvWebRtcRuntime::set_pose_lookup(PoseLookup lookup)
{
  impl_->set_pose_lookup(std::move(lookup));
}

void AvWebRtcRuntime::set_audio_port(AudioControlPort * port)
{
  impl_->set_audio_port(port);
}

void AvWebRtcRuntime::set_audio_packet_port(AudioPacketPort * port)
{
  impl_->set_audio_packet_port(port);
}

void AvWebRtcRuntime::set_active_controller(const std::string & session_id)
{
  impl_->set_active_controller(session_id);
}

void AvWebRtcRuntime::set_ai_branch_metrics(const AiBranchMetrics & metrics)
{
  impl_->set_ai_branch_metrics(metrics);
}

bool AvWebRtcRuntime::submit_perception(std::vector<uint8_t> payload)
{
  return impl_->submit_perception(std::move(payload));
}

MediaStatsSnapshot AvWebRtcRuntime::media_stats() const
{
  return impl_->media_stats();
}

void AvWebRtcRuntime::start()
{
  impl_->start();
}

void AvWebRtcRuntime::stop()
{
  impl_->stop();
}

void AvWebRtcRuntime::poll(int64_t now_ns)
{
  impl_->poll(now_ns);
}

const FrameMetaRingBuffer & AvWebRtcRuntime::frame_meta_ring() const
{
  return impl_->frame_meta_ring();
}

size_t AvWebRtcRuntime::viewer_count() const
{
  return impl_->viewer_count();
}

AvWebRtcRuntimeStatus AvWebRtcRuntime::status() const
{
  return impl_->status();
}
}  // namespace robot_webrtc::av
