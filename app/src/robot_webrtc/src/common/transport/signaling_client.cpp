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

#include "robot_webrtc/common/transport/signaling_client.hpp"

#include <array>
#include <utility>

#include <rtc/rtc.hpp>

#include "robot_webrtc/common/json/json_object.hpp"
#include "robot_webrtc/common/auth/session_token.hpp"

namespace robot_webrtc::common
{
namespace
{
std::string hex(const std::array<uint8_t, 32> & digest)
{
  static const char * digits = "0123456789abcdef";
  std::string out;
  out.reserve(digest.size() * 2);
  for (const uint8_t byte : digest) {
    out.push_back(digits[(byte >> 4) & 0xF]);
    out.push_back(digits[byte & 0xF]);
  }
  return out;
}

// `ice_servers` is an array of {"urls": [...] | "url": "...", "username", "password"}.
void read_ice_servers(const JsonObject & object, std::vector<IceServerSpec> & out)
{
  out.clear();
  JsonValue array;
  if (!object.get("ice_servers", array) || !array.is_array()) {
    return;
  }
  JsonArray items;
  if (!array.as_array(items)) {
    return;
  }
  for (size_t i = 0; i < items.count() && out.size() < 8; ++i) {
    JsonValue entry;
    if (!items.at(i, entry) || !entry.is_object()) {
      continue;
    }
    JsonObject server;
    std::string error;
    if (!server.parse(entry.text.data(), entry.text.size(), error)) {
      continue;
    }
    IceServerSpec spec;
    JsonValue urls;
    if (server.get("urls", urls) && urls.is_array()) {
      JsonArray list;
      if (urls.as_array(list)) {
        for (size_t k = 0; k < list.count(); ++k) {
          JsonValue url;
          if (list.at(k, url) && url.is_string()) {
            spec.urls.push_back(url.text);
          }
        }
      }
    }
    JsonValue url;
    if (spec.urls.empty() && server.get("url", url) && url.is_string()) {
      spec.urls.push_back(url.text);
    }
    JsonValue user;
    if (server.get("username", user) && user.is_string()) {
      spec.username = user.text;
    }
    JsonValue password;
    if (server.get("password", password) && password.is_string()) {
      spec.password = password.text;
    }
    if (!spec.urls.empty()) {
      out.push_back(std::move(spec));
    }
  }
}
}  // namespace

std::string device_signature(
  const std::string & secret, const std::string & device_id, const std::string & endpoint,
  const std::string & challenge)
{
  const std::string message = device_id + ":" + endpoint + ":" + challenge;
  return hex(
    hmac_sha256(
      reinterpret_cast<const uint8_t *>(secret.data()), secret.size(),
      reinterpret_cast<const uint8_t *>(message.data()), message.size()));
}

std::string encode_relay(const std::string & type, const SignalingRelay & relay)
{
  JsonBuilder builder;
  builder.string("type", type);
  builder.string("session_id", relay.session_id);
  if (!relay.sdp.empty()) {
    builder.string("sdp", relay.sdp);
  }
  if (!relay.candidate.empty()) {
    builder.string("candidate", relay.candidate);
  }
  if (!relay.mid.empty()) {
    builder.string("mid", relay.mid);
  }
  if (!relay.reason.empty()) {
    builder.string("reason", relay.reason);
  }
  if (relay.max_viewers > 0) {
    builder.integer("max_viewers", relay.max_viewers);
  }
  if (relay.has_ok) {
    builder.boolean("ok", relay.ok);
  }
  if (!relay.fallback.empty()) {
    builder.string("fallback", relay.fallback);
  }
  return builder.str();
}

SignalingParseResult parse_signaling_payload(const std::string & payload)
{
  SignalingParseResult result;
  JsonObject object;
  std::string error;
  if (!object.parse(payload.data(), payload.size(), error)) {
    result.error = error;
    return result;
  }
  JsonValue value;
  if (!object.get("type", value) || !value.is_string()) {
    result.error = "missing type";
    return result;
  }
  result.message.type = value.text;
  const auto read = [&object](const char * key, std::string & out) {
      JsonValue field;
      if (object.get(key, field) && field.is_string()) {
        out = field.text;
      }
    };
  read("session_id", result.message.session_id);
  read("role", result.message.role);
  read("sdp", result.message.sdp);
  read("candidate", result.message.candidate);
  read("mid", result.message.mid);
  read("challenge", result.message.challenge);
  read("robot_id", result.message.robot_id);
  read("error", result.message.error);
  read("message", result.message.message);
  read("reason", result.message.reason);
  read("fallback", result.message.fallback);
  JsonValue ice_restart;
  if (object.get("ice_restart", ice_restart) && ice_restart.is_bool()) {
    result.message.ice_restart = ice_restart.boolean;
  }
  JsonValue ok;
  if (object.get("ok", ok) && ok.is_bool()) {
    result.message.has_ok = true;
    result.message.ok = ok.boolean;
  }
  JsonValue max_viewers;
  if (object.get("max_viewers", max_viewers) && max_viewers.is_number()) {
    result.message.max_viewers = static_cast<int>(max_viewers.number);
  }
  JsonValue ts;
  if (object.get("ts", ts) && ts.is_number()) {
    result.message.has_ts = true;
    result.message.ts = static_cast<int64_t>(ts.number);
  }
  read_ice_servers(object, result.message.ice_servers);
  result.ok = true;
  return result;
}

bool parse_signaling_message(const std::string & payload, SignalingMessage & out)
{
  const SignalingParseResult result = parse_signaling_payload(payload);
  if (!result.ok) {
    return false;
  }
  out = result.message;
  return true;
}

SignalingClient::SignalingClient(
  SignalingConfig config, std::shared_ptr<SignalingTransport> transport,
  std::function<int64_t()> monotonic_ns)
: config_(std::move(config)),
  transport_(std::move(transport)),
  monotonic_ns_(std::move(monotonic_ns))
{
}

void SignalingClient::send_json(const std::string & payload)
{
  if (transport_ && transport_->open()) {
    transport_->send(payload);
  }
}

bool SignalingClient::connect()
{
  if (!transport_) {
    return false;
  }
  // The device initiates with `hello`; the server answers with the
  // challenge we must sign before auth.
  state_ = "hello_wait";
  hello_sent_ = false;
  if (!transport_->connect()) {
    state_ = "disconnected";
    if (monotonic_ns_) {
      next_reconnect_ns_ = monotonic_ns_() + config_.reconnect_delay_ms * 1'000'000;
    }
    return false;
  }
  return true;
}

void SignalingClient::poll(int64_t now_ns)
{
  if (transport_ && transport_->open()) {
    if (state_ == "hello_wait" && !hello_sent_) {
      hello_sent_ = true;
      send_json("{\"type\":\"hello\"}");
    }
    return;
  }
  if (state_ == "ready") {
    // The socket died under us: browsers holding a session must be released.
    state_ = "disconnected";
    if (connection_handler_) {
      connection_handler_(false);
    }
    next_reconnect_ns_ = now_ns + config_.reconnect_delay_ms * 1'000'000;
    return;
  }
  if (now_ns < next_reconnect_ns_) {
    return;
  }
  next_reconnect_ns_ = now_ns + config_.reconnect_delay_ms * 1'000'000;
  connect();
}

void SignalingClient::handle_hello(const SignalingMessage & message)
{
  challenge_ = message.challenge;
  JsonBuilder builder;
  builder.string("type", "auth");
  builder.string("client", "device");
  builder.string("device_id", config_.device_id);
  builder.string("endpoint", config_.endpoint);
  builder.string("challenge", challenge_);
  builder.string(
    "signature",
    device_signature(config_.secret, config_.device_id, config_.endpoint, challenge_));
  send_json(builder.str());
  state_ = "auth_sent";
}

void SignalingClient::handle_rejected(const SignalingMessage & message)
{
  state_ = "rejected";
  if (message.error == "busy" || message.error == "unauthorized") {
    // Another device session holds this endpoint, or the shared secret is
    // wrong; retrying immediately would only hammer the limiter.
    state_ = "rejected:" + message.error;
  }
  if (monotonic_ns_) {
    next_reconnect_ns_ = monotonic_ns_() + config_.reconnect_delay_ms * 1'000'000;
  }
}

void SignalingClient::on_transport_message(const std::string & payload)
{
  SignalingMessage message;
  if (!parse_signaling_message(payload, message)) {
    return;
  }
  if (message.type == "hello") {
    handle_hello(message);
    return;
  }
  if (message.type == "ready") {
    ice_servers_ = message.ice_servers;
    state_ = "ready";
    if (connection_handler_) {
      connection_handler_(true);
    }
    return;
  }
  if (message.type == "ping") {
    JsonBuilder pong;
    pong.string("type", "pong");
    if (message.has_ts) {
      pong.integer("ts", message.ts);
    }
    send_json(pong.str());
    return;
  }
  if (message.type == "error") {
    handle_rejected(message);
    return;
  }
  if (message.type == "offer") {
    if (offer_handler_) {
      offer_handler_(message);
    }
    return;
  }
  if (message.type == "answer" || message.type == "candidate") {
    if (answer_handler_) {
      answer_handler_(message);
    }
    return;
  }
  if (message.type == "bye") {
    if (closed_handler_) {
      closed_handler_(message);
    }
  }
}

SignalingWebSocketTransport::SignalingWebSocketTransport(std::string url)
: url_(std::move(url))
{
}

SignalingWebSocketTransport::~SignalingWebSocketTransport()
{
  if (socket_) {
    socket_->close();
    socket_.reset();
  }
}

void SignalingWebSocketTransport::set_message_handler(
  std::function<void(const std::string &)> handler)
{
  message_handler_ = std::move(handler);
}

void SignalingWebSocketTransport::set_closed_handler(std::function<void()> handler)
{
  closed_handler_ = std::move(handler);
}

bool SignalingWebSocketTransport::connect()
{
  if (socket_) {
    socket_->close();
    socket_.reset();
  }
  try {
    socket_ = std::make_shared<rtc::WebSocket>();
  } catch (const std::exception &) {
    socket_.reset();
    return false;
  }
  auto socket = socket_;
  socket->onMessage(
    [this](rtc::message_variant data) {
      if (!std::holds_alternative<rtc::string>(data)) {
        return;
      }
      if (message_handler_) {
        message_handler_(std::get<rtc::string>(data));
      }
    });
  // Any terminal state (failed or closed) is reported once; the client decides
  // whether to reconnect, so this never loops on its own.
  socket->onClosed(
    [this]() {
      if (closed_handler_) {
        closed_handler_();
      }
    });
  try {
    socket->open(url_);
  } catch (const std::exception &) {
    socket_.reset();
    return false;
  }
  return true;
}

void SignalingWebSocketTransport::send(const std::string & payload)
{
  if (!socket_) {
    return;
  }
  try {
    socket_->send(payload);
  } catch (const std::exception &) {
    // The socket died mid-send; onClosed reports it and the client reconnects.
  }
}

bool SignalingWebSocketTransport::open() const
{
  return socket_ && socket_->isOpen();
}
void SignalingClient::send_relay(const std::string & type, const SignalingRelay & relay)
{
  send_json(encode_relay(type, relay));
}

void SignalingClient::on_transport_closed()
{
  const bool was_ready = state_ == "ready";
  state_ = "disconnected";
  hello_sent_ = false;
  if (was_ready && connection_handler_) {
    connection_handler_(false);
  }
  if (monotonic_ns_) {
    next_reconnect_ns_ = monotonic_ns_() + config_.reconnect_delay_ms * 1'000'000;
  }
}

void SignalingClient::disconnect()
{
  state_ = "disconnected";
  if (connection_handler_) {
    connection_handler_(false);
  }
}
}  // namespace robot_webrtc::common
