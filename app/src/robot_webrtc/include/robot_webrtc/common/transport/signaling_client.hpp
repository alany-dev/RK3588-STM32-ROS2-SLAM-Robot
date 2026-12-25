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

#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace rtc
{
class WebSocket;
}

namespace robot_webrtc::common
{
struct IceServerSpec
{
  std::vector<std::string> urls;
  std::string username;
  std::string password;
};

struct SignalingConfig
{
  std::string url;          // ws://host/ws
  std::string device_id;
  std::string secret;       // shared HMAC secret from the signalling config
  std::string endpoint = "data";
  std::string robot_id;
  int64_t reconnect_delay_ms = 2000;
};

// Outbound relay destined for one browser session.
struct SignalingRelay
{
  std::string session_id;
  std::string sdp;
  std::string candidate;
  std::string mid;
  // Device-originated rejection/result fields (optional).
  std::string reason;
  int max_viewers = 0;
  bool has_ok = false;
  bool ok = false;
  std::string fallback;
};

// Inbound signalling message from a browser session.  `role` is what the
// signalling service says the browser is; it is advisory only - the Data node
// re-asserts identity with the session JWT before granting any control, because
// role changes and kicks are only pushed to the browser, never to this device.
struct SignalingMessage
{
  std::string type;
  std::string session_id;
  std::string role;
  std::string sdp;
  std::string candidate;
  std::string mid;
  // `hello` only: the challenge that must be signed.
  std::string challenge;
  std::string robot_id;
  // `ready` only: the ICE servers this robot must gather with.
  std::vector<IceServerSpec> ice_servers;
  // `error` only.
  std::string error;
  std::string message;
  // Optional offer/rejection metadata.
  bool ice_restart = false;
  std::string reason;
  int max_viewers = 0;
  bool has_ok = false;
  bool ok = false;
  std::string fallback;
  bool has_ts = false;
  int64_t ts = 0;
};

// HMAC-SHA256 signature the device sends during `auth`
// (deploy/vps/signaling/signaling/auth.py:device_signature).
std::string device_signature(
  const std::string & secret, const std::string & device_id, const std::string & endpoint,
  const std::string & challenge);

struct SignalingParseResult
{
  bool ok = false;
  SignalingMessage message;
  std::string error;
};

// Encodes/decodes the small subset of signalling JSON the device exchanges.
// A device-originated message must name the browser session it answers for the
// hub to route it (deploy/vps/signaling/signaling/hub.py:relay).
std::string encode_relay(const std::string & type, const SignalingRelay & relay);
bool parse_signaling_message(const std::string & payload, SignalingMessage & out);
SignalingParseResult parse_signaling_payload(const std::string & payload);

// Transport seam so the handshake bookkeeping is unit testable without a
// WebSocket server.  The production implementation wraps rtc::WebSocket.
class SignalingTransport
{
public:
  virtual ~SignalingTransport() = default;
  virtual bool connect() = 0;
  virtual void send(const std::string & payload) = 0;
  virtual bool open() const = 0;
};

// Production transport: one rtc::WebSocket, opened on the node thread.
class SignalingWebSocketTransport : public SignalingTransport
{
public:
  explicit SignalingWebSocketTransport(std::string url);
  ~SignalingWebSocketTransport() override;

  bool connect() override;
  void send(const std::string & payload) override;
  bool open() const override;

  // Wires the socket to the client: every text frame becomes a message, and
  // a socket that drops or fails is reported as "bye" so the client resets.
  void set_message_handler(std::function<void(const std::string &)> handler);
  void set_closed_handler(std::function<void()> handler);

private:
  std::string url_;
  std::shared_ptr<rtc::WebSocket> socket_;
  std::function<void(const std::string &)> message_handler_;
  std::function<void()> closed_handler_;
};

// Drives the device side of the signalling protocol: hello, device auth,
// offer/answer/candidate relay, and reconnect.  It never touches WebRTC state
// directly; the callback hands finished session messages to the data node.
class SignalingClient
{
public:
  using ConnectionHandler = std::function<void (bool connected)>;
  // Receives the browser offer; returns true when a peer connection is ready
  // to consume the offer.
  using OfferHandler = std::function<bool (const SignalingMessage &)>;
  using AnswerHandler = std::function<void (const SignalingMessage &)>;
  using ClosedHandler = std::function<void (const SignalingMessage & message)>;

  SignalingClient(
    SignalingConfig config, std::shared_ptr<SignalingTransport> transport,
    std::function<int64_t()> monotonic_ns);

  void set_offer_handler(OfferHandler handler) {offer_handler_ = std::move(handler);}
  void set_answer_handler(AnswerHandler handler) {answer_handler_ = std::move(handler);}
  void set_closed_handler(ClosedHandler handler) {closed_handler_ = std::move(handler);}
  void set_connection_handler(ConnectionHandler handler) {connection_handler_ = std::move(handler);}
  // Called from the node timer when the transport is down or auth was rejected.
  void poll(int64_t now_ns);

  bool connect();
  // Feeds one inbound frame; both the WebSocket and the tests call this.
  void on_transport_message(const std::string & payload);
  // The socket died; the next poll() reconnects.
  void on_transport_closed();
  // Sends an outbound relay (answer/candidate) for one browser session.
  void send_relay(const std::string & type, const SignalingRelay & relay);
  void disconnect();
  std::string state() const {return state_;}
  // ICE servers announced by the most recent `ready` message.
  const std::vector<IceServerSpec> & ice_servers() const {return ice_servers_;}
  SignalingParseResult parse(const std::string & payload) const
  {
    return parse_signaling_payload(payload);
  }
  const SignalingConfig & config() const {return config_;}

private:
  void send_json(const std::string & payload);
  void handle_hello(const SignalingMessage & message);
  void handle_rejected(const SignalingMessage & message);

  SignalingConfig config_;
  std::shared_ptr<SignalingTransport> transport_;
  std::function<int64_t()> monotonic_ns_;
  OfferHandler offer_handler_;
  AnswerHandler answer_handler_;
  ClosedHandler closed_handler_;
  ConnectionHandler connection_handler_;
  std::vector<IceServerSpec> ice_servers_;
  std::string state_ = "idle";
  std::string challenge_;
  bool hello_sent_ = false;
  int64_t next_reconnect_ns_ = 0;
};
}  // namespace robot_webrtc::common
