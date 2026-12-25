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

#include <gtest/gtest.h>

#include <cstdint>
#include <string>
#include <vector>

#include "robot_webrtc/common/transport/signaling_client.hpp"

// Device side of deploy/vps/signaling: hello challenge, HMAC auth, ICE server
// fan-out and session relay.  A fake transport replaces the WebSocket so the
// handshake is tested without a server.
namespace
{
using robot_webrtc::common::SignalingClient;
using robot_webrtc::common::SignalingConfig;
using robot_webrtc::common::SignalingMessage;
using robot_webrtc::common::SignalingRelay;
using robot_webrtc::common::SignalingTransport;
using robot_webrtc::common::device_signature;
using robot_webrtc::common::parse_signaling_payload;

class FakeTransport : public SignalingTransport
{
public:
  bool connect() override
  {
    ++connects;
    online = online_ok;
    return online;
  }
  void send(const std::string & payload) override {sent.push_back(payload);}
  bool open() const override {return online;}

  std::vector<std::string> sent;
  int connects = 0;
  bool online = false;
  bool online_ok = true;
};

class SignalingTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    SignalingConfig config;
    config.url = "wss://example.invalid/ws";
    config.device_id = "rk3588-1";
    config.secret = "device-secret";
    config.endpoint = "data";
    config.robot_id = "robot";
    config.reconnect_delay_ms = 2000;
    transport_ = new FakeTransport();
    client_.reset(
      new SignalingClient(
        config,
        std::shared_ptr<SignalingTransport>(transport_), [this]() {return now_ns_;}));
  }

  std::string last_sent() const {return transport_->sent.empty() ? "" : transport_->sent.back();}

  FakeTransport * transport_;
  std::unique_ptr<SignalingClient> client_;
  int64_t now_ns_ = 10'000'000;
};

TEST_F(SignalingTest, DeviceSignsTheServerChallenge)
{
  // deploy/vps/signaling/signaling/auth.py:device_signature =
  // HMAC-SHA256(secret, "device_id:endpoint:challenge") in lowercase hex.
  const std::string signature = device_signature("k", "d1", "data", "abc");
  EXPECT_EQ(signature.size(), 64u);
  EXPECT_EQ(signature, device_signature("k", "d1", "data", "abc"));
  EXPECT_NE(signature, device_signature("k", "d1", "av", "abc"));
  EXPECT_EQ(signature.find_first_not_of("0123456789abcdef"), std::string::npos);
}

TEST_F(SignalingTest, HelloIsAnsweredWithASignedAuth)
{
  ASSERT_TRUE(client_->connect());
  EXPECT_EQ(client_->state(), "hello_wait");
  client_->on_transport_message(
    "{\"type\":\"hello\",\"robot_id\":\"robot\",\"protocol\":1,\"challenge\":\"c-123\"}");
  EXPECT_EQ(client_->state(), "auth_sent");
  const std::string auth = last_sent();
  EXPECT_NE(auth.find("\"type\":\"auth\""), std::string::npos) << auth;
  EXPECT_NE(auth.find("\"client\":\"device\""), std::string::npos) << auth;
  EXPECT_NE(
    auth.find(device_signature("device-secret", "rk3588-1", "data", "c-123")),
    std::string::npos) << auth;
}

TEST_F(SignalingTest, ReadyPublishesTheIceServersTheRobotMustGatherWith)
{
  client_->on_transport_message("{\"type\":\"ready\",\"endpoint\":\"data\"}");
  EXPECT_EQ(client_->state(), "ready");
  client_->on_transport_message(
    "{\"type\":\"ready\",\"endpoint\":\"data\",\"ice_servers\":["
    "{\"urls\":[\"stun:stun.example:3478\",\"turn:turn.example:3478\"],"
    "\"username\":\"u\",\"password\":\"p\"}]}");
  ASSERT_EQ(client_->ice_servers().size(), 1u);
  EXPECT_EQ(client_->ice_servers()[0].urls.size(), 2u);
  EXPECT_EQ(client_->ice_servers()[0].username, "u");
  EXPECT_EQ(client_->ice_servers()[0].password, "p");
}

TEST_F(SignalingTest, OfferIsHandedToTheSessionBuilderAndAnswerIsRelayedBack)
{
  SignalingMessage received;
  client_->set_offer_handler(
    [&received](const SignalingMessage & message) {
      received = message;
      return true;
    });
  client_->on_transport_message(
    "{\"type\":\"offer\",\"session_id\":\"b7\",\"robot_id\":\"robot\","
    "\"endpoint\":\"data\",\"role\":\"operator\",\"sdp\":\"v=0...\"}");
  EXPECT_EQ(received.session_id, "b7");
  EXPECT_EQ(received.role, "operator");
  EXPECT_EQ(received.sdp, "v=0...");

  // Relaying back needs an open socket; the fake starts closed.
  ASSERT_TRUE(client_->connect());
  SignalingRelay relay;
  relay.session_id = "b7";
  relay.sdp = "v=0 answer";
  client_->send_relay("answer", relay);
  const std::string answer = last_sent();
  EXPECT_NE(answer.find("\"session_id\":\"b7\""), std::string::npos) << answer;
  EXPECT_NE(answer.find("\"sdp\":\"v=0 answer\""), std::string::npos) << answer;
}

TEST_F(SignalingTest, ByeClosesTheSessionItNames)
{
  std::string closed;
  client_->set_closed_handler(
    [&closed](const SignalingMessage & message) {
      closed = message.session_id;
    });
  client_->on_transport_message("{\"type\":\"bye\",\"session_id\":\"b9\"}");
  EXPECT_EQ(closed, "b9");
}

TEST_F(SignalingTest, RejectedAuthIsReportedAndRetriedLater)
{
  client_->connect();
  client_->on_transport_message("{\"type\":\"error\",\"error\":\"unauthorized\"}");
  EXPECT_EQ(client_->state(), "rejected:unauthorized");
  // The socket is still open: poll must not reconnect, the retry waits for the
  // reconnect delay so a wrong shared secret cannot hammer the server.
  client_->poll(now_ns_);
  EXPECT_EQ(transport_->connects, 1);
  transport_->online = false;
  client_->poll(now_ns_ + 2100 * 1'000'000);
  EXPECT_EQ(transport_->connects, 2);
}

TEST_F(SignalingTest, LosingTheSocketWhileReadyTellsTheNodeToStopControl)
{
  bool connected = false;
  int changes = 0;
  client_->set_connection_handler(
    [this, &connected, &changes](bool value) {
      connected = value;
      ++changes;
      (void)now_ns_;
    });
  client_->on_transport_message("{\"type\":\"ready\"}");
  EXPECT_TRUE(connected);
  transport_->online = false;
  client_->on_transport_closed();
  EXPECT_FALSE(connected);
  EXPECT_EQ(changes, 2);
  EXPECT_EQ(client_->state(), "disconnected");
}

TEST_F(SignalingTest, PingIsAnsweredWithPongAndOfferCarriesIceRestart)
{
  ASSERT_TRUE(client_->connect());
  client_->on_transport_message("{\"type\":\"ping\",\"ts\":1234}");
  const std::string pong = last_sent();
  EXPECT_NE(pong.find("\"type\":\"pong\""), std::string::npos) << pong;
  EXPECT_NE(pong.find("\"ts\":1234"), std::string::npos) << pong;

  const auto parsed = client_->parse(
    "{\"type\":\"offer\",\"session_id\":\"b1\",\"sdp\":\"v=0\","
    "\"ice_restart\":true,\"reason\":\"busy\",\"ok\":false,"
    "\"fallback\":\"full_rebuild\",\"max_viewers\":4}");
  ASSERT_TRUE(parsed.ok);
  EXPECT_TRUE(parsed.message.ice_restart);
  EXPECT_EQ(parsed.message.reason, "busy");
  EXPECT_TRUE(parsed.message.has_ok);
  EXPECT_FALSE(parsed.message.ok);
  EXPECT_EQ(parsed.message.fallback, "full_rebuild");
  EXPECT_EQ(parsed.message.max_viewers, 4);
}

TEST_F(SignalingTest, DeviceRejectionRelayCarriesReasonAndMaxViewers)
{
  ASSERT_TRUE(client_->connect());
  SignalingRelay busy;
  busy.session_id = "b1";
  busy.reason = "busy";
  busy.max_viewers = 4;
  client_->send_relay("bye", busy);
  const std::string bye = last_sent();
  EXPECT_NE(bye.find("\"type\":\"bye\""), std::string::npos) << bye;
  EXPECT_NE(bye.find("\"reason\":\"busy\""), std::string::npos) << bye;
  EXPECT_NE(bye.find("\"max_viewers\":4"), std::string::npos) << bye;

  SignalingRelay restart;
  restart.session_id = "b1";
  restart.reason = "ice_restart_not_supported";
  restart.fallback = "full_rebuild";
  restart.has_ok = true;
  restart.ok = false;
  client_->send_relay("ice_restart_result", restart);
  const std::string result = last_sent();
  EXPECT_NE(result.find("\"type\":\"ice_restart_result\""), std::string::npos) << result;
  EXPECT_NE(result.find("\"ok\":false"), std::string::npos) << result;
  EXPECT_NE(result.find("\"fallback\":\"full_rebuild\""), std::string::npos) << result;
}

TEST_F(SignalingTest, DeviceInitiatesHelloOnceTheSocketIsOpen)
{
  ASSERT_TRUE(client_->connect());
  EXPECT_TRUE(transport_->sent.empty());
  client_->poll(now_ns_);
  ASSERT_EQ(transport_->sent.size(), 1u);
  EXPECT_NE(last_sent().find("\"type\":\"hello\""), std::string::npos)
    << last_sent();
  client_->poll(now_ns_ + 1'000'000);
  EXPECT_EQ(transport_->sent.size(), 1u);
  client_->on_transport_message(
    "{\"type\":\"hello\",\"robot_id\":\"robot\",\"protocol\":1,"
    "\"challenge\":\"c-123\"}");
  EXPECT_EQ(client_->state(), "auth_sent");
  EXPECT_NE(last_sent().find("\"type\":\"auth\""), std::string::npos);
}

TEST(SignalingParseTest, MalformedPayloadIsRejectedWithAReason)
{
  const auto bad = parse_signaling_payload("{not json");
  EXPECT_FALSE(bad.ok);
  EXPECT_FALSE(bad.error.empty());
  const auto no_type = parse_signaling_payload("{\"session_id\":\"x\"}");
  EXPECT_FALSE(no_type.ok);
}

}  // namespace
