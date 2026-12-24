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
#include <thread>
#include <vector>

#include <rtc/rtc.hpp>

#include "robot_webrtc/control/protocol/motion_frame.hpp"
#include "robot_webrtc/control/transport/webrtc_data_session.hpp"

// Two real libdatachannel peers on the loopback interface: the robot side is
// the WebRtcDataSession under test, the browser side is a plain
// rtc::PeerConnection that offers.  No STUN/TURN is contacted, so the test
// runs on an offline host.
namespace
{
using robot_webrtc::control::RawMotionFrame;
using robot_webrtc::common::WebRtcConfig;
using robot_webrtc::control::WebRtcDataSession;

constexpr int kWaitMs = 3000;
constexpr int kPollMs = 5;

// Pumps the robot session until `predicate` holds; libdatachannel delivers on
// its own threads, so movement has to be waited for rather than assumed.
template<typename Predicate>
bool wait_for(Predicate predicate, WebRtcDataSession * session = nullptr)
{
  for (int elapsed = 0; elapsed < kWaitMs; elapsed += kPollMs) {
    if (predicate()) {
      return true;
    }
    if (session != nullptr) {
      WebRtcDataSession::RelayMessage relay;
      // Relays are produced by the robot peer; this test only needs them
      // drained so the queue cannot stall.
      while (session->poll_relay(relay)) {
      }
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(kPollMs));
  }
  return predicate();
}

struct BrowserPeer
{
  std::shared_ptr<rtc::PeerConnection> pc;
  std::shared_ptr<rtc::DataChannel> control;
  std::shared_ptr<rtc::DataChannel> motion;
  std::shared_ptr<rtc::DataChannel> telemetry_state;
  std::shared_ptr<rtc::DataChannel> telemetry_map;
  std::vector<std::string> control_messages;
  std::vector<std::vector<uint8_t>> motion_messages;
  std::vector<std::string> telemetry_state_messages;
  std::vector<std::vector<uint8_t>> telemetry_map_messages;
};

class LoopbackTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    robot_.reset(new WebRtcDataSession(WebRtcConfig{}));
    ASSERT_TRUE(robot_->prepare_for_offer(session_id_));

    rtc::Configuration config;
    // Loopback only: host candidates are enough and nothing is leaked to the
    // network, which keeps the test hermetic and fast.
    config.bindAddress = "127.0.0.1";
    browser_.pc = std::make_shared<rtc::PeerConnection>(config);
    BrowserPeer * browser = &browser_;
    browser->pc->onLocalDescription(
      [this](rtc::Description description) {
        robot_->apply_offer(session_id_, std::string(description));
      });
    browser->pc->onLocalCandidate(
      [this](rtc::Candidate candidate) {
        robot_->apply_candidate(session_id_, std::string(candidate), candidate.mid());
      });
    rtc::DataChannelInit control_init;
    control_init.reliability.unordered = false;
    browser->control = browser->pc->createDataChannel("control", control_init);
    rtc::DataChannelInit motion_init;
    motion_init.reliability.unordered = true;
    motion_init.reliability.maxRetransmits = 0;
    browser->motion = browser->pc->createDataChannel("motion", motion_init);
    rtc::DataChannelInit state_init;
    state_init.reliability.unordered = true;
    state_init.reliability.maxRetransmits = 0;
    browser->telemetry_state = browser->pc->createDataChannel("telemetry-state", state_init);
    rtc::DataChannelInit map_init;
    map_init.reliability.unordered = false;
    browser->telemetry_map = browser->pc->createDataChannel("telemetry-map", map_init);
    rtc::DataChannel * control = browser->control.get();
    control->onMessage(
      [this, browser](rtc::message_variant data) {
        if (std::holds_alternative<rtc::string>(data)) {
          browser->control_messages.push_back(std::get<rtc::string>(data));
        }
      });
    rtc::DataChannel * motion = browser->motion.get();
    motion->onMessage(
      [this, browser](rtc::message_variant data) {
        if (std::holds_alternative<rtc::binary>(data)) {
          const rtc::binary & payload = std::get<rtc::binary>(data);
          std::vector<uint8_t> bytes;
          bytes.assign(
            reinterpret_cast<const uint8_t *>(payload.data()),
            reinterpret_cast<const uint8_t *>(payload.data()) + payload.size());
          browser->motion_messages.push_back(std::move(bytes));
        }
      });
    rtc::DataChannel * telemetry_state = browser->telemetry_state.get();
    telemetry_state->onMessage(
      [browser](rtc::message_variant data) {
        if (std::holds_alternative<rtc::string>(data)) {
          browser->telemetry_state_messages.push_back(std::get<rtc::string>(data));
        }
      });
    rtc::DataChannel * telemetry_map = browser->telemetry_map.get();
    telemetry_map->onMessage(
      [browser](rtc::message_variant data) {
        if (std::holds_alternative<rtc::binary>(data)) {
          const rtc::binary & payload = std::get<rtc::binary>(data);
          std::vector<uint8_t> bytes;
          bytes.assign(
            reinterpret_cast<const uint8_t *>(payload.data()),
            reinterpret_cast<const uint8_t *>(payload.data()) + payload.size());
          browser->telemetry_map_messages.push_back(std::move(bytes));
        }
      });
    // The answer is produced automatically once apply_offer() runs.
  }

  void TearDown() override
  {
    if (robot_) {
      robot_->close_all();
    }
    if (browser_.pc) {
      browser_.pc->close();
    }
    robot_.reset();
    browser_ = BrowserPeer{};
  }

  // Drains robot-side relays back into the browser (answer + candidates).
  void pump_relays()
  {
    WebRtcDataSession::RelayMessage relay;
    while (robot_->poll_relay(relay)) {
      if (relay.type == "answer") {
        browser_.pc->setRemoteDescription(rtc::Description(relay.sdp, "answer"));
      } else if (relay.type == "candidate") {
        if (relay.mid.empty()) {
          browser_.pc->addRemoteCandidate(rtc::Candidate(relay.candidate));
        } else {
          browser_.pc->addRemoteCandidate(rtc::Candidate(relay.candidate, relay.mid));
        }
      }
    }
  }

  // Full negotiation handshake up to open channels.
  void connect()
  {
    rtc::DataChannel * channels[] = {
      browser_.control.get(), browser_.motion.get(),
      browser_.telemetry_state.get(), browser_.telemetry_map.get()};
    for (size_t i = 0; i < 4000; ++i) {
      pump_relays();
      bool open = true;
      for (rtc::DataChannel * channel : channels) {
        open = open && channel->isOpen();
      }
      WebRtcDataSession::Message ignored;
      while (robot_->poll_message(ignored)) {
      }
      if (open) {
        return;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    FAIL() << "DataChannels did not open";
  }

  std::unique_ptr<WebRtcDataSession> robot_;
  BrowserPeer browser_;
  const std::string session_id_ = "browser-1";
};

TEST_F(LoopbackTest, ControlMessageArrivesWithItsLabel)
{
  connect();
  ASSERT_TRUE(robot_->session_open(session_id_));
  ASSERT_TRUE(browser_.control->send(std::string("{\"type\":\"status_request\"}")));
  WebRtcDataSession::Message message;
  ASSERT_TRUE(wait_for([&]() {return robot_->poll_message(message);}));
  EXPECT_EQ(message.session_id, session_id_);
  EXPECT_EQ(message.channel, "control");
  EXPECT_EQ(
    std::string(message.data.begin(), message.data.end()),
    "{\"type\":\"status_request\"}");
}

TEST_F(LoopbackTest, MotionFrameRoundTripsBitExactInBothDirections)
{
  connect();
  RawMotionFrame frame;
  frame.version = robot_webrtc::control::kMotionProtocolVersion;
  frame.type = robot_webrtc::control::kMotionFrameType;
  frame.flags = robot_webrtc::control::kMotionFlagDeadman |
    robot_webrtc::control::kMotionFlagEnable;
  frame.seq = 7;
  frame.control_token = 0xDEADBEEF;
  frame.linear = 0.25F;
  frame.steering = -0.5F;
  uint8_t bytes[robot_webrtc::control::kMotionFrameSize] = {0};
  robot_webrtc::control::write_motion_frame(frame, bytes);
  rtc::binary payload(robot_webrtc::control::kMotionFrameSize);
  for (size_t i = 0; i < robot_webrtc::control::kMotionFrameSize; ++i) {
    payload[i] = static_cast<std::byte>(bytes[i]);
  }
  ASSERT_TRUE(browser_.motion->send(payload));

  WebRtcDataSession::Message message;
  ASSERT_TRUE(wait_for([&]() {return robot_->poll_message(message);}));
  EXPECT_EQ(message.channel, "motion");
  ASSERT_EQ(message.data.size(), robot_webrtc::control::kMotionFrameSize);
  EXPECT_EQ(memcmp(message.data.data(), bytes, robot_webrtc::control::kMotionFrameSize), 0);
  RawMotionFrame parsed;
  ASSERT_TRUE(
    robot_webrtc::control::parse_motion_frame(
      message.data.data(), message.data.size(),
      parsed));
  EXPECT_EQ(parsed.control_token, 0xDEADBEEFu);
  EXPECT_FLOAT_EQ(parsed.linear, 0.25F);

  // Robot -> browser keeps the same layout (state feedback path, ticket 14).
  ASSERT_TRUE(robot_->send_motion(session_id_, bytes, robot_webrtc::control::kMotionFrameSize));
  ASSERT_TRUE(wait_for([&]() {return !browser_.motion_messages.empty();}));
  EXPECT_EQ(
    memcmp(browser_.motion_messages.back().data(), bytes, robot_webrtc::control::kMotionFrameSize),
    0);
}

TEST_F(LoopbackTest, RepliesTravelBackOnTheControlChannel)
{
  connect();
  ASSERT_TRUE(robot_->send_control(session_id_, "{\"type\":\"state\"}"));
  ASSERT_TRUE(wait_for([&]() {return !browser_.control_messages.empty();}));
  EXPECT_EQ(browser_.control_messages.back(), "{\"type\":\"state\"}");
}

TEST_F(LoopbackTest, TelemetryStateAndMapTravelOnTheirChannels)
{
  connect();
  ASSERT_TRUE(robot_->channel_open(session_id_, "telemetry-state"));
  ASSERT_TRUE(robot_->channel_open(session_id_, "telemetry-map"));
  ASSERT_FALSE(robot_->channel_open(session_id_, "missing-channel"));
  ASSERT_TRUE(robot_->send_telemetry_state(session_id_, "{\"seq\":1}"));
  ASSERT_TRUE(wait_for([&]() {return !browser_.telemetry_state_messages.empty();}));
  EXPECT_EQ(browser_.telemetry_state_messages.back(), "{\"seq\":1}");

  const std::vector<uint8_t> chunk = {0x52, 0x4D, 0x41, 0x50, 0x01, 0x02, 0x03};
  ASSERT_TRUE(robot_->send_telemetry_map(session_id_, chunk.data(), chunk.size()));
  ASSERT_TRUE(wait_for([&]() {return !browser_.telemetry_map_messages.empty();}));
  EXPECT_EQ(browser_.telemetry_map_messages.back(), chunk);
  EXPECT_FALSE(robot_->send_telemetry_map("nobody", chunk.data(), chunk.size()));
}

TEST_F(LoopbackTest, ClosingTheBrowserPeerIsReportedAsASessionEnd)
{
  connect();
  browser_.pc->close();
  std::vector<std::string> closed;
  ASSERT_TRUE(
    wait_for(
      [&]() {
        std::vector<std::string> now;
        robot_->take_closed_sessions(now);
        closed.insert(closed.end(), now.begin(), now.end());
        return !closed.empty();
      }, robot_.get()));
  EXPECT_EQ(closed.front(), session_id_);
  EXPECT_FALSE(robot_->send_control(session_id_, "{}"));
}

}  // namespace
