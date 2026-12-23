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

#include <string>

#include <rtc/rtc.hpp>

#include "robot_webrtc/control/transport/webrtc_data_session.hpp"

// Configuration only: the ICE servers announced by the signalling service must
// reach libdatachannel with their credentials, or a TURN-only browser can never
// connect.
namespace
{
using robot_webrtc::common::IceServerEntry;
using robot_webrtc::common::WebRtcConfig;
using robot_webrtc::control::WebRtcDataSession;

TEST(WebRtcDataSessionTest, IceServersCarryTheirCredentials)
{
  WebRtcConfig config;
  IceServerEntry stun;
  stun.uri = "stun:stun.example:3478";
  IceServerEntry turn;
  turn.uri = "turn:turn.example:3478";
  turn.username = "user1";
  turn.password = "pass1";
  config.ice_servers = {stun, turn};
  WebRtcDataSession session(config);
  const rtc::Configuration built = session.make_configuration();
  ASSERT_EQ(built.iceServers.size(), 2u);
  EXPECT_EQ(built.iceServers[0].hostname, "stun.example");
  EXPECT_EQ(built.iceServers[1].hostname, "turn.example");
  EXPECT_EQ(built.iceServers[1].username, "user1");
  EXPECT_EQ(built.iceServers[1].password, "pass1");
}

TEST(WebRtcDataSessionTest, EmptyUriEntriesAreSkippedAndSendsFailClosed)
{
  WebRtcConfig config;
  IceServerEntry broken;
  config.ice_servers = {broken};
  WebRtcDataSession session(config);
  EXPECT_TRUE(session.make_configuration().iceServers.empty());
  // Nothing was ever prepared: sending must report failure, not throw.
  EXPECT_FALSE(session.send_control("nobody", "{}"));
  EXPECT_FALSE(session.send_motion("nobody", nullptr, 0));
  EXPECT_FALSE(session.session_open("nobody"));
  EXPECT_EQ(session.open_sessions(), 0u);
}

}  // namespace
