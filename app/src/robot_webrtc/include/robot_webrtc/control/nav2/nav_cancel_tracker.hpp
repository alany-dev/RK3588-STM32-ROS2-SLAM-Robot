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
#pragma once

#include <array>
#include <cstddef>
#include <set>
#include <string>
#include <vector>

namespace robot_webrtc::control
{
// The Nav2 cancellation that gates a takeover: both action servers must answer
// the cancel request, and every goal they listed must reach a terminal state.
// Nav2 can hold a goal through either action (a single pose or a route), so a
// goal only counts as gone when the status stream says so -- a cancel that was
// merely *accepted* leaves the goal CANCELING, and the robot still brakes.
// Pure state: the handshake is unit tested without a simulator.
class NavCancelTracker
{
public:
  enum class Action : std::size_t
  {
    kNavigateToPose = 0,
    kNavigateThroughPoses = 1,
  };

  void begin();
  void reset();
  // `accepted` is false when the server refused or did not answer; `goal_ids`
  // are the goals the response says are being cancelled.
  void record_response(Action action, bool accepted, const std::vector<std::string> & goal_ids);
  void observe_status(Action action, const std::string & goal_id, bool terminal);
  // A server that never answered cannot gate a takeover: the caller turns this
  // into the same timeout SAFE_STOP as a cancel that was refused.
  bool answered(Action action) const {return response_received_[static_cast<std::size_t>(action)];}
  bool answered_all() const;
  bool refused() const {return refused_;}
  bool ready() const;
  bool active() const {return active_;}

private:
  static constexpr std::size_t kActionCount = 2;

  bool active_ = false;
  bool refused_ = false;
  std::array<bool, kActionCount> response_received_{};
  std::array<std::set<std::string>, kActionCount> awaiting_terminal_;
  // Goals that went terminal before the cancel response named them: Nav2 can
  // retire a goal while the request is still in flight.
  std::array<std::set<std::string>, kActionCount> terminal_seen_;
};
}  // namespace robot_webrtc::control
