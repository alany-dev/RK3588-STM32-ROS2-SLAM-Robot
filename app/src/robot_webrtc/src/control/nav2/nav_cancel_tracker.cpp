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
#include "robot_webrtc/control/nav2/nav_cancel_tracker.hpp"

namespace robot_webrtc::control
{
void NavCancelTracker::begin()
{
  reset();
  active_ = true;
}

void NavCancelTracker::reset()
{
  active_ = false;
  refused_ = false;
  response_received_.fill(false);
  for (std::size_t i = 0; i < kActionCount; ++i) {
    awaiting_terminal_[i].clear();
    terminal_seen_[i].clear();
  }
}

void NavCancelTracker::record_response(
  Action action, bool accepted, const std::vector<std::string> & goal_ids)
{
  if (!active_) {
    return;
  }
  const std::size_t index = static_cast<std::size_t>(action);
  if (response_received_[index]) {
    // A second answer can only be a duplicate; the first one was authoritative.
    return;
  }
  if (!accepted) {
    refused_ = true;
    return;
  }
  response_received_[index] = true;
  for (const std::string & goal_id : goal_ids) {
    if (terminal_seen_[index].count(goal_id) == 0) {
      awaiting_terminal_[index].insert(goal_id);
    }
  }
}

void NavCancelTracker::observe_status(
  Action action, const std::string & goal_id, bool terminal)
{
  if (!active_ || !terminal) {
    return;
  }
  const std::size_t index = static_cast<std::size_t>(action);
  terminal_seen_[index].insert(goal_id);
  awaiting_terminal_[index].erase(goal_id);
}

bool NavCancelTracker::answered_all() const
{
  return response_received_[0] && response_received_[1];
}

bool NavCancelTracker::ready() const
{
  return active_ && !refused_ && answered_all() &&
         awaiting_terminal_[0].empty() && awaiting_terminal_[1].empty();
}
}  // namespace robot_webrtc::control
