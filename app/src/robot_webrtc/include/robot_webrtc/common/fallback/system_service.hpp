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

#include <string>

// ROS-free helpers for the ISP/3A process supervisor (ticket 22).  Kept out of
// the node class so process probes and systemctl restarts stay unit-testable
// and free of ROS dependencies.
namespace robot_webrtc::common
{
bool safe_service_token(const std::string & value);
// True when a /proc/<pid>/comm entry equals `name`; an empty name or an
// unreadable /proc is treated as running (fail open).
bool process_running_by_name(const std::string & name);
// Fire-and-forget restart through systemctl (and sudo -n when the AV service
// runs unprivileged with the deployed sudoers drop-in).
void restart_system_service_async(const std::string & service);
}  // namespace robot_webrtc::common
