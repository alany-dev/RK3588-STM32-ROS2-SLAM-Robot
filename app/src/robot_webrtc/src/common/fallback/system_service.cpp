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
#include "robot_webrtc/common/fallback/system_service.hpp"

#include <dirent.h>

#include <cctype>
#include <cstdlib>
#include <fstream>
#include <string>
#include <thread>

namespace robot_webrtc::common
{
bool safe_service_token(const std::string & value)
{
  if (value.empty()) {
    return false;
  }
  for (const char c : value) {
    if (!(std::isalnum(static_cast<unsigned char>(c)) || c == '_' || c == '-' ||
      c == '.' || c == '@'))
    {
      return false;
    }
  }
  return true;
}

bool process_running_by_name(const std::string & name)
{
  if (name.empty()) {
    return true;
  }
  DIR * dir = opendir("/proc");
  if (dir == nullptr) {
    return true;
  }
  bool found = false;
  while (dirent * entry = readdir(dir)) {
    if (entry->d_name[0] < '0' || entry->d_name[0] > '9') {
      continue;
    }
    const std::string path = std::string("/proc/") + entry->d_name + "/comm";
    std::ifstream input(path);
    if (!input) {
      continue;
    }
    std::string comm;
    std::getline(input, comm);
    if (!comm.empty() && comm.back() == '\n') {
      comm.pop_back();
    }
    if (comm == name) {
      found = true;
      break;
    }
  }
  closedir(dir);
  return found;
}

void restart_system_service_async(const std::string & service)
{
  if (!safe_service_token(service)) {
    return;
  }
  const std::string command = "(systemctl restart " + service +
    " >/dev/null 2>&1 || sudo -n systemctl restart " + service +
    " >/dev/null 2>&1) || true";
  std::thread([command]() {(void)std::system(command.c_str());}).detach();
}
}  // namespace robot_webrtc::common
