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
#include "robot_webrtc/control/telemetry/board_health.hpp"

#include <dirent.h>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

namespace robot_webrtc::control
{
namespace
{
bool read_text_file(const std::string & path, std::string & out)
{
  std::ifstream input(path);
  if (!input) {
    return false;
  }
  std::ostringstream buffer;
  buffer << input.rdbuf();
  out = buffer.str();
  return true;
}

uint64_t read_u64(const std::string & path)
{
  std::string text;
  if (!read_text_file(path, text)) {
    return 0;
  }
  char * end = nullptr;
  const uint64_t value = static_cast<uint64_t>(std::strtoull(text.c_str(), &end, 10));
  if (end == text.c_str()) {
    return 0;
  }
  return value;
}

void read_thermal(const std::string & directory, std::vector<double> & out)
{
  out.clear();
  DIR * dir = opendir(directory.c_str());
  if (dir == nullptr) {
    return;
  }
  std::vector<std::string> names;
  while (dirent * entry = readdir(dir)) {
    const std::string name = entry->d_name;
    if (name.rfind("thermal_zone", 0) == 0) {
      names.push_back(name);
    }
  }
  closedir(dir);
  std::sort(names.begin(), names.end());
  for (const std::string & name : names) {
    std::string text;
    double celsius = 0.0;
    if (read_text_file(directory + "/" + name + "/temp", text) &&
      parse_thermal_temp(text, celsius))
    {
      out.push_back(celsius);
    }
  }
}
}  // namespace

bool parse_proc_stat(
  const std::string & text, CpuTimes & aggregate, std::vector<CpuTimes> & per_core)
{
  aggregate = CpuTimes{};
  per_core.clear();
  bool have_aggregate = false;
  std::istringstream stream(text);
  std::string line;
  while (std::getline(stream, line)) {
    if (line.rfind("cpu", 0) != 0) {
      continue;
    }
    std::istringstream fields(line);
    std::string label;
    fields >> label;
    CpuTimes times;
    uint64_t value = 0;
    int index = 0;
    while (fields >> value) {
      // user nice system idle iowait irq softirq steal guest guest_nice
      if (index <= 7) {
        times.total += value;
      }
      if (index == 3 || index == 4) {
        times.idle += value;
      }
      ++index;
    }
    if (label == "cpu") {
      aggregate = times;
      have_aggregate = true;
    } else if (label.size() > 3 && std::isdigit(static_cast<unsigned char>(label[3]))) {
      per_core.push_back(times);
    }
  }
  return have_aggregate;
}

double cpu_usage_percent(const CpuTimes & previous, const CpuTimes & current)
{
  if (current.total <= previous.total || current.idle < previous.idle) {
    return 0.0;
  }
  const uint64_t total_delta = current.total - previous.total;
  const uint64_t idle_delta = current.idle - previous.idle;
  if (total_delta == 0) {
    return 0.0;
  }
  const double busy = static_cast<double>(total_delta - std::min(idle_delta, total_delta));
  const double percent = 100.0 * busy / static_cast<double>(total_delta);
  return std::clamp(percent, 0.0, 100.0);
}

bool parse_meminfo(const std::string & text, double & used_mb, double & total_mb)
{
  double total_kb = 0.0;
  double available_kb = 0.0;
  bool have_total = false;
  bool have_available = false;
  std::istringstream stream(text);
  std::string line;
  while (std::getline(stream, line)) {
    std::istringstream fields(line);
    std::string key;
    double value = 0.0;
    if (!(fields >> key >> value)) {
      continue;
    }
    if (key == "MemTotal:") {
      total_kb = value;
      have_total = true;
    } else if (key == "MemAvailable:") {
      available_kb = value;
      have_available = true;
    }
  }
  if (!have_total) {
    return false;
  }
  total_mb = total_kb / 1024.0;
  used_mb = have_available ? std::max(0.0, total_kb - available_kb) / 1024.0 : 0.0;
  return true;
}

bool parse_net_dev(const std::string & text, uint64_t & rx_bytes, uint64_t & tx_bytes)
{
  rx_bytes = 0;
  tx_bytes = 0;
  std::istringstream stream(text);
  std::string line;
  bool found = false;
  while (std::getline(stream, line)) {
    const size_t colon = line.find(':');
    if (colon == std::string::npos) {
      continue;
    }
    std::string name = line.substr(0, colon);
    name.erase(
      std::remove_if(
        name.begin(), name.end(), [](unsigned char c) {
          return std::isspace(c) != 0;
        }), name.end());
    if (name == "lo" || name.empty() || name == "Inter-|" || name == "face") {
      continue;
    }
    std::istringstream fields(line.substr(colon + 1));
    uint64_t rx = 0;
    uint64_t tx = 0;
    // rx: bytes packets errs drop fifo frame compressed multicast
    // tx: bytes ... starts at field 8.
    for (int i = 0; i < 16; ++i) {
      uint64_t value = 0;
      if (!(fields >> value)) {
        break;
      }
      if (i == 0) {
        rx = value;
      } else if (i == 8) {
        tx = value;
      }
    }
    rx_bytes += rx;
    tx_bytes += tx;
    found = true;
  }
  return found;
}

bool parse_uptime(const std::string & text, double & seconds)
{
  std::istringstream stream(text);
  if (!(stream >> seconds)) {
    return false;
  }
  return std::isfinite(seconds) && seconds >= 0.0;
}

bool parse_thermal_temp(const std::string & text, double & celsius)
{
  std::istringstream stream(text);
  double milli = 0.0;
  if (!(stream >> milli) || !std::isfinite(milli)) {
    return false;
  }
  celsius = milli / 1000.0;
  return true;
}

bool parse_npu_load(const std::string & text, double & util_percent)
{
  // Formats seen on RK3588 kernels:
  //   "NPU load: Core0: 12%, Core1: 0%, Core2: 0%,"
  //   "Core0: 12%, Core1: 0%, Core2: 0%,"
  //   "12@1000000000Hz" (devfreq style)
  util_percent = 0.0;
  double sum = 0.0;
  int count = 0;
  size_t pos = 0;
  while (pos < text.size()) {
    while (pos < text.size() && !std::isdigit(static_cast<unsigned char>(text[pos]))) {
      ++pos;
    }
    if (pos >= text.size()) {
      break;
    }
    char * end = nullptr;
    const double value = std::strtod(text.c_str() + pos, &end);
    if (end == text.c_str() + pos) {
      break;
    }
    const size_t next = static_cast<size_t>(end - text.c_str());
    if (next < text.size() && text[next] == '%') {
      sum += value;
      ++count;
    } else if (next < text.size() && text[next] == '@') {
      // "12@1000000000Hz": the first number is the util in tenths? Treat as
      // percent when it is 0..100, otherwise ignore.
      if (value >= 0.0 && value <= 100.0) {
        sum += value;
        ++count;
      }
    }
    pos = next;
  }
  if (count == 0) {
    return false;
  }
  util_percent = std::clamp(sum / static_cast<double>(count), 0.0, 100.0);
  return true;
}

BoardHealthCollector::BoardHealthCollector(BoardHealthPaths paths)
: paths_(std::move(paths))
{
}

void BoardHealthCollector::sample(int64_t now_ns)
{
  std::string text;
  if (read_text_file(paths_.proc_stat, text)) {
    CpuTimes aggregate;
    std::vector<CpuTimes> cores;
    if (parse_proc_stat(text, aggregate, cores)) {
      if (have_cpu_) {
        sample_.cpu_avg_percent = cpu_usage_percent(previous_cpu_, aggregate);
        sample_.cpu_per_core.clear();
        const size_t count = std::min(cores.size(), previous_cores_.size());
        sample_.cpu_per_core.reserve(count);
        for (size_t i = 0; i < count; ++i) {
          sample_.cpu_per_core.push_back(cpu_usage_percent(previous_cores_[i], cores[i]));
        }
      }
      previous_cpu_ = aggregate;
      previous_cores_ = cores;
      have_cpu_ = true;
    }
  }
  if (read_text_file(paths_.proc_meminfo, text)) {
    double used_mb = 0.0;
    double total_mb = 0.0;
    if (parse_meminfo(text, used_mb, total_mb)) {
      sample_.memory_used_mb = used_mb;
      sample_.memory_total_mb = total_mb;
    }
  }
  if (read_text_file(paths_.proc_uptime, text)) {
    double seconds = 0.0;
    if (parse_uptime(text, seconds)) {
      sample_.uptime_s = seconds;
    }
  }
  read_thermal(paths_.thermal_dir, sample_.temperature_c);

  if (read_text_file(paths_.npu_load, text)) {
    double util = 0.0;
    if (parse_npu_load(text, util)) {
      sample_.npu_util_percent = util;
    }
  }
  const uint64_t freq_hz = read_u64(paths_.npu_cur_freq);
  if (freq_hz > 0) {
    sample_.npu_freq_mhz = static_cast<double>(freq_hz) / 1'000'000.0;
  }

  if (read_text_file(paths_.proc_net_dev, text)) {
    uint64_t rx = 0;
    uint64_t tx = 0;
    if (parse_net_dev(text, rx, tx)) {
      if (have_net_ && now_ns > previous_net_ns_) {
        const double elapsed_s = static_cast<double>(now_ns - previous_net_ns_) / 1e9;
        if (elapsed_s > 0.0) {
          const double rx_delta = rx >= previous_rx_bytes_ ?
            static_cast<double>(rx - previous_rx_bytes_) : 0.0;
          const double tx_delta = tx >= previous_tx_bytes_ ?
            static_cast<double>(tx - previous_tx_bytes_) : 0.0;
          sample_.network_rx_bps = rx_delta * 8.0 / elapsed_s;
          sample_.network_tx_bps = tx_delta * 8.0 / elapsed_s;
        }
      }
      previous_rx_bytes_ = rx;
      previous_tx_bytes_ = tx;
      previous_net_ns_ = now_ns;
      have_net_ = true;
    }
  }
}
}  // namespace robot_webrtc::control
