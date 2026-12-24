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
#include <string>
#include <vector>

// Board health sampled from /proc and /sys (CPU, memory, thermal, network,
// uptime, NPU where the RK3588 devfreq/debugfs nodes exist).  The collector is
// ROS-free and its parsers are exposed so unit tests can feed synthetic text
// without depending on the host's /proc layout.
namespace robot_webrtc::control
{
struct BoardHealthPaths
{
  std::string proc_stat = "/proc/stat";
  std::string proc_meminfo = "/proc/meminfo";
  std::string proc_net_dev = "/proc/net/dev";
  std::string proc_uptime = "/proc/uptime";
  std::string thermal_dir = "/sys/class/thermal";
  std::string npu_load = "/sys/kernel/debug/rknpu/load";
  std::string npu_cur_freq = "/sys/class/devfreq/fdab0000.npu/cur_freq";
};

struct CpuTimes
{
  uint64_t total = 0;
  uint64_t idle = 0;
};

struct BoardHealthSample
{
  double cpu_avg_percent = 0.0;
  std::vector<double> cpu_per_core;
  double npu_util_percent = 0.0;
  double npu_freq_mhz = 0.0;
  double memory_used_mb = 0.0;
  double memory_total_mb = 0.0;
  std::vector<double> temperature_c;
  double network_rx_bps = 0.0;
  double network_tx_bps = 0.0;
  double uptime_s = 0.0;
};

bool parse_proc_stat(
  const std::string & text, CpuTimes & aggregate, std::vector<CpuTimes> & per_core);
double cpu_usage_percent(const CpuTimes & previous, const CpuTimes & current);
bool parse_meminfo(const std::string & text, double & used_mb, double & total_mb);
bool parse_net_dev(const std::string & text, uint64_t & rx_bytes, uint64_t & tx_bytes);
bool parse_uptime(const std::string & text, double & seconds);
bool parse_thermal_temp(const std::string & text, double & celsius);
bool parse_npu_load(const std::string & text, double & util_percent);

class BoardHealthCollector
{
public:
  explicit BoardHealthCollector(BoardHealthPaths paths = BoardHealthPaths());

  // Samples /proc and /sys; CPU and network rates are deltas since the
  // previous call, so the first sample reports 0 for those two.
  void sample(int64_t now_ns);
  const BoardHealthSample & sample_data() const {return sample_;}

private:
  BoardHealthPaths paths_;
  BoardHealthSample sample_;
  bool have_cpu_ = false;
  CpuTimes previous_cpu_;
  std::vector<CpuTimes> previous_cores_;
  bool have_net_ = false;
  uint64_t previous_rx_bytes_ = 0;
  uint64_t previous_tx_bytes_ = 0;
  int64_t previous_net_ns_ = 0;
};
}  // namespace robot_webrtc::control
