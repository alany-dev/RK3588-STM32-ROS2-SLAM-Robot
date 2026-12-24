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

#include <unistd.h>

#include <cstdint>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

#include "robot_webrtc/control/telemetry/board_health.hpp"

namespace
{
using robot_webrtc::control::BoardHealthCollector;
using robot_webrtc::control::BoardHealthPaths;
using robot_webrtc::control::CpuTimes;
using robot_webrtc::control::cpu_usage_percent;
using robot_webrtc::control::parse_meminfo;
using robot_webrtc::control::parse_net_dev;
using robot_webrtc::control::parse_npu_load;
using robot_webrtc::control::parse_proc_stat;
using robot_webrtc::control::parse_thermal_temp;
using robot_webrtc::control::parse_uptime;

void write_file(const std::string & path, const std::string & text)
{
  std::ofstream output(path);
  ASSERT_TRUE(output.is_open()) << path;
  output << text;
}

TEST(BoardHealthTest, ParsesProcAndSysfsFormats)
{
  CpuTimes aggregate;
  std::vector<CpuTimes> cores;
  ASSERT_TRUE(
    parse_proc_stat(
      "cpu  100 0 0 50 0 0 0 0 0 0\n"
      "cpu0 50 0 0 25 0 0 0 0 0 0\n"
      "cpu1 50 0 0 25 0 0 0 0 0 0\n",
      aggregate, cores));
  EXPECT_EQ(aggregate.total, 150u);
  EXPECT_EQ(aggregate.idle, 50u);
  ASSERT_EQ(cores.size(), 2u);
  EXPECT_EQ(cores[0].total, 75u);
  EXPECT_DOUBLE_EQ(cpu_usage_percent(CpuTimes{100, 50}, CpuTimes{200, 60}), 90.0);
  EXPECT_DOUBLE_EQ(cpu_usage_percent(CpuTimes{100, 50}, CpuTimes{100, 50}), 0.0);

  double used_mb = 0.0;
  double total_mb = 0.0;
  ASSERT_TRUE(
    parse_meminfo(
      "MemTotal:       4096000 kB\nMemAvailable:   1024000 kB\n",
      used_mb, total_mb));
  EXPECT_DOUBLE_EQ(total_mb, 4000.0);
  EXPECT_DOUBLE_EQ(used_mb, 3000.0);

  uint64_t rx = 0;
  uint64_t tx = 0;
  ASSERT_TRUE(
    parse_net_dev(
      "Inter-|   Receive                                                |  Transmit\n"
      " face |bytes    packets errs drop fifo frame compressed multicast|"
      "bytes    packets errs drop fifo colls carrier compressed\n"
      "  eth0: 1000 10 0 0 0 0 0 0 2000 20 0 0 0 0 0 0\n"
      "    lo: 999 1 0 0 0 0 0 0 888 1 0 0 0 0 0 0\n",
      rx, tx));
  EXPECT_EQ(rx, 1000u);
  EXPECT_EQ(tx, 2000u);

  double seconds = 0.0;
  ASSERT_TRUE(parse_uptime("1234.56 100.0\n", seconds));
  EXPECT_DOUBLE_EQ(seconds, 1234.56);
  double celsius = 0.0;
  ASSERT_TRUE(parse_thermal_temp("45000\n", celsius));
  EXPECT_DOUBLE_EQ(celsius, 45.0);
  double util = 0.0;
  ASSERT_TRUE(parse_npu_load("NPU load: Core0: 12%, Core1: 30%, Core2: 0%,", util));
  EXPECT_DOUBLE_EQ(util, 14.0);
  ASSERT_TRUE(parse_npu_load("50@1000000000Hz", util));
  EXPECT_DOUBLE_EQ(util, 50.0);
}

TEST(BoardHealthTest, CollectorSamplesDeltasFromInjectedPaths)
{
  const std::filesystem::path root =
    std::filesystem::temp_directory_path() /
    ("robot_webrtc_health_" + std::to_string(static_cast<int64_t>(getpid())));
  std::filesystem::create_directories(root / "thermal_zone0");
  write_file(
    (root / "stat").string(),
    "cpu  100 0 0 50 0 0 0 0 0 0\n"
    "cpu0 50 0 0 25 0 0 0 0 0 0\n"
    "cpu1 50 0 0 25 0 0 0 0 0 0\n");
  write_file(
    (root / "meminfo").string(),
    "MemTotal:       4096000 kB\nMemAvailable:   1024000 kB\n");
  write_file(
    (root / "net_dev").string(),
    "  eth0: 1000 10 0 0 0 0 0 0 2000 20 0 0 0 0 0 0\n");
  write_file((root / "uptime").string(), "1234.56 100.0\n");
  write_file((root / "thermal_zone0" / "temp").string(), "45000\n");
  write_file((root / "npu_load").string(), "NPU load: Core0: 12%, Core1: 30%,");
  write_file((root / "npu_freq").string(), "1000000000\n");

  BoardHealthPaths paths;
  paths.proc_stat = (root / "stat").string();
  paths.proc_meminfo = (root / "meminfo").string();
  paths.proc_net_dev = (root / "net_dev").string();
  paths.proc_uptime = (root / "uptime").string();
  paths.thermal_dir = (root / "thermal_zone0").parent_path().string();
  paths.npu_load = (root / "npu_load").string();
  paths.npu_cur_freq = (root / "npu_freq").string();
  BoardHealthCollector collector(paths);
  collector.sample(0);
  EXPECT_DOUBLE_EQ(collector.sample_data().cpu_avg_percent, 0.0);
  EXPECT_DOUBLE_EQ(collector.sample_data().network_rx_bps, 0.0);
  EXPECT_DOUBLE_EQ(collector.sample_data().memory_used_mb, 3000.0);
  EXPECT_DOUBLE_EQ(collector.sample_data().uptime_s, 1234.56);
  ASSERT_EQ(collector.sample_data().temperature_c.size(), 1u);
  EXPECT_DOUBLE_EQ(collector.sample_data().temperature_c[0], 45.0);
  EXPECT_DOUBLE_EQ(collector.sample_data().npu_util_percent, 21.0);
  EXPECT_DOUBLE_EQ(collector.sample_data().npu_freq_mhz, 1000.0);

  write_file(
    (root / "stat").string(),
    "cpu  200 0 0 60 0 0 0 0 0 0\n"
    "cpu0 100 0 0 30 0 0 0 0 0 0\n"
    "cpu1 100 0 0 30 0 0 0 0 0 0\n");
  write_file(
    (root / "net_dev").string(),
    "  eth0: 2000 10 0 0 0 0 0 0 4000 20 0 0 0 0 0 0\n");
  collector.sample(1'000'000'000LL);
  // total delta 110, idle delta 10 -> 90.909...%
  EXPECT_NEAR(collector.sample_data().cpu_avg_percent, 90.909, 0.01);
  ASSERT_EQ(collector.sample_data().cpu_per_core.size(), 2u);
  EXPECT_NEAR(collector.sample_data().cpu_per_core[0], 90.909, 0.01);
  EXPECT_DOUBLE_EQ(collector.sample_data().network_rx_bps, 8000.0);
  EXPECT_DOUBLE_EQ(collector.sample_data().network_tx_bps, 16000.0);

  std::filesystem::remove_all(root);
}
}  // namespace
