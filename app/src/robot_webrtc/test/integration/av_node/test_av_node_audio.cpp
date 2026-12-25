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

#include <fcntl.h>
#include <signal.h>
#include <sys/types.h>
#include <sys/wait.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <filesystem>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

#include "robot_webrtc/common/json/json_object.hpp"

namespace
{
using robot_webrtc::common::JsonObject;
using robot_webrtc::common::JsonValue;

std::string executable_directory()
{
  std::vector<char> buffer(4096, 0);
  const ssize_t size = readlink(
    "/proc/self/exe", buffer.data(), buffer.size() - 1);
  if (size <= 0) {
    return std::string();
  }
  return std::filesystem::path(
    std::string(buffer.data(), static_cast<size_t>(size)))
         .parent_path().string();
}

pid_t spawn_av_node(const std::string & executable)
{
  const pid_t pid = fork();
  if (pid != 0) {
    return pid;
  }
  const int devnull = open("/dev/null", O_WRONLY);
  if (devnull >= 0) {
    dup2(devnull, STDOUT_FILENO);
    dup2(devnull, STDERR_FILENO);
    close(devnull);
  }
  std::vector<std::string> args = {
    executable,
    "--ros-args",
    "-p", "capture_enabled:=false",
    "-p", "encode_enabled:=false",
    "-p", "streaming:=false",
    "-p", "pose_enabled:=false",
    "-p", "audio_enabled:=false",
    "-p", "image_publish_fps:=0.0",
    // Non-default values check parameter plumbing and validation fallback:
    // a device that does not exist must not be opened when audio is off;
    // aec_delay_ms=-5 must warn and fall back to 81; volume 40% -> raw 176.
    "-p", "audio_device:=hw:9,9",
    "-p", "audio_aec_delay_ms:=-5",
    "-p", "audio_volume_percent:=40",
  };
  std::vector<char *> argv;
  argv.reserve(args.size() + 1);
  for (std::string & arg : args) {
    argv.push_back(arg.data());
  }
  argv.push_back(nullptr);
  execv(executable.c_str(), argv.data());
  _exit(127);
}

std::string get_string(const JsonObject & object, const char * key)
{
  JsonValue value;
  if (!object.get(key, value) || !value.is_string()) {
    return std::string();
  }
  return value.text;
}
}  // namespace

TEST(AvNodeAudioContract, PublishesAudioStateAndValidatedDiagnostics)
{
  const std::string executable =
    executable_directory() + "/robot_webrtc_av";
  ASSERT_TRUE(std::filesystem::exists(executable)) << executable;
  rclcpp::init(0, nullptr);
  auto node = std::make_shared<rclcpp::Node>("av_audio_contract_test");

  std::mutex mutex;
  bool got_state = false;
  std::string state_json;
  std::map<std::string, std::string> audio_values;
  bool got_status = false;
  auto state_sub = node->create_subscription<std_msgs::msg::String>(
    "/robot_webrtc/audio_state", rclcpp::QoS(10),
    [&](std_msgs::msg::String::SharedPtr message) {
      std::lock_guard<std::mutex> lock(mutex);
      state_json = message->data;
      got_state = true;
    });
  auto diag_sub =
    node->create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
    "/diagnostics", rclcpp::QoS(10),
    [&](diagnostic_msgs::msg::DiagnosticArray::SharedPtr message) {
      std::lock_guard<std::mutex> lock(mutex);
      for (const auto & status : message->status) {
        if (status.name != "robot_webrtc_av") {
          continue;
        }
        got_status = true;
        for (const auto & kv : status.values) {
          if (kv.key.rfind("audio.", 0) == 0) {
            audio_values[kv.key] = kv.value;
          }
        }
      }
    });

  const pid_t child = spawn_av_node(executable);
  ASSERT_GT(child, 0);
  const auto deadline =
    std::chrono::steady_clock::now() + std::chrono::seconds(15);
  while (std::chrono::steady_clock::now() < deadline) {
    rclcpp::spin_some(node);
    {
      std::lock_guard<std::mutex> lock(mutex);
      if (got_state && got_status) {
        break;
      }
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  kill(child, SIGTERM);
  int child_status = 0;
  bool reaped = false;
  for (int attempt = 0; attempt < 100; ++attempt) {
    if (waitpid(child, &child_status, WNOHANG) == child) {
      reaped = true;
      break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  if (!reaped) {
    kill(child, SIGKILL);
    waitpid(child, &child_status, 0);
  }
  rclcpp::shutdown();

  ASSERT_TRUE(got_state) << "no /robot_webrtc/audio_state from the AV node";
  JsonObject state;
  std::string parse_error;
  ASSERT_TRUE(
    state.parse(state_json.data(), state_json.size(), parse_error))
    << parse_error << " " << state_json;
  JsonValue value;
  ASSERT_TRUE(state.get("enabled", value));
  EXPECT_FALSE(value.boolean);
  ASSERT_TRUE(state.get("available", value));
  EXPECT_FALSE(value.boolean);
  ASSERT_TRUE(state.get("degraded", value));
  EXPECT_FALSE(value.boolean);
  ASSERT_TRUE(state.get("ptt_mode", value));
  EXPECT_TRUE(value.boolean);
  ASSERT_TRUE(state.get("volume", value));
  EXPECT_DOUBLE_EQ(value.number, 0.4);
  EXPECT_EQ(get_string(state, "device"), "hw:9,9");

  ASSERT_TRUE(got_status) << "no /diagnostics audio status from the AV node";
  EXPECT_EQ(audio_values["audio.enabled"], "false");
  EXPECT_EQ(audio_values["audio.available"], "false");
  EXPECT_EQ(audio_values["audio.degraded"], "false");
  EXPECT_EQ(audio_values["audio.device_requested"], "hw:9,9");
  EXPECT_EQ(audio_values["audio.aec_delay_ms"], "81");
  EXPECT_EQ(audio_values["audio.volume"], "0.4");
  EXPECT_EQ(audio_values["audio.volume_raw"], "176");
  EXPECT_EQ(audio_values["audio.period_ms"], "20");
  EXPECT_EQ(audio_values["audio.buffer_ms"], "80");
  EXPECT_EQ(audio_values["audio.ptt_active"], "false");
  EXPECT_EQ(audio_values["audio.mic_muted"], "false");
  EXPECT_EQ(audio_values["audio.speaker_muted"], "false");
  EXPECT_EQ(audio_values["audio.encoded_packets"], "0");
}
