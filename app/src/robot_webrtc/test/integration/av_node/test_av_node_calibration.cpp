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
#include <gtest/gtest.h>

#include <fcntl.h>
#include <signal.h>
#include <sys/types.h>
#include <sys/wait.h>
#include <unistd.h>

#include <chrono>
#include <filesystem>
#include <fstream>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <rclcpp/rclcpp.hpp>

namespace
{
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

std::string write_temp_yaml(const std::string & name, const std::string & content)
{
  const std::filesystem::path path =
    std::filesystem::temp_directory_path() / ("robot_webrtc_" + name);
  std::ofstream file(path);
  file << content;
  file.close();
  return path.string();
}

pid_t spawn_av_node(
  const std::string & executable, const std::vector<std::string> & extra_args)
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
    "-p", "eis_imu_device:=/tmp/robot_webrtc_no_such_i2c",
  };
  args.insert(args.end(), extra_args.begin(), extra_args.end());
  std::vector<char *> argv;
  argv.reserve(args.size() + 1);
  for (std::string & arg : args) {
    argv.push_back(arg.data());
  }
  argv.push_back(nullptr);
  execv(executable.c_str(), argv.data());
  _exit(127);
}

void stop_child(pid_t child)
{
  if (child <= 0) {
    return;
  }
  kill(child, SIGTERM);
  int child_status = 0;
  for (int attempt = 0; attempt < 100; ++attempt) {
    if (waitpid(child, &child_status, WNOHANG) == child) {
      return;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  kill(child, SIGKILL);
  waitpid(child, &child_status, 0);
}
}  // namespace

TEST(AvNodeCalibrationMode, LoadsCalibrationYamlAndPublishesVersion)
{
  const std::string executable =
    executable_directory() + "/robot_webrtc_av";
  ASSERT_TRUE(std::filesystem::exists(executable)) << executable;
  const std::string calibration_path = write_temp_yaml(
    "calibration_test.yaml",
    "schema_version: robot-calibration-v1\n"
    "calibration_version: \"cal-test-v1\"\n"
    "camera:\n"
    "  width: 1920\n"
    "  height: 1080\n"
    "  stabilized_width: 1536\n"
    "  stabilized_height: 864\n"
    "  K: [1000.0, 0.0, 960.0, 0.0, 1000.0, 540.0, 0.0, 0.0, 1.0]\n"
    "  D: [0.01, -0.02, 0.0, 0.0, 0.0]\n"
    "timing:\n"
    "  exposure_time_path: unavailable to unprivileged AV user\n");
  const std::string lock_path = "/tmp/robot_webrtc_av_calibration_test.lock";

  rclcpp::init(0, nullptr);
  auto node = std::make_shared<rclcpp::Node>("av_calibration_contract_test");
  std::mutex mutex;
  std::map<std::string, std::string> values;
  bool got_status = false;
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
          values[kv.key] = kv.value;
        }
      }
    });

  const pid_t child = spawn_av_node(executable, {
    "-p", "calibration_mode:=true",
    "-p", "calibration_file:=" + calibration_path,
    "-p", "device_lock_file:=" + lock_path,
  });
  ASSERT_GT(child, 0);
  const auto deadline =
    std::chrono::steady_clock::now() + std::chrono::seconds(15);
  while (std::chrono::steady_clock::now() < deadline) {
    rclcpp::spin_some(node);
    {
      std::lock_guard<std::mutex> lock(mutex);
      if (got_status) {
        break;
      }
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  stop_child(child);
  rclcpp::shutdown();

  ASSERT_TRUE(got_status) << "no /diagnostics from calibration AV node";
  EXPECT_EQ(values["calibration.mode"], "true");
  EXPECT_EQ(values["calibration.file"], calibration_path);
  EXPECT_EQ(values["calibration.loaded"], "true");
  EXPECT_EQ(values["calibration.version"], "cal-test-v1");
  EXPECT_EQ(values["calibration.complete"], "false");
  EXPECT_NE(values["calibration.missing_fields"].find("K_stab"), std::string::npos);
  EXPECT_EQ(values["calibration.imu_debug_topic"], "/robot_webrtc/av/imu_debug");
}

TEST(AvNodeCalibrationMode, RejectsSecondAvProcessWithDeviceLock)
{
  const std::string executable =
    executable_directory() + "/robot_webrtc_av";
  ASSERT_TRUE(std::filesystem::exists(executable)) << executable;
  const std::string lock_path = "/tmp/robot_webrtc_av_lock_test.lock";
  std::filesystem::remove(lock_path);
  rclcpp::init(0, nullptr);
  auto node = std::make_shared<rclcpp::Node>("av_lock_contract_test");
  std::mutex mutex;
  bool got_status = false;
  auto diag_sub =
    node->create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
    "/diagnostics", rclcpp::QoS(10),
    [&](diagnostic_msgs::msg::DiagnosticArray::SharedPtr message) {
      for (const auto & status : message->status) {
        if (status.name == "robot_webrtc_av") {
          std::lock_guard<std::mutex> lock(mutex);
          got_status = true;
        }
      }
    });
  const pid_t first = spawn_av_node(executable, {
    "-p", "device_lock_file:=" + lock_path,
  });
  ASSERT_GT(first, 0);
  const auto deadline =
    std::chrono::steady_clock::now() + std::chrono::seconds(15);
  while (std::chrono::steady_clock::now() < deadline) {
    rclcpp::spin_some(node);
    {
      std::lock_guard<std::mutex> lock(mutex);
      if (got_status) {
        break;
      }
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  ASSERT_TRUE(got_status) << "first AV node did not start";
  const pid_t second = spawn_av_node(executable, {
    "-p", "device_lock_file:=" + lock_path,
  });
  ASSERT_GT(second, 0);
  int second_status = 0;
  bool second_exited = false;
  const auto exit_deadline =
    std::chrono::steady_clock::now() + std::chrono::seconds(10);
  while (std::chrono::steady_clock::now() < exit_deadline) {
    if (waitpid(second, &second_status, WNOHANG) == second) {
      second_exited = true;
      break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  if (!second_exited) {
    kill(second, SIGKILL);
    waitpid(second, &second_status, 0);
  }
  stop_child(first);
  rclcpp::shutdown();
  ASSERT_TRUE(second_exited) << "second AV node ignored the device lock";
  EXPECT_FALSE(WIFEXITED(second_status) && WEXITSTATUS(second_status) == 0);
}
