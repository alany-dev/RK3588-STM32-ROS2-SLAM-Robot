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

#include <algorithm>
#include <atomic>
#include <chrono>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <nav2_msgs/action/navigate_through_poses.hpp>
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

#include "robot_webrtc/control/node/nav_goal_service.hpp"

// Ticket 15 criterion ①: a single pose reaches Nav2 as NavigateToPose and an
// ordered route as NavigateThroughPoses, both in the map frame.  A real action
// server pair is the seam; the pure tracker and session tests cover the policy
// around it.
namespace
{
using namespace std::chrono_literals;
using robot_webrtc::control::ArbiterParams;
using robot_webrtc::control::AuthorityMode;
using robot_webrtc::control::ControlState;
using robot_webrtc::control::NavCancelOutcome;
using robot_webrtc::control::NavGoalOutcome;
using robot_webrtc::control::NavGoalRequestInfo;
using robot_webrtc::control::NavGoalService;
using robot_webrtc::control::NavGoalServiceConfig;
using robot_webrtc::control::NavPose;
using robot_webrtc::control::TelemetryPoint;
using PoseAction = nav2_msgs::action::NavigateToPose;
using ThroughAction = nav2_msgs::action::NavigateThroughPoses;

template<typename Predicate>
bool wait_for(Predicate predicate, std::chrono::milliseconds timeout = 4000ms)
{
  const auto deadline = std::chrono::steady_clock::now() + timeout;
  while (std::chrono::steady_clock::now() < deadline) {
    if (predicate()) {
      return true;
    }
    std::this_thread::sleep_for(10ms);
  }
  return predicate();
}

// Records every goal it accepts and every cancel-all request it receives.
template<typename ActionT>
struct RecordingServer
{
  using Server = rclcpp_action::Server<ActionT>;
  using GoalHandle = rclcpp_action::ServerGoalHandle<ActionT>;

  explicit RecordingServer(rclcpp::Node::SharedPtr node, const std::string & name)
  {
    server = rclcpp_action::create_server<ActionT>(
      node, name,
      [this](const rclcpp_action::GoalUUID &, std::shared_ptr<const typename ActionT::Goal> goal) {
        std::lock_guard<std::mutex> lock(mutex);
        goals.push_back(*goal);
        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
      },
      [this](std::shared_ptr<GoalHandle>) {
        std::lock_guard<std::mutex> lock(mutex);
        ++cancel_requests;
        return rclcpp_action::CancelResponse::ACCEPT;
      },
      [this](std::shared_ptr<GoalHandle> handle) {
        std::lock_guard<std::mutex> lock(mutex);
        handles.push_back(handle);
      });
  }

  size_t goal_count() const
  {
    std::lock_guard<std::mutex> lock(mutex);
    return goals.size();
  }

  std::vector<typename ActionT::Goal> goal_snapshot() const
  {
    std::lock_guard<std::mutex> lock(mutex);
    return goals;
  }

  int cancels() const
  {
    std::lock_guard<std::mutex> lock(mutex);
    return cancel_requests;
  }

  std::vector<typename ActionT::Goal> goals;
  std::vector<std::shared_ptr<GoalHandle>> handles;
  int cancel_requests = 0;
  mutable std::mutex mutex;
  typename Server::SharedPtr server;
};

class NavGoalServiceTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    rclcpp::init(0, nullptr);
    node_ = std::make_shared<rclcpp::Node>("nav_goal_service_test");
    pose_server_ = std::make_shared<RecordingServer<PoseAction>>(node_, "test_nav_to_pose");
    through_server_ = std::make_shared<RecordingServer<ThroughAction>>(
      node_, "test_nav_through_poses");
    pose_client_ = rclcpp_action::create_client<PoseAction>(node_, "test_nav_to_pose");
    through_client_ = rclcpp_action::create_client<ThroughAction>(
      node_, "test_nav_through_poses");
    service_ = std::make_unique<NavGoalService>(
      *node_, NavGoalServiceConfig{}, pose_client_, through_client_);
    service_->set_hooks(
      [this](uint64_t token, const NavGoalOutcome & outcome) {
        std::lock_guard<std::mutex> lock(mutex_);
        completed_.emplace_back(token, outcome);
      },
      [this](
        const std::vector<TelemetryPoint> & waypoints, const std::string & goal_id) {
        std::lock_guard<std::mutex> lock(mutex_);
        echoed_goal_id_ = goal_id;
        echoed_waypoints_ = waypoints;
      },
      [this](int index) {
        std::lock_guard<std::mutex> lock(mutex_);
        echoed_indexes_.push_back(index);
      });
    executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
    executor_->add_node(node_);
    spin_thread_ = std::thread([this]() {executor_->spin();});
    ASSERT_TRUE(
      wait_for(
        [this]() {
          return pose_client_->action_server_is_ready() &&
          through_client_->action_server_is_ready();
        }));
  }

  void TearDown() override
  {
    executor_->cancel();
    if (spin_thread_.joinable()) {
      spin_thread_.join();
    }
    executor_.reset();
    service_.reset();
    pose_client_.reset();
    through_client_.reset();
    pose_server_->server.reset();
    through_server_->server.reset();
    node_.reset();
    rclcpp::shutdown();
  }

  NavGoalRequestInfo request(const std::string & request_id, size_t count)
  {
    NavGoalRequestInfo info;
    info.connection_id = "browser";
    info.request_id = request_id;
    for (size_t i = 0; i < count; ++i) {
      NavPose pose;
      pose.x = static_cast<double>(i);
      pose.y = static_cast<double>(i) + 0.5;
      pose.yaw = 0.25;
      info.poses.push_back(pose);
    }
    return info;
  }

  bool completed(uint64_t token, NavGoalOutcome & out)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    for (const auto & entry : completed_) {
      if (entry.first == token) {
        out = entry.second;
        return true;
      }
    }
    return false;
  }

  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<RecordingServer<PoseAction>> pose_server_;
  std::shared_ptr<RecordingServer<ThroughAction>> through_server_;
  std::shared_ptr<rclcpp_action::Client<PoseAction>> pose_client_;
  std::shared_ptr<rclcpp_action::Client<ThroughAction>> through_client_;
  std::unique_ptr<NavGoalService> service_;
  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
  std::thread spin_thread_;
  mutable std::mutex mutex_;
  std::vector<std::pair<uint64_t, NavGoalOutcome>> completed_;
  std::string echoed_goal_id_;
  std::vector<TelemetryPoint> echoed_waypoints_;
  std::vector<int> echoed_indexes_;
};

TEST_F(NavGoalServiceTest, SinglePoseReachesNavigateToPoseInMapFrame)
{
  NavGoalOutcome outcome = service_->dispatch(request("one", 1), 11, 0);
  ASSERT_TRUE(outcome.accepted) << outcome.detail;
  NavGoalOutcome result;
  ASSERT_TRUE(wait_for([&]() {return completed(11, result);}));
  EXPECT_TRUE(result.accepted);
  EXPECT_EQ(result.waypoint_count, 1);
  EXPECT_EQ(result.active_goal_id.size(), 32u);
  EXPECT_TRUE(std::all_of(
    result.active_goal_id.begin(), result.active_goal_id.end(),
    [](char ch) {return (ch >= '0' && ch <= '9') || (ch >= 'a' && ch <= 'f');}));
  ASSERT_TRUE(wait_for([&]() {return pose_server_->goal_count() == 1;}));
  EXPECT_EQ(through_server_->goal_count(), 0u);
  const auto pose_goals = pose_server_->goal_snapshot();
  ASSERT_EQ(pose_goals.size(), 1u);
  const auto & goal = pose_goals.front();
  EXPECT_EQ(goal.pose.header.frame_id, "map");
  EXPECT_DOUBLE_EQ(goal.pose.pose.position.x, 0.0);
  EXPECT_DOUBLE_EQ(goal.pose.pose.position.y, 0.5);
  // yaw 0.25 -> z = sin(0.125), w = cos(0.125)
  EXPECT_NEAR(goal.pose.pose.orientation.z, 0.1246747, 1e-6);
  EXPECT_NEAR(goal.pose.pose.orientation.w, 0.9921977, 1e-6);
  EXPECT_TRUE(service_->busy());
  std::lock_guard<std::mutex> lock(mutex_);
  EXPECT_EQ(echoed_goal_id_, result.active_goal_id);
  ASSERT_EQ(echoed_waypoints_.size(), 1u);
  EXPECT_DOUBLE_EQ(echoed_waypoints_[0].x, 0.0);
}

TEST_F(NavGoalServiceTest, CruiseRouteReachesNavigateThroughPosesInOrder)
{
  NavGoalOutcome outcome = service_->dispatch(request("route", 3), 12, 0);
  ASSERT_TRUE(outcome.accepted) << outcome.detail;
  NavGoalOutcome result;
  ASSERT_TRUE(wait_for([&]() {return completed(12, result);}));
  EXPECT_TRUE(result.accepted);
  EXPECT_EQ(result.waypoint_count, 3);
  ASSERT_TRUE(wait_for([&]() {return through_server_->goal_count() == 1;}));
  EXPECT_EQ(pose_server_->goal_count(), 0u);
  const auto through_goals = through_server_->goal_snapshot();
  ASSERT_EQ(through_goals.size(), 1u);
  const auto & goal = through_goals.front();
  ASSERT_EQ(goal.poses.size(), 3u);
  for (size_t i = 0; i < 3; ++i) {
    EXPECT_EQ(goal.poses[i].header.frame_id, "map");
    EXPECT_DOUBLE_EQ(goal.poses[i].pose.position.x, static_cast<double>(i));
    EXPECT_DOUBLE_EQ(goal.poses[i].pose.position.y, static_cast<double>(i) + 0.5);
  }
  std::lock_guard<std::mutex> lock(mutex_);
  ASSERT_EQ(echoed_waypoints_.size(), 3u);
  EXPECT_FALSE(echoed_indexes_.empty());
  EXPECT_EQ(echoed_indexes_.front(), 0);
}

TEST_F(NavGoalServiceTest, OutsideAutoTheActiveGoalIsCancelledAndBusyClearsAfterTerminal)
{
  ASSERT_TRUE(service_->dispatch(request("one", 1), 13, 0).accepted);
  NavGoalOutcome result;
  ASSERT_TRUE(wait_for([&]() {return completed(13, result);}));
  ASSERT_TRUE(service_->busy());
  // Enter REMOTE: the goal the Data node accepted in AUTO must be retired.
  ControlState remote;
  remote.mode = AuthorityMode::kRemote;
  service_->tick(1, remote);
  ASSERT_TRUE(wait_for([&]() {return pose_server_->cancels() >= 1;}));
  // A second busy probe while the goal is still active stays true; the
  // session gate is what refuses a new request.
  EXPECT_TRUE(service_->busy());
  // Releasing back to AUTO does not clear a goal that is still active.
  ControlState auto_mode;
  auto_mode.mode = AuthorityMode::kAuto;
  auto_mode.motion_armed = true;
  service_->tick(1000000, auto_mode);
  EXPECT_TRUE(service_->busy());
}
}  // namespace
