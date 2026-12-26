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
#include "robot_webrtc/control/node/nav_goal_service.hpp"

#include <cmath>
#include <utility>

#include <action_msgs/msg/goal_status.hpp>

namespace robot_webrtc::control
{
namespace
{
constexpr const char * kIdleState = "idle";

const char * status_name(uint8_t status)
{
  switch (status) {
    case action_msgs::msg::GoalStatus::STATUS_ACCEPTED: return "accepted";
    case action_msgs::msg::GoalStatus::STATUS_EXECUTING: return "executing";
    case action_msgs::msg::GoalStatus::STATUS_CANCELING: return "canceling";
    case action_msgs::msg::GoalStatus::STATUS_SUCCEEDED: return "succeeded";
    case action_msgs::msg::GoalStatus::STATUS_CANCELED: return "canceled";
    case action_msgs::msg::GoalStatus::STATUS_ABORTED: return "aborted";
    default: return "unknown";
  }
}

bool is_active_status(uint8_t status)
{
  return status == action_msgs::msg::GoalStatus::STATUS_ACCEPTED ||
         status == action_msgs::msg::GoalStatus::STATUS_EXECUTING ||
         status == action_msgs::msg::GoalStatus::STATUS_CANCELING;
}

int64_t stamp_ns(const builtin_interfaces::msg::Time & stamp)
{
  return static_cast<int64_t>(stamp.sec) * 1'000'000'000LL +
         static_cast<int64_t>(stamp.nanosec);
}

geometry_msgs::msg::Quaternion quaternion_from_yaw(double yaw)
{
  geometry_msgs::msg::Quaternion quaternion;
  quaternion.z = std::sin(yaw / 2.0);
  quaternion.w = std::cos(yaw / 2.0);
  return quaternion;
}

// Goal UUIDs are 16 arbitrary bytes internally, but control JSON is UTF-8 text:
// emitting the raw bytes makes the browser drop the nav_goal_result message.
// Use the same lowercase 32-character hex form as telemetry-state.nav.goal_id.
std::string goal_id_hex(const std::string & raw)
{
  static const char * hex = "0123456789abcdef";
  std::string out;
  out.reserve(raw.size() * 2);
  for (const unsigned char byte : raw) {
    out.push_back(hex[(byte >> 4) & 0xF]);
    out.push_back(hex[byte & 0xF]);
  }
  return out;
}
}  // namespace

NavGoalService::NavGoalService(
  rclcpp::Node & node, const NavGoalServiceConfig & config,
  std::shared_ptr<NavigateClient> navigate_client,
  std::shared_ptr<NavigateThroughClient> through_client)
: node_(node),
  config_(config),
  navigate_client_(std::move(navigate_client)),
  through_client_(std::move(through_client))
{
  const NavGoalServiceConfig defaults;
  if (!std::isfinite(config_.action_response_timeout_s) ||
    config_.action_response_timeout_s <= 0.0)
  {
    config_.action_response_timeout_s = defaults.action_response_timeout_s;
  }
  if (!std::isfinite(config_.retire_repeat_s) || config_.retire_repeat_s <= 0.0) {
    config_.retire_repeat_s = defaults.retire_repeat_s;
  }
  if (!std::isfinite(config_.pending_grace_s) || config_.pending_grace_s <= 0.0) {
    config_.pending_grace_s = defaults.pending_grace_s;
  }
  if (config_.frame_id.empty()) {
    config_.frame_id = defaults.frame_id;
  }
}

void NavGoalService::set_hooks(CompleteFn complete, EchoFn echo, IndexFn index)
{
  complete_ = std::move(complete);
  echo_ = std::move(echo);
  index_ = std::move(index);
}

void NavGoalService::complete(uint64_t token, const NavGoalOutcome & outcome)
{
  if (complete_) {
    complete_(token, outcome);
  }
}

void NavGoalService::observe_status(
  NavCancelTracker::Action action, const action_msgs::msg::GoalStatusArray & message)
{
  std::vector<NavGoalStatusRecord> records;
  records.reserve(message.status_list.size());
  bool current_terminal = false;
  for (const auto & status : message.status_list) {
    NavGoalStatusRecord record;
    record.goal_id = std::string(
      status.goal_info.goal_id.uuid.begin(), status.goal_info.goal_id.uuid.end());
    record.active = is_active_status(status.status);
    record.stamp_ns = stamp_ns(status.goal_info.stamp);
    records.push_back(record);
    if (!record.goal_id.empty() && record.goal_id == current_goal_id_) {
      current_state_ = status_name(status.status);
      current_terminal = !record.active;
    }
  }
  tracker_.update_action_status(action, records);
  const std::string active = tracker_.newest_active_goal_id();
  if (active.empty()) {
    // The goal retired (succeeded/canceled/aborted): keep the terminal state
    // visible until the next goal, but stop claiming it is active.
    if (!current_terminal) {
      current_state_ = kIdleState;
    }
    current_goal_id_.clear();
    route_goal_id_.clear();
    route_poses_.clear();
    route_index_ = 0;
    return;
  }
  if (active != current_goal_id_) {
    current_goal_id_ = active;
    current_state_ = "accepted";
  }
}

void NavGoalService::note_goal_pose(int64_t now_ns)
{
  tracker_.rviz_goal_pending(now_ns);
}

bool NavGoalService::busy() const
{
  return tracker_.has_active_goal() || !pending_.empty();
}

NavGoalOutcome NavGoalService::dispatch(
  const NavGoalRequestInfo & request, uint64_t token, int64_t now_ns)
{
  NavGoalOutcome outcome;
  outcome.waypoint_count = static_cast<int>(request.poses.size());
  outcome.nav_state = current_state_;
  const bool through = request.poses.size() > 1;
  if (through && !through_client_) {
    outcome.reason = "invalid_state";
    outcome.detail = "navigate_through_poses is not available on this robot";
    return outcome;
  }
  if (!through && !navigate_client_) {
    outcome.reason = "invalid_state";
    outcome.detail = "navigate_to_pose is not available on this robot";
    return outcome;
  }
  // A request whose action server is not up would otherwise wait for the whole
  // response deadline; report the refusal in the paired result instead.
  const bool ready = through ? through_client_->action_server_is_ready() :
    navigate_client_->action_server_is_ready();
  if (!ready) {
    outcome.reason = "invalid_state";
    outcome.detail = "the Nav2 action server is not available";
    return outcome;
  }

  Pending pending;
  pending.request_id = request.request_id;
  pending.waypoint_count = static_cast<int>(request.poses.size());
  pending.deadline_ns =
    now_ns + static_cast<int64_t>(config_.action_response_timeout_s * 1e9);
  pending_[token] = pending;
  route_poses_ = request.poses;
  route_index_ = 0;

  // The action server answered the goal request: this is the moment the paired
  // `nav_goal_result` becomes true, so it is sent from here rather than from the
  // next tick.
  auto on_goal_response =
    [this, token, through](const auto & goal_handle) {
      const auto entry = pending_.find(token);
      if (entry == pending_.end()) {
        return;
      }
      const int waypoint_count = entry->second.waypoint_count;
      pending_.erase(entry);
      NavGoalOutcome result;
      result.waypoint_count = waypoint_count;
      if (!goal_handle) {
        result.accepted = false;
        result.reason = "invalid_state";
        result.detail = "Nav2 rejected the goal";
        result.nav_state = current_state_;
        complete(token, result);
        return;
      }
      const auto & uuid = goal_handle->get_goal_id();
      const std::string goal_id(uuid.begin(), uuid.end());
      const std::string wire_goal_id = goal_id_hex(goal_id);
      route_goal_id_ = goal_id;
      tracker_.web_goal_accepted(goal_id);
      current_goal_id_ = goal_id;
      current_state_ = "accepted";
      result.accepted = true;
      result.nav_state = current_state_;
      result.active_goal_id = wire_goal_id;
      if (echo_) {
        std::vector<TelemetryPoint> waypoints;
        waypoints.reserve(route_poses_.size());
        for (const NavPose & pose : route_poses_) {
          TelemetryPoint point;
          point.x = pose.x;
          point.y = pose.y;
          point.yaw = pose.yaw;
          waypoints.push_back(point);
        }
        echo_(waypoints, wire_goal_id);
      }
      if (through && index_) {
        index_(0);
      }
      complete(token, result);
    };

  // `NavigateThroughPoses` reports how many waypoints are left, which is the
  // current index the console highlights.  `NavigateToPose` feedback has no
  // waypoint count and leaves the index at 0.
  auto on_through_feedback =
    [this](const auto &, const std::shared_ptr<const NavigateThrough::Feedback> & feedback) {
      if (!feedback) {
        return;
      }
      const int remaining = feedback->number_of_poses_remaining;
      const int index = static_cast<int>(route_poses_.size()) - remaining;
      route_index_ = index < 0 ? 0 : index;
      if (index_) {
        index_(route_index_);
      }
    };

  auto on_result = [this](const auto & wrapped) {
      switch (wrapped.code) {
        case rclcpp_action::ResultCode::SUCCEEDED: current_state_ = "succeeded"; break;
        case rclcpp_action::ResultCode::CANCELED: current_state_ = "canceled"; break;
        case rclcpp_action::ResultCode::ABORTED: current_state_ = "aborted"; break;
        default: current_state_ = "unknown"; break;
      }
      const std::string goal_id(wrapped.goal_id.begin(), wrapped.goal_id.end());
      tracker_.mark_goal_terminal(goal_id);
      if (route_goal_id_ == goal_id) {
        route_goal_id_.clear();
        route_poses_.clear();
        route_index_ = 0;
      }
    };

  if (through) {
    NavigateThrough::Goal goal;
    goal.poses.reserve(request.poses.size());
    for (const NavPose & pose : request.poses) {
      geometry_msgs::msg::PoseStamped stamped;
      stamped.header.frame_id = config_.frame_id;
      stamped.header.stamp = node_.now();
      stamped.pose.position.x = pose.x;
      stamped.pose.position.y = pose.y;
      stamped.pose.orientation = quaternion_from_yaw(pose.yaw);
      goal.poses.push_back(std::move(stamped));
    }
    typename NavigateThroughClient::SendGoalOptions options;
    options.goal_response_callback = on_goal_response;
    options.feedback_callback = on_through_feedback;
    options.result_callback = on_result;
    try {
      through_client_->async_send_goal(goal, options);
    } catch (const std::exception & error) {
      pending_.erase(token);
      outcome.reason = "invalid_state";
      outcome.detail = std::string("Nav2 send failed: ") + error.what();
      return outcome;
    }
  } else {
    Navigate::Goal goal;
    const NavPose & pose = request.poses.front();
    goal.pose.header.frame_id = config_.frame_id;
    goal.pose.header.stamp = node_.now();
    goal.pose.pose.position.x = pose.x;
    goal.pose.pose.position.y = pose.y;
    goal.pose.pose.orientation = quaternion_from_yaw(pose.yaw);
    typename NavigateClient::SendGoalOptions options;
    options.goal_response_callback = on_goal_response;
    options.result_callback = on_result;
    try {
      navigate_client_->async_send_goal(goal, options);
    } catch (const std::exception & error) {
      pending_.erase(token);
      outcome.reason = "invalid_state";
      outcome.detail = std::string("Nav2 send failed: ") + error.what();
      return outcome;
    }
  }
  outcome.accepted = true;
  outcome.detail = "dispatched";
  return outcome;
}

NavCancelOutcome NavGoalService::cancel_now(int64_t now_ns)
{
  NavCancelOutcome outcome;
  outcome.nav_state = current_state_;
  outcome.active_goal_id = current_goal_id_.empty() ? std::string() : goal_id_hex(current_goal_id_);
  if (!navigate_client_ && !through_client_) {
    outcome.reason = "invalid_state";
    outcome.detail = "Nav2 is not available on this robot";
    return outcome;
  }
  if (!tracker_.has_active_goal()) {
    outcome.reason = "invalid_state";
    outcome.detail = "no active Nav2 goal";
    return outcome;
  }
  try {
    if (navigate_client_) {
      navigate_client_->async_cancel_all_goals();
    }
    if (through_client_) {
      through_client_->async_cancel_all_goals();
    }
  } catch (const std::exception & error) {
    outcome.reason = "invalid_state";
    outcome.detail = std::string("cancel failed: ") + error.what();
    return outcome;
  }
  current_state_ = "canceling";
  tracker_.cancel_issued(now_ns);
  outcome.accepted = true;
  outcome.nav_state = current_state_;
  outcome.detail = "canceling";
  return outcome;
}

void NavGoalService::tick(int64_t now_ns, const ControlState & state)
{
  tracker_.expire_pending(now_ns, static_cast<int64_t>(config_.pending_grace_s * 1e9));
  // Goals that appear while Nav2 does not hold authority are registered for
  // retirement; a goal that appeared during REMOTE stays registered after the
  // release, so returning to AUTO never resumes it.  An E-stop latch or a
  // disarmed motion state suspends Nav2 authority even in AUTO: the goal
  // source (Web or RViz) is cancelled rather than left to resume on re-arm.
  const bool nav2_authority = state.mode == AuthorityMode::kAuto &&
    !state.estop.latched && state.motion_armed;
  tracker_.note_authority(nav2_authority);
  for (auto entry = pending_.begin(); entry != pending_.end(); ) {
    const uint64_t entry_token = entry->first;
    if (now_ns < entry->second.deadline_ns) {
      ++entry;
      continue;
    }
    NavGoalOutcome outcome;
    outcome.accepted = false;
    outcome.reason = "timeout";
    outcome.detail = "the Nav2 action server did not answer";
    outcome.nav_state = current_state_;
    outcome.waypoint_count = entry->second.waypoint_count;
    entry = pending_.erase(entry);
    complete(entry_token, outcome);
  }
  issue_retire_cancel(now_ns);
}

void NavGoalService::issue_retire_cancel(int64_t now_ns)
{
  if (!tracker_.cancel_due(now_ns, static_cast<int64_t>(config_.retire_repeat_s * 1e9))) {
    return;
  }
  try {
    if (navigate_client_) {
      navigate_client_->async_cancel_all_goals();
    }
    if (through_client_) {
      through_client_->async_cancel_all_goals();
    }
  } catch (const std::exception & error) {
    RCLCPP_WARN(node_.get_logger(), "retiring a Nav2 goal failed: %s", error.what());
  }
  tracker_.cancel_issued(now_ns);
}
}  // namespace robot_webrtc::control
