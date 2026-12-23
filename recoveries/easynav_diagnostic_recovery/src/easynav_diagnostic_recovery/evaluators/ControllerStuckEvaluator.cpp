// Copyright 2026 Intelligent Robotics Lab
//
// This file is part of the project Easy Navigation (EasyNav in short)
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

/// \file
/// \brief Implementation of the ControllerStuckEvaluator class.

#include "easynav_diagnostic_recovery/evaluators/ControllerStuckEvaluator.hpp"

#include <cmath>
#include <string>

#include "crom/diagnostic_msgs/msg/key_value.hpp"

namespace easynav
{

using easynav_diagnostic_recovery::DiagnosticStatus;
using easynav_diagnostic_recovery::controller_command;
using easynav_diagnostic_recovery::control_owner;
using easynav_diagnostic_recovery::has_goals;
using easynav_diagnostic_recovery::paused;
using easynav_diagnostic_recovery::robot_pose;
using easynav_diagnostic_recovery::safety_channel;

void ControllerStuckEvaluator::on_initialize()
{
  linear_velocity_threshold_ = parameter("linear_velocity_threshold", linear_velocity_threshold_);
  progress_distance_threshold_ = parameter(
    "progress_distance_threshold", progress_distance_threshold_);
  stuck_time_threshold_ = parameter("stuck_time_threshold", stuck_time_threshold_);
}

void ControllerStuckEvaluator::update(NavState & nav_state)
{
  DiagnosticStatus status;
  status.name = get_plugin_name();
  status.hardware_id = "controller_stuck";
  status.level = DiagnosticStatus::OK;
  status.message = "making progress";

  // While paused the controller keeps commanding as if still navigating. Freezing the
  // reference would not be enough: the robot does not move while paused, so a frozen
  // reference would already be too old when the navigation resumes. It is re-armed in every
  // cycle: a full window of real non-progress is required again after resuming. The same
  // during a protective stop of the safety channel.
  const crom::Time now = this->now();
  const auto * pose = robot_pose(nav_state);

  const auto * channel = safety_channel(nav_state);
  const bool protective_stop = channel != nullptr && channel->protective_stop;
  if (paused(nav_state) || protective_stop) {
    status.message =
      protective_stop ? "protective stop by the safety channel" : "navigation paused";
    if (pose != nullptr) {
      const auto & position = pose->pose.pose.position;
      reference_position_ = {position.x, position.y};
    } else {
      reference_position_.reset();
    }
    reference_time_ = now;
    publish_diagnostic(nav_state, status);
    return;
  }

  // While a mitigation commands the robot this would diagnose the recovery itself as a new
  // failure. The reference is frozen: back under the controller, any real movement made by
  // the mitigation already counts as progress.
  if (control_owner(nav_state) != easynav_diagnostic_recovery::kControllerOwner) {
    status.message = "a recovery mitigation owns control_owner";
    publish_diagnostic(nav_state, status);
    return;
  }

  // A robot held back by a safety reflex from something real is not "stuck".
  for (const auto & reflex_status : diagnostics(nav_state)) {
    if (reflex_status.hardware_id == "safety_reflex" &&
      reflex_status.level != DiagnosticStatus::OK)
    {
      status.message = "a safety reflex is intervening";
      reference_position_.reset();  // A fresh window once it clears
      publish_diagnostic(nav_state, status);
      return;
    }
  }

  // Without an active goal, nothing was expected to make progress in the first place.
  if (!has_goals(nav_state)) {
    status.message = "no active goal";
    reference_position_.reset();
    publish_diagnostic(nav_state, status);
    return;
  }

  // The last command of the controller ("cmd_vel"), however old.
  const auto * command = controller_command(nav_state);
  if (command == nullptr) {
    status.message = "no cmd_vel yet";
    publish_diagnostic(nav_state, status);
    return;
  }

  const auto & cmd = *command;
  const double commanded_speed = std::hypot(cmd.twist.linear.x, cmd.twist.linear.y);
  if (commanded_speed < linear_velocity_threshold_) {
    status.message = "not commanded to move";
    reference_position_.reset();
    publish_diagnostic(nav_state, status);
    return;
  }

  if (pose == nullptr) {
    status.message = "no robot_pose yet";
    publish_diagnostic(nav_state, status);
    return;
  }

  const double x = pose->pose.pose.position.x;
  const double y = pose->pose.pose.position.y;

  if (!reference_position_.has_value()) {
    reference_position_ = {x, y};
    reference_time_ = now;
    publish_diagnostic(nav_state, status);
    return;
  }

  const double dx = x - reference_position_->first;
  const double dy = y - reference_position_->second;
  if (std::hypot(dx, dy) > progress_distance_threshold_) {
    reference_position_ = {x, y};
    reference_time_ = now;
    publish_diagnostic(nav_state, status);
    return;
  }

  // The time started again: the window starts now.
  if (now < reference_time_) {
    reference_time_ = now;
  }

  const double stuck_for = (now - reference_time_).seconds();
  if (stuck_for >= stuck_time_threshold_) {
    status.level = DiagnosticStatus::ERROR;
    status.message = "commanded to move but not making progress";

    crom::diagnostic_msgs::msg::KeyValue duration_kv;
    duration_kv.key = "stuck_duration";
    duration_kv.value = std::to_string(stuck_for);
    status.values.push_back(duration_kv);
  }

  publish_diagnostic(nav_state, status);
}

}  // namespace easynav

#include <pluginlib/class_list_macros.hpp>  // NOLINT

PLUGINLIB_EXPORT_CLASS(
  easynav::ControllerStuckEvaluator,
  easynav_diagnostic_recovery::RecoveryEvaluatorBase)
