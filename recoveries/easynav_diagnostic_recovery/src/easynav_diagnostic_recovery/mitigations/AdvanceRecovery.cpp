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

#include "easynav_diagnostic_recovery/mitigations/AdvanceRecovery.hpp"

#include <cmath>
#include <stdexcept>
#include <string>

#include "crom/rcl_interfaces/msg/log.hpp"

#include "easynav_common/TFInfo.hpp"
#include "easynav_common/Time.hpp"

namespace easynav
{

using easynav_diagnostic_recovery::DiagnosticStatus;
using easynav_diagnostic_recovery::RecoveryStatus;
using Log = crom::rcl_interfaces::msg::Log;

void AdvanceRecovery::on_initialize()
{
  advance_distance_ = parameter("advance_distance", advance_distance_);
  advance_speed_ = parameter("advance_speed", advance_speed_);
  escalate_after_ = parameter("escalate_after", escalate_after_);
  episode_gap_ = parameter("episode_gap", episode_gap_);
}

bool AdvanceRecovery::can_handle(const DiagnosticStatus & status) const
{
  return status.hardware_id == "controller_stuck" && status.level >= DiagnosticStatus::ERROR;
}

void AdvanceRecovery::on_start(NavState & nav_state)
{
  const crom::Time now = easynav_diagnostic_recovery::cycle_now();
  start_position_.reset();

  // A stored time later than now is of a time that started again: a new episode.
  const bool time_restarted = (episode_start_.has_value() && now < *episode_start_) ||
    (last_stop_time_.has_value() && now < *last_stop_time_);
  if (!episode_start_.has_value() || time_restarted ||
    (last_stop_time_.has_value() && (now - *last_stop_time_).seconds() > episode_gap_))
  {
    // The first activation, or so long since the last stop that this is another episode.
    episode_start_ = now;
  }

  const auto * pose = easynav_diagnostic_recovery::robot_pose(nav_state);
  if (pose == nullptr) {
    throw std::runtime_error("no robot pose: the advance cannot be measured");
  }
  const auto & position = pose->pose.pose.position;
  start_position_ = {position.x, position.y};

  report(
    nav_state, Log::WARN,
    "AdvanceRecovery [" + get_plugin_name() + "]: robot commanded to move but stuck, advancing " +
    std::to_string(advance_distance_) + " m");
}

RecoveryStatus AdvanceRecovery::on_cycle(NavState & nav_state)
{
  const auto * pose = easynav_diagnostic_recovery::robot_pose(nav_state);
  if (!start_position_.has_value() || !episode_start_.has_value() || pose == nullptr) {
    // It did not start: nothing to measure the advance from.
    stop_robot(nav_state);
    return RecoveryStatus::FAILED;
  }

  const crom::Time now = easynav_diagnostic_recovery::cycle_now();
  if (now < *episode_start_) {
    episode_start_ = now;  // The time started again: so does the episode.
  }
  if ((now - *episode_start_).seconds() >= escalate_after_) {
    report(
      nav_state, Log::ERROR,
      "AdvanceRecovery [" + get_plugin_name() + "]: stuck episode has lasted over " +
      std::to_string(escalate_after_) + " s in total, giving up");
    episode_start_.reset();
    stop_robot(nav_state);
    return RecoveryStatus::FAILED;
  }

  const auto & position = pose->pose.pose.position;
  const double dx = position.x - start_position_->first;
  const double dy = position.y - start_position_->second;

  if (std::hypot(dx, dy) >= advance_distance_) {
    // This advance is done; the episode goes on, so coming back soon counts towards escalating.
    stop_robot(nav_state);
    return RecoveryStatus::SUCCEEDED;
  }

  crom::geometry_msgs::msg::TwistStamped cmd;
  cmd.header.stamp = easynav::to_stamp(now);
  cmd.header.frame_id = easynav::get_tf_info().robot_frame;
  cmd.twist.linear.x = advance_speed_;

  command_velocity(nav_state, cmd);
  return RecoveryStatus::RUNNING;
}

void AdvanceRecovery::on_stop(NavState &)
{
  last_stop_time_ = now();
}

}  // namespace easynav

#include <pluginlib/class_list_macros.hpp>  // NOLINT

PLUGINLIB_EXPORT_CLASS(
  easynav::AdvanceRecovery,
  easynav_diagnostic_recovery::RecoveryMitigationBase)
