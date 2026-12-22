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
#include "easynav_diagnostic_recovery/mitigations/RotateRecovery.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <stdexcept>
#include <string>
#include <vector>

#include "crom/rcl_interfaces/msg/log.hpp"

#include "easynav_common/TFInfo.hpp"
#include "easynav_common/Time.hpp"
#include "easynav_common/Transforms.hpp"

namespace easynav
{

using easynav_diagnostic_recovery::DiagnosticStatus;
using easynav_diagnostic_recovery::RecoveryStatus;
using Log = crom::rcl_interfaces::msg::Log;

namespace
{
std::string fmt(double v)
{
  char b[32];
  std::snprintf(b, sizeof(b), "%.0f", v);
  return b;
}
}  // namespace

void RotateRecovery::on_initialize()
{
  const auto & name = get_plugin_name();
  angle_ = parameter("angle", angle_);
  angular_speed_ = parameter("angular_speed", angular_speed_);
  settle_time_ = parameter("settle_time", settle_time_);
  timeout_ = parameter("timeout", timeout_);
  episode_gap_ = parameter("episode_gap", episode_gap_);
  hardware_ids_ = parameter("hardware_ids", hardware_ids_);

  if (!(std::abs(angular_speed_) > 0.0) || !std::isfinite(angular_speed_)) {
    get_component().warn("[%s] angular_speed must be non-zero: using 0.5 rad/s", name.c_str());
    angular_speed_ = 0.5;
  }
  angular_speed_ = std::abs(angular_speed_);
  if (!std::isfinite(angle_) || angle_ == 0.0) {
    get_component().warn("[%s] angle must be non-zero: using a full turn", name.c_str());
    angle_ = 2.0 * M_PI;
  }
  if (!(settle_time_ >= 0.0)) {settle_time_ = 0.0;}
  if (timeout_ <= 0.0 || !std::isfinite(timeout_)) {
    timeout_ = 2.0 * std::abs(angle_) / angular_speed_ + 5.0;
  }
}

bool RotateRecovery::can_handle(const DiagnosticStatus & status) const
{
  return status.level >= DiagnosticStatus::ERROR &&
         std::find(hardware_ids_.begin(), hardware_ids_.end(), status.hardware_id) !=
         hardware_ids_.end();
}

double RotateRecovery::yaw(const easynav::NavState & nav_state) const
{
  const auto * pose = easynav_diagnostic_recovery::robot_pose(nav_state);
  if (pose == nullptr) {
    throw std::runtime_error("no robot pose: the turn cannot be measured");
  }
  return easynav::get_yaw(pose->pose.pose.orientation);
}

void RotateRecovery::on_start(NavState & nav_state)
{
  const crom::Time now = easynav_diagnostic_recovery::cycle_now();
  // Long enough since the last one, or the time started again: a new episode.
  if (last_stop_time_.has_value() &&
    (now < *last_stop_time_ || (now - *last_stop_time_).seconds() > episode_gap_))
  {
    done_this_episode_ = false;
  }
  // Once per episode: back so soon means the turn did not help
  give_up_ = done_this_episode_;
  start_time_ = now;
  settle_start_.reset();
  turned_ = 0.0;
  last_yaw_ = yaw(nav_state);
  if (give_up_) {
    report(
      nav_state, Log::WARN,
      "RotateRecovery [" + get_plugin_name() + "]: already turned in place, still no path: "
      "escalating");
    return;
  }
  report(
    nav_state, Log::WARN,
    "RotateRecovery [" + get_plugin_name() + "]: no path, turning in place " +
    fmt(std::abs(angle_) * 180.0 / M_PI) + " deg to look around");
}

RecoveryStatus RotateRecovery::on_cycle(NavState & nav_state)
{
  if (give_up_) {
    stop_robot(nav_state);
    return RecoveryStatus::FAILED;
  }
  const crom::Time now = easynav_diagnostic_recovery::cycle_now();

  // Turned enough: stand still for the planner, then done
  if (settle_start_.has_value()) {
    stop_robot(nav_state);
    if (now < *settle_start_) {
      settle_start_ = now;  // The time started again: so does the settle.
    }
    return (now - *settle_start_).seconds() >= settle_time_ ? RecoveryStatus::SUCCEEDED :
           RecoveryStatus::RUNNING;
  }

  const double y = yaw(nav_state);
  turned_ += std::abs(std::remainder(y - last_yaw_, 2.0 * M_PI));
  last_yaw_ = y;
  if (turned_ >= std::abs(angle_)) {
    done_this_episode_ = true;
    settle_start_ = now;
    stop_robot(nav_state);
    return settle_time_ <= 0.0 ? RecoveryStatus::SUCCEEDED : RecoveryStatus::RUNNING;
  }
  if (now < start_time_) {
    start_time_ = now;  // The time started again: the time of the turn counts from now.
  }
  if ((now - start_time_).seconds() >= timeout_) {
    done_this_episode_ = true;
    report(
      nav_state, Log::ERROR,
      "RotateRecovery [" + get_plugin_name() + "]: could not turn in " + fmt(timeout_) +
      " s (turned " + fmt(turned_ * 180.0 / M_PI) + " deg): escalating");
    stop_robot(nav_state);
    return RecoveryStatus::FAILED;
  }

  crom::geometry_msgs::msg::TwistStamped cmd;
  cmd.header.stamp = easynav::to_stamp(now);
  cmd.header.frame_id = easynav::get_tf_info().robot_frame;
  cmd.twist.angular.z = angle_ > 0.0 ? angular_speed_ : -angular_speed_;
  command_velocity(nav_state, cmd);
  return RecoveryStatus::RUNNING;
}

void RotateRecovery::on_stop(NavState &)
{
  last_stop_time_ = now();
}

}  // namespace easynav

#include <pluginlib/class_list_macros.hpp>  // NOLINT

PLUGINLIB_EXPORT_CLASS(
  easynav::RotateRecovery,
  easynav_diagnostic_recovery::RecoveryMitigationBase)
