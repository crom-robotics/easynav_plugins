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

#include "easynav_diagnostic_recovery/mitigations/SafeRetreatRecovery.hpp"

#include <cmath>
#include <string>

#include "crom/rcl_interfaces/msg/log.hpp"

#include "easynav_common/TFInfo.hpp"
#include "easynav_common/Time.hpp"
#include "easynav_diagnostic_recovery/ObstacleProximity.hpp"

namespace easynav
{

using easynav_diagnostic_recovery::DiagnosticStatus;
using easynav_diagnostic_recovery::RecoveryStatus;
using easynav_diagnostic_recovery::Situation;
using Log = crom::rcl_interfaces::msg::Log;

void SafeRetreatRecovery::on_initialize()
{
  retreat_speed_ = parameter("retreat_speed", retreat_speed_);
  safe_distance_ = parameter("safe_distance", safe_distance_);
  z_min_filter_ = parameter("z_min_filter", z_min_filter_);
  min_clearance_ = parameter("min_clearance", min_clearance_);
  const auto geometry = get_robot_geometry();
  robot_height_ = geometry.height;
  robot_radius_ = geometry.radius;
}

bool SafeRetreatRecovery::can_handle(const DiagnosticStatus & status) const
{
  return status.hardware_id == "obstacle_proximity" && status.level >= DiagnosticStatus::ERROR;
}

void SafeRetreatRecovery::on_start(Situation & situation)
{
  direction_ = 0;  // Chosen in the first cycle, from where the obstacle is then.
  report(
    situation, Log::WARN,
    "SafeRetreatRecovery [" + get_plugin_name() + "]: retreating from a too-close obstacle");
}

RecoveryStatus SafeRetreatRecovery::on_cycle(Situation & situation)
{
  const auto obstacle = easynav_diagnostic_recovery::compute_nearest_obstacle(
    situation, z_min_filter_, robot_height_);

  if (!obstacle.perceived) {
    // Blind: stay stopped and give up, so the next mitigation takes over.
    report(
      situation, Log::ERROR,
      "SafeRetreatRecovery [" + get_plugin_name() + "]: no perception, cannot retreat safely");
    stop_robot(situation);
    return RecoveryStatus::FAILED;
  }

  if (!std::isfinite(obstacle.distance) || obstacle.distance >= safe_distance_) {
    // Nothing near anymore, or already far enough: done.
    stop_robot(situation);
    return RecoveryStatus::SUCCEEDED;
  }

  auto clear = [&](int direction) {
      return easynav_diagnostic_recovery::free_distance_along_x(
        situation, direction, robot_radius_, z_min_filter_, robot_height_) >= min_clearance_;
    };

  if (direction_ == 0) {
    // Away from the obstacle: backward if it is ahead, forward if it is behind or beside.
    const int preferred = std::cos(obstacle.bearing) > 0.0 ? -1 : 1;
    const bool beside = std::abs(std::cos(obstacle.bearing)) < 0.5;  // 60-120 deg
    if (clear(preferred)) {
      direction_ = preferred;
    } else if (beside && clear(-preferred)) {
      direction_ = -preferred;
    } else {
      report(
        situation, Log::ERROR,
        "SafeRetreatRecovery [" + get_plugin_name() + "]: no clear way away from the obstacle "
        "(bearing=" + std::to_string(obstacle.bearing) + " rad)");
      stop_robot(situation);
      return RecoveryStatus::FAILED;
    }
    report(
      situation, Log::WARN,
      "SafeRetreatRecovery [" + get_plugin_name() + "]: moving " +
      (direction_ > 0 ? "forward" : "backward") + " away from the obstacle");
  } else if (!clear(direction_)) {
    report(
      situation, Log::ERROR,
      "SafeRetreatRecovery [" + get_plugin_name() + "]: the way is blocked, stopping");
    stop_robot(situation);
    return RecoveryStatus::FAILED;
  }

  crom::geometry_msgs::msg::TwistStamped cmd;
  cmd.header.stamp = easynav::to_stamp(situation.now);
  cmd.header.frame_id = easynav::get_tf_info().robot_frame;
  cmd.twist.linear.x = direction_ * retreat_speed_;

  command_velocity(situation, cmd);
  return RecoveryStatus::RUNNING;
}

}  // namespace easynav

#include <pluginlib/class_list_macros.hpp>  // NOLINT

PLUGINLIB_EXPORT_CLASS(
  easynav::SafeRetreatRecovery,
  easynav_diagnostic_recovery::RecoveryMitigationBase)
