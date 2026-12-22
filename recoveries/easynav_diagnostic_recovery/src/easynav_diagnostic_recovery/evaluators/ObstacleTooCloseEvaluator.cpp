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
/// \brief Implementation of the ObstacleTooCloseEvaluator class.

#include "easynav_diagnostic_recovery/evaluators/ObstacleTooCloseEvaluator.hpp"

#include <cmath>
#include <string>

#include "crom/diagnostic_msgs/msg/key_value.hpp"

#include "easynav_diagnostic_recovery/ObstacleProximity.hpp"

namespace easynav
{

using easynav_diagnostic_recovery::DiagnosticStatus;
using easynav_diagnostic_recovery::robot_pose;

void ObstacleTooCloseEvaluator::on_initialize()
{
  safe_distance_ = parameter("safe_distance", safe_distance_);
  z_min_filter_ = parameter("z_min_filter", z_min_filter_);
  robot_height_ = get_robot_geometry().height;
  linear_velocity_epsilon_ = parameter("linear_velocity_epsilon", linear_velocity_epsilon_);
  angular_velocity_epsilon_ = parameter("angular_velocity_epsilon", angular_velocity_epsilon_);
  debounce_duration_ = parameter("debounce_duration", debounce_duration_);
}

void ObstacleTooCloseEvaluator::update(NavState & nav_state)
{
  DiagnosticStatus status;
  status.name = get_plugin_name();
  // The vocabulary shared with SafeRetreatRecovery::can_handle(): no other dependency.
  status.hardware_id = "obstacle_proximity";
  status.level = DiagnosticStatus::OK;
  status.message = "no obstacle too close";

  const auto * pose = robot_pose(nav_state);
  if (pose == nullptr) {
    stopped_since_.reset();
    publish_diagnostic(nav_state, status);
    return;
  }

  const auto & twist = pose->twist.twist;
  const double linear_speed = std::hypot(twist.linear.x, twist.linear.y);
  const double angular_speed = std::abs(twist.angular.z);
  const bool stopped = linear_speed < linear_velocity_epsilon_ &&
    angular_speed < angular_velocity_epsilon_;

  if (!stopped) {
    // Still moving (e.g. the safety reflex is still braking): too early to judge proximity.
    stopped_since_.reset();
    status.message = "still moving";
    publish_diagnostic(nav_state, status);
    return;
  }

  // The time started again: the robot is stopped since now.
  const crom::Time now = this->now();
  if (!stopped_since_.has_value() || now < *stopped_since_) {
    stopped_since_ = now;
  }

  const double stopped_for = (now - *stopped_since_).seconds();
  if (stopped_for < debounce_duration_) {
    // A single slow sample could still be taken mid-brake: "stopped" must be sustained.
    status.message = "recently stopped, confirming before evaluating proximity";
    publish_diagnostic(nav_state, status);
    return;
  }

  const auto obstacle = easynav_diagnostic_recovery::compute_nearest_obstacle(
    point_perceptions(nav_state), tf(), z_min_filter_, robot_height_);
  if (std::isfinite(obstacle.distance) && obstacle.distance < safe_distance_) {
    status.level = DiagnosticStatus::ERROR;
    status.message = "stopped too close to an obstacle";

    crom::diagnostic_msgs::msg::KeyValue distance_kv;
    distance_kv.key = "distance";
    distance_kv.value = std::to_string(obstacle.distance);
    status.values.push_back(distance_kv);

    crom::diagnostic_msgs::msg::KeyValue bearing_kv;
    bearing_kv.key = "bearing";
    bearing_kv.value = std::to_string(obstacle.bearing);
    status.values.push_back(bearing_kv);
  }

  publish_diagnostic(nav_state, status);
}

}  // namespace easynav

#include <pluginlib/class_list_macros.hpp>  // NOLINT

PLUGINLIB_EXPORT_CLASS(
  easynav::ObstacleTooCloseEvaluator,
  easynav_diagnostic_recovery::RecoveryEvaluatorBase)
