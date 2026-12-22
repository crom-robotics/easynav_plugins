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
/// \brief Implementation of the AmclRelocalizeMitigation class.

#include "easynav_costmap_localizer/AmclRelocalizeMitigation.hpp"

#include <algorithm>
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

namespace
{

// RViz2's "2D Pose Estimate": 0.5 m in x and y, pi/12 rad in yaw (standard deviations)
constexpr double kInitialVarianceXY = 0.25;
constexpr double kInitialVarianceYaw = 0.06853891945200942;

// The scores of the old pose may still be there: an attempt is checked after this (s)
constexpr double kSettleTime = 1.0;

// What AMCLLocalizer leaves in the navigation state (double), once it has computed it.
// Made once: no string is made in a cycle.
struct Keys
{
  std::string covariance_trace {"localizer.amcl.covariance_trace"};
  std::string match_score {"localizer.amcl.match_score"};
  std::string quality_ratio {"localizer.amcl.quality_ratio"};
};
const Keys kKeys;

// The largest initial pose written: the message with a frame name of up to ~600 characters
constexpr std::size_t kInitialPoseCapacity = 1024;

}  // namespace

void AmclRelocalizeMitigation::on_initialize()
{
  const auto & plugin_name = get_plugin_name();

  attempts_ = parameter("attempts", static_cast<int>(attempts_));
  attempt_timeout_ = parameter("attempt_timeout", attempt_timeout_);
  max_offset_ = parameter("max_offset", max_offset_);
  covariance_threshold_ = parameter("covariance_threshold", covariance_threshold_);
  match_threshold_ = parameter("match_threshold", match_threshold_);
  quality_ratio_threshold_ = parameter("quality_ratio_threshold", quality_ratio_threshold_);

  if (attempts_ < 1 || !(attempt_timeout_ > 0.0) || !(max_offset_ >= 0.0)) {
    throw std::runtime_error(
            "[" + plugin_name + "] invalid parameters: attempts >= 1, attempt_timeout > 0, "
            "max_offset >= 0");
  }

  // It no longer rotates: these are not used
  for (const char * removed : {"rotation_speed", "timeout"}) {
    if (get_component().param_given(plugin_name + "." + removed)) {
      get_component().warn(
        "[%s] '%s' has no effect any more: remove it (the pose is reset "
        "instead: attempts, attempt_timeout, max_offset)", plugin_name.c_str(), removed);
    }
  }

  // Written in real time: its memory is reserved whole here
  initial_pose_out_.emplace(
    get_component().connect_out<PoseMsg>(
      "initialpose", crom::Options::with_capacity(kInitialPoseCapacity).as_fixed()));
}

bool AmclRelocalizeMitigation::can_handle(const DiagnosticStatus & status) const
{
  return status.hardware_id == "localizer.amcl" && status.level >= DiagnosticStatus::ERROR;
}

void AmclRelocalizeMitigation::on_start(NavState & nav_state)
{
  attempt_ = 0;
  // Selected on a diagnostic evaluated before AMCL converged: resetting it would lose it again
  converged_at_start_ = converged(nav_state);
  if (converged_at_start_) {
    return;
  }
  const auto * robot_pose = easynav_diagnostic_recovery::robot_pose(nav_state);
  has_lost_pose_ = robot_pose != nullptr;
  if (!has_lost_pose_) {
    report(
      nav_state, Log::ERROR,
      "AmclRelocalizeMitigation [" + get_plugin_name() + "]: no robot pose to reset to");
    return;
  }
  lost_pose_ = PoseMsg();
  lost_pose_.pose.pose = robot_pose->pose.pose;
  start_attempt(nav_state);
}

void AmclRelocalizeMitigation::start_attempt(NavState & nav_state)
{
  auto pose = lost_pose_;
  pose.header.frame_id = get_tf_info().map_frame;
  pose.header.stamp = to_stamp(now());
  if (attempt_ > 0) {
    // Uniform over the disc of radius max_offset
    std::uniform_real_distribution<double> unit(0.0, 1.0);
    const double r = max_offset_ * std::sqrt(unit(rng_));
    const double a = 2.0 * M_PI * unit(rng_);
    pose.pose.pose.position.x += r * std::cos(a);
    pose.pose.pose.position.y += r * std::sin(a);
  }
  pose.pose.covariance[0] = kInitialVarianceXY;
  pose.pose.covariance[7] = kInitialVarianceXY;
  pose.pose.covariance[35] = kInitialVarianceYaw;
  initial_pose_out_->set(pose);
  attempt_start_ = now();

  const auto & p = pose.pose.pose.position;
  report(
    nav_state, Log::WARN,
    "AmclRelocalizeMitigation [" + get_plugin_name() + "]: localization lost, resetting the " +
    "pose to (" + std::to_string(p.x) + ", " + std::to_string(p.y) + "), attempt " +
    std::to_string(attempt_ + 1) + " of " + std::to_string(attempts_));
}

bool AmclRelocalizeMitigation::converged(const NavState & nav_state) const
{
  if (!nav_state.has(kKeys.covariance_trace)) {
    return false;
  }
  const double trace = nav_state.get<double>(kKeys.covariance_trace);
  // A compact cloud is not enough: it must also match the map.
  const bool matches = match_threshold_ <= 0.0 || !nav_state.has(kKeys.match_score) ||
    nav_state.get<double>(kKeys.match_score) >= match_threshold_;
  const bool steady = quality_ratio_threshold_ <= 0.0 || !nav_state.has(kKeys.quality_ratio) ||
    nav_state.get<double>(kKeys.quality_ratio) >= quality_ratio_threshold_;
  return trace <= covariance_threshold_ && matches && steady;
}

RecoveryStatus AmclRelocalizeMitigation::on_cycle(NavState & nav_state)
{
  stop_robot(nav_state);  // still while AMCL converges
  if (converged_at_start_) {
    return RecoveryStatus::SUCCEEDED;
  }
  if (!has_lost_pose_) {
    return RecoveryStatus::FAILED;
  }

  // The time started again: the attempt is timed afresh.
  const crom::Time now = this->now();
  if (now < attempt_start_) {
    attempt_start_ = now;
  }
  const double elapsed = (now - attempt_start_).seconds();
  if (elapsed >= std::min(kSettleTime, attempt_timeout_) && converged(nav_state)) {
    return RecoveryStatus::SUCCEEDED;
  }
  if (elapsed < attempt_timeout_) {
    return RecoveryStatus::RUNNING;
  }
  if (++attempt_ < attempts_) {
    start_attempt(nav_state);
    return RecoveryStatus::RUNNING;
  }
  report(
    nav_state, Log::ERROR,
    "AmclRelocalizeMitigation [" + get_plugin_name() + "]: gave up after " +
    std::to_string(attempts_) + " pose resets without relocalizing");
  return RecoveryStatus::FAILED;
}

}  // namespace easynav

#include <pluginlib/class_list_macros.hpp>  // NOLINT

PLUGINLIB_EXPORT_CLASS(
  easynav::AmclRelocalizeMitigation,
  easynav_diagnostic_recovery::RecoveryMitigationBase)
