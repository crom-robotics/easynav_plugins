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

#include "easynav_diagnostic_recovery/SafetyReflexBase.hpp"

#include <exception>

#include "easynav_common/TFInfo.hpp"
#include "easynav_common/Time.hpp"

namespace easynav_diagnostic_recovery
{

bool
SafetyReflexBase::internal_check_and_mitigate(Situation & situation)
{
  if (!reflex_span_) {
    reflex_span_.emplace(get_plugin_name() + ".reflex");
    check_span_.emplace(get_plugin_name() + ".check");
  }
  return traced(situation, *reflex_span_, [&] {return check_and_mitigate(situation);});
}

bool
SafetyReflexBase::check_and_mitigate(Situation & situation)
{
  bool triggered = false;
  try {
    triggered = traced(situation, *check_span_, [&] {return check(situation);});
  } catch (const std::exception & e) {
    if (rarely_()) {
      get_component().error(
        "Exception in check() of safety reflex [%s]: %s -- failing safe (stopping)",
        get_plugin_name().c_str(), e.what());
    }
    stop_robot(situation);
    report_diagnostic(
      situation, DiagnosticStatus::ERROR, std::string("check() failed: ") + e.what());
    return true;
  }

  if (!triggered) {
    report_diagnostic(situation, DiagnosticStatus::OK, "not triggered");
    return false;
  }

  try {
    mitigate(situation);
  } catch (const std::exception & e) {
    if (rarely_()) {
      get_component().error(
        "Exception in mitigate() of safety reflex [%s]: %s -- failing safe (stopping)",
        get_plugin_name().c_str(), e.what());
    }
    stop_robot(situation);
    report_diagnostic(
      situation, DiagnosticStatus::ERROR, std::string("mitigate() failed: ") + e.what());
    return true;
  }

  report_diagnostic(situation, DiagnosticStatus::WARN, "triggered");
  return true;
}

void
SafetyReflexBase::stop_robot(Situation & situation)
{
  crom::geometry_msgs::msg::TwistStamped zero_speed;
  zero_speed.header.stamp = easynav::to_stamp(situation.now);
  zero_speed.header.frame_id = easynav::get_tf_info().robot_frame;
  override_velocity(situation, zero_speed);
}

std::optional<crom::geometry_msgs::msg::TwistStamped>
SafetyReflexBase::commanded_velocity(const Situation & situation) const
{
  if (situation.takeover_command != nullptr) {
    return *situation.takeover_command;
  }
  if (const auto * command = situation.recent_controller_command()) {
    return *command;
  }
  return std::nullopt;
}

void
SafetyReflexBase::override_velocity(
  Situation & situation, const crom::geometry_msgs::msg::TwistStamped & cmd)
{
  situation.actions->override_velocity(cmd);
}

void
SafetyReflexBase::report_diagnostic(
  Situation & situation, std::uint8_t level, const std::string & message)
{
  // Only when it changes: this runs in every real-time cycle.
  if (last_reported_level_.has_value() && *last_reported_level_ == level) {
    return;
  }
  last_reported_level_ = level;

  DiagnosticStatus status;
  status.name = get_plugin_name();
  status.hardware_id = kHardwareId;
  status.level = level;
  status.message = message;
  situation.actions->say(status);
}

}  // namespace easynav_diagnostic_recovery
