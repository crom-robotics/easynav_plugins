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
#include "easynav_core/VelocityCommand.hpp"

namespace easynav_diagnostic_recovery
{

bool
SafetyReflexBase::internal_check_and_mitigate(easynav::NavState & nav_state)
{
  span_name(check_span_, "check");
  return traced(span_name(reflex_span_, "reflex"), [&] {return check_and_mitigate(nav_state);});
}

bool
SafetyReflexBase::check_and_mitigate(easynav::NavState & nav_state)
{
  bool triggered = false;
  try {
    triggered = traced(*check_span_, [&] {return check(nav_state);});
  } catch (const std::exception & e) {
    if (rarely_()) {
      get_component().error(
        "Exception in check() of safety reflex [%s]: %s -- failing safe (stopping)",
        get_plugin_name().c_str(), e.what());
    }
    stop_robot(nav_state);
    report_diagnostic(
      nav_state, DiagnosticStatus::ERROR, std::string("check() failed: ") + e.what());
    return true;
  }

  if (!triggered) {
    report_diagnostic(nav_state, DiagnosticStatus::OK, "not triggered");
    return false;
  }

  try {
    mitigate(nav_state);
  } catch (const std::exception & e) {
    if (rarely_()) {
      get_component().error(
        "Exception in mitigate() of safety reflex [%s]: %s -- failing safe (stopping)",
        get_plugin_name().c_str(), e.what());
    }
    stop_robot(nav_state);
    report_diagnostic(
      nav_state, DiagnosticStatus::ERROR, std::string("mitigate() failed: ") + e.what());
    return true;
  }

  report_diagnostic(nav_state, DiagnosticStatus::WARN, "triggered");
  return true;
}

void
SafetyReflexBase::stop_robot(easynav::NavState & nav_state)
{
  crom::geometry_msgs::msg::TwistStamped zero_speed;
  zero_speed.header.stamp = easynav::to_stamp(now());
  zero_speed.header.frame_id = easynav::get_tf_info().robot_frame;
  override_velocity(nav_state, zero_speed);
}

std::optional<crom::geometry_msgs::msg::TwistStamped>
SafetyReflexBase::commanded_velocity(const easynav::NavState & nav_state) const
{
  if (auto cmd = easynav::velocity_command::peek(nav_state, easynav::VelocitySource::TAKEOVER)) {
    return cmd;
  }
  return easynav::velocity_command::peek(nav_state, easynav::VelocitySource::CONTROLLER);
}

void
SafetyReflexBase::override_velocity(
  easynav::NavState & nav_state, const crom::geometry_msgs::msg::TwistStamped & cmd)
{
  easynav::velocity_command::propose(nav_state, easynav::VelocitySource::OVERRIDE, cmd);
}

void
SafetyReflexBase::report_diagnostic(
  easynav::NavState & nav_state, std::uint8_t level, const std::string & message)
{
  // Only when it changes: this runs in every real-time cycle. What the navigation state has
  // counts too: a recovery manager that starts clears what the one before left.
  const std::string & key = diagnostic_key();
  if (last_reported_level_.has_value() && *last_reported_level_ == level &&
    nav_state.has(key) && nav_state.get<DiagnosticStatus>(key).level == level)
  {
    return;
  }
  last_reported_level_ = level;

  DiagnosticStatus status;
  status.hardware_id = kHardwareId;
  status.level = level;
  status.message = message;
  set_diagnostic(nav_state, status);
}

}  // namespace easynav_diagnostic_recovery
