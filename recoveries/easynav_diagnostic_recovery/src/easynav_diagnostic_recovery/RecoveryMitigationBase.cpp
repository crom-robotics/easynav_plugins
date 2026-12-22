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

#include "easynav_diagnostic_recovery/RecoveryMitigationBase.hpp"

#include <atomic>
#include <exception>
#include <stdexcept>

#include "crom/rcl_interfaces/msg/log.hpp"

#include "easynav_common/TFInfo.hpp"
#include "easynav_common/Time.hpp"
#include "easynav_core/VelocityCommand.hpp"

namespace easynav_diagnostic_recovery
{

namespace
{
using Log = crom::rcl_interfaces::msg::Log;

// Of the whole process: the report of a new mitigation is never taken for an old one.
std::atomic<std::uint64_t> next_report_seq {1};
}  // namespace

void
RecoveryMitigationBase::internal_start(easynav::NavState & nav_state)
{
  try {
    traced(span_name(start_span_, "start"), [&] {on_start(nav_state);});
  } catch (const std::exception & e) {
    get_component().error(
      "Exception in on_start() of mitigation [%s]: %s", get_plugin_name().c_str(), e.what());
  }
}

RecoveryStatus
RecoveryMitigationBase::internal_cycle(easynav::NavState & nav_state)
{
  try {
    return traced(span_name(cycle_span_, "cycle"), [&] {return on_cycle(nav_state);});
  } catch (const std::exception & e) {
    get_component().error(
      "Exception in on_cycle() of mitigation [%s]: %s -- failing safe (stopping)",
      get_plugin_name().c_str(), e.what());
    // It ends here: said once, not in every cycle.
    if (requires_control()) {
      stop_robot(nav_state);
    }
    return RecoveryStatus::FAILED;
  }
}

void
RecoveryMitigationBase::internal_stop(easynav::NavState & nav_state)
{
  try {
    traced(span_name(stop_span_, "stop"), [&] {on_stop(nav_state);});
  } catch (const std::exception & e) {
    get_component().error(
      "Exception in on_stop() of mitigation [%s]: %s", get_plugin_name().c_str(), e.what());
  }
}

void
RecoveryMitigationBase::stop_robot(easynav::NavState & nav_state)
{
  crom::geometry_msgs::msg::TwistStamped zero_speed;
  zero_speed.header.stamp = easynav::to_stamp(now());
  zero_speed.header.frame_id = easynav::get_tf_info().robot_frame;
  command_velocity(nav_state, zero_speed);
}

void
RecoveryMitigationBase::command_velocity(
  easynav::NavState & nav_state, const crom::geometry_msgs::msg::TwistStamped & cmd)
{
  if (!requires_control()) {
    throw std::logic_error(
            "only a mitigation that requires control commands the robot (requires_control())");
  }
  easynav::velocity_command::propose(nav_state, easynav::VelocitySource::TAKEOVER, cmd);
}

void
RecoveryMitigationBase::report(
  easynav::NavState & nav_state, std::uint8_t level, const std::string & msg)
{
  auto & component = get_component();
  switch (level) {
    case Log::DEBUG: component.debug(msg); break;
    case Log::WARN: component.warn(msg); break;
    case Log::ERROR: component.error(msg); break;
    case Log::FATAL: component.fatal(msg); break;
    case Log::INFO:
    default: component.info(msg); break;
  }

  MitigationReport entry;
  entry.seq = next_report_seq.fetch_add(1);
  entry.log.stamp = easynav::to_stamp(now());
  entry.log.level = level;
  entry.log.name = get_plugin_name();
  entry.log.msg = msg;
  nav_state.set(keys::kPendingReport, entry);
  // The key holds the last one, for people; every one goes to the manager, in order.
  if (reports_ && !reports_->send(entry.log)) {
    static crom::Throttle rarely(std::chrono::seconds(5));
    if (rarely()) {
      component.warn(
        "[%s] its reports are not being told: too many at once", get_plugin_name().c_str());
    }
  }
}

void
RecoveryMitigationBase::cancel_mission(easynav::NavState & nav_state)
{
  nav_state.set(keys::kMissionCancelRequested, true);
}

void
RecoveryMitigationBase::request_shutdown(easynav::NavState & nav_state, const std::string & reason)
{
  // The reason first: who sees the request finds it.
  nav_state.set(keys::kSystemShutdownReason, reason);
  nav_state.set(keys::kSystemShutdownRequested, true);
}

}  // namespace easynav_diagnostic_recovery
