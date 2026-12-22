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

#include <exception>

#include "easynav_common/TFInfo.hpp"
#include "easynav_common/Time.hpp"

namespace easynav_diagnostic_recovery
{

const crom::SpanName &
RecoveryMitigationBase::span_name(std::optional<crom::SpanName> & name, const char * what)
{
  if (!name) {
    name.emplace(get_plugin_name() + "." + what);
  }
  return *name;
}

void
RecoveryMitigationBase::internal_start(Situation & situation)
{
  try {
    traced(situation, span_name(start_span_, "start"), [&] {on_start(situation);});
  } catch (const std::exception & e) {
    get_component().error(
      "Exception in on_start() of mitigation [%s]: %s", get_plugin_name().c_str(), e.what());
  }
}

RecoveryStatus
RecoveryMitigationBase::internal_cycle(Situation & situation)
{
  try {
    return traced(
      situation, span_name(cycle_span_, "cycle"), [&] {return on_cycle(situation);});
  } catch (const std::exception & e) {
    get_component().error(
      "Exception in on_cycle() of mitigation [%s]: %s -- failing safe (stopping)",
      get_plugin_name().c_str(), e.what());
    // It ends here: said once, not in every cycle.
    if (requires_control()) {
      stop_robot(situation);
    }
    return RecoveryStatus::FAILED;
  }
}

void
RecoveryMitigationBase::internal_stop(Situation & situation)
{
  try {
    traced(situation, span_name(stop_span_, "stop"), [&] {on_stop(situation);});
  } catch (const std::exception & e) {
    get_component().error(
      "Exception in on_stop() of mitigation [%s]: %s", get_plugin_name().c_str(), e.what());
  }
}

void
RecoveryMitigationBase::stop_robot(Situation & situation)
{
  crom::geometry_msgs::msg::TwistStamped zero_speed;
  zero_speed.header.stamp = easynav::to_stamp(situation.now);
  zero_speed.header.frame_id = easynav::get_tf_info().robot_frame;
  command_velocity(situation, zero_speed);
}

void
RecoveryMitigationBase::command_velocity(
  Situation & situation, const crom::geometry_msgs::msg::TwistStamped & cmd)
{
  situation.actions->command_velocity(cmd);
}

void
RecoveryMitigationBase::report(Situation & situation, std::uint8_t level, const std::string & msg)
{
  situation.actions->report(situation.now, level, get_plugin_name(), msg);
}

void
RecoveryMitigationBase::cancel_mission(Situation & situation)
{
  situation.actions->cancel_mission();
}

void
RecoveryMitigationBase::request_shutdown(Situation & situation, const std::string & reason)
{
  situation.actions->shutdown(reason);
}

}  // namespace easynav_diagnostic_recovery
