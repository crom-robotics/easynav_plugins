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
#include "easynav_diagnostic_recovery/mitigations/ShutdownRecovery.hpp"

#include <algorithm>
#include <string>
#include <vector>

#include "crom/rcl_interfaces/msg/log.hpp"

#include "easynav_common/TFInfo.hpp"
#include "easynav_common/Time.hpp"

namespace easynav
{

using easynav_diagnostic_recovery::DiagnosticStatus;
using easynav_diagnostic_recovery::RecoveryStatus;
using easynav_diagnostic_recovery::Situation;
using Log = crom::rcl_interfaces::msg::Log;

void ShutdownRecovery::on_initialize()
{
  handled_hardware_ids_ = parameter("handled_hardware_ids", handled_hardware_ids_);
}

bool ShutdownRecovery::can_handle(const DiagnosticStatus & status) const
{
  return status.level >= DiagnosticStatus::ERROR &&
         std::find(
    handled_hardware_ids_.begin(), handled_hardware_ids_.end(), status.hardware_id) !=
         handled_hardware_ids_.end();
}

void ShutdownRecovery::on_start(Situation & situation)
{
  std::string reason;
  std::vector<std::string> names;
  for (const auto & status : situation.diagnostics->all()) {
    if (!can_handle(status)) {continue;}
    if (!reason.empty()) {reason += "\n";}
    reason += status.name + ": " + status.message;
    names.push_back(status.name);
  }
  if (reason.empty()) {reason = "unrecoverable diagnostic";}

  std::string names_str;
  for (const auto & name : names) {
    names_str += (names_str.empty() ? "" : ", ") + name;
  }
  // The full reason goes with the request; the report only says what happens and why.
  report(
    situation, Log::FATAL,
    "ShutdownRecovery [" + get_plugin_name() + "]: terminating EasyNav (unrecoverable: " +
    names_str + ")");

  request_shutdown(situation, reason);

  if (situation.has_goals()) {
    cancel_mission(situation);
  }
}

RecoveryStatus ShutdownRecovery::on_cycle(Situation & situation)
{
  crom::geometry_msgs::msg::TwistStamped cmd;
  cmd.header.stamp = easynav::to_stamp(situation.now);
  cmd.header.frame_id = easynav::get_tf_info().robot_frame;

  command_velocity(situation, cmd);
  return RecoveryStatus::RUNNING;
}

}  // namespace easynav

#include <pluginlib/class_list_macros.hpp>  // NOLINT

PLUGINLIB_EXPORT_CLASS(
  easynav::ShutdownRecovery,
  easynav_diagnostic_recovery::RecoveryMitigationBase)
