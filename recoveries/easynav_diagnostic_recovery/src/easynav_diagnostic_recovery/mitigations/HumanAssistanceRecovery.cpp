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
#include "easynav_diagnostic_recovery/mitigations/HumanAssistanceRecovery.hpp"

#include <algorithm>
#include <string>
#include <vector>

#include "crom/rcl_interfaces/msg/log.hpp"

namespace easynav
{

using easynav_diagnostic_recovery::DiagnosticStatus;
using easynav_diagnostic_recovery::RecoveryStatus;
using easynav_diagnostic_recovery::Situation;
using Log = crom::rcl_interfaces::msg::Log;

void HumanAssistanceRecovery::on_initialize()
{
  timeout_ = parameter("timeout", timeout_);
  ignored_hardware_ids_ = parameter("ignored_hardware_ids", ignored_hardware_ids_);
}

bool HumanAssistanceRecovery::can_handle(const DiagnosticStatus & status) const
{
  return status.level >= DiagnosticStatus::ERROR &&
         std::find(
    ignored_hardware_ids_.begin(), ignored_hardware_ids_.end(), status.hardware_id) ==
         ignored_hardware_ids_.end();
}

void HumanAssistanceRecovery::on_start(Situation & situation)
{
  std::string summary;
  for (const auto & status : situation.diagnostics->all()) {
    if (status.level >= DiagnosticStatus::ERROR) {
      if (!summary.empty()) {summary += ", ";}
      summary += status.name + " (" + status.message + ")";
    }
  }

  report(
    situation, Log::ERROR,
    "HumanAssistanceRecovery [" + get_plugin_name() + "]: no other mitigation resolved this — "
    "requesting human assistance for: " + (summary.empty() ? "unknown" : summary));

  last_wait_report_.reset();
  if (timeout_ > 0.0) {
    start_time_ = situation.now;
  }
}

RecoveryStatus HumanAssistanceRecovery::on_cycle(Situation & situation)
{
  bool any_error = false;
  for (const auto & status : situation.diagnostics->all()) {
    // Only errors it handles: an ignored one (e.g. ros_graph) is for another mitigation, which
    // can only be selected once this one ends.
    if (can_handle(status)) {
      any_error = true;
      break;
    }
  }

  if (!any_error) {
    // What was wrong is gone, presumably fixed by a person. The mission was never failed.
    stop_robot(situation);
    return RecoveryStatus::SUCCEEDED;
  }

  const crom::Time now = situation.now;
  if (timeout_ > 0.0) {
    if (now < start_time_) {
      start_time_ = now;  // The time started again: so does the wait.
    }
    if ((now - start_time_).seconds() >= timeout_) {
      report(
        situation, Log::ERROR,
        "HumanAssistanceRecovery [" + get_plugin_name() + "]: no human response after " +
        std::to_string(timeout_) + " s, giving up");
      stop_robot(situation);
      return RecoveryStatus::FAILED;
    }
  }

  // Once per period, not in every cycle. A last report of another time does not count.
  if (!last_wait_report_.has_value() || now < *last_wait_report_ ||
    (now - *last_wait_report_).seconds() >= wait_report_period_)
  {
    report(
      situation, Log::ERROR,
      "HumanAssistanceRecovery [" + get_plugin_name() + "]: still waiting for human assistance");
    last_wait_report_ = now;
  }

  stop_robot(situation);
  return RecoveryStatus::RUNNING;
}

}  // namespace easynav

#include <pluginlib/class_list_macros.hpp>  // NOLINT

PLUGINLIB_EXPORT_CLASS(
  easynav::HumanAssistanceRecovery,
  easynav_diagnostic_recovery::RecoveryMitigationBase)
