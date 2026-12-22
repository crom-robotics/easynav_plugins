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
#include "easynav_diagnostic_recovery/mitigations/CancelMissionRecovery.hpp"

#include "crom/rcl_interfaces/msg/log.hpp"

namespace easynav
{

using easynav_diagnostic_recovery::DiagnosticStatus;
using easynav_diagnostic_recovery::RecoveryStatus;
using easynav_diagnostic_recovery::Situation;
using Log = crom::rcl_interfaces::msg::Log;

void CancelMissionRecovery::on_initialize()
{
}

bool CancelMissionRecovery::can_handle(const DiagnosticStatus & status) const
{
  return status.level >= DiagnosticStatus::ERROR;
}

void CancelMissionRecovery::on_start(Situation & situation)
{
  report(
    situation, Log::ERROR,
    "CancelMissionRecovery [" + get_plugin_name() +
    "]: nothing else resolved this — cancelling the active mission");

  cancel_mission(situation);
}

RecoveryStatus CancelMissionRecovery::on_cycle(Situation &)
{
  // The request was handled by the manager in the cycle it was made. FAILED, not SUCCEEDED:
  // the diagnostic is not fixed, and success would have it selected again at once.
  return RecoveryStatus::FAILED;
}

}  // namespace easynav

#include <pluginlib/class_list_macros.hpp>  // NOLINT

PLUGINLIB_EXPORT_CLASS(
  easynav::CancelMissionRecovery,
  easynav_diagnostic_recovery::RecoveryMitigationBase)
