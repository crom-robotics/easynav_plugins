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
/// \brief A mitigation that has the mission aborted.

#ifndef EASYNAV_DIAGNOSTIC_RECOVERY__MITIGATIONS__CANCELMISSIONRECOVERY_HPP_
#define EASYNAV_DIAGNOSTIC_RECOVERY__MITIGATIONS__CANCELMISSIONRECOVERY_HPP_

#include "easynav_diagnostic_recovery/RecoveryMitigationBase.hpp"

namespace easynav
{

/**
 * @class CancelMissionRecovery
 * @brief Level-1 mission-level last resort: cancels the active mission, reporting the error.
 *
 * The final rung of the escalation ladder: it accepts any ERROR diagnostic no other
 * mitigation resolved. Meant to have the highest priority number of all (tried last).
 *
 * It does not move the robot (requires_control() is false): when it starts it asks the
 * manager for the mission to be aborted (what setting "mission_cancel_requested" in the
 * NavState was), which the manager does in that same cycle.
 *
 * Its cycle reports FAILED, not SUCCEEDED: cancelling the mission does not resolve the
 * diagnostic that triggered it (a lost localization stays lost), and claiming success would
 * make it eligible again at once, to cancel and report forever.
 */
class CancelMissionRecovery : public easynav_diagnostic_recovery::RecoveryMitigationBase
{
public:
  void on_initialize() override;

  [[nodiscard]] bool can_handle(
    const easynav_diagnostic_recovery::DiagnosticStatus & status) const override;

protected:
  void on_start(easynav_diagnostic_recovery::Situation & situation) override;
  easynav_diagnostic_recovery::RecoveryStatus on_cycle(
    easynav_diagnostic_recovery::Situation & situation) override;
};

}  // namespace easynav

#endif  // EASYNAV_DIAGNOSTIC_RECOVERY__MITIGATIONS__CANCELMISSIONRECOVERY_HPP_
