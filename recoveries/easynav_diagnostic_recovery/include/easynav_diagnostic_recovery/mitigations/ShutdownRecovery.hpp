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
/// \brief A mitigation that has EasyNav terminated.

#ifndef EASYNAV_DIAGNOSTIC_RECOVERY__MITIGATIONS__SHUTDOWNRECOVERY_HPP_
#define EASYNAV_DIAGNOSTIC_RECOVERY__MITIGATIONS__SHUTDOWNRECOVERY_HPP_

#include <string>
#include <vector>

#include "easynav_diagnostic_recovery/RecoveryMitigationBase.hpp"

namespace easynav
{

/**
 * @class ShutdownRecovery
 * @brief Level-1 system-level mitigation: terminates EasyNav in an orderly way.
 *
 * For diagnostics that neither an automatic mitigation, a person, nor cancelling the active
 * mission can fix (e.g. a miswired graph): EasyNav cannot navigate as configured, so it must
 * stop, say why, and exit.
 *
 * It only handles ERROR diagnostics whose hardware_id is in "handled_hardware_ids"
 * (["ros_graph"]), so it never takes diagnostics meant for the rest of the escalation ladder.
 *
 * When it starts it asks for EasyNav to terminate ("system_shutdown_requested" in the
 * navigation state), with the diagnostics it handles as the reason ("system_shutdown_reason":
 * "<name>: <message>", one per line), and, only if there is a mission with goals left, for
 * the mission to be aborted ("mission_cancel_requested"), so its client is told why it ended.
 *
 * requires_control() is true: until the process ends it holds the robot with a zero command.
 * Its cycle never finishes: there is nothing to return control to.
 */
class ShutdownRecovery : public easynav_diagnostic_recovery::RecoveryMitigationBase
{
public:
  void on_initialize() override;

  [[nodiscard]] bool can_handle(
    const easynav_diagnostic_recovery::DiagnosticStatus & status) const override;
  [[nodiscard]] bool requires_control() const override {return true;}

protected:
  void on_start(easynav::NavState & nav_state) override;
  easynav_diagnostic_recovery::RecoveryStatus on_cycle(
    easynav::NavState & nav_state) override;

private:
  /// The hardware_id values it handles (at ERROR level or above).
  std::vector<std::string> handled_hardware_ids_ {"ros_graph"};
};

}  // namespace easynav

#endif  // EASYNAV_DIAGNOSTIC_RECOVERY__MITIGATIONS__SHUTDOWNRECOVERY_HPP_
