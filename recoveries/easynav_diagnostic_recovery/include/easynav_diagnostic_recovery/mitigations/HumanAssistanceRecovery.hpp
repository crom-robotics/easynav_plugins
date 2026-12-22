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
/// \brief A mitigation that holds the robot and asks a person for help.

#ifndef EASYNAV_DIAGNOSTIC_RECOVERY__MITIGATIONS__HUMANASSISTANCERECOVERY_HPP_
#define EASYNAV_DIAGNOSTIC_RECOVERY__MITIGATIONS__HUMANASSISTANCERECOVERY_HPP_

#include <optional>
#include <string>
#include <vector>

#include "crom/crom.hpp"

#include "easynav_diagnostic_recovery/RecoveryMitigationBase.hpp"

namespace easynav
{

/**
 * @class HumanAssistanceRecovery
 * @brief Level-1 last-resort mitigation: asks a human operator for help.
 *
 * Generic: it does not know or care which component raised the diagnostic. can_handle()
 * accepts any ERROR, so it is meant to have the lowest priority (or to be listed last in
 * "mitigation_types"): reached once every more specific mitigation was tried and excluded.
 * There is no acknowledgement other than the physical one: whatever fixed the problem shows
 * as the diagnostics going back to OK.
 *
 * It holds the robot stopped (requires_control()). Once no diagnostic it handles is in
 * error, presumably because a person fixed what was wrong, it returns control and the robot
 * resumes its mission; it never fails the mission itself.
 *
 * Parameters ("<plugin>."): "timeout" (0.0 s: wait forever; otherwise it gives up, FAILED,
 * after that long, so a mitigation of lower priority takes over; if the time starts again,
 * the wait counts from then) and "ignored_hardware_ids" (["ros_graph"]: diagnostics it never
 * takes, problems no person fixes by clearing the surroundings of the robot).
 */
class HumanAssistanceRecovery : public easynav_diagnostic_recovery::RecoveryMitigationBase
{
public:
  void on_initialize() override;

  [[nodiscard]] bool can_handle(
    const easynav_diagnostic_recovery::DiagnosticStatus & status) const override;
  [[nodiscard]] bool requires_control() const override {return true;}

protected:
  void on_start(easynav_diagnostic_recovery::Situation & situation) override;
  easynav_diagnostic_recovery::RecoveryStatus on_cycle(
    easynav_diagnostic_recovery::Situation & situation) override;

private:
  double timeout_ {0.0};  ///< s before giving up; 0: never
  std::vector<std::string> ignored_hardware_ids_ {"ros_graph"};

  crom::Time start_time_;
  /// When "still waiting" was last reported: once per wait_report_period_, not per cycle.
  std::optional<crom::Time> last_wait_report_;

  static constexpr double wait_report_period_ {10.0};
};

}  // namespace easynav

#endif  // EASYNAV_DIAGNOSTIC_RECOVERY__MITIGATIONS__HUMANASSISTANCERECOVERY_HPP_
