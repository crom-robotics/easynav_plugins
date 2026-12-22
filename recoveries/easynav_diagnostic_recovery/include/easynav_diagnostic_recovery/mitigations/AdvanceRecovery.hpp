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
/// \brief A mitigation that advances a short distance when the robot is stuck.

#ifndef EASYNAV_DIAGNOSTIC_RECOVERY__MITIGATIONS__ADVANCERECOVERY_HPP_
#define EASYNAV_DIAGNOSTIC_RECOVERY__MITIGATIONS__ADVANCERECOVERY_HPP_

#include <optional>
#include <utility>

#include "crom/crom.hpp"

#include "easynav_diagnostic_recovery/RecoveryMitigationBase.hpp"

namespace easynav
{

/**
 * @class AdvanceRecovery
 * @brief Level-1 movement mitigation: advances a short distance when the robot is stuck.
 *
 * Selected for ERROR diagnostics with hardware_id "controller_stuck". It commands the robot
 * (requires_control()): a slow, straight-forward motion. "Only if there is no obstacle" is
 * enforced by the level-0 reflex, as for any other command, not here.
 *
 * It never reports SUCCEEDED as "the stuck condition is fixed": completing one advance only
 * means this activation is done. If the diagnostic comes back, it is activated again, and it
 * "advances a bit" for as long as the problem keeps reappearing. It only gives up (FAILED, so
 * the manager escalates to the next candidate) once the total time of the episode, across
 * every activation, reaches "escalate_after". A gap longer than "episode_gap" between
 * activations starts a new episode, and so does the time starting again.
 *
 * Without a robot pose it cannot measure what it advances: it fails, stopped.
 *
 * Parameters ("<plugin>."): "advance_distance" (0.3 m), "advance_speed" (0.1 m/s),
 * "escalate_after" (15.0 s) and "episode_gap" (10.0 s).
 */
class AdvanceRecovery : public easynav_diagnostic_recovery::RecoveryMitigationBase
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
  void on_stop(easynav_diagnostic_recovery::Situation & situation) override;

private:
  double advance_distance_ {0.3};  ///< m of one activation
  double advance_speed_ {0.1};     ///< m/s
  double escalate_after_ {15.0};   ///< s of the whole episode before giving up
  double episode_gap_ {10.0};      ///< s since the last stop for a new episode

  /// When the episode started; unset once escalated.
  std::optional<crom::Time> episode_start_;
  /// When it last stopped, whatever the result.
  std::optional<crom::Time> last_stop_time_;
  /// Where the robot was (x, y) when this activation started; unset if it was not known.
  std::optional<std::pair<double, double>> start_position_;
};

}  // namespace easynav

#endif  // EASYNAV_DIAGNOSTIC_RECOVERY__MITIGATIONS__ADVANCERECOVERY_HPP_
