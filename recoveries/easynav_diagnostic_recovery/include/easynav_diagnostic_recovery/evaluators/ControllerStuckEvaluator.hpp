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
/// \brief An evaluator: the robot is commanded to move and makes no progress.

#ifndef EASYNAV_DIAGNOSTIC_RECOVERY__EVALUATORS__CONTROLLERSTUCKEVALUATOR_HPP_
#define EASYNAV_DIAGNOSTIC_RECOVERY__EVALUATORS__CONTROLLERSTUCKEVALUATOR_HPP_

#include <optional>
#include <utility>

#include "crom/crom.hpp"

#include "easynav_common/types/NavState.hpp"
#include "easynav_diagnostic_recovery/RecoveryEvaluatorBase.hpp"

namespace easynav
{

/**
 * @class ControllerStuckEvaluator
 * @brief Diagnoses "commanded to move, but not making progress".
 *
 * Compares the robot pose across a window while the controller commands a motion that is not
 * trivial; if the robot barely moves for long enough, reports ERROR with hardware_id
 * "controller_stuck".
 *
 * Four preconditions must hold before it judges anything, each skipping to OK otherwise:
 * - The navigation must not be paused: the controller keeps commanding while paused (only
 *   what reaches the robot is zeroed, elsewhere). The reference is re-armed in every paused
 *   cycle, not frozen: the robot really does not move while paused, and a frozen reference
 *   would fire a false ERROR the instant the navigation resumes. The same during a protective
 *   stop of the safety channel.
 * - The controller must own the control: while a mitigation commands the robot, this would
 *   diagnose the very recovery it is part of as a new failure. The reference is frozen.
 * - No safety reflex may be intervening: a robot held back from a real obstacle is not
 *   "stuck". The reference is reset.
 * - There must be an active goal: without one, nothing was expected to make progress. The
 *   reference is reset.
 */
class ControllerStuckEvaluator : public easynav_diagnostic_recovery::RecoveryEvaluatorBase
{
public:
  ControllerStuckEvaluator() = default;
  ~ControllerStuckEvaluator() = default;

  void on_initialize() override;

protected:
  void update(NavState & nav_state) override;

private:
  /// @brief Below this commanded linear speed (m/s), the robot is not "commanded to move".
  double linear_velocity_threshold_ {0.02};

  /// @brief Minimum displacement (m) since the reference position to count as "progress".
  double progress_distance_threshold_ {0.05};

  /// @brief Seconds without progress, while commanded to move, before reporting ERROR.
  double stuck_time_threshold_ {2.0};

  /// @brief Last position considered "progress" (x, y), and when it was recorded.
  std::optional<std::pair<double, double>> reference_position_;
  crom::Time reference_time_;
};

}  // namespace easynav

#endif  // EASYNAV_DIAGNOSTIC_RECOVERY__EVALUATORS__CONTROLLERSTUCKEVALUATOR_HPP_
