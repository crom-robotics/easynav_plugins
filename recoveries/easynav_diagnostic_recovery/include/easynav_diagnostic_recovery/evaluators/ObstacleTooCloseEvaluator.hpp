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
/// \brief An evaluator: the robot is stopped too close to an obstacle.

#ifndef EASYNAV_DIAGNOSTIC_RECOVERY__EVALUATORS__OBSTACLETOOCLOSEEVALUATOR_HPP_
#define EASYNAV_DIAGNOSTIC_RECOVERY__EVALUATORS__OBSTACLETOOCLOSEEVALUATOR_HPP_

#include <optional>

#include "crom/crom.hpp"

#include "easynav_common/types/NavState.hpp"
#include "easynav_diagnostic_recovery/RecoveryEvaluatorBase.hpp"

namespace easynav
{

/**
 * @class ObstacleTooCloseEvaluator
 * @brief Diagnoses "stopped too close to an obstacle" (hardware_id "obstacle_proximity").
 *
 * A *compound* condition on purpose, not just "is something close": the robot must already be
 * (nearly) stationary before it reports ERROR. The collision safety reflex reacts first and
 * stops the robot; this evaluator must not fire while that stop is still happening, or a
 * mitigation that moves the robot (e.g. SafeRetreatRecovery) could take over mid-brake and
 * replace a controlled motion with an unsafe one. "Already stopped" is checked against the
 * measured velocity of the robot, not the state of the reflex, so it works whatever stopped
 * the robot.
 *
 * "Stopped" must also be *sustained* for a short window before it is trusted: the real-time
 * loop and this one run in parallel, so a single slow sample could still be taken mid-brake.
 * Within that window it reports OK, not yet the real proximity check.
 */
class ObstacleTooCloseEvaluator : public easynav_diagnostic_recovery::RecoveryEvaluatorBase
{
public:
  ObstacleTooCloseEvaluator() = default;
  ~ObstacleTooCloseEvaluator() = default;

  void on_initialize() override;

protected:
  void update(NavState & nav_state) override;

private:
  /// @brief Distance (m) below which the robot is too close to operate normally. More
  /// conservative (larger) than the trigger distance of the safety reflex, on purpose.
  double safe_distance_ {0.6};

  /// @brief Points below it (robot frame) are not obstacles, e.g. the ground (m).
  double z_min_filter_ {0.0};

  /// @brief Points above it are not obstacles: the height of the robot (robot_geometry).
  double robot_height_ {0.5};

  /// @brief Below this linear speed (m/s), the robot is considered stopped.
  double linear_velocity_epsilon_ {0.02};

  /// @brief Below this angular speed (rad/s), the robot is considered stopped.
  double angular_velocity_epsilon_ {0.05};

  /// @brief Seconds the "stopped" condition must hold, uninterrupted, before it is trusted.
  double debounce_duration_ {0.2};

  /// @brief Since when the robot has been continuously stopped; reset the moment it moves.
  std::optional<crom::Time> stopped_since_;
};

}  // namespace easynav

#endif  // EASYNAV_DIAGNOSTIC_RECOVERY__EVALUATORS__OBSTACLETOOCLOSEEVALUATOR_HPP_
