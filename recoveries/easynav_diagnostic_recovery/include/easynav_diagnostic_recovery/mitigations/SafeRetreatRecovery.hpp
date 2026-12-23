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
/// \brief A mitigation that moves the robot straight away from an obstacle that is too close.

#ifndef EASYNAV_DIAGNOSTIC_RECOVERY__MITIGATIONS__SAFERETREATRECOVERY_HPP_
#define EASYNAV_DIAGNOSTIC_RECOVERY__MITIGATIONS__SAFERETREATRECOVERY_HPP_

#include "easynav_diagnostic_recovery/ObstacleProximity.hpp"
#include "easynav_diagnostic_recovery/RecoveryMitigationBase.hpp"

namespace easynav
{

/**
 * @class SafeRetreatRecovery
 * @brief Level-1 movement mitigation: moves straight away from a too-close obstacle.
 *
 * Selected for ERROR diagnostics with hardware_id "obstacle_proximity" (the one of
 * ObstacleTooCloseEvaluator). It commands the robot (requires_control()): a slow, straight
 * motion in every real-time cycle, checking the distance to the nearest obstacle until it
 * is "safe_distance" or more.
 *
 * The direction is chosen in the first cycle and kept: backward if the nearest obstacle is
 * ahead, forward if it is behind or beside (a differential-drive robot cannot strafe; moving
 * along its axis also moves it away from an obstacle beside it). If that way is not clear
 * ("min_clearance" along the corridor the robot sweeps) and the obstacle is roughly beside
 * (60-120 deg), the other way is tried. It fails, stopped, when no way is clear, when the way
 * gets blocked while moving, or without perception.
 *
 * Parameters ("<plugin>."): "retreat_speed" (0.15 m/s), "safe_distance" (0.6 m),
 * "z_min_filter" (0.0 m: points below it are not obstacles) and "min_clearance" (0.05 m).
 * The radius and the height of the robot are the ones of its geometry.
 */
class SafeRetreatRecovery : public easynav_diagnostic_recovery::RecoveryMitigationBase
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
  double retreat_speed_ {0.15};  ///< m/s, the magnitude
  double safe_distance_ {0.6};   ///< m: far enough, the retreat is done
  double z_min_filter_ {0.0};    ///< m: points below it (robot frame) are not obstacles
  double robot_height_ {0.5};    ///< m: points above it are not obstacles
  double robot_radius_ {0.3};    ///< m
  double min_clearance_ {0.05};  ///< m free required along the way it moves
  int direction_ {0};            ///< +1 forward, -1 backward, 0 not chosen yet
  /// What it looks at the obstacles with: kept, so that a real-time cycle allocates nothing.
  easynav_diagnostic_recovery::ProximityMemory memory_;
};

}  // namespace easynav

#endif  // EASYNAV_DIAGNOSTIC_RECOVERY__MITIGATIONS__SAFERETREATRECOVERY_HPP_
