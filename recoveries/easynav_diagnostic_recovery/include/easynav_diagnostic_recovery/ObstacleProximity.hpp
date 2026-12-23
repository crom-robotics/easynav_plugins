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
/// \brief How close the nearest obstacle is, and how far the robot can move straight.

#ifndef EASYNAV_DIAGNOSTIC_RECOVERY__OBSTACLEPROXIMITY_HPP_
#define EASYNAV_DIAGNOSTIC_RECOVERY__OBSTACLEPROXIMITY_HPP_

#include <limits>

#include "crom/crom.hpp"
#include "pcl/point_cloud.h"
#include "pcl/point_types.h"

#include "easynav_common/types/NavState.hpp"
#include "easynav_sensors/types/PointPerception.hpp"

namespace easynav_diagnostic_recovery
{

/**
 * @struct ObstacleProximity
 * @brief Distance and bearing (both in the robot frame) of the nearest perceived point.
 */
struct ObstacleProximity
{
  /// @brief Distance to the nearest perceived point (m). +infinity if there is none.
  double distance {std::numeric_limits<double>::infinity()};
  /// @brief Bearing to it (rad), 0 = straight ahead, atan2 convention.
  double bearing {0.0};
  /// @brief Whether any point perception had data. If not, distance = +infinity means
  /// "unknown", not "nothing near".
  bool perceived {false};
};

/// @brief What a query works with. Code that asks in every real-time cycle keeps one (a member)
/// and gives it: the query allocates nothing once warm.
struct ProximityMemory
{
  easynav::PointPerceptionsOpsView view;
  pcl::PointCloud<pcl::PointXYZ> cloud;
};

/**
 * @brief Finds the perceived point nearest to the robot, whatever it is commanded to do.
 *
 * A static query ("how close is the nearest obstacle right now"), for evaluators and
 * mitigations that reason about proximity apart from the current motion: whether it is safe
 * to resume, or which way to retreat.
 *
 * @param perceptions The points of the sensors (RecoveryPluginBase::point_perceptions()).
 * @param tf The transforms of who asks, as its loop sees them (RecoveryPluginBase::tf()).
 * @param z_min Points below this height (robot frame) are ignored, e.g. the ground.
 * @param z_max Points above this height (robot frame) are ignored, e.g. above the robot.
 * @return Distance and bearing of the nearest point; distance = +infinity if no point is in
 * range (see ObstacleProximity::perceived).
 */
ObstacleProximity compute_nearest_obstacle(
  const easynav::PointPerceptions & perceptions, crom::Tf & tf,
  double z_min = -std::numeric_limits<double>::infinity(),
  double z_max = std::numeric_limits<double>::infinity());

/// @brief The same, working in \p memory: for a real-time step.
ObstacleProximity compute_nearest_obstacle(
  const easynav::PointPerceptions & perceptions, crom::Tf & tf, double z_min, double z_max,
  ProximityMemory & memory);

/// @brief The same, with every point perception of the navigation state. It looks the
/// perceptions up (a lock, a list): not for a real-time step, which keeps a reader.
ObstacleProximity compute_nearest_obstacle(
  const easynav::NavState & nav_state, crom::Tf & tf,
  double z_min = -std::numeric_limits<double>::infinity(),
  double z_max = std::numeric_limits<double>::infinity());

/**
 * @brief How far the robot can move straight along its x axis before touching a perceived
 * point.
 *
 * Only the points in the corridor the robot sweeps (|y| < \p robot_radius) and on the side
 * it moves towards count. Used to check that a straight escape (forward or backward) is
 * clear.
 *
 * @param perceptions The points of the sensors (RecoveryPluginBase::point_perceptions()).
 * @param tf The transforms of who asks, as its loop sees them (RecoveryPluginBase::tf()).
 * @param direction +1 to move forward, -1 backward.
 * @param robot_radius The circumscribed radius of the robot (m).
 * @param z_min Points below this height (robot frame) are ignored.
 * @param z_max Points above this height (robot frame) are ignored.
 * @return The free distance (m): 0 if already touching, +infinity if nothing is in the way.
 * Without any valid perception, 0 (nothing says it is clear).
 */
double free_distance_along_x(
  const easynav::PointPerceptions & perceptions, crom::Tf & tf, int direction,
  double robot_radius,
  double z_min = -std::numeric_limits<double>::infinity(),
  double z_max = std::numeric_limits<double>::infinity());

/// @brief The same, working in \p memory: for a real-time step.
double free_distance_along_x(
  const easynav::PointPerceptions & perceptions, crom::Tf & tf, int direction,
  double robot_radius, double z_min, double z_max, ProximityMemory & memory);

/// @brief The same, with every point perception of the navigation state. Not for a
/// real-time step.
double free_distance_along_x(
  const easynav::NavState & nav_state, crom::Tf & tf, int direction, double robot_radius,
  double z_min = -std::numeric_limits<double>::infinity(),
  double z_max = std::numeric_limits<double>::infinity());

}  // namespace easynav_diagnostic_recovery

#endif  // EASYNAV_DIAGNOSTIC_RECOVERY__OBSTACLEPROXIMITY_HPP_
