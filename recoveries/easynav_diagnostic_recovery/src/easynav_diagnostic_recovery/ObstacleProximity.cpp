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

#include "easynav_diagnostic_recovery/ObstacleProximity.hpp"

#include <algorithm>
#include <cmath>

#include "easynav_common/TFInfo.hpp"
#include "easynav_sensors/types/PointPerception.hpp"

namespace easynav_diagnostic_recovery
{

namespace
{

bool any_valid(const easynav::PointPerceptions & perceptions)
{
  for (const auto & perception : perceptions) {
    if (perception && perception->valid) {return true;}
  }
  return false;
}

}  // namespace

ObstacleProximity compute_nearest_obstacle(
  const easynav::PointPerceptions & perceptions, crom::Tf & tf, double z_min, double z_max)
{
  ProximityMemory memory;
  return compute_nearest_obstacle(perceptions, tf, z_min, z_max, memory);
}

ObstacleProximity compute_nearest_obstacle(
  const easynav::PointPerceptions & perceptions, crom::Tf & tf, double z_min, double z_max,
  ProximityMemory & memory)
{
  ObstacleProximity result;
  result.perceived = any_valid(perceptions);
  if (!result.perceived) {
    return result;
  }

  const auto & cloud = memory.cloud;
  memory.view.look_at(perceptions).fuse(tf, easynav::get_tf_info().robot_frame)
  .as_points(memory.cloud);

  double min_dist_sq = std::numeric_limits<double>::infinity();
  double nearest_x = 0.0;
  double nearest_y = 0.0;
  for (const auto & p : cloud.points) {
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) {continue;}
    if (p.z < z_min || p.z > z_max) {continue;}
    const double d_sq = static_cast<double>(p.x) * p.x + static_cast<double>(p.y) * p.y;
    if (d_sq < min_dist_sq) {
      min_dist_sq = d_sq;
      nearest_x = p.x;
      nearest_y = p.y;
    }
  }

  if (std::isfinite(min_dist_sq)) {
    result.distance = std::sqrt(min_dist_sq);
    result.bearing = std::atan2(nearest_y, nearest_x);
  }
  return result;
}

ObstacleProximity compute_nearest_obstacle(
  const easynav::NavState & nav_state, crom::Tf & tf, double z_min, double z_max)
{
  return compute_nearest_obstacle(
    easynav::get_by_type<easynav::PointPerception>(nav_state), tf, z_min, z_max);
}

double free_distance_along_x(
  const easynav::PointPerceptions & perceptions, crom::Tf & tf, int direction,
  double robot_radius, double z_min, double z_max)
{
  ProximityMemory memory;
  return free_distance_along_x(perceptions, tf, direction, robot_radius, z_min, z_max, memory);
}

double free_distance_along_x(
  const easynav::PointPerceptions & perceptions, crom::Tf & tf, int direction,
  double robot_radius, double z_min, double z_max, ProximityMemory & memory)
{
  if (!any_valid(perceptions)) {
    return 0.0;
  }

  const auto & cloud = memory.cloud;
  memory.view.look_at(perceptions).fuse(tf, easynav::get_tf_info().robot_frame)
  .as_points(memory.cloud);

  double free = std::numeric_limits<double>::infinity();
  for (const auto & p : cloud.points) {
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) {continue;}
    if (p.z < z_min || p.z > z_max) {continue;}
    const double ahead = direction * static_cast<double>(p.x);  // Along the motion.
    const double lateral = std::abs(static_cast<double>(p.y));
    if (lateral >= robot_radius || ahead <= 0.0) {continue;}  // Outside the swept corridor.
    // The disk of the robot touches the point once its centre is this far along x from it.
    const double reach = std::sqrt(robot_radius * robot_radius - lateral * lateral);
    free = std::min(free, std::max(0.0, ahead - reach));
  }
  return free;
}

double free_distance_along_x(
  const easynav::NavState & nav_state, crom::Tf & tf, int direction, double robot_radius,
  double z_min, double z_max)
{
  return free_distance_along_x(
    easynav::get_by_type<easynav::PointPerception>(nav_state), tf, direction, robot_radius,
    z_min, z_max);
}

}  // namespace easynav_diagnostic_recovery
