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
/// \brief Declaration of the CollisionSafetyReflex plugin.

#ifndef EASYNAV_DIAGNOSTIC_RECOVERY__REFLEXES__COLLISIONSAFETYREFLEX_HPP_
#define EASYNAV_DIAGNOSTIC_RECOVERY__REFLEXES__COLLISIONSAFETYREFLEX_HPP_

#include <chrono>
#include <cstddef>
#include <optional>
#include <vector>

#include "pcl/point_cloud.h"
#include "pcl/point_types.h"

#include "crom/crom.hpp"
#include "crom/visualization_msgs/msg/marker_array.hpp"

#include "easynav_common/types/NavState.hpp"
#include "easynav_diagnostic_recovery/SafetyReflexBase.hpp"

namespace easynav
{

/**
 * @class CollisionSafetyReflex
 * @brief Reference level-0 safety reflex: stops the robot on imminent collision.
 *
 * Run in every real-time cycle, right before the command goes out, whether it comes from the
 * controller or from a recovery mitigation that moves the robot.
 *
 * Forward-projects the command against the nearby points of the sensors to decide whether
 * going on would cause a collision within the current braking distance.
 *
 * Fails safe: commanded to move with no valid point perception, it cannot check, so it
 * brakes too. Rotating in place is allowed.
 *
 * With "debug_markers" it shows what it looks at on "collision_area", while somebody reads it.
 *
 * Once warm, a cycle allocates nothing but the text of its warning, once a second at most,
 * while it brakes.
 */
class CollisionSafetyReflex : public easynav_diagnostic_recovery::SafetyReflexBase
{
public:
  /// The most points shown in the markers: what the output has room for.
  static constexpr std::size_t kMaxMarkerPoints = 4096;

  CollisionSafetyReflex() = default;
  ~CollisionSafetyReflex() = default;

  void on_initialize() override;

protected:
  bool check(NavState & nav_state) override;
  void mitigate(NavState & nav_state) override;

private:
  void publish_collision_zone_marker(
    const std::vector<double> & min,
    const std::vector<double> & max,
    const pcl::PointCloud<pcl::PointXYZ> & cloud,
    bool imminent_collision,
    crom::Time stamp);

  bool debug_markers_ {false};
  double robot_radius_ {0.3};   // robot_geometry
  double robot_height_ {0.5};   // robot_geometry
  double z_min_filter_ {0.0};
  double brake_acc_ {0.5};
  double safety_margin_ {0.1};
  double downsample_leaf_size_ {0.1};

  // The box it looks at, kept: no list made in every cycle.
  std::vector<double> box_min_ {0.0, 0.0, 0.0};
  std::vector<double> box_max_ {0.0, 0.0, 0.0};
  // The points in it, and the view it takes them with: kept too.
  PointPerceptionsOpsView view_;
  pcl::PointCloud<pcl::PointXYZ> cloud_;

  crom::Time collision_stamp_;
  bool no_perception_ {false};  ///< Why check() last triggered: no data, or a collision.
  // Only with debug_markers.
  std::optional<crom::Out<crom::visualization_msgs::msg::MarkerArray>> collision_marker_pub_;
  crom::visualization_msgs::msg::MarkerArray markers_;
  // Its own: the warning of one reflex does not silence another's.
  crom::Throttle stopping_log_ {std::chrono::seconds(1)};
};

}  // namespace easynav

#endif  // EASYNAV_DIAGNOSTIC_RECOVERY__REFLEXES__COLLISIONSAFETYREFLEX_HPP_
