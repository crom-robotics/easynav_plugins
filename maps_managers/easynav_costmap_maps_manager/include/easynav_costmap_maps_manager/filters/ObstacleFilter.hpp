// Copyright 2025 Intelligent Robotics Lab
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


#ifndef EASYNAV_COSTMAP_MAPS_MANAGER__FILTERS__OBSTACLEFILTER_HPP_
#define EASYNAV_COSTMAP_MAPS_MANAGER__FILTERS__OBSTACLEFILTER_HPP_

#include <chrono>
#include <optional>
#include <string>

#include "crom/crom.hpp"

#include "easynav_common/types/NavState.hpp"
#include "easynav_sensors/types/PointPerception.hpp"

#include "easynav_costmap_maps_manager/filters/CostmapFilter.hpp"

namespace easynav
{

/// @brief Marks in the dynamic map the cells where the sensors see something.
class ObstacleFilter : public CostmapFilter
{
public:
  ObstacleFilter();

  /// @throws std::runtime_error if a parameter is not a number.
  void on_initialize() override;

protected:
  /// Marks in the map of `layers` the points of the perceptions of the navigation state
  /// (sensors in no group), around "robot_pose" if there is one.
  void update(NavState & nav_state, CostmapLayers & layers) override;

  /// Points below this height (m, map frame) are ignored: floor hits ("<plugin>.min_height")
  double min_height_ {0.1};

  /// Only points within this distance (m) of the robot, along x and along y of the map frame,
  /// update the map ("<plugin>.update_distance"); 0 or less: every point does.
  double update_distance_ {5.0};

  /// One warning per second of each thing that may be missing in every cycle.
  crom::Throttle no_perceptions_ {std::chrono::seconds(1)};
  PointPerceptionsReader perceptions_;  ///< The point perceptions of the sensors in no group.
  bool initialized_ {false};
};

}  // namespace easynav

#endif  // EASYNAV_COSTMAP_MAPS_MANAGER__FILTERS__OBSTACLEFILTER_HPP_
