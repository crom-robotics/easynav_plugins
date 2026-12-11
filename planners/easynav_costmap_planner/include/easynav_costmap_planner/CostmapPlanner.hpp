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

/// \file
/// \brief Declaration of the CostmapPlanner class implementing A* path planning using Costmap2D.

#ifndef EASYNAV_COSTMAP_PLANNER__COSTMAPPLANNER_HPP_
#define EASYNAV_COSTMAP_PLANNER__COSTMAPPLANNER_HPP_

#include <chrono>
#include <cstdint>
#include <optional>
#include <vector>

#include "crom/crom.hpp"

#include "crom/geometry_msgs/msg/pose.hpp"
#include "crom/easynav_interfaces/msg/costmap.hpp"
#include "crom/nav_msgs/msg/goals.hpp"
#include "crom/nav_msgs/msg/odometry.hpp"
#include "crom/nav_msgs/msg/path.hpp"

#include "easynav_core/PlannerMethodBase.hpp"
#include "easynav_costmap_common/costmap_2d.hpp"

namespace easynav
{

/// \brief A planner implementing the A* algorithm on a Costmap2D grid.
///
/// This class generates a collision-free path using A* search over a 2D costmap.
/// It supports cost-based penalties and anisotropic movement costs.
class CostmapPlanner : public PlannerMethodBase
{
public:
  /**
   * @brief Default constructor.
   *
   * Initializes internal parameters and configuration values.
   */
  CostmapPlanner();

  /**
   * @brief Initializes the planner.
   *
   * Reads its parameters and opens the topic of its path ("<node>/<plugin>/path").
   *
   * @throws std::runtime_error if initialization fails.
   */
  void on_initialize() override;

  /**
   * @brief Executes a planning cycle using the current navigation state.
   *
   * Computes a path from the robot's current pose to the goal using A*.
   *
   * @param cycle The cycle it runs in: its time is the time of the whole update.
   */
  void update(crom::Cycle & cycle) override;

protected:
  double cost_factor_;        ///< Scaling factor applied to cell cost values.
  double inflation_penalty_;  ///< Extra cost penalty for paths near inflated obstacles.
  double heuristic_scale_ {1.0};  ///< Scaling factor applied to the heuristic term in A*.
  bool continuous_replan_ {true};    ///< Wheter replan path at freq time
  crom::nav_msgs::msg::Path current_path_;  ///< Most recently computed path.
  std::optional<crom::In<crom::nav_msgs::msg::Goals>> goals_;  ///< Where to go: "goals".
  /// Where the robot is: "odometry/filtered".
  std::optional<crom::In<crom::nav_msgs::msg::Odometry>> robot_pose_;
  /// The costmap, with its exact costs: "global_costmap/costmap_raw".
  std::optional<crom::In<crom::easynav_interfaces::msg::Costmap>> costmap_in_;
  /// The last costmap that arrived, if it made sense; and the instant of what it shows.
  std::optional<Costmap2D> costmap_;
  crom::Time costmap_time_;
  crom::Throttle bad_costmap_ {std::chrono::seconds(1)};
  crom::Throttle costmap_elsewhere_ {std::chrono::seconds(1)};

  /// @brief The costmap, taken again when a new one arrived; nullptr while there is none
  /// that makes sense (then nothing is planned).
  const Costmap2D * costmap();
  crom::geometry_msgs::msg::Pose current_goal_;  ///< Current goal.

  /// What the last plan was made from, to skip planning again when nothing changed.
  int last_sx_ {-1};
  int last_sy_ {-1};
  crom::geometry_msgs::msg::Pose last_goal_pose_;
  crom::Time last_plan_time_;

  /**
   * @brief Internal A* path planning routine.
   *
   * Computes a path on the given costmap from the start pose to the goal pose.
   *
   * Movement cost is influenced by:
   * - The cost of each cell (retrieved from the costmap).
   * - Additional inflation penalties near obstacles.
   * - Anisotropic weights for axial vs diagonal movement.
   *
   * @param map The costmap to plan over.
   * @param start The robot's starting pose in world coordinates.
   * @param goal The goal pose in world coordinates.
   * @return A vector of poses representing the planned path.
   */
  std::vector<crom::geometry_msgs::msg::Pose> a_star_path(
    const Costmap2D & map,
    const crom::geometry_msgs::msg::Pose & start,
    const crom::geometry_msgs::msg::Pose & goal);

  /// @brief Gives an empty path, so a failed plan never keeps the last one.
  void clear_current_path(crom::Time now);
};

}  // namespace easynav

#endif  // EASYNAV_COSTMAP_PLANNER__COSTMAPPLANNER_HPP_
