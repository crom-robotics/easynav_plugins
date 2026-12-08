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


#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <string>

#include "easynav_costmap_common/costmap_2d.hpp"
#include "easynav_common/TFInfo.hpp"
#include "easynav_common/types/NavState.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "easynav_sensors/types/PointPerception.hpp"

#include "easynav_costmap_common/cost_values.hpp"

#include "easynav_costmap_maps_manager/filters/ObstacleFilter.hpp"


namespace easynav
{

ObstacleFilter::ObstacleFilter()
{
}

void
ObstacleFilter::on_initialize()
{
  min_height_ = parameter("min_height", min_height_);
  update_distance_ = parameter("update_distance", update_distance_);
  robot_pose_.emplace(get_component().connect<nav_msgs::msg::Odometry>("/odometry/filtered"));

  for (const auto & [name, value] : {std::pair{"min_height", min_height_},
      {"update_distance", update_distance_}})
  {
    if (std::isnan(value)) {
      throw std::runtime_error("[" + plugin_name_ + "] " + name + " is not a number");
    }
  }
}

void
ObstacleFilter::update(crom::Cycle & cycle, crom::Tf & tf, NavState & nav_state)
{
  const auto & perceptions = nav_state.get_no_group<PointPerception>();
  if (perceptions.empty()) {
    if (no_perceptions_()) {
      get_component().warn("[%s] There are no points perceptions", plugin_name_.c_str());
    }
    return;
  }

  if (!nav_state.has("map")) {
    if (no_map_()) {
      get_component().warn("[%s] There is no map in NavState", plugin_name_.c_str());
    }
    return;
  }
  auto dynamic_map_ptr = nav_state.get_ptr<Costmap2D>("map");
  Costmap2D & dynamic_map = *dynamic_map_ptr;

  // No map yet: nothing to mark
  const double resolution = dynamic_map.getResolution();
  if (dynamic_map.getSizeInCellsX() == 0 || dynamic_map.getSizeInCellsY() == 0 ||
    !std::isfinite(resolution) || resolution <= 0.0)
  {
    return;
  }

  const auto tf_info = get_tf_info();

  // The latest of the transforms the points were fused with
  std::int64_t stamp = 0;

  auto view = PointPerceptionsOpsView(perceptions);
  bool cropped = false;
  const nav_msgs::msg::Odometry * robot_pose = robot_pose_->get();
  if (update_distance_ > 0.0 && robot_pose != nullptr) {
    const auto robot = robot_pose->pose.pose.position;
    // A robot that is nowhere has no square around it
    if (std::isfinite(robot.x) && std::isfinite(robot.y)) {
      // Only the square around the robot updates the map. Cropped first, eagerly in the map
      // frame, so that the voxel downsampling (the costly step) only sees the points kept.
      view.fuse(tf, tf_info.map_frame, stamp, false)
      .filter(
        {robot.x - update_distance_, robot.y - update_distance_, min_height_},
        {robot.x + update_distance_, robot.y + update_distance_, NAN}, false)
      .downsample(resolution);
      cropped = true;
    }
  }
  if (!cropped) {
    view.downsample(resolution)
    .fuse(tf, tf_info.map_frame, stamp, false)
    .filter({NAN, NAN, min_height_}, {NAN, NAN, NAN});
  }

  const auto & fused = view.as_points();

  // Points already in the map frame carry no transform: the map is of this cycle
  nav_state.set("map_time", stamp != 0 ? stamp : cycle.now_ns());

  // Where the map is, to tell the points that fall in it
  const double map_min_x = dynamic_map.getOriginX();
  const double map_min_y = dynamic_map.getOriginY();
  const double map_max_x = map_min_x + dynamic_map.getSizeInCellsX() * resolution;
  const double map_max_y = map_min_y + dynamic_map.getSizeInCellsY() * resolution;

  double min_x = std::numeric_limits<double>::max();
  double min_y = std::numeric_limits<double>::max();
  double max_x = std::numeric_limits<double>::lowest();
  double max_y = std::numeric_limits<double>::lowest();
  bool any = false;

  for (const auto & p : fused) {
    // A point that is nowhere is no obstacle
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) {
      continue;
    }
    any = true;
    min_x = std::min(min_x, static_cast<double>(p.x));
    min_y = std::min(min_y, static_cast<double>(p.y));
    max_x = std::max(max_x, static_cast<double>(p.x));
    max_y = std::max(max_y, static_cast<double>(p.y));

    if (p.x < map_min_x || p.y < map_min_y || p.x > map_max_x || p.y > map_max_y) {
      continue;
    }
    unsigned int cx, cy;
    if (dynamic_map.worldToMap(p.x, p.y, cx, cy)) {
      dynamic_map.setCost(cx, cy, LETHAL_OBSTACLE);
    }
  }

  if (any) {
    ObstacleBounds bb{min_x, min_y, max_x, max_y};
    nav_state.set("map.obstacle_bounds", bb);
  }
}

}  // namespace easynav

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(easynav::ObstacleFilter, easynav::CostmapFilter)
