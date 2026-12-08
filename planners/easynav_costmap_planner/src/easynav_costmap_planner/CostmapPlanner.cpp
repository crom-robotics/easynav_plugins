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
/// \brief Implementation of the CostmapPlanner class using A* on Costmap2D.

#include <stdexcept>
#include <chrono>
#include <cstdint>
#include <queue>
#include <unordered_map>
#include <algorithm>
#include <cmath>
#include <tuple>

#include "easynav_costmap_planner/CostmapPlanner.hpp"
#include "easynav_common/TFInfo.hpp"
#include "easynav_common/Time.hpp"

#include "nav_msgs/msg/goals.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "easynav_costmap_common/costmap_2d.hpp"
#include "easynav_costmap_common/cost_values.hpp"

namespace easynav
{

struct GridNode
{
  int x, y;
  double cost;
  double priority;
  bool operator>(const GridNode & other) const
  {
    return priority > other.priority;
  }
};

static double heuristic(int x1, int y1, int x2, int y2)
{
  return std::hypot(x2 - x1, y2 - y1);
}

static std::vector<std::pair<int, int>> neighbors8 = {
  {-1, -1}, {-1, 0}, {-1, 1},
  {0, -1}, {0, 1},
  {1, -1}, {1, 0}, {1, 1}
};

static double compute_path_length(const nav_msgs::msg::Path & path)
{
  double total_length = 0.0;
  for (size_t i = 1; i < path.poses.size(); ++i) {
    const auto & p1 = path.poses[i - 1].pose.position;
    const auto & p2 = path.poses[i].pose.position;
    total_length += std::hypot(p2.x - p1.x, p2.y - p1.y);
  }
  return total_length;
}

// Simple path smoother: moving average over a sliding window in XY.
// Keeps endpoints unchanged to preserve exact start and goal.
// Whether the straight segment a-b crosses no cell in collision.
static bool segment_free(
  const Costmap2D & map, const geometry_msgs::msg::Point & a, const geometry_msgs::msg::Point & b)
{
  const double step = map.getResolution() / 10.0;  // Fine enough not to skip a cell corner.
  const int n = std::max(1, static_cast<int>(std::ceil(std::hypot(b.x - a.x, b.y - a.y) / step)));
  for (int k = 0; k <= n; ++k) {
    const double t = static_cast<double>(k) / n;
    unsigned int mx, my;
    if (!map.worldToMap(a.x + t * (b.x - a.x), a.y + t * (b.y - a.y), mx, my) ||
      map.getCost(mx, my) >= INSCRIBED_INFLATED_OBSTACLE)
    {
      return false;
    }
  }
  return true;
}

static void smooth_path(
  std::vector<geometry_msgs::msg::Pose> & poses, const Costmap2D & map, int window_size = 5)
{
  if (poses.size() < 3 || window_size <= 1) {
    return;
  }

  // Ensure window_size is odd and at least 3
  if (window_size < 3) {
    window_size = 3;
  }
  if (window_size % 2 == 0) {
    window_size += 1;
  }

  const int half = window_size / 2;
  const size_t n = poses.size();
  std::vector<geometry_msgs::msg::Pose> original = poses;

  // Leave first and last pose untouched
  for (size_t i = 1; i + 1 < n; ++i) {
    double sum_x = 0.0;
    double sum_y = 0.0;
    int count = 0;

    const int begin = static_cast<int>(std::max<size_t>(
        0,
        i > static_cast<size_t>(half) ? i - half : 0));
    const int end = static_cast<int>(std::min<size_t>(n - 1, i + half));

    for (int j = begin; j <= end; ++j) {
      sum_x += original[j].position.x;
      sum_y += original[j].position.y;
      ++count;
    }

    if (count > 0) {
      geometry_msgs::msg::Point smoothed = poses[i].position;
      smoothed.x = sum_x / static_cast<double>(count);
      smoothed.y = sum_y / static_cast<double>(count);
      // Keep the original pose if smoothing would take the path through an obstacle.
      if (segment_free(map, poses[i - 1].position, smoothed) &&
        segment_free(map, smoothed, original[i + 1].position))
      {
        poses[i].position = smoothed;
      }
    }
  }
}

CostmapPlanner::CostmapPlanner()
{
  NavState::register_printer<nav_msgs::msg::Path>(
    [](const nav_msgs::msg::Path & path) {
      std::ostringstream ret;
      ret << "{ " << to_seconds(to_ns(path.header.stamp)) << " } Path with " <<
        path.poses.size() << " poses and length "
          << compute_path_length(path) << " m.";
      return ret.str();
    });
}

void CostmapPlanner::on_initialize()
{
  cost_factor_ = parameter("cost_factor", 2.0);
  inflation_penalty_ = parameter("inflation_penalty", 5.0);
  heuristic_scale_ = parameter("heuristic_scale", 1.0);
  continuous_replan_ = parameter("continuous_replan", true);

  goals_.emplace(get_component().connect<nav_msgs::msg::Goals>("/goals"));
  robot_pose_.emplace(get_component().connect<nav_msgs::msg::Odometry>("/odometry/filtered"));
  costmap_in_.emplace(
    get_component().connect<easynav_interfaces::msg::Costmap>("/global_costmap/costmap_raw"));
  costmap_.reset();
  costmap_time_ = 0;
}

const Costmap2D * CostmapPlanner::costmap()
{
  if (costmap_in_ && costmap_in_->updated()) {
    const easynav_interfaces::msg::Costmap * msg = costmap_in_->get();
    // A costmap that makes no sense is not planned on, nor is the old one as if it were new.
    costmap_.reset();
    if (msg != nullptr && msg->header.frame_id == get_tf_info().map_frame) {
      try {
        costmap_.emplace(*msg);
        costmap_time_ = to_ns(msg->header.stamp);
      } catch (const std::invalid_argument & e) {
        if (bad_costmap_()) {
          get_component().error(
            "[%s] a costmap that makes no sense: %s", get_plugin_name().c_str(), e.what());
        }
      }
    } else if (msg != nullptr && costmap_elsewhere_()) {
      get_component().error(
        "[%s] a costmap in frame '%s', not in '%s'", get_plugin_name().c_str(),
        msg->header.frame_id.c_str(), get_tf_info().map_frame.c_str());
    }
  }
  return costmap_ ? &*costmap_ : nullptr;
}

void CostmapPlanner::update(crom::Cycle & cycle, NavState & /*nav_state*/)
{
  const nav_msgs::msg::Goals * goals_in = goals_->get();
  const nav_msgs::msg::Odometry * robot_pose_in = robot_pose_->get();
  const Costmap2D * costmap_now = costmap();
  if (goals_in == nullptr || robot_pose_in == nullptr) {
    return;
  }
  if (costmap_now == nullptr) {
    // No map to plan on: nothing to follow either.
    clear_current_path(cycle.now_ns());
    return;
  }

  // The same instant for everything this update does
  const std::int64_t now = cycle.now_ns();

  const auto & goals = *goals_in;
  if (goals.goals.empty()) {
    clear_current_path(now);
    return;
  }

  const auto & map = *costmap_now;
  const auto & robot_pose = *robot_pose_in;
  const auto & goal = goals.goals.front().pose;
  const auto tf_info = get_tf_info();

  const std::int64_t latest_stamp = std::max(
    {costmap_time_, to_ns(robot_pose.header.stamp),
      to_ns(goals.goals.front().header.stamp)});
  current_path_.header.stamp = to_stamp(latest_stamp);

  if (goals.header.frame_id != tf_info.map_frame) {
    get_component().warn("Goals frame is not '%s': %s", tf_info.map_frame.c_str(),
      goals.header.frame_id.c_str());
    clear_current_path(now);
    return;
  }

  unsigned int gx, gy;
  if (!map.worldToMap(goal.position.x, goal.position.y, gx, gy)) {
    get_component().warn("Goal (%.2f, %.2f) is outside the map", goal.position.x,
      goal.position.y);
    clear_current_path(now);
    return;
  }

  if (!continuous_replan_ &&
    to_ns(goals.header.stamp) < to_ns(current_path_.header.stamp) &&
    goals.goals.front().pose == current_goal_)
  {
    return;
  }

  current_goal_ = goal;

  // Lightweight skip: if inputs unchanged, avoid recomputation for a short window
  unsigned int sx_chk, sy_chk;
  if (map.worldToMap(
      robot_pose.pose.pose.position.x, robot_pose.pose.pose.position.y, sx_chk,
      sy_chk))
  {
    const bool same_start_cell = (static_cast<int>(sx_chk) == last_sx_) &&
      (static_cast<int>(sy_chk) == last_sy_);
    const bool same_goal_pose = (
      std::fabs(goal.position.x - last_goal_pose_.position.x) < 1e-6 &&
      std::fabs(goal.position.y - last_goal_pose_.position.y) < 1e-6 &&
      goal.orientation.x == last_goal_pose_.orientation.x &&
      goal.orientation.y == last_goal_pose_.orientation.y &&
      goal.orientation.z == last_goal_pose_.orientation.z &&
      goal.orientation.w == last_goal_pose_.orientation.w);

    // The first time, the window starts now
    if (last_plan_time_ == 0) {
      last_plan_time_ = now;
    }
    const double since_last = to_seconds(now - last_plan_time_);
    // Only allow skipping when continuous_replan_ is disabled (event-based planning)
    if (!continuous_replan_ && same_start_cell && same_goal_pose && since_last < 0.05) {
      // Skip re-planning when nothing relevant changed recently
      set_path(current_path_);
      return;
    }
  }

  auto poses = a_star_path(map, robot_pose.pose.pose, goal);
  if (!poses.empty()) {
    // Apply a light smoothing to the raw grid path
    smooth_path(poses, map);

    current_path_.poses.clear();
    current_path_.header.stamp = to_stamp(now);
    current_path_.header.frame_id = goals.header.frame_id;
    for (const auto & pose : poses) {
      geometry_msgs::msg::PoseStamped pose_stamped;
      pose_stamped.header.frame_id = goals.header.frame_id;
      pose_stamped.header.stamp = current_path_.header.stamp;
      pose_stamped.pose = pose;
      current_path_.poses.push_back(pose_stamped);
    }
    // Update last inputs snapshot
    unsigned int sx, sy;
    if (map.worldToMap(robot_pose.pose.pose.position.x, robot_pose.pose.pose.position.y, sx, sy)) {
      last_sx_ = static_cast<int>(sx);
      last_sy_ = static_cast<int>(sy);
    }
    last_goal_pose_ = goal;
    last_plan_time_ = now;
    set_path(current_path_);
  } else {
    // No route to the goal.
    clear_current_path(now);
  }
}

void CostmapPlanner::clear_current_path(std::int64_t now)
{
  if (!current_path_.poses.empty()) {
    current_path_.poses.clear();
    current_path_.header.stamp = to_stamp(now);
  }
  set_path(current_path_);
}

std::vector<geometry_msgs::msg::Pose> CostmapPlanner::a_star_path(
  const Costmap2D & map,
  const geometry_msgs::msg::Pose & start,
  const geometry_msgs::msg::Pose & goal)
{
  unsigned int sx, sy, gx, gy;
  if (!map.worldToMap(start.position.x, start.position.y, sx, sy)) {return {};}
  if (!map.worldToMap(goal.position.x, goal.position.y, gx, gy)) {return {};}

  int width = map.getSizeInCellsX();
  // Precompute constants used inside the neighbor loop
  const double axial_cost = 1.0;
  const double diagonal_cost = std::sqrt(2.0);
  auto idx = [&](int x, int y) {return y * width + x;};

  std::priority_queue<GridNode, std::vector<GridNode>, std::greater<>> open;

  const int height = map.getSizeInCellsY();
  const int total_cells = width * height;
  std::vector<int> parent_x(total_cells, -1);
  std::vector<int> parent_y(total_cells, -1);
  std::vector<double> cost_so_far(total_cells, std::numeric_limits<double>::infinity());

  const double initial_h = heuristic(
    static_cast<int>(sx), static_cast<int>(sy),
    static_cast<int>(gx), static_cast<int>(gy)) * heuristic_scale_;
  open.push(GridNode{static_cast<int>(sx), static_cast<int>(sy), 0.0, initial_h});
  cost_so_far[idx(sx, sy)] = 0.0;

  // A robot already inside the inflated zone (e.g. after cutting a corner) may leave it: the
  // inscribed cells within its inscribed radius are traversable. Never lethal or unknown cells.
  const bool escaping = map.getCost(sx, sy) >= INSCRIBED_INFLATED_OBSTACLE;
  const double escape_cells = get_robot_geometry().inscribed_radius / map.getResolution() + 1.0;

  while (!open.empty()) {
    auto current = open.top();
    open.pop();
    if (current.x == static_cast<int>(gx) && current.y == static_cast<int>(gy)) {break;}

    for (auto [dx, dy] : neighbors8) {
      int nx = current.x + dx;
      int ny = current.y + dy;
      if (!map.inBounds(nx, ny)) {continue;}

      uint8_t cell_cost = map.getCost(nx, ny);
      // Reject cells that would cause collision (>= INSCRIBED_INFLATED_OBSTACLE = 253)
      if (cell_cost >= INSCRIBED_INFLATED_OBSTACLE) {
        const bool leaving = escaping && cell_cost == INSCRIBED_INFLATED_OBSTACLE &&
          std::hypot(nx - static_cast<int>(sx), ny - static_cast<int>(sy)) <= escape_cells;
        if (!leaving) {continue;}
      }

      const double normalized_cost =
        static_cast<double>(cell_cost) / INSCRIBED_INFLATED_OBSTACLE;
      const double traversal_cost =
        1.0 + (cost_factor_ + inflation_penalty_) * normalized_cost;

      double step_cost = (dx == 0 || dy == 0) ? axial_cost : diagonal_cost;
      double new_cost = cost_so_far[idx(current.x, current.y)] + traversal_cost * step_cost;
      int nid = idx(nx, ny);

      if (new_cost < cost_so_far[nid]) {
        cost_so_far[nid] = new_cost;
        const double h = heuristic(nx, ny, static_cast<int>(gx), static_cast<int>(gy)) *
          heuristic_scale_;
        open.push(GridNode{nx, ny, new_cost, new_cost + h});
        parent_x[nid] = current.x;
        parent_y[nid] = current.y;
      }
    }
  }

  if (!std::isfinite(cost_so_far[idx(static_cast<int>(gx), static_cast<int>(gy))])) {
    // Goal never reached: unreachable.
    return {};
  }

  std::vector<geometry_msgs::msg::Pose> path;
  int cx = static_cast<int>(gx), cy = static_cast<int>(gy);
  while (parent_x[idx(cx, cy)] != -1) {
    double wx, wy;
    map.mapToWorld(cx, cy, wx, wy);
    geometry_msgs::msg::Pose pose;
    pose.position.x = wx;
    pose.position.y = wy;
    pose.orientation = goal.orientation;
    path.push_back(pose);
    int px = parent_x[idx(cx, cy)];
    int py = parent_y[idx(cx, cy)];
    cx = px;
    cy = py;
  }
  std::reverse(path.begin(), path.end());

  // Zero hops: start and goal are the same cell.
  if (path.empty()) {path.push_back(goal);}
  return path;
}

}  // namespace easynav

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(easynav::CostmapPlanner, easynav::PlannerMethodBase)
