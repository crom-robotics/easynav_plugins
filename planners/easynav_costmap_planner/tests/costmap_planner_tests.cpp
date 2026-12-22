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
/// \brief Tests for CostmapPlanner: a failed plan leaves an empty path, not the previous one.

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "gtest/gtest.h"

#include "crom/nav_msgs/msg/goals.hpp"
#include "crom/nav_msgs/msg/odometry.hpp"
#include "crom/nav_msgs/msg/path.hpp"

#include "easynav_common/Time.hpp"
#include "easynav_common/testing/Domain.hpp"
#include "easynav_common/testing/LogCapture.hpp"
#include "easynav_common/types/NavState.hpp"
#include "easynav_costmap_common/cost_values.hpp"
#include "easynav_costmap_common/costmap_2d.hpp"
#include "easynav_costmap_planner/CostmapPlanner.hpp"

using easynav::NavState;
using Goals = crom::nav_msgs::msg::Goals;
using Odometry = crom::nav_msgs::msg::Odometry;
using Path = crom::nav_msgs::msg::Path;

class TestableCostmapPlanner : public easynav::CostmapPlanner
{
public:
  using CostmapPlanner::a_star_path;

  // One update as its node runs it: a new cycle of its view, in a cycle of its component.
  void step(NavState & nav_state)
  {
    nav_state.begin_cycle();
    easynav::testing::in_cycles(
      get_component(), [&](crom::Cycle & cycle) {internal_update(cycle, nav_state);});
  }
};

class CostmapPlannerTest : public ::testing::Test
{
protected:
  static constexpr unsigned int kCells = 40;
  static constexpr double kResolution = 0.1;

  void SetUp() override
  {
    // A state of its own, and the view of each node that writes or reads in it.
    state_ = NavState();
    mine_ = state_.view("planner_node");
    goal_manager_ = state_.view("system_node");
    localizer_ = state_.view("localizer_node");
    maps_manager_ = state_.view("maps_manager_node");
    controller_ = state_.view("controller_node");

    make_planner(easynav::testing::Parameters());

    // Free 4 x 4 m map, robot near a corner.
    map_ = easynav::Costmap2D(kCells, kCells, kResolution, 0.0, 0.0, easynav::FREE_SPACE);
    send_map();
    send_pose(robot_at(0.55, 0.55));
  }

  static Odometry robot_at(double x, double y)
  {
    Odometry robot;
    robot.header.frame_id = "map";
    robot.pose.pose.position.x = x;
    robot.pose.pose.position.y = y;
    robot.pose.pose.orientation.w = 1.0;
    return robot;
  }

  // What the maps manager does: "map" and the instant it shows, "map_time". Returns it.
  crom::Time send_map()
  {
    const crom::Time stamp = node_->now();
    maps_manager_.set("map", map_);
    maps_manager_.set("map_time", stamp);
    return stamp;
  }

  // What the localizer does: "robot_pose".
  void send_pose(const Odometry & pose)
  {
    localizer_.set("robot_pose", pose);
    pose_sent_ = pose;
  }

  // A planner in a component of its own, with those parameters. The one there was goes first.
  void make_planner(const easynav::testing::Parameters & parameters)
  {
    planner_.reset();
    node_.reset();
    node_ = std::make_unique<crom::Component>("planner_node", "/", parameters.arguments());
    planner_ = std::make_shared<TestableCostmapPlanner>();
    planner_->initialize(*node_, "planner");
  }

  Goals goals_to(double x, double y) const
  {
    Goals goals;
    goals.header.frame_id = "map";
    goals.header.stamp = easynav::to_stamp(node_->now());
    crom::geometry_msgs::msg::PoseStamped goal;
    goal.header = goals.header;
    goal.pose.position.x = x;
    goal.pose.position.y = y;
    goal.pose.orientation.w = 1.0;
    goals.goals.push_back(goal);
    return goals;
  }

  void set_goal(double x, double y) {send_goals(goals_to(x, y));}

  // What the goal manager does: "goals".
  void send_goals(const Goals & goals)
  {
    goal_manager_.set("goals", goals);
    goals_sent_ = goals;
  }

  // One update of the planner, on the view of its node.
  void update() {planner_->step(mine_);}

  // Lethal ring around (x, y).
  void wall_off(double x, double y)
  {
    unsigned int cx, cy;
    ASSERT_TRUE(map_.worldToMap(x, y, cx, cy));
    for (int dx = -2; dx <= 2; ++dx) {
      for (int dy = -2; dy <= 2; ++dy) {
        if (std::abs(dx) == 2 || std::abs(dy) == 2) {
          map_.setCost(cx + dx, cy + dy, easynav::LETHAL_OBSTACLE);
        }
      }
    }
    send_map();
  }

  // Vertical lethal wall at x, across the whole map, optionally leaving a gap at gap_y.
  void vertical_wall(double x, double gap_y = -1.0)
  {
    unsigned int cx, cy, gx = 0, gy = 0;
    ASSERT_TRUE(map_.worldToMap(x, 0.05, cx, cy));
    const bool gap = gap_y >= 0.0 && map_.worldToMap(x, gap_y, gx, gy);
    for (unsigned int y = 0; y < kCells; ++y) {
      if (!gap || y + 1 < gy || y > gy + 1) {
        map_.setCost(cx, y, easynav::LETHAL_OBSTACLE);
      }
    }
    send_map();
  }

  void set_cell(double x, double y, unsigned char cost)
  {
    unsigned int cx, cy;
    ASSERT_TRUE(map_.worldToMap(x, y, cx, cy));
    map_.setCost(cx, cy, cost);
    send_map();
  }

  // Every point along the path's segments, not just its poses, is out of collision.
  void expect_path_clear(const Path & p) const
  {
    for (std::size_t i = 1; i < p.poses.size(); ++i) {
      const auto & a = p.poses[i - 1].pose.position;
      const auto & b = p.poses[i].pose.position;
      const int n = std::max(1, static_cast<int>(std::hypot(b.x - a.x, b.y - a.y) / 0.005));
      for (int k = 0; k <= n; ++k) {
        const double t = static_cast<double>(k) / n;
        const double x = a.x + t * (b.x - a.x);
        const double y = a.y + t * (b.y - a.y);
        unsigned int cx, cy;
        ASSERT_TRUE(map_.worldToMap(x, y, cx, cy));
        EXPECT_LT(map_.getCost(cx, cy), easynav::INSCRIBED_INFLATED_OBSTACLE) <<
          "segment " << i << " (" << a.x << ", " << a.y << ") -> (" << b.x << ", " << b.y <<
          ") crosses (" << x << ", " << y << ")";
      }
    }
  }

  // Lethal rectangle [x0, x1] x [y0, y1] (m).
  void block(double x0, double y0, double x1, double y1)
  {
    unsigned int cx0, cy0, cx1, cy1;
    ASSERT_TRUE(map_.worldToMap(x0, y0, cx0, cy0));
    ASSERT_TRUE(map_.worldToMap(x1, y1, cx1, cy1));
    for (unsigned int x = cx0; x <= cx1; ++x) {
      for (unsigned int y = cy0; y <= cy1; ++y) {
        map_.setCost(x, y, easynav::LETHAL_OBSTACLE);
      }
    }
    send_map();
  }

  // Cells within r (m) of (x, y) at cost, unless already costlier.
  void disc(double x, double y, double r, unsigned char cost)
  {
    for (unsigned int cx = 0; cx < kCells; ++cx) {
      for (unsigned int cy = 0; cy < kCells; ++cy) {
        double wx, wy;
        map_.mapToWorld(cx, cy, wx, wy);
        if (std::hypot(wx - x, wy - y) <= r && map_.getCost(cx, cy) < cost) {
          map_.setCost(cx, cy, cost);
        }
      }
    }
    send_map();
  }

  unsigned char cost_at(const crom::geometry_msgs::msg::Pose & pose) const
  {
    unsigned int cx, cy;
    EXPECT_TRUE(map_.worldToMap(pose.position.x, pose.position.y, cx, cy));
    return map_.getCost(cx, cy);
  }

  // The positions of a path: what two paths made at different times have in common.
  static std::vector<crom::geometry_msgs::msg::Pose> route(const Path & p)
  {
    std::vector<crom::geometry_msgs::msg::Pose> poses;
    for (const auto & pose : p.poses) {poses.push_back(pose.pose);}
    return poses;
  }

  // Whether the planner left a path, as the node that follows it sees it now.
  bool has_path()
  {
    controller_.begin_cycle();
    return controller_.has("path");
  }

  // The path the node that follows it reads in a cycle of its own.
  Path path()
  {
    controller_.begin_cycle();
    EXPECT_TRUE(controller_.has("path"));
    return controller_.has("path") ? controller_.get<Path>("path") : Path();
  }

  easynav::testing::Domain domain_;
  NavState state_;
  NavState mine_;          // The planner's node.
  NavState goal_manager_;  // The writer of "goals".
  NavState localizer_;     // The writer of "robot_pose".
  NavState maps_manager_;  // The writer of "map" and "map_time".
  NavState controller_;    // A reader of "path".
  Goals goals_sent_;
  Odometry pose_sent_;
  std::unique_ptr<crom::Component> node_;
  std::shared_ptr<TestableCostmapPlanner> planner_;
  easynav::Costmap2D map_;
};

TEST_F(CostmapPlannerTest, NothingPlannedWithoutInputs)
{
  // An empty state: nothing to plan with, and nothing left.
  NavState empty;
  NavState mine = empty.view("planner_node");
  planner_->step(mine);
  EXPECT_FALSE(mine.has("path"));
  EXPECT_TRUE(empty.keys_of<Path>().empty());
}

TEST_F(CostmapPlannerTest, ReachableGoalProducesAPathEndingAtTheGoal)
{
  set_goal(3.05, 3.05);
  update();

  ASSERT_TRUE(has_path());
  const auto p = path();
  ASSERT_FALSE(p.poses.empty());
  EXPECT_EQ(p.header.frame_id, "map");
  EXPECT_NEAR(p.poses.back().pose.position.x, 3.05, kResolution);
  EXPECT_NEAR(p.poses.back().pose.position.y, 3.05, kResolution);
}

TEST_F(CostmapPlannerTest, GoalOnTheRobotCellGivesASinglePose)
{
  set_goal(0.55, 0.55);
  update();

  ASSERT_EQ(path().poses.size(), 1u);
}

TEST_F(CostmapPlannerTest, PathGoesThroughTheGapOfAWall)
{
  vertical_wall(2.05, 3.55);
  set_goal(3.05, 0.55);
  update();

  const auto p = path();
  ASSERT_FALSE(p.poses.empty());
  expect_path_clear(p);
}

TEST_F(CostmapPlannerTest, PathAroundACornerNeverCutsIt)
{
  // Block between robot and goal: the path turns around its corners.
  block(1.2, 0.0, 2.4, 2.6);
  set_goal(3.05, 0.55);
  update();

  const auto p = path();
  ASSERT_FALSE(p.poses.empty());
  expect_path_clear(p);
}

TEST_F(CostmapPlannerTest, PathThroughANarrowPassageStaysInside)
{
  // Three-cell gap in a wall: smoothing must not pull the path into its sides.
  vertical_wall(2.05, 2.05);
  set_goal(3.55, 0.55);
  update();

  const auto p = path();
  ASSERT_FALSE(p.poses.empty());
  expect_path_clear(p);
}

TEST_F(CostmapPlannerTest, LowInflationCostDoesNotOutweighASingleCellDetour)
{
  set_cell(2.05, 0.55, 1);

  crom::geometry_msgs::msg::Pose start;
  start.position.x = 0.55;
  start.position.y = 0.55;
  crom::geometry_msgs::msg::Pose goal;
  goal.position.x = 3.45;
  goal.position.y = 0.55;
  goal.orientation.w = 1.0;

  const auto poses = planner_->a_star_path(map_, start, goal);
  ASSERT_FALSE(poses.empty());

  unsigned int low_cost_x, low_cost_y;
  ASSERT_TRUE(map_.worldToMap(2.05, 0.55, low_cost_x, low_cost_y));
  const bool traverses_low_cost_cell = std::any_of(
    poses.begin(), poses.end(), [&](const crom::geometry_msgs::msg::Pose & pose) {
      unsigned int x, y;
      const bool in_map = map_.worldToMap(pose.position.x, pose.position.y, x, y);
      return in_map && x == low_cost_x && y == low_cost_y;
    });
  EXPECT_TRUE(traverses_low_cost_cell);
}

TEST_F(CostmapPlannerTest, UnreachableGoalsGiveAnEmptyPath)
{
  // Walled off.
  wall_off(1.55, 3.05);
  set_goal(1.55, 3.05);
  update();
  EXPECT_TRUE(path().poses.empty()) << "walled off";

  // On a lethal cell.
  set_cell(3.05, 1.05, easynav::LETHAL_OBSTACLE);
  set_goal(3.05, 1.05);
  update();
  EXPECT_TRUE(path().poses.empty()) << "lethal goal";

  // On an inscribed (inflated) cell.
  set_cell(3.05, 2.05, easynav::INSCRIBED_INFLATED_OBSTACLE);
  set_goal(3.05, 2.05);
  update();
  EXPECT_TRUE(path().poses.empty()) << "inflated goal";

  // Behind a wall that splits the map.
  vertical_wall(2.55);
  set_goal(3.55, 0.55);
  update();
  EXPECT_TRUE(path().poses.empty()) << "split map";
}

// The robot inside the inflated zone (e.g. after cutting a corner): it may leave it, but the
// rest of the path is out of it.
TEST_F(CostmapPlannerTest, ARobotInsideTheInflatedZoneLeavesIt)
{
  // An obstacle 0.1 m from the robot, inflated by 0.3 m: the robot and every cell around it,
  // two cells deep, are inside
  disc(0.45, 0.55, 0.05, easynav::LETHAL_OBSTACLE);
  disc(0.45, 0.55, 0.3, easynav::INSCRIBED_INFLATED_OBSTACLE);
  ASSERT_EQ(cost_at(pose_sent_.pose.pose),
    easynav::INSCRIBED_INFLATED_OBSTACLE);

  set_goal(3.05, 3.05);
  update();
  const auto p = path();
  ASSERT_FALSE(p.poses.empty());
  EXPECT_NEAR(p.poses.back().pose.position.x, 3.05, 1e-6);

  // Inflated cells only at the start, within the inscribed radius (0.3 m), never lethal
  bool left = false;
  for (const auto & pose : p.poses) {
    const auto cost = cost_at(pose.pose);
    EXPECT_LT(cost, easynav::LETHAL_OBSTACLE);
    if (cost < easynav::INSCRIBED_INFLATED_OBSTACLE) {
      left = true;
    } else {
      EXPECT_FALSE(left) << "back into the inflated zone at (" << pose.pose.position.x <<
        ", " << pose.pose.position.y << ")";
      EXPECT_LE(std::hypot(pose.pose.position.x - 0.55, pose.pose.position.y - 0.55), 0.4);
    }
  }
  EXPECT_TRUE(left);
}

TEST_F(CostmapPlannerTest, LeavingTheInflatedZoneNeverCrossesLethalOrUnknownCells)
{
  // Inside the inflated zone, closed by lethal cells beyond it
  disc(0.55, 0.55, 0.25, easynav::INSCRIBED_INFLATED_OBSTACLE);
  wall_off(0.55, 0.55);
  set_goal(3.05, 3.05);
  update();
  EXPECT_TRUE(path().poses.empty()) << "lethal ring";

  // The same, closed by unknown cells
  SetUp();
  disc(0.55, 0.55, 0.15, easynav::INSCRIBED_INFLATED_OBSTACLE);
  for (int dx = -2; dx <= 2; ++dx) {
    for (int dy = -2; dy <= 2; ++dy) {
      if (std::abs(dx) == 2 || std::abs(dy) == 2) {
        set_cell(0.55 + dx * kResolution, 0.55 + dy * kResolution, easynav::NO_INFORMATION);
      }
    }
  }
  set_goal(3.05, 3.05);
  update();
  EXPECT_TRUE(path().poses.empty()) << "unknown ring";
}

TEST_F(CostmapPlannerTest, LeavingTheInflatedZoneGoesNoFartherThanTheInscribedRadius)
{
  // A band of inflated cells 1 m wide around the robot, beyond its inscribed radius (0.3 m)
  disc(0.55, 0.55, 1.0, easynav::INSCRIBED_INFLATED_OBSTACLE);
  set_goal(3.05, 3.05);
  update();
  EXPECT_TRUE(path().poses.empty());
}

TEST_F(CostmapPlannerTest, FromAFreeCellInflatedCellsAreNotCrossed)
{
  // The robot in a free cell, a one-cell inflated band across the map between it and the goal
  for (unsigned int y = 0; y < kCells; ++y) {
    map_.setCost(20, y, easynav::INSCRIBED_INFLATED_OBSTACLE);
  }
  send_map();
  set_goal(3.05, 3.05);
  update();
  EXPECT_TRUE(path().poses.empty()) << "the band is only crossed when starting inside it";
}

TEST_F(CostmapPlannerTest, UnreachableGoalDoesNotKeepThePreviousPath)
{
  set_goal(3.05, 3.05);
  update();
  ASSERT_FALSE(path().poses.empty());

  wall_off(1.55, 3.05);
  set_goal(1.55, 3.05);
  update();

  EXPECT_TRUE(path().poses.empty()) << "a path to the previous goal was kept";
}

TEST_F(CostmapPlannerTest, UnreachableStaysEmptyAcrossCycles)
{
  wall_off(1.55, 3.05);
  set_goal(1.55, 3.05);
  for (int i = 0; i < 5; ++i) {
    update();
    EXPECT_TRUE(path().poses.empty()) << "cycle " << i;
  }
}

TEST_F(CostmapPlannerTest, PlansAgainOnceTheGoalIsReachable)
{
  // reachable -> unreachable -> reachable
  set_goal(3.05, 3.05);
  update();
  ASSERT_FALSE(path().poses.empty());

  wall_off(1.55, 3.05);
  set_goal(1.55, 3.05);
  update();
  ASSERT_TRUE(path().poses.empty());

  set_goal(3.05, 0.55);
  update();
  const auto p = path();
  ASSERT_FALSE(p.poses.empty());
  EXPECT_NEAR(p.poses.back().pose.position.x, 3.05, kResolution);
  EXPECT_NEAR(p.poses.back().pose.position.y, 0.55, kResolution);
}

TEST_F(CostmapPlannerTest, NoGoalClearsThePath)
{
  set_goal(3.05, 3.05);
  update();
  ASSERT_FALSE(path().poses.empty());

  send_goals(Goals());
  update();
  EXPECT_TRUE(path().poses.empty());

  // A new goal after the mission ended plans normally.
  set_goal(3.05, 3.05);
  update();
  EXPECT_FALSE(path().poses.empty());
}

TEST_F(CostmapPlannerTest, GoalOutsideTheMapClearsThePath)
{
  set_goal(3.05, 3.05);
  update();
  ASSERT_FALSE(path().poses.empty());

  set_goal(10.0, 10.0);
  update();
  EXPECT_TRUE(path().poses.empty()) << "beyond the map";

  set_goal(-1.0, 1.0);
  update();
  EXPECT_TRUE(path().poses.empty()) << "negative coordinates";
}

TEST_F(CostmapPlannerTest, GoalInAnotherFrameClearsThePath)
{
  set_goal(3.05, 3.05);
  update();
  ASSERT_FALSE(path().poses.empty());

  auto goals = goals_sent_;
  goals.header.frame_id = "odom";
  send_goals(goals);
  update();
  EXPECT_TRUE(path().poses.empty());
}

TEST_F(CostmapPlannerTest, ThePathCarriesTheTimeOfTheCycleAndTheFrameOfTheGoals)
{
  const crom::Time before = node_->now();
  set_goal(3.05, 3.05);
  update();
  const auto p = path();
  ASSERT_FALSE(p.poses.empty());
  const crom::Time stamp = easynav::to_time(p.header.stamp);
  EXPECT_GE(stamp, before);
  EXPECT_LE(stamp, node_->now());
  for (const auto & pose : p.poses) {
    EXPECT_EQ(pose.header.frame_id, "map");
    EXPECT_EQ(easynav::to_time(pose.header.stamp), stamp);
  }
}

TEST_F(CostmapPlannerTest, GivenParametersAreRead)
{
  // An inflation penalty that makes the low cost cell not worth crossing... nor avoiding:
  // what is checked is that both instances plan, each with its own values.
  make_planner(
    easynav::testing::Parameters().set("planner.cost_factor", 0.0)
    .set("planner.inflation_penalty", 0.0).set("planner.heuristic_scale", 1.0)
    .set("planner.continuous_replan", false).set("planner.freq", 2.0));
  EXPECT_DOUBLE_EQ(planner_->get_frequency(), 2.0);
  set_goal(3.05, 3.05);
  update();
  EXPECT_FALSE(path().poses.empty());
}

TEST_F(CostmapPlannerTest, WithoutContinuousReplanAnAttendedGoalIsNotPlannedAgain)
{
  make_planner(easynav::testing::Parameters().set("planner.continuous_replan", false));
  set_goal(3.05, 3.05);
  update();
  const auto first = path();
  ASSERT_FALSE(first.poses.empty());

  // The map changes after the goal was given, the goal does not: the path stays as it was.
  vertical_wall(2.05, 3.55);
  for (int i = 0; i < 3; ++i) {
    update();
    EXPECT_EQ(path().poses, first.poses) << "cycle " << i;
  }

  // A new goal is planned, around the wall.
  set_goal(3.05, 0.55);
  update();
  const auto second = path();
  ASSERT_FALSE(second.poses.empty());
  EXPECT_NE(second.poses, first.poses);
  expect_path_clear(second);
}

TEST_F(CostmapPlannerTest, WithContinuousReplanAChangedMapChangesThePath)
{
  set_goal(3.05, 0.55);
  update();
  const auto first = path();
  ASSERT_FALSE(first.poses.empty());

  vertical_wall(2.05, 3.55);
  update();
  const auto second = path();
  ASSERT_FALSE(second.poses.empty());
  EXPECT_GT(second.poses.size(), first.poses.size());
  expect_path_clear(second);
}

TEST_F(CostmapPlannerTest, APathIsGivenInEveryUpdateAndEmptiedWhenThereIsNone)
{
  set_goal(3.05, 3.05);
  update();
  ASSERT_TRUE(has_path());
  const auto planned = path().poses.size();
  EXPECT_GT(planned, 0u);
  EXPECT_EQ(path().header.frame_id, "map");

  // Nothing changed: the same path again, set again (who follows it sees it is alive).
  const auto sets = state_.changes("path");
  update();
  EXPECT_EQ(state_.changes("path"), sets + 1);
  EXPECT_EQ(path().poses.size(), planned);

  // No route any more: an empty path, so the last one is not followed.
  wall_off(1.55, 3.05);
  set_goal(1.55, 3.05);
  update();
  ASSERT_TRUE(has_path());
  EXPECT_TRUE(path().poses.empty());
}

TEST_F(CostmapPlannerTest, TwoPlannersOfOneProcessKeepTheirOwnMemory)
{
  // What one planned last is not what the other compares with.
  make_planner(easynav::testing::Parameters().set("planner.continuous_replan", false));
  crom::Component other_node("other_planner_node", "/",
    easynav::testing::Parameters().set("planner.continuous_replan", false).arguments());
  TestableCostmapPlanner other;
  other.initialize(other_node, "planner");

  set_goal(3.05, 3.05);
  update();
  ASSERT_FALSE(path().poses.empty());

  // The same map, goals and robot, in the state of another system.
  NavState other_state;
  other_state.view("maps_manager_node").set("map", map_);
  other_state.view("maps_manager_node").set("map_time", node_->now());
  other_state.view("system_node").set("goals", goals_sent_);
  other_state.view("localizer_node").set("robot_pose", pose_sent_);
  NavState other_mine = other_state.view("other_planner_node");
  other.step(other_mine);
  ASSERT_TRUE(other_mine.has("path"));
  EXPECT_EQ(route(other_mine.get<Path>("path")), route(path()));
}

TEST_F(CostmapPlannerTest, WithoutAMapThatMakesSenseNothingIsPlannedNorFollowed)
{
  set_goal(3.05, 3.05);
  update();
  ASSERT_FALSE(path().poses.empty());

  // An empty costmap (no map published by the maps manager): nowhere to plan.
  const easynav::Costmap2D good = map_;
  map_ = easynav::Costmap2D();
  send_map();
  update();
  EXPECT_TRUE(path().poses.empty());

  // The map again: planned again.
  map_ = good;
  send_map();
  update();
  EXPECT_FALSE(path().poses.empty());
}

TEST_F(CostmapPlannerTest, TheMapIsReadInEveryUpdateAndKeptWhileNobodySetsIt)
{
  set_goal(3.05, 3.05);
  update();
  ASSERT_FALSE(path().poses.empty());
  // No new map for a while: the one there is still planned on.
  const auto maps = state_.changes("map");
  for (int i = 0; i < 3; ++i) {
    update();
    EXPECT_FALSE(path().poses.empty()) << "update " << i;
  }
  EXPECT_EQ(state_.changes("map"), maps);
  // The path is stamped no earlier than the map it was made on.
  const crom::Time sent = send_map();
  update();
  EXPECT_GE(easynav::to_time(path().header.stamp), sent);
}

// --- The data path: what it reads from the navigation state and what it leaves there ---

TEST_F(CostmapPlannerTest, WithoutGoalsOrWithoutPoseNothingIsLeft)
{
  const Goals goals = goals_to(3.05, 3.05);
  // Only the map: nothing.
  {
    NavState state;
    NavState mine = state.view("planner_node");
    state.view("maps_manager_node").set("map", map_);
    state.view("maps_manager_node").set("map_time", node_->now());
    planner_->step(mine);
    EXPECT_FALSE(mine.has("path"));
    // The goals and no pose: nothing.
    state.view("system_node").set("goals", goals);
    planner_->step(mine);
    EXPECT_FALSE(mine.has("path"));
    // The pose at last: a path.
    state.view("localizer_node").set("robot_pose", pose_sent_);
    planner_->step(mine);
    ASSERT_TRUE(mine.has("path"));
    EXPECT_FALSE(mine.get<Path>("path").poses.empty());
  }
  // The map and the pose, no goals: nothing.
  {
    NavState state;
    NavState mine = state.view("planner_node");
    state.view("maps_manager_node").set("map", map_);
    state.view("maps_manager_node").set("map_time", node_->now());
    state.view("localizer_node").set("robot_pose", pose_sent_);
    for (int i = 0; i < 3; ++i) {
      planner_->step(mine);
      EXPECT_FALSE(mine.has("path")) << "update " << i;
    }
  }
  // Only the pose, only the goals: nothing.
  {
    NavState state;
    NavState mine = state.view("planner_node");
    state.view("localizer_node").set("robot_pose", pose_sent_);
    planner_->step(mine);
    EXPECT_FALSE(mine.has("path"));
  }
  {
    NavState state;
    NavState mine = state.view("planner_node");
    state.view("system_node").set("goals", goals);
    planner_->step(mine);
    EXPECT_FALSE(mine.has("path"));
  }
}

TEST_F(CostmapPlannerTest, WithoutAMapThePathIsEmptyUntilThereIsOne)
{
  NavState state;
  NavState mine = state.view("planner_node");
  NavState maps = state.view("maps_manager_node");
  state.view("system_node").set("goals", goals_to(3.05, 3.05));
  state.view("localizer_node").set("robot_pose", pose_sent_);

  // Goals and pose, no map: nothing to follow, said with an empty path.
  for (int i = 0; i < 3; ++i) {
    planner_->step(mine);
    ASSERT_TRUE(mine.has("path")) << "update " << i;
    EXPECT_TRUE(mine.get<Path>("path").poses.empty()) << "update " << i;
  }

  // The time of a map without the map is not a map.
  maps.set("map_time", node_->now());
  planner_->step(mine);
  EXPECT_TRUE(mine.get<Path>("path").poses.empty());

  maps.set("map", map_);
  planner_->step(mine);
  EXPECT_FALSE(mine.get<Path>("path").poses.empty());
}

TEST_F(CostmapPlannerTest, AMapWithoutItsTimeIsPlannedOn)
{
  NavState state;
  NavState mine = state.view("planner_node");
  state.view("maps_manager_node").set("map", map_);
  state.view("system_node").set("goals", goals_to(3.05, 3.05));
  state.view("localizer_node").set("robot_pose", pose_sent_);

  easynav::testing::LogCapture log;
  const crom::Time before = node_->now();
  planner_->step(mine);
  ASSERT_TRUE(mine.has("path"));
  const Path & p = mine.get<Path>("path");
  EXPECT_FALSE(p.poses.empty());
  EXPECT_GE(easynav::to_time(p.header.stamp), before);
  EXPECT_EQ(log.count({"Exception in update()"}, "ERROR"), 0u);
}

TEST_F(CostmapPlannerTest, AMapSetByPointerIsReadAsOneSetByValue)
{
  set_goal(3.05, 0.55);
  update();
  const Path by_value = path();
  ASSERT_FALSE(by_value.poses.empty());

  NavState state;
  NavState mine = state.view("planner_node");
  state.view("maps_manager_node").set("map", std::make_shared<easynav::Costmap2D>(map_));
  state.view("maps_manager_node").set("map_time", node_->now());
  state.view("system_node").set("goals", goals_sent_);
  state.view("localizer_node").set("robot_pose", pose_sent_);
  // A planner that remembers nothing of the other state.
  make_planner(easynav::testing::Parameters());
  planner_->step(mine);
  ASSERT_TRUE(mine.has("path"));
  EXPECT_EQ(route(mine.get<Path>("path")), route(by_value));
}

TEST_F(CostmapPlannerTest, AMapOfAnotherTypeLeavesNoPathAndDoesNotBringItDown)
{
  NavState state;
  NavState mine = state.view("planner_node");
  state.view("maps_manager_node").set("map", std::string("not a costmap"));
  state.view("system_node").set("goals", goals_to(3.05, 3.05));
  state.view("localizer_node").set("robot_pose", pose_sent_);

  // The base says it, at most once a second: not counted here.
  for (int i = 0; i < 3; ++i) {
    EXPECT_NO_THROW(planner_->step(mine)) << "update " << i;
    EXPECT_FALSE(mine.has("path")) << "update " << i;
  }
}

TEST_F(CostmapPlannerTest, AMapSomewhereElseGivesAnEmptyPath)
{
  set_goal(3.05, 3.05);
  update();
  ASSERT_FALSE(path().poses.empty());

  // The map of another place: neither the robot nor the goal are in it.
  const easynav::Costmap2D here = map_;
  map_ = easynav::Costmap2D(kCells, kCells, kResolution, 100.0, 100.0, easynav::FREE_SPACE);
  send_map();
  update();
  EXPECT_TRUE(path().poses.empty()) << "robot and goal outside";

  // The goal inside it, the robot outside: no start to plan from.
  set_goal(102.0, 102.0);
  update();
  EXPECT_TRUE(path().poses.empty()) << "robot outside";

  // The robot gets there: planned, in the coordinates of that map.
  send_pose(robot_at(100.55, 100.55));
  update();
  const Path there = path();
  ASSERT_FALSE(there.poses.empty());
  EXPECT_NEAR(there.poses.back().pose.position.x, 102.0, kResolution);
  EXPECT_GE(there.poses.front().pose.position.x, 100.0);

  // Back to the first map: the robot is outside of it now.
  map_ = here;
  send_map();
  update();
  EXPECT_TRUE(path().poses.empty()) << "back";
}

TEST_F(CostmapPlannerTest, TheRobotOutsideTheMapGivesAnEmptyPath)
{
  set_goal(3.05, 3.05);
  for (const auto & [x, y] : std::vector<std::pair<double, double>>{
    {-0.01, 0.55}, {0.55, -0.01}, {4.0, 0.55}, {0.55, 4.0}, {1e9, 1e9}})
  {
    send_pose(robot_at(x, y));
    update();
    EXPECT_TRUE(path().poses.empty()) << x << ", " << y;
  }
  // On the last cell of each side it is inside.
  for (const auto & [x, y] : std::vector<std::pair<double, double>>{
    {0.0, 0.0}, {3.99, 0.0}, {0.0, 3.99}, {3.99, 3.99}})
  {
    send_pose(robot_at(x, y));
    update();
    EXPECT_FALSE(path().poses.empty()) << x << ", " << y;
  }
}

TEST_F(CostmapPlannerTest, GoalsOnTheEdgesOfTheMap)
{
  // The corners of the map are in it; the first point beyond each side is not.
  for (const auto & [x, y] : std::vector<std::pair<double, double>>{
    {0.0, 0.0}, {3.99, 0.0}, {0.0, 3.99}, {3.99, 3.99}})
  {
    set_goal(x, y);
    update();
    const Path p = path();
    ASSERT_FALSE(p.poses.empty()) << x << ", " << y;
    EXPECT_NEAR(p.poses.back().pose.position.x, x, kResolution);
    EXPECT_NEAR(p.poses.back().pose.position.y, y, kResolution);
  }
  for (const auto & [x, y] : std::vector<std::pair<double, double>>{
    {4.0, 2.0}, {2.0, 4.0}, {-0.001, 2.0}, {2.0, -0.001}})
  {
    set_goal(x, y);
    update();
    EXPECT_TRUE(path().poses.empty()) << x << ", " << y;
  }
}

TEST_F(CostmapPlannerTest, OnlyTheFirstGoalIsPlannedTo)
{
  Goals goals = goals_to(3.05, 0.55);
  goals.goals.push_back(goals_to(0.55, 3.05).goals.front());
  send_goals(goals);
  update();
  const Path first = path();
  ASSERT_FALSE(first.poses.empty());
  EXPECT_NEAR(first.poses.back().pose.position.x, 3.05, kResolution);
  EXPECT_NEAR(first.poses.back().pose.position.y, 0.55, kResolution);

  // The first one reached, the goal manager leaves the rest: the next one is planned to.
  goals.goals.erase(goals.goals.begin());
  send_goals(goals);
  update();
  const Path second = path();
  ASSERT_FALSE(second.poses.empty());
  EXPECT_NEAR(second.poses.back().pose.position.x, 0.55, kResolution);
  EXPECT_NEAR(second.poses.back().pose.position.y, 3.05, kResolution);
}

TEST_F(CostmapPlannerTest, ThePathFollowsTheGoalsTheMapAndThePoseAsTheyChange)
{
  // A sequence of changes, one per update: each path is the one of what there is then.
  set_goal(3.05, 0.55);
  update();
  const Path straight = path();
  ASSERT_FALSE(straight.poses.empty());

  // The map changes: around the wall.
  vertical_wall(2.05, 3.55);
  update();
  const Path around = path();
  ASSERT_GT(around.poses.size(), straight.poses.size());
  expect_path_clear(around);

  // The robot moves: the path starts next to where it is now.
  send_pose(robot_at(1.55, 3.05));
  update();
  const Path from_there = path();
  ASSERT_FALSE(from_there.poses.empty());
  EXPECT_LT(from_there.poses.size(), around.poses.size());
  EXPECT_NEAR(from_there.poses.front().pose.position.x, 1.55, 2 * kResolution);
  EXPECT_NEAR(from_there.poses.front().pose.position.y, 3.05, 2 * kResolution);
  expect_path_clear(from_there);

  // The goals change: to the new one.
  set_goal(0.55, 0.55);
  update();
  const Path back = path();
  ASSERT_FALSE(back.poses.empty());
  EXPECT_NEAR(back.poses.back().pose.position.x, 0.55, kResolution);
  EXPECT_NEAR(back.poses.back().pose.position.y, 0.55, kResolution);

  // The gap closes: no route to the other side.
  set_goal(3.05, 0.55);
  vertical_wall(2.05);
  update();
  EXPECT_TRUE(path().poses.empty());

  // The mission ends, and another one starts on this side.
  send_goals(Goals());
  update();
  EXPECT_TRUE(path().poses.empty());
  set_goal(0.55, 0.55);
  update();
  EXPECT_FALSE(path().poses.empty());
}

TEST_F(CostmapPlannerTest, WhatItReadIsNotChanged)
{
  vertical_wall(2.05, 3.55);
  set_goal(3.05, 0.55);
  const auto maps = state_.changes("map");
  const auto goals = state_.changes("goals");
  const auto poses = state_.changes("robot_pose");
  for (int i = 0; i < 3; ++i) {
    update();
  }

  // Its inputs are as their writers left them, and it wrote none of them.
  EXPECT_EQ(state_.changes("map"), maps);
  EXPECT_EQ(state_.changes("goals"), goals);
  EXPECT_EQ(state_.changes("robot_pose"), poses);
  controller_.begin_cycle();
  const auto & map = controller_.get<easynav::Costmap2D>("map");
  ASSERT_EQ(map.getSizeInCellsX(), kCells);
  ASSERT_EQ(map.getSizeInCellsY(), kCells);
  for (unsigned int x = 0; x < kCells; ++x) {
    for (unsigned int y = 0; y < kCells; ++y) {
      ASSERT_EQ(map.getCost(x, y), map_.getCost(x, y)) << x << ", " << y;
    }
  }
  EXPECT_EQ(controller_.get<Goals>("goals"), goals_sent_);
  EXPECT_EQ(controller_.get<Odometry>("robot_pose"), pose_sent_);
}

TEST_F(CostmapPlannerTest, ThePathIsWrittenOnlyByThePlannerNode)
{
  set_goal(3.05, 3.05);
  update();
  ASSERT_FALSE(path().poses.empty());
  EXPECT_EQ(state_.keys_of<Path>(), std::vector<std::string>{"path"});

  // Another node cannot put a path of its own in its place.
  EXPECT_THROW(controller_.set("path", Path()), std::runtime_error);
  EXPECT_THROW(maps_manager_.set("path", Path()), std::runtime_error);
  EXPECT_FALSE(path().poses.empty());

  // Its node can: it is how it discards a path that makes no sense.
  EXPECT_NO_THROW(state_.view("planner_node").set("path", Path()));
  EXPECT_TRUE(path().poses.empty());
  update();
  EXPECT_FALSE(path().poses.empty());
}

TEST_F(CostmapPlannerTest, APathSomebodyElseWroteIsNotOverwrittenNorFatal)
{
  // A state where another node owns "path": the planner says so and goes on.
  NavState state;
  NavState mine = state.view("planner_node");
  state.view("someone_else").set("path", Path());
  state.view("maps_manager_node").set("map", map_);
  state.view("maps_manager_node").set("map_time", node_->now());
  state.view("system_node").set("goals", goals_to(3.05, 3.05));
  state.view("localizer_node").set("robot_pose", pose_sent_);

  // (Said at most once a second: not counted here.)
  for (int i = 0; i < 3; ++i) {
    EXPECT_NO_THROW(planner_->step(mine)) << "update " << i;
    EXPECT_TRUE(mine.get<Path>("path").poses.empty()) << "update " << i;
  }
  EXPECT_EQ(state.changes("path"), 1u);
}

TEST_F(CostmapPlannerTest, WhoReadsThePathKeepsItStillDuringItsCycle)
{
  set_goal(3.05, 3.05);
  update();
  controller_.begin_cycle();
  const Path & seen = controller_.get<Path>("path");
  const auto planned = seen.poses.size();
  ASSERT_GT(planned, 0u);

  // The planner empties the path meanwhile: the reader's cycle still has the one it read.
  send_goals(Goals());
  update();
  EXPECT_EQ(controller_.get<Path>("path").poses.size(), planned);
  EXPECT_EQ(seen.poses.size(), planned);
  controller_.begin_cycle();
  EXPECT_TRUE(controller_.get<Path>("path").poses.empty());
}

TEST_F(CostmapPlannerTest, TheEmptyPathKeepsTheFrameAndTakesTheTimeOfTheCycleThatEmptiedIt)
{
  set_goal(3.05, 3.05);
  update();
  const Path planned = path();
  ASSERT_FALSE(planned.poses.empty());

  const crom::Time before = node_->now();
  send_goals(Goals());
  update();
  const Path empty = path();
  EXPECT_TRUE(empty.poses.empty());
  EXPECT_EQ(empty.header.frame_id, "map");
  EXPECT_GE(easynav::to_time(empty.header.stamp), before);
  EXPECT_LE(easynav::to_time(empty.header.stamp), node_->now());

  // Still empty: the same empty path, with the time it was emptied.
  update();
  EXPECT_EQ(path(), empty);
}

TEST_F(CostmapPlannerTest, ThePathIsShownInTheNavigationState)
{
  set_goal(3.05, 0.55);
  update();
  const Path p = path();
  ASSERT_FALSE(p.poses.empty());
  const std::string shown = state_.debug_string();
  EXPECT_NE(
    shown.find("Path with " + std::to_string(p.poses.size()) + " poses and length "),
    std::string::npos) << shown;

  send_goals(Goals());
  update();
  state_.begin_cycle();  // A view shows what it read until its next cycle.
  const std::string emptied = state_.debug_string();
  EXPECT_NE(emptied.find("Path with 0 poses and length 0 m."), std::string::npos) << emptied;
}

// --- The topic for people and tools: "<node>/<plugin>/path" ---

TEST_F(CostmapPlannerTest, ThePathIsPublishedForWhoLooksWhenItChanges)
{
  crom::Component viewer("viewer", "/", easynav::testing::Parameters().arguments());
  auto in = viewer.connect_in<Path>("/planner_node/planner/path");

  // A new path each time it is planned.
  set_goal(3.05, 3.05);
  update();
  ASSERT_TRUE(in.updated());
  const Path * seen = in.get();
  ASSERT_NE(seen, nullptr);
  EXPECT_EQ(*seen, path());
  EXPECT_FALSE(seen->poses.empty());

  // Emptied: published once, not in every update that leaves it empty.
  send_goals(Goals());
  update();
  ASSERT_TRUE(in.updated());
  seen = in.get();
  ASSERT_NE(seen, nullptr);
  EXPECT_TRUE(seen->poses.empty());
  for (int i = 0; i < 3; ++i) {
    update();
    EXPECT_FALSE(in.updated()) << "update " << i;
  }

  // Planned again: published again.
  set_goal(3.05, 0.55);
  update();
  ASSERT_TRUE(in.updated());
  seen = in.get();
  ASSERT_NE(seen, nullptr);
  EXPECT_EQ(*seen, path());
}

TEST_F(CostmapPlannerTest, WithNobodyLookingThePathIsOnlyInTheNavigationState)
{
  set_goal(3.05, 3.05);
  update();
  ASSERT_FALSE(path().poses.empty());

  // Who arrives later sees nothing until the next path.
  crom::Component viewer("viewer", "/", easynav::testing::Parameters().arguments());
  auto in = viewer.connect_in<Path>("/planner_node/planner/path");
  EXPECT_EQ(in.get(), nullptr);
  update();
  const Path * seen = in.get();
  ASSERT_NE(seen, nullptr);
  EXPECT_EQ(*seen, path());
}

TEST_F(CostmapPlannerTest, ItReadsNoTopics)
{
  // Goals, pose and map on the topics of the port without NavState: not what it plans with.
  crom::Component other("other", "/", easynav::testing::Parameters().arguments());
  auto goals_out = other.connect_out<Goals>("/goals");
  auto pose_out = other.connect_out<Odometry>("/odometry/filtered");
  goals_out.set(goals_to(3.05, 3.05));
  pose_out.set(pose_sent_);
  EXPECT_EQ(goals_out.readers(), 0u);
  EXPECT_EQ(pose_out.readers(), 0u);
  update();
  EXPECT_FALSE(has_path());
}
