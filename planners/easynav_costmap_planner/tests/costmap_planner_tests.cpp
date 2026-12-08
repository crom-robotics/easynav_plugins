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
#include <optional>
#include <string>
#include <utility>

#include "gtest/gtest.h"

#include "easynav_interfaces/msg/costmap.hpp"
#include "nav_msgs/msg/goals.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/path.hpp"

#include "easynav_common/Time.hpp"
#include "easynav_common/testing/Domain.hpp"
#include "easynav_common/testing/LogCapture.hpp"
#include "easynav_common/types/NavState.hpp"
#include "easynav_costmap_common/cost_values.hpp"
#include "easynav_costmap_common/costmap_2d.hpp"
#include "easynav_costmap_planner/CostmapPlanner.hpp"

class TestableCostmapPlanner : public easynav::CostmapPlanner
{
public:
  using CostmapPlanner::a_star_path;
  using CostmapPlanner::update;

  // One update, in a cycle of its component; what it gives stays, as on "/plan".
  void update(easynav::NavState & nav_state)
  {
    (void)take_path();
    easynav::testing::in_cycles(
      get_component(), [&](crom::Cycle & cycle) {CostmapPlanner::update(cycle, nav_state);});
    if (auto path = take_path()) {
      given = std::move(path);
    }
  }

  std::optional<nav_msgs::msg::Path> given;  // The last path it gave.
};

class CostmapPlannerTest : public ::testing::Test
{
protected:
  static constexpr unsigned int kCells = 40;
  static constexpr double kResolution = 0.1;

  void SetUp() override
  {
    make_planner(easynav::testing::Parameters());

    // Free 4 x 4 m map, robot near a corner.
    map_ = easynav::Costmap2D(kCells, kCells, kResolution, 0.0, 0.0, easynav::FREE_SPACE);
    send_map();

    nav_msgs::msg::Odometry robot;
    robot.header.frame_id = "map";
    robot.pose.pose.position.x = 0.55;
    robot.pose.pose.position.y = 0.55;
    robot.pose.pose.orientation.w = 1.0;
    send_pose(robot);
  }

  // What the maps manager does: the costmap on "/global_costmap/costmap_raw", made now.
  // Returns the instant it is stamped with.
  std::int64_t send_map(const std::string & frame = "map")
  {
    easynav_interfaces::msg::Costmap msg;
    map_.toCostmapMsg(msg);
    msg.header.frame_id = frame;
    const std::int64_t stamp = node_->now_ns();
    msg.header.stamp = easynav::to_stamp(stamp);
    costmap_out_.set(msg);
    return stamp;
  }

  // What the localizer does: the robot's pose on "/odometry/filtered".
  void send_pose(const nav_msgs::msg::Odometry & pose)
  {
    pose_out_.set(pose);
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

  void set_goal(double x, double y)
  {
    nav_msgs::msg::Goals goals;
    goals.header.frame_id = "map";
    goals.header.stamp = easynav::to_stamp(node_->now_ns());
    geometry_msgs::msg::PoseStamped goal;
    goal.header = goals.header;
    goal.pose.position.x = x;
    goal.pose.position.y = y;
    goal.pose.orientation.w = 1.0;
    goals.goals.push_back(goal);
    send_goals(goals);
  }

  // What the goal manager does: the goals on "/goals".
  void send_goals(const nav_msgs::msg::Goals & goals)
  {
    goals_out_.set(goals);
    goals_sent_ = goals;
  }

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
  void expect_path_clear(const nav_msgs::msg::Path & p) const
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

  unsigned char cost_at(const geometry_msgs::msg::Pose & pose) const
  {
    unsigned int cx, cy;
    EXPECT_TRUE(map_.worldToMap(pose.position.x, pose.position.y, cx, cy));
    return map_.getCost(cx, cy);
  }

  nav_msgs::msg::Path path() const
  {
    EXPECT_TRUE(planner_->given.has_value());
    return planner_->given.value_or(nav_msgs::msg::Path());
  }

  easynav::testing::Domain domain_;
  crom::Component goal_manager_ {"system_node", "/", easynav::testing::Parameters().arguments()};
  crom::Out<nav_msgs::msg::Goals> goals_out_ {goal_manager_.connect_out<nav_msgs::msg::Goals>(
      "/goals")};
  nav_msgs::msg::Goals goals_sent_;
  crom::Component localizer_ {"localizer_node", "/", easynav::testing::Parameters().arguments()};
  crom::Out<nav_msgs::msg::Odometry> pose_out_ {localizer_.connect_out<nav_msgs::msg::Odometry>(
      "/odometry/filtered")};
  nav_msgs::msg::Odometry pose_sent_;
  crom::Out<easynav_interfaces::msg::Costmap> costmap_out_ {
    goal_manager_.connect_out<easynav_interfaces::msg::Costmap>(
      "/global_costmap/costmap_raw", crom::Options::with_capacity(1024 * 1024))};
  std::unique_ptr<crom::Component> node_;
  std::shared_ptr<TestableCostmapPlanner> planner_;
  easynav::Costmap2D map_;
  easynav::NavState nav_state_;
};

TEST_F(CostmapPlannerTest, NothingPlannedWithoutInputs)
{
  easynav::NavState empty;
  planner_->update(empty);
  EXPECT_FALSE(planner_->given.has_value());
}

TEST_F(CostmapPlannerTest, ReachableGoalProducesAPathEndingAtTheGoal)
{
  set_goal(3.05, 3.05);
  planner_->update(nav_state_);

  ASSERT_TRUE(planner_->given.has_value());
  const auto p = path();
  ASSERT_FALSE(p.poses.empty());
  EXPECT_EQ(p.header.frame_id, "map");
  EXPECT_NEAR(p.poses.back().pose.position.x, 3.05, kResolution);
  EXPECT_NEAR(p.poses.back().pose.position.y, 3.05, kResolution);
}

TEST_F(CostmapPlannerTest, GoalOnTheRobotCellGivesASinglePose)
{
  set_goal(0.55, 0.55);
  planner_->update(nav_state_);

  ASSERT_EQ(path().poses.size(), 1u);
}

TEST_F(CostmapPlannerTest, PathGoesThroughTheGapOfAWall)
{
  vertical_wall(2.05, 3.55);
  set_goal(3.05, 0.55);
  planner_->update(nav_state_);

  const auto p = path();
  ASSERT_FALSE(p.poses.empty());
  expect_path_clear(p);
}

TEST_F(CostmapPlannerTest, PathAroundACornerNeverCutsIt)
{
  // Block between robot and goal: the path turns around its corners.
  block(1.2, 0.0, 2.4, 2.6);
  set_goal(3.05, 0.55);
  planner_->update(nav_state_);

  const auto p = path();
  ASSERT_FALSE(p.poses.empty());
  expect_path_clear(p);
}

TEST_F(CostmapPlannerTest, PathThroughANarrowPassageStaysInside)
{
  // Three-cell gap in a wall: smoothing must not pull the path into its sides.
  vertical_wall(2.05, 2.05);
  set_goal(3.55, 0.55);
  planner_->update(nav_state_);

  const auto p = path();
  ASSERT_FALSE(p.poses.empty());
  expect_path_clear(p);
}

TEST_F(CostmapPlannerTest, LowInflationCostDoesNotOutweighASingleCellDetour)
{
  set_cell(2.05, 0.55, 1);

  geometry_msgs::msg::Pose start;
  start.position.x = 0.55;
  start.position.y = 0.55;
  geometry_msgs::msg::Pose goal;
  goal.position.x = 3.45;
  goal.position.y = 0.55;
  goal.orientation.w = 1.0;

  const auto poses = planner_->a_star_path(map_, start, goal);
  ASSERT_FALSE(poses.empty());

  unsigned int low_cost_x, low_cost_y;
  ASSERT_TRUE(map_.worldToMap(2.05, 0.55, low_cost_x, low_cost_y));
  const bool traverses_low_cost_cell = std::any_of(
    poses.begin(), poses.end(), [&](const geometry_msgs::msg::Pose & pose) {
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
  planner_->update(nav_state_);
  EXPECT_TRUE(path().poses.empty()) << "walled off";

  // On a lethal cell.
  set_cell(3.05, 1.05, easynav::LETHAL_OBSTACLE);
  set_goal(3.05, 1.05);
  planner_->update(nav_state_);
  EXPECT_TRUE(path().poses.empty()) << "lethal goal";

  // On an inscribed (inflated) cell.
  set_cell(3.05, 2.05, easynav::INSCRIBED_INFLATED_OBSTACLE);
  set_goal(3.05, 2.05);
  planner_->update(nav_state_);
  EXPECT_TRUE(path().poses.empty()) << "inflated goal";

  // Behind a wall that splits the map.
  vertical_wall(2.55);
  set_goal(3.55, 0.55);
  planner_->update(nav_state_);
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
  planner_->update(nav_state_);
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
  planner_->update(nav_state_);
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
  planner_->update(nav_state_);
  EXPECT_TRUE(path().poses.empty()) << "unknown ring";
}

TEST_F(CostmapPlannerTest, LeavingTheInflatedZoneGoesNoFartherThanTheInscribedRadius)
{
  // A band of inflated cells 1 m wide around the robot, beyond its inscribed radius (0.3 m)
  disc(0.55, 0.55, 1.0, easynav::INSCRIBED_INFLATED_OBSTACLE);
  set_goal(3.05, 3.05);
  planner_->update(nav_state_);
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
  planner_->update(nav_state_);
  EXPECT_TRUE(path().poses.empty()) << "the band is only crossed when starting inside it";
}

TEST_F(CostmapPlannerTest, UnreachableGoalDoesNotKeepThePreviousPath)
{
  set_goal(3.05, 3.05);
  planner_->update(nav_state_);
  ASSERT_FALSE(path().poses.empty());

  wall_off(1.55, 3.05);
  set_goal(1.55, 3.05);
  planner_->update(nav_state_);

  EXPECT_TRUE(path().poses.empty()) << "a path to the previous goal was kept";
}

TEST_F(CostmapPlannerTest, UnreachableStaysEmptyAcrossCycles)
{
  wall_off(1.55, 3.05);
  set_goal(1.55, 3.05);
  for (int i = 0; i < 5; ++i) {
    planner_->update(nav_state_);
    EXPECT_TRUE(path().poses.empty()) << "cycle " << i;
  }
}

TEST_F(CostmapPlannerTest, PlansAgainOnceTheGoalIsReachable)
{
  // reachable -> unreachable -> reachable
  set_goal(3.05, 3.05);
  planner_->update(nav_state_);
  ASSERT_FALSE(path().poses.empty());

  wall_off(1.55, 3.05);
  set_goal(1.55, 3.05);
  planner_->update(nav_state_);
  ASSERT_TRUE(path().poses.empty());

  set_goal(3.05, 0.55);
  planner_->update(nav_state_);
  const auto p = path();
  ASSERT_FALSE(p.poses.empty());
  EXPECT_NEAR(p.poses.back().pose.position.x, 3.05, kResolution);
  EXPECT_NEAR(p.poses.back().pose.position.y, 0.55, kResolution);
}

TEST_F(CostmapPlannerTest, NoGoalClearsThePath)
{
  set_goal(3.05, 3.05);
  planner_->update(nav_state_);
  ASSERT_FALSE(path().poses.empty());

  send_goals(nav_msgs::msg::Goals());
  planner_->update(nav_state_);
  EXPECT_TRUE(path().poses.empty());

  // A new goal after the mission ended plans normally.
  set_goal(3.05, 3.05);
  planner_->update(nav_state_);
  EXPECT_FALSE(path().poses.empty());
}

TEST_F(CostmapPlannerTest, GoalOutsideTheMapClearsThePath)
{
  set_goal(3.05, 3.05);
  planner_->update(nav_state_);
  ASSERT_FALSE(path().poses.empty());

  set_goal(10.0, 10.0);
  planner_->update(nav_state_);
  EXPECT_TRUE(path().poses.empty()) << "beyond the map";

  set_goal(-1.0, 1.0);
  planner_->update(nav_state_);
  EXPECT_TRUE(path().poses.empty()) << "negative coordinates";
}

TEST_F(CostmapPlannerTest, GoalInAnotherFrameClearsThePath)
{
  set_goal(3.05, 3.05);
  planner_->update(nav_state_);
  ASSERT_FALSE(path().poses.empty());

  auto goals = goals_sent_;
  goals.header.frame_id = "odom";
  send_goals(goals);
  planner_->update(nav_state_);
  EXPECT_TRUE(path().poses.empty());
}

TEST_F(CostmapPlannerTest, ThePathCarriesTheTimeOfTheCycleAndTheFrameOfTheGoals)
{
  const std::int64_t before = node_->now_ns();
  set_goal(3.05, 3.05);
  planner_->update(nav_state_);
  const auto p = path();
  ASSERT_FALSE(p.poses.empty());
  const std::int64_t stamp = easynav::to_ns(p.header.stamp);
  EXPECT_GE(stamp, before);
  EXPECT_LE(stamp, node_->now_ns());
  for (const auto & pose : p.poses) {
    EXPECT_EQ(pose.header.frame_id, "map");
    EXPECT_EQ(easynav::to_ns(pose.header.stamp), stamp);
  }
}

TEST_F(CostmapPlannerTest, APathIsGivenInEveryUpdateAndEmptiedWhenThereIsNone)
{
  set_goal(3.05, 3.05);
  planner_->update(nav_state_);
  ASSERT_TRUE(planner_->given.has_value());
  const auto planned = planner_->given->poses.size();
  EXPECT_GT(planned, 0u);
  EXPECT_EQ(planner_->given->header.frame_id, "map");

  // Nothing changed: the same path again, not nothing (its node publishes what it gets).
  planner_->given.reset();
  planner_->update(nav_state_);
  ASSERT_TRUE(planner_->given.has_value());
  EXPECT_EQ(planner_->given->poses.size(), planned);

  // No route any more: an empty path, so the last one is not followed.
  wall_off(1.55, 3.05);
  set_goal(1.55, 3.05);
  planner_->update(nav_state_);
  ASSERT_TRUE(planner_->given.has_value());
  EXPECT_TRUE(planner_->given->poses.empty());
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
  planner_->update(nav_state_);
  EXPECT_FALSE(path().poses.empty());
}

TEST_F(CostmapPlannerTest, WithoutContinuousReplanAnAttendedGoalIsNotPlannedAgain)
{
  make_planner(easynav::testing::Parameters().set("planner.continuous_replan", false));
  set_goal(3.05, 3.05);
  planner_->update(nav_state_);
  const auto first = path();
  ASSERT_FALSE(first.poses.empty());

  // The map changes after the goal was given, the goal does not: the path stays as it was.
  vertical_wall(2.05, 3.55);
  send_map();
  for (int i = 0; i < 3; ++i) {
    planner_->update(nav_state_);
    EXPECT_EQ(path().poses, first.poses) << "cycle " << i;
  }

  // A new goal is planned, around the wall.
  set_goal(3.05, 0.55);
  planner_->update(nav_state_);
  const auto second = path();
  ASSERT_FALSE(second.poses.empty());
  EXPECT_NE(second.poses, first.poses);
  expect_path_clear(second);
}

TEST_F(CostmapPlannerTest, WithContinuousReplanAChangedMapChangesThePath)
{
  set_goal(3.05, 0.55);
  planner_->update(nav_state_);
  const auto first = path();
  ASSERT_FALSE(first.poses.empty());

  vertical_wall(2.05, 3.55);
  planner_->update(nav_state_);
  const auto second = path();
  ASSERT_FALSE(second.poses.empty());
  EXPECT_GT(second.poses.size(), first.poses.size());
  expect_path_clear(second);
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
  planner_->update(nav_state_);
  ASSERT_FALSE(path().poses.empty());

  easynav::NavState other_state;
  // The map, the goals and the robot: the same topics as the first one.
  other.update(other_state);
  ASSERT_TRUE(other.given.has_value());
  EXPECT_FALSE(other.given->poses.empty());
}

TEST_F(CostmapPlannerTest, WithoutAMapThatMakesSenseNothingIsPlannedNorFollowed)
{
  set_goal(3.05, 3.05);
  planner_->update(nav_state_);
  ASSERT_FALSE(path().poses.empty());

  // A costmap in another frame: no map, so the last path is not followed any more.
  easynav::testing::LogCapture log;
  send_map("odom");
  planner_->update(nav_state_);
  EXPECT_TRUE(path().poses.empty());
  EXPECT_EQ(log.count({"a costmap in frame 'odom', not in 'map'"}, "ERROR"), 1u);

  // The map again: planned again.
  send_map();
  planner_->update(nav_state_);
  EXPECT_FALSE(path().poses.empty());

  // A costmap whose cells are not its size: no map either.
  easynav_interfaces::msg::Costmap broken;
  map_.toCostmapMsg(broken);
  broken.header.frame_id = "map";
  broken.data.pop_back();
  costmap_out_.set(broken);
  planner_->update(nav_state_);
  EXPECT_TRUE(path().poses.empty());
  EXPECT_EQ(log.count({"a costmap that makes no sense"}, "ERROR"), 1u);

  // An empty costmap (no map published by the maps manager): nowhere to plan.
  map_ = easynav::Costmap2D();
  send_map();
  planner_->update(nav_state_);
  EXPECT_TRUE(path().poses.empty());
}

TEST_F(CostmapPlannerTest, TheMapIsTakenWhenANewOneArrivesAndKeptUntilThen)
{
  set_goal(3.05, 3.05);
  planner_->update(nav_state_);
  ASSERT_FALSE(path().poses.empty());
  // No new costmap for a while: the one there was is still planned on.
  for (int i = 0; i < 3; ++i) {
    planner_->update(nav_state_);
    EXPECT_FALSE(path().poses.empty()) << "update " << i;
  }
  // The path is stamped no earlier than the costmap it was made on.
  const std::int64_t sent = send_map();
  planner_->update(nav_state_);
  EXPECT_GE(easynav::to_ns(path().header.stamp), sent);
}
