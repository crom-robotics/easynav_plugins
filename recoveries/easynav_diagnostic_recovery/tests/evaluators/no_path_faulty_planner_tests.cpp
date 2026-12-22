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
/// \brief NoPathEvaluator against a planner that misbehaves: a planner plugin of the test,
/// run in its node, that starts leaving empty paths in the navigation state.

#include <cstdint>
#include <memory>
#include <string>

#include "gtest/gtest.h"

#include "crom/geometry_msgs/msg/pose_stamped.hpp"
#include "crom/nav_msgs/msg/goals.hpp"
#include "crom/nav_msgs/msg/odometry.hpp"
#include "crom/nav_msgs/msg/path.hpp"

#include "easynav_core/PlannerMethodBase.hpp"
#include "easynav_diagnostic_recovery/evaluators/NoPathEvaluator.hpp"

#include "EvaluatorTest.hpp"

using evaluator_testing::DiagnosticStatus;
using evaluator_testing::Parameters;

namespace
{

// A planner that plans a straight line to the first goal, and from its update number
// "<plugin>.fault_after" on fails as "<plugin>.fault" says: "none" or "empty_path".
class FaultyPlanner : public easynav::PlannerMethodBase
{
public:
  void on_initialize() override
  {
    fault_ = parameter("fault", "none");
    fault_after_ = parameter("fault_after", 0);
  }

protected:
  void update(easynav::NavState & nav_state) override
  {
    crom::nav_msgs::msg::Path path = plan(nav_state);
    if (updates_++ >= fault_after_ && fault_ == "empty_path") {
      path.poses.clear();
    }
    nav_state.set("path", path);
  }

private:
  static crom::nav_msgs::msg::Path plan(const easynav::NavState & nav_state)
  {
    crom::nav_msgs::msg::Path path;
    if (!nav_state.has("robot_pose") || !nav_state.has("goals")) {return path;}
    const auto & goals = nav_state.get<crom::nav_msgs::msg::Goals>("goals");
    if (goals.goals.empty()) {return path;}
    const auto & start =
      nav_state.get<crom::nav_msgs::msg::Odometry>("robot_pose").pose.pose.position;
    const auto & goal = goals.goals.front().pose.position;
    for (int i = 0; i <= 10; ++i) {
      const double t = i / 10.0;
      crom::geometry_msgs::msg::PoseStamped pose;
      pose.pose.position.x = start.x + t * (goal.x - start.x);
      pose.pose.position.y = start.y + t * (goal.y - start.y);
      path.poses.push_back(pose);
    }
    return path;
  }

  std::string fault_ {"none"};
  std::int64_t fault_after_ {0};
  std::int64_t updates_ {0};
};

class NoPathWithFaultyPlannerTest : public ::testing::Test
{
protected:
  void make(const std::string & fault, int fault_after)
  {
    planner_node_ = std::make_unique<crom::Component>(
      "planner_node", "/",
      Parameters().set("plan.fault", fault).set("plan.fault_after", fault_after).arguments());
    planner_.initialize(*planner_node_, "plan");
    // The verdict of each cycle, at once.
    recovery_node_ = std::make_unique<crom::Component>(
      "recovery_node", "/", Parameters().set("no_path.debounce_duration", 0.0).arguments());
    evaluator_.initialize(*recovery_node_, "no_path");

    // Robot at the origin, a goal left.
    test_.set_pose(0.0, 0.0);
    test_.set_goals(1);
  }

  // One planning cycle of the planner node, then the evaluator in the recovery node.
  std::uint8_t cycle()
  {
    easynav::testing::in_cycles(
      *planner_node_, [&](crom::Cycle & cycle) {
        planner_state_.begin_cycle();
        planner_.internal_update(cycle, planner_state_);
      });
    evaluator_.restart_schedule();
    test_.at(time_ += 0.1).run(
      *recovery_node_, [&](easynav::NavState & nav_state) {
        evaluator_.internal_update(nav_state);
      });
    const auto status = test_.diagnostic("no_path");
    return status ? status->level : DiagnosticStatus::STALE;
  }

  easynav::testing::Domain domain_;
  recovery_testing::TestState test_;
  easynav::NavState planner_state_ {test_.state().view("planner_node")};
  std::unique_ptr<crom::Component> planner_node_;
  std::unique_ptr<crom::Component> recovery_node_;
  FaultyPlanner planner_;
  easynav::NoPathEvaluator evaluator_;
  double time_ {1.0};
};

}  // namespace

TEST_F(NoPathWithFaultyPlannerTest, AHealthyPlannerIsOk)
{
  make("none", 0);
  EXPECT_EQ(cycle(), DiagnosticStatus::OK);
  EXPECT_EQ(cycle(), DiagnosticStatus::OK);
  EXPECT_EQ(test_.diagnostic("no_path")->message, "path available");
}

TEST_F(NoPathWithFaultyPlannerTest, APlannerThatStartsReturningEmptyPathsIsAnError)
{
  make("empty_path", 2);
  ASSERT_EQ(cycle(), DiagnosticStatus::OK);
  ASSERT_EQ(cycle(), DiagnosticStatus::OK);
  EXPECT_EQ(cycle(), DiagnosticStatus::ERROR);
  EXPECT_EQ(test_.diagnostic("no_path")->hardware_id, "planner")
    << "what the recovery mitigations handle";
  EXPECT_EQ(test_.diagnostic("no_path")->message, "planner produced an empty path");
}

TEST_F(NoPathWithFaultyPlannerTest, AnEmptyPathFromTheStartIsAnError)
{
  make("empty_path", 0);
  EXPECT_EQ(cycle(), DiagnosticStatus::ERROR);
}
