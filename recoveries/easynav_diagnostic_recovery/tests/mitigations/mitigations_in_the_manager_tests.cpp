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
/// \brief The mitigations as the manager uses them: loaded by name, selected for the
/// diagnostics they handle, and run in the loop each one works in.

#include <cmath>
#include <string>
#include <utility>
#include <vector>

#include "gtest/gtest.h"

#include "easynav_diagnostic_recovery/testing/RecoveryTesting.hpp"

using recovery_testing::DiagnosticStatus;
using recovery_testing::Parameters;

namespace
{

using Names = std::vector<std::string>;

// A manager with these mitigations: {name, class}, the first with the highest priority.
Parameters mitigations(const std::vector<std::pair<std::string, std::string>> & plugins)
{
  Parameters parameters;
  Names names;
  int priority = 1;
  for (const auto & [name, type] : plugins) {
    names.push_back(name);
    parameters.set("recovery_manager." + name + ".plugin", "easynav_diagnostic_recovery/" + type);
    parameters.set("recovery_manager." + name + ".priority", priority++);
  }
  parameters.set("recovery_manager.mitigation_types", names);
  return parameters;
}

class MitigationsInTheManagerTest : public recovery_testing::ManagerTest
{
protected:
  // Whether a text is among those of the reports since the last call.
  bool reported(const std::string & text)
  {
    for (const auto & told : report_texts()) {
      if (told.find(text) != std::string::npos) {return true;}
    }
    return false;
  }

  // The robot is here, looking this way ("robot_pose").
  void robot_at(double x, double y, double yaw = 0.0) {world_.set_pose(x, y, yaw);}

  // A mission with this many goals left ("goals").
  void mission(std::size_t goals) {world_.set_goals(goals);}
};

}  // namespace

TEST_F(MitigationsInTheManagerTest, SafeRetreatIsSelectedForAnObstacleTooCloseAndRunsInRealTime)
{
  start(mitigations({{"retreat", "SafeRetreatRecovery"}}));
  EXPECT_EQ(manager_->get_num_mitigations(), 1u);
  // An error of something else is not for it.
  say("recovery_manager.no_path", DiagnosticStatus::ERROR, "planner", "no path");
  decide(2);
  EXPECT_EQ(active().mitigation, "");

  say("recovery_manager.too_close", DiagnosticStatus::ERROR, "obstacle_proximity", "too close");
  decide();
  EXPECT_EQ(active().mitigation, "recovery_manager.retreat");
  EXPECT_EQ(active().diagnostic, "recovery_manager.too_close");
  EXPECT_EQ(world_.control_owner(), "recovery:recovery_manager.retreat");
  EXPECT_FALSE(takeover()) << "it commands where it runs: in real time";

  // No sensor says anything: blind, it stops the robot and gives up.
  easynav::testing::LogCapture log;
  EXPECT_TRUE(rt());
  const auto command = takeover();
  ASSERT_TRUE(command);
  EXPECT_DOUBLE_EQ(command->twist.linear.x, 0.0);
  EXPECT_EQ(world_.control_owner(), "controller") << "given back where it ended";
  decide();
  EXPECT_EQ(active().mitigation, "");
  // It started and ended in one real-time cycle: "mitigation" has both reports, in order,
  // and so has the log.
  const auto texts = report_texts();
  ASSERT_EQ(texts.size(), 2u);
  EXPECT_EQ(
    texts[0], "SafeRetreatRecovery [recovery_manager.retreat]: retreating from a too-close "
    "obstacle");
  EXPECT_EQ(
    texts[1], "SafeRetreatRecovery [recovery_manager.retreat]: no perception, cannot retreat "
    "safely");
  EXPECT_EQ(
    log.count(
      {"SafeRetreatRecovery [recovery_manager.retreat]: retreating from a too-close obstacle"},
      "WARN"), 1u);
  EXPECT_EQ(
    log.count(
      {"SafeRetreatRecovery [recovery_manager.retreat]: no perception, cannot retreat safely"},
      "ERROR"), 1u);
}

TEST_F(MitigationsInTheManagerTest, SafeRetreatMovesAwayFromWhatTheSensorsSeeUntilItIsFar)
{
  easynav::TFInfo frames;
  frames.robot_frame = "base_link";
  easynav::set_tf_info(frames);
  start(mitigations({{"retreat", "SafeRetreatRecovery"}}));
  world_.set_points("laser", "base_link", {{0.35f, 0.0f, 0.0f}});
  say("recovery_manager.too_close", DiagnosticStatus::ERROR, "obstacle_proximity", "too close");
  decide();
  ASSERT_EQ(active().mitigation, "recovery_manager.retreat");

  // Ahead: backward, in every real-time cycle, with the points of that cycle.
  for (int i = 0; i < 3; ++i) {
    EXPECT_TRUE(rt());
    const auto command = takeover();
    ASSERT_TRUE(command) << i;
    EXPECT_DOUBLE_EQ(command->twist.linear.x, -0.15);
    EXPECT_EQ(command->header.frame_id, "base_link");
  }
  decide();
  EXPECT_EQ(active().mitigation, "recovery_manager.retreat");
  EXPECT_EQ(world_.control_owner(), "recovery:recovery_manager.retreat");
  EXPECT_TRUE(reported("moving backward away from the obstacle"));

  // Far enough: stopped, done, and the controller commands again.
  world_.set_points("laser", "base_link", {{0.7f, 0.0f, 0.0f}});
  EXPECT_TRUE(rt());
  const auto command = takeover();
  ASSERT_TRUE(command);
  EXPECT_DOUBLE_EQ(command->twist.linear.x, 0.0);
  EXPECT_EQ(world_.control_owner(), "controller");
  decide();
  EXPECT_EQ(active().mitigation, "");
  EXPECT_FALSE(rt()) << "nothing more to command";
}

TEST_F(MitigationsInTheManagerTest, AdvanceIsSelectedForAStuckControllerAndMovesTheRobot)
{
  start(mitigations({{"advance", "AdvanceRecovery"}}).set("recovery_manager.advance.advance_speed",
    0.2));
  robot_at(1.0, 2.0);
  say("recovery_manager.stuck", DiagnosticStatus::ERROR, "controller_stuck", "not moving");
  decide();
  EXPECT_EQ(active().mitigation, "recovery_manager.advance");
  EXPECT_EQ(world_.control_owner(), "recovery:recovery_manager.advance");

  EXPECT_TRUE(rt());
  auto command = takeover();
  ASSERT_TRUE(command);
  EXPECT_DOUBLE_EQ(command->twist.linear.x, 0.2);
  EXPECT_TRUE(rt());
  ASSERT_TRUE(takeover()) << "in every cycle";

  // It has advanced its 0.3 m: done, stopped.
  robot_at(1.31, 2.0);
  EXPECT_TRUE(rt());
  command = takeover();
  ASSERT_TRUE(command);
  EXPECT_DOUBLE_EQ(command->twist.linear.x, 0.0);
  decide();
  EXPECT_EQ(active().mitigation, "");
  EXPECT_TRUE(reported("robot commanded to move but stuck, advancing 0.300000 m"));
}

TEST_F(MitigationsInTheManagerTest, AdvanceWithoutARobotPoseFailsStoppedInTheManager)
{
  start(mitigations({{"advance", "AdvanceRecovery"}}));
  say("recovery_manager.stuck", DiagnosticStatus::ERROR, "controller_stuck", "not moving");
  decide();
  ASSERT_EQ(active().mitigation, "recovery_manager.advance");
  easynav::testing::LogCapture log;
  EXPECT_TRUE(rt());
  const auto command = takeover();
  ASSERT_TRUE(command);
  EXPECT_DOUBLE_EQ(command->twist.linear.x, 0.0);
  EXPECT_EQ(
    log.count({"on_start() of mitigation [recovery_manager.advance]", "no robot pose"}, "ERROR"),
    1u);
  decide(3);
  EXPECT_EQ(active().mitigation, "") << "failed: not tried again on this diagnostic";
  EXPECT_EQ(active().episode, 1u);
}

TEST_F(MitigationsInTheManagerTest, RotateIsSelectedWhenThereIsNoPathAndTurnsTheRobot)
{
  start(mitigations({{"rotate", "RotateRecovery"}}));
  robot_at(0.0, 0.0, 1.0);
  // Not yet an error: no path published yet.
  say("recovery_manager.no_path", DiagnosticStatus::WARN, "planner", "no path yet");
  decide(2);
  EXPECT_EQ(active().mitigation, "");

  say("recovery_manager.no_path", DiagnosticStatus::ERROR, "planner", "empty path");
  decide();
  EXPECT_EQ(active().mitigation, "recovery_manager.rotate");
  EXPECT_EQ(world_.control_owner(), "recovery:recovery_manager.rotate");
  EXPECT_TRUE(rt());
  const auto command = takeover();
  ASSERT_TRUE(command);
  EXPECT_DOUBLE_EQ(command->twist.angular.z, 0.5);
  EXPECT_DOUBLE_EQ(command->twist.linear.x, 0.0);
  decide();
  EXPECT_EQ(active().mitigation, "recovery_manager.rotate") << "still turning";
  EXPECT_TRUE(reported("no path, turning in place 360 deg to look around"));
}

TEST_F(MitigationsInTheManagerTest, HumanAssistanceHoldsTheRobotUntilTheErrorIsGone)
{
  start(mitigations({{"human", "HumanAssistanceRecovery"}}));
  // What it ignores is not for it.
  say("recovery_manager.graph", DiagnosticStatus::ERROR, "ros_graph", "miswired");
  decide(2);
  EXPECT_EQ(active().mitigation, "");
  say("recovery_manager.graph", DiagnosticStatus::OK, "ros_graph");

  say("localizer", DiagnosticStatus::ERROR, "localizer.amcl", "diverged");
  decide();
  EXPECT_EQ(active().mitigation, "recovery_manager.human");
  EXPECT_EQ(world_.control_owner(), "recovery:recovery_manager.human");
  easynav::testing::LogCapture log;
  for (int i = 0; i < 3; ++i) {
    EXPECT_TRUE(rt());
    const auto command = takeover();
    ASSERT_TRUE(command);
    EXPECT_DOUBLE_EQ(command->twist.linear.x, 0.0);
    EXPECT_DOUBLE_EQ(command->twist.angular.z, 0.0);
    decide();
    EXPECT_EQ(active().mitigation, "recovery_manager.human");
  }
  // It asks and says it waits in its first real-time cycle: "mitigation" has both, in
  // order, and so has the log.
  const auto texts = report_texts();
  ASSERT_EQ(texts.size(), 2u);
  EXPECT_NE(texts[0].find("requesting human assistance for"), std::string::npos) << texts[0];
  EXPECT_EQ(
    texts[1], "HumanAssistanceRecovery [recovery_manager.human]: still waiting for human "
    "assistance");
  EXPECT_EQ(
    log.count(
      {"HumanAssistanceRecovery [recovery_manager.human]: no other mitigation resolved "
        "this — requesting human assistance for: localizer (diverged)"}, "ERROR"), 1u);
  EXPECT_EQ(log.count({"still waiting for human assistance"}, "ERROR"), 1u);

  // Somebody fixed it.
  say("localizer", DiagnosticStatus::OK, "localizer.amcl");
  decide();
  rt();
  decide();
  EXPECT_EQ(active().mitigation, "");
  EXPECT_EQ(world_.control_owner(), "controller");
  EXPECT_TRUE(system_->aborted.empty()) << "it never fails the mission";
  EXPECT_TRUE(system_->shutdowns.empty());
}

TEST_F(MitigationsInTheManagerTest, CancelMissionHasTheMissionAbortedInTheCycleItIsSelected)
{
  start(mitigations({{"cancel", "CancelMissionRecovery"}}));
  mission(2);
  say("localizer", DiagnosticStatus::ERROR, "localizer.amcl", "diverged");
  say("slow", DiagnosticStatus::WARN, "controller", "late");
  decide();
  EXPECT_EQ(active().mitigation, "recovery_manager.cancel");
  EXPECT_EQ(world_.control_owner(), "controller") << "it does not command the robot";
  ASSERT_EQ(system_->aborted.size(), 1u);
  EXPECT_EQ(system_->aborted[0], "localizer (diverged)");
  EXPECT_TRUE(
    reported(
      "CancelMissionRecovery [recovery_manager.cancel]: nothing else resolved this — "
      "cancelling the active mission"));
  EXPECT_FALSE(rt()) << "the real-time loop has nothing to do with it";

  // The manager served the request in that cycle ("mission_cancel_requested" is false again).
  EXPECT_FALSE(world_.cancel_requested());
  // So its first cycle ends it, failed: it is not selected again for this diagnostic.
  decide();
  EXPECT_EQ(active().mitigation, "");
  decide(4);
  EXPECT_EQ(active().mitigation, "");
  EXPECT_EQ(active().episode, 1u);
  EXPECT_EQ(system_->aborted.size(), 1u);
  EXPECT_TRUE(system_->shutdowns.empty());
}

TEST_F(MitigationsInTheManagerTest, ShutdownHasEasyNavTerminatedAndHoldsTheRobot)
{
  start(mitigations({{"shutdown", "ShutdownRecovery"}}));
  say("recovery_manager.graph", DiagnosticStatus::ERROR, "ros_graph", "nobody reads cmd_vel");
  say("localizer", DiagnosticStatus::ERROR, "localizer.amcl", "diverged");
  decide();
  EXPECT_EQ(active().mitigation, "recovery_manager.shutdown");
  EXPECT_EQ(active().diagnostic, "recovery_manager.graph");
  EXPECT_EQ(world_.control_owner(), "recovery:recovery_manager.shutdown");
  EXPECT_TRUE(system_->shutdowns.empty()) << "it has not started yet";

  // It asks from the real-time loop; the loop that decides tells the system.
  EXPECT_TRUE(rt());
  EXPECT_TRUE(system_->shutdowns.empty());
  decide();
  ASSERT_EQ(system_->shutdowns.size(), 1u);
  EXPECT_EQ(system_->shutdowns[0], "recovery_manager.graph: nobody reads cmd_vel");
  EXPECT_TRUE(system_->aborted.empty()) << "no mission to abort";
  EXPECT_TRUE(
    reported(
      "ShutdownRecovery [recovery_manager.shutdown]: terminating EasyNav (unrecoverable: "
      "recovery_manager.graph)"));

  // Until the process ends it holds the robot, and asks no more.
  for (int i = 0; i < 5; ++i) {
    EXPECT_TRUE(rt());
    const auto command = takeover();
    ASSERT_TRUE(command);
    EXPECT_DOUBLE_EQ(command->twist.linear.x, 0.0);
    EXPECT_DOUBLE_EQ(command->twist.angular.z, 0.0);
    decide();
  }
  EXPECT_EQ(active().mitigation, "recovery_manager.shutdown");
  EXPECT_EQ(active().episode, 1u);
  EXPECT_EQ(system_->shutdowns.size(), 1u);
}

TEST_F(MitigationsInTheManagerTest, ShutdownWithAMissionHasItAbortedToo)
{
  start(mitigations({{"shutdown", "ShutdownRecovery"}}));
  mission(1);
  say("recovery_manager.graph", DiagnosticStatus::ERROR, "ros_graph", "nobody reads cmd_vel");
  decide();
  ASSERT_EQ(active().mitigation, "recovery_manager.shutdown");
  rt();
  EXPECT_TRUE(system_->aborted.empty()) << "only the loop that decides touches the mission";
  decide();
  ASSERT_EQ(system_->aborted.size(), 1u);
  EXPECT_EQ(system_->aborted[0], "recovery_manager.graph (nobody reads cmd_vel)");
  ASSERT_EQ(system_->shutdowns.size(), 1u);
  rt(3);
  decide(3);
  EXPECT_EQ(system_->aborted.size(), 1u);
  EXPECT_EQ(system_->shutdowns.size(), 1u);
}

TEST_F(MitigationsInTheManagerTest, TheLadderGoesFromTheSpecificToTheLastResort)
{
  // By priority: each diagnostic to its own mitigation; then a person; then the mission.
  start(
    mitigations(
      {{"shutdown", "ShutdownRecovery"}, {"retreat", "SafeRetreatRecovery"},
        {"advance", "AdvanceRecovery"}, {"rotate", "RotateRecovery"},
        {"human", "HumanAssistanceRecovery"}, {"cancel", "CancelMissionRecovery"}})
    .set("recovery_manager.human.timeout", 0.001));
  EXPECT_EQ(manager_->get_num_mitigations(), 6u);
  mission(1);

  // No path, and no robot pose to turn with: the turn fails...
  say("recovery_manager.no_path", DiagnosticStatus::ERROR, "planner", "empty path");
  decide();
  EXPECT_EQ(active().mitigation, "recovery_manager.rotate");
  EXPECT_TRUE(rt());
  decide();
  EXPECT_EQ(active().mitigation, "");
  // ...a person is asked, and nobody comes in time...
  decide();
  EXPECT_EQ(active().mitigation, "recovery_manager.human");
  EXPECT_TRUE(system_->aborted.empty());
  EXPECT_TRUE(rt());
  for (int i = 0; i < 50 && active().mitigation == "recovery_manager.human"; ++i) {
    rt();
    decide();
  }
  // ...and the mission is given up.
  decide();
  EXPECT_EQ(active().mitigation, "recovery_manager.cancel");
  ASSERT_EQ(system_->aborted.size(), 1u);
  EXPECT_EQ(system_->aborted[0], "recovery_manager.no_path (empty path)");
  decide(4);
  EXPECT_EQ(active().mitigation, "") << "nothing left to try";
  EXPECT_TRUE(system_->shutdowns.empty()) << "the graph is fine: EasyNav goes on";
  EXPECT_EQ(active().episode, 3u);
}
