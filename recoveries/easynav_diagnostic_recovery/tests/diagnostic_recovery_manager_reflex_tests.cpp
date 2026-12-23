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
/// \brief What the recovery manager owns besides evaluators and mitigations: the safety
/// reflexes, in every real-time cycle whoever commands the robot; what a manager finds of
/// the one before; and what mitigations ask of the system through the navigation state.

#include <string>
#include <vector>

#include "gtest/gtest.h"

#include "easynav_diagnostic_recovery/testing/RecoveryTesting.hpp"

using easynav::NavState;
using recovery_testing::DiagnosticStatus;
using recovery_testing::Parameters;
namespace keys = easynav_diagnostic_recovery::keys;

namespace
{

using Names = std::vector<std::string>;
const char kDummyEvaluator[] = "easynav_diagnostic_recovery/DummyEvaluator";
const char kDummyMitigation[] = "easynav_diagnostic_recovery/DummyMitigation";
const char kDummyReflex[] = "easynav_diagnostic_recovery/DummySafetyReflex";

Parameters reflex(bool trigger)
{
  return Parameters().set("recovery_manager.safety_reflex_types", Names{"guard"})
         .set("recovery_manager.guard.plugin", kDummyReflex)
         .set("recovery_manager.guard.trigger", trigger);
}

class DiagnosticRecoveryManagerReflexTest : public recovery_testing::ManagerTest {};

}  // namespace

TEST_F(DiagnosticRecoveryManagerReflexTest, ConfigureSucceedsWithNoReflexes)
{
  start();
  EXPECT_EQ(manager_->get_num_safety_reflexes(), 0u);
  EXPECT_FALSE(rt(3));
  EXPECT_FALSE(override_command());
}

TEST_F(DiagnosticRecoveryManagerReflexTest, ConfigureLoadsSafetyReflex)
{
  start(reflex(false));
  EXPECT_EQ(manager_->get_num_safety_reflexes(), 1u);
  // The reflex does not intervene, so recovery commands nothing, and says so once.
  EXPECT_FALSE(rt(5));
  EXPECT_FALSE(override_command());
  EXPECT_EQ(world_.said.size(), 1u);
  decide();
  const auto diagnostic = said("recovery_manager.guard");
  ASSERT_TRUE(diagnostic);
  EXPECT_EQ(diagnostic->level, DiagnosticStatus::OK);
  EXPECT_EQ(diagnostic->message, "not triggered");
  EXPECT_EQ(diagnostic->hardware_id, "safety_reflex");
  EXPECT_FALSE(manager_->is_mission_held());
}

TEST_F(DiagnosticRecoveryManagerReflexTest, ConfigureFailsWithUnknownReflexPlugin)
{
  EXPECT_THROW(
    start(
      Parameters().set("recovery_manager.safety_reflex_types", Names{"bogus"})
      .set("recovery_manager.bogus.plugin", "no_such_pkg/NoSuchReflex")),
    std::runtime_error);
  manager_.reset();
}

TEST_F(DiagnosticRecoveryManagerReflexTest, ReflexesSurviveReconfiguration)
{
  start(reflex(true));
  EXPECT_TRUE(rt());
  decide();
  ASSERT_TRUE(override_command());
  // Configured again: a new manager and new reflexes, on the same navigation state.
  start(reflex(true));
  EXPECT_EQ(manager_->get_num_safety_reflexes(), 1u);
  EXPECT_TRUE(rt());
  ASSERT_TRUE(override_command());
  // The new manager, in the first cycle of the loop that decides, clears what the one
  // before left under its name; the reflex sees it and says its own again.
  decide();
  EXPECT_EQ(world_.diagnostic("recovery_manager.guard")->level, DiagnosticStatus::OK);
  EXPECT_TRUE(rt());
  EXPECT_EQ(world_.diagnostic("recovery_manager.guard")->level, DiagnosticStatus::WARN);
  EXPECT_EQ(world_.diagnostic("recovery_manager.guard")->message, "triggered");
  EXPECT_EQ(world_.state().get_group_keys("diagnostics").size(), 1u);
}

TEST_F(DiagnosticRecoveryManagerReflexTest, CleanupGivesControlBackAndDropsDiagnostics)
{
  // The first recovery system runs, and leaves this state behind: a mitigation that
  // commanded, errors of its evaluator and of its reflex, an error of somebody else.
  start(
    reflex(false).set("recovery_manager.guard.throw_in_check", true)
    .set("recovery_manager.evaluator_types", Names{"broken"})
    .set("recovery_manager.broken.plugin", kDummyEvaluator)
    .set("recovery_manager.broken.level", 2)
    .set("recovery_manager.mitigation_types", Names{"move"})
    .set("recovery_manager.move.plugin", kDummyMitigation)
    .set("recovery_manager.move.requires_control", true)
    .set("recovery_manager.move.cycles", 100));
  say("sensors", DiagnosticStatus::ERROR, "sensors", "no data");
  decide();
  rt(2);
  decide();
  ASSERT_EQ(world_.control_owner(), "recovery:recovery_manager.move");
  ASSERT_EQ(world_.diagnostic("recovery_manager.broken")->level, DiagnosticStatus::ERROR);
  ASSERT_EQ(world_.diagnostic("recovery_manager.guard")->level, DiagnosticStatus::ERROR);
  const Names members = world_.state().get_group_keys("diagnostics");
  ASSERT_EQ(members.size(), 4u) << "and the rate of the evaluator";
  (void)reports();
  (void)takeover();

  // The new one has none of those plugins: on its first cycle it drops what they left.
  start();
  EXPECT_FALSE(rt(3)) << "the mitigation that held control is gone";
  EXPECT_FALSE(takeover());
  decide();
  EXPECT_EQ(world_.control_owner(), "controller");
  EXPECT_EQ(world_.diagnostic("recovery_manager.broken")->level, DiagnosticStatus::OK);
  EXPECT_EQ(
    world_.diagnostic("recovery_manager.broken")->message,
    "cleared: the recovery system started again");
  EXPECT_EQ(world_.diagnostic("recovery_manager.guard")->level, DiagnosticStatus::OK);
  // What the rest of EasyNav said is still true, and still in the group.
  EXPECT_EQ(world_.diagnostic("sensors")->level, DiagnosticStatus::ERROR);
  EXPECT_EQ(world_.state().get_group_keys("diagnostics"), members);
  EXPECT_TRUE(manager_->is_mission_held()) << "by the error of the sensors only";
  EXPECT_EQ(active().mitigation, "");
  EXPECT_TRUE(reports().empty());
  say("sensors", DiagnosticStatus::OK, "sensors");
  decide();
  EXPECT_FALSE(manager_->is_mission_held());
}

TEST_F(DiagnosticRecoveryManagerReflexTest, MitigationSignalsBecomeSystemActions)
{
  start();
  decide();
  EXPECT_TRUE(system_->aborted.empty());
  EXPECT_TRUE(system_->shutdowns.empty());

  // What CancelMissionRecovery and ShutdownRecovery leave in the navigation state.
  NavState & state = world_.recovery().main();
  state.set(keys::kMissionCancelRequested, true);
  state.set(keys::kSystemShutdownReason, std::string("ros_graph: broken"));
  state.set(keys::kSystemShutdownRequested, true);
  decide();

  ASSERT_EQ(system_->aborted.size(), 1u);
  EXPECT_EQ(system_->aborted.front(), "mission cancelled by recovery escalation");
  ASSERT_EQ(system_->shutdowns.size(), 1u);
  EXPECT_EQ(system_->shutdowns.front(), "ros_graph: broken");
  EXPECT_FALSE(world_.cancel_requested()) << "the request is consumed";

  // Requested once, not every cycle.
  decide(3);
  EXPECT_EQ(system_->aborted.size(), 1u);
  EXPECT_EQ(system_->shutdowns.size(), 1u);
  // Another request to abort is another one; the shutdown was asked for already.
  state.set(keys::kMissionCancelRequested, true);
  state.set(keys::kSystemShutdownRequested, true);
  decide();
  EXPECT_EQ(system_->aborted.size(), 2u);
  EXPECT_EQ(system_->shutdowns.size(), 1u);
}

TEST_F(DiagnosticRecoveryManagerReflexTest, AShutdownWithoutReasonHasOne)
{
  start();
  world_.recovery().main().set(keys::kSystemShutdownRequested, true);
  decide();
  EXPECT_EQ(system_->shutdowns, Names{"unrecoverable diagnostic"});
}

TEST_F(DiagnosticRecoveryManagerReflexTest, HoldsMissionProgressWhileRecovering)
{
  start();
  decide();
  ASSERT_EQ(system_->holds, std::vector<bool>({false})) << "the first cycle sets it anyway";

  // A diagnostic in ERROR (e.g. AMCL diverged) holds the mission's progress...
  say("fake", DiagnosticStatus::ERROR);
  decide(2);
  ASSERT_EQ(system_->holds, std::vector<bool>({false, true})) << "only on changes";

  // ...until it is resolved.
  say("fake", DiagnosticStatus::OK);
  decide();
  ASSERT_EQ(system_->holds, std::vector<bool>({false, true, false}));

  // A new manager says it anyway in its first cycle: the one before may have left it held.
  say("fake", DiagnosticStatus::ERROR);
  decide();
  start();
  decide();
  ASSERT_EQ(system_->holds, std::vector<bool>({false, true, false, true, true}));
}

TEST_F(DiagnosticRecoveryManagerReflexTest, ReflexesRunEveryRtCycleWhoeverHasControl)
{
  start(reflex(true));
  ASSERT_EQ(manager_->get_num_safety_reflexes(), 1u);
  // The controller commands motion: the reflex overrides it, in every cycle.
  for (int i = 0; i < 3; ++i) {
    world_.propose_controller_command(0.5);
    EXPECT_TRUE(rt());
    const auto command = override_command();
    ASSERT_TRUE(command) << "the reflex did not override the command, cycle " << i;
    EXPECT_DOUBLE_EQ(command->twist.linear.x, 0.0);
    EXPECT_DOUBLE_EQ(command->twist.angular.z, 0.0);
    EXPECT_EQ(command->header.frame_id, easynav::get_tf_info().robot_frame);
  }
  EXPECT_FALSE(takeover()) << "an override, not a takeover";
  decide();
  const auto diagnostic = said("recovery_manager.guard");
  ASSERT_TRUE(diagnostic);
  EXPECT_EQ(diagnostic->level, DiagnosticStatus::WARN);
  EXPECT_EQ(diagnostic->message, "triggered");
  EXPECT_FALSE(manager_->is_mission_held()) << "a warning";
}

TEST_F(DiagnosticRecoveryManagerReflexTest, AReflexWhoseCheckThrowsStopsTheRobotAndIsAnError)
{
  start(reflex(false).set("recovery_manager.guard.throw_in_check", true));
  easynav::testing::LogCapture log;
  EXPECT_TRUE(rt(3));
  ASSERT_TRUE(override_command());
  EXPECT_EQ(world_.overrides.size(), 3u);
  EXPECT_EQ(log.count({"check() of safety reflex [recovery_manager.guard]", "failing safe"},
    "ERROR"), 1u) << "told once a second, not in every cycle";
  decide();
  const auto diagnostic = said("recovery_manager.guard");
  ASSERT_TRUE(diagnostic);
  EXPECT_EQ(diagnostic->level, DiagnosticStatus::ERROR);
  EXPECT_EQ(diagnostic->message, "check() failed: dummy reflex told to throw");
  EXPECT_TRUE(manager_->is_mission_held()) << "an error of the recovery system itself";
}

TEST_F(DiagnosticRecoveryManagerReflexTest, ReflexesRunWhileAMitigationCommandsTheRobot)
{
  start(
    reflex(true).set("recovery_manager.mitigation_types", Names{"move"})
    .set("recovery_manager.move.plugin", kDummyMitigation)
    .set("recovery_manager.move.requires_control", true)
    .set("recovery_manager.move.cycles", 100).set("recovery_manager.move.linear_speed", 0.3)
    .set("recovery_manager.move.hardware_id", "motion"));
  say("stuck", DiagnosticStatus::ERROR, "motion");
  decide();
  EXPECT_TRUE(rt());
  const auto moved = takeover();
  ASSERT_TRUE(moved);
  EXPECT_DOUBLE_EQ(moved->twist.linear.x, 0.3);
  ASSERT_TRUE(override_command()) << "the reflex has the last word in the same cycle";
}

TEST_F(DiagnosticRecoveryManagerReflexTest, EveryReflexRunsInEveryCycle)
{
  start(
    Parameters().set("recovery_manager.safety_reflex_types", Names{"quiet", "loud"})
    .set("recovery_manager.quiet.plugin", kDummyReflex)
    .set("recovery_manager.loud.plugin", kDummyReflex)
    .set("recovery_manager.loud.trigger", true));
  EXPECT_TRUE(rt());
  decide();
  EXPECT_EQ(said("recovery_manager.quiet")->level, DiagnosticStatus::OK);
  EXPECT_EQ(said("recovery_manager.loud")->level, DiagnosticStatus::WARN);
  EXPECT_EQ(
    world_.state().get_group_keys("diagnostics"),
    (Names{"diagnostics.recovery_manager.quiet", "diagnostics.recovery_manager.loud"}));
}

TEST_F(DiagnosticRecoveryManagerReflexTest, TheDiagnosticOfAReflexIsRepeatedForWhoArrivesLater)
{
  start(reflex(true));
  rt();
  decide();
  ASSERT_TRUE(said("recovery_manager.guard"));
  // Somebody who starts listening later hears it within a second, though it did not change.
  auto late = easynav_.connect_in<recovery_testing::DiagnosticArray>("diagnostics");
  bool heard = false;
  for (int i = 0; i < 1500 && !heard; ++i) {
    rt();
    decide();
    late.drain(
      [&](const recovery_testing::DiagnosticArray & array, const crom::SampleInfo &) {
        for (const auto & status : array.status) {
          heard = heard || status.name == "recovery_manager.guard";
        }
      });
  }
  EXPECT_TRUE(heard);
}
