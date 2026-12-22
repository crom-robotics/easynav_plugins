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
/// \brief The safety reflexes of the recovery manager: in every real-time cycle, whoever
/// commands the robot.

#include <string>
#include <vector>

#include "gtest/gtest.h"

#include "easynav_diagnostic_recovery/testing/RecoveryTesting.hpp"

using recovery_testing::DiagnosticStatus;
using recovery_testing::Parameters;

namespace
{

using Names = std::vector<std::string>;
const char kDummyMitigation[] = "easynav_diagnostic_recovery/DummyMitigation";
const char kDummyReflex[] = "easynav_diagnostic_recovery/DummySafetyReflex";

Parameters reflex(bool trigger)
{
  return Parameters().set("recovery_manager.safety_reflex_types", Names{"guard"})
         .set("recovery_manager.guard.plugin", kDummyReflex)
         .set("recovery_manager.guard.trigger", trigger);
}

class ReflexTest : public recovery_testing::ManagerTest {};

}  // namespace

TEST_F(ReflexTest, AReflexThatDoesNotTriggerCommandsNothingAndSaysSoOnce)
{
  start(reflex(false));
  EXPECT_FALSE(rt(5));
  EXPECT_FALSE(override_command());
  decide();
  const auto diagnostic = said("recovery_manager.guard");
  ASSERT_TRUE(diagnostic);
  EXPECT_EQ(diagnostic->level, DiagnosticStatus::OK);
  EXPECT_EQ(diagnostic->message, "not triggered");
  EXPECT_EQ(diagnostic->hardware_id, "safety_reflex");
  EXPECT_FALSE(status().mission_held);
}

TEST_F(ReflexTest, AReflexThatTriggersOverridesTheCommandInEveryCycle)
{
  start(reflex(true));
  for (int i = 0; i < 3; ++i) {
    EXPECT_TRUE(rt());
    const auto command = override_command();
    ASSERT_TRUE(command) << i;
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
  EXPECT_FALSE(status().mission_held) << "a warning";
}

TEST_F(ReflexTest, AReflexWhoseCheckThrowsStopsTheRobotAndIsAnError)
{
  start(reflex(false).set("recovery_manager.guard.throw_in_check", true));
  easynav::testing::LogCapture log;
  EXPECT_TRUE(rt(3));
  ASSERT_TRUE(override_command());
  EXPECT_EQ(log.count({"check() of safety reflex [recovery_manager.guard]", "failing safe"},
    "ERROR"), 1u) << "told once a second, not in every cycle";
  decide();
  const auto diagnostic = said("recovery_manager.guard");
  ASSERT_TRUE(diagnostic);
  EXPECT_EQ(diagnostic->level, DiagnosticStatus::ERROR);
  EXPECT_EQ(diagnostic->message, "check() failed: dummy reflex told to throw");
  EXPECT_TRUE(status().mission_held) << "an error of the recovery system itself";
}

TEST_F(ReflexTest, ReflexesRunWhileAMitigationCommandsTheRobot)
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

TEST_F(ReflexTest, EveryReflexRunsInEveryCycle)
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
}

TEST_F(ReflexTest, TheDiagnosticOfAReflexIsRepeatedForWhoArrivesLater)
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
