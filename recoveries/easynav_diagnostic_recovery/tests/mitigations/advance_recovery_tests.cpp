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
/// \brief AdvanceRecovery: how far it advances, and when the episode of a stuck robot is
/// given up.

#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include "gtest/gtest.h"

#include "easynav_diagnostic_recovery/mitigations/AdvanceRecovery.hpp"
#include "easynav_diagnostic_recovery/testing/RecoveryTesting.hpp"

using easynav_diagnostic_recovery::RecoveryStatus;
using recovery_testing::DiagnosticStatus;
using recovery_testing::Log;
using recovery_testing::Parameters;
using recovery_testing::status_of;

namespace
{

class AdvanceRecoveryTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    easynav::TFInfo frames;
    frames.robot_frame = "base_link";
    easynav::set_tf_info(frames);
  }
  void TearDown() override {easynav::set_tf_info(easynav::TFInfo());}

  // A mitigation "advance" with these parameters.
  easynav::AdvanceRecovery & make(const Parameters & parameters = Parameters())
  {
    nodes_.push_back(
      std::make_unique<crom::Component>(
        "recovery_node_" + std::to_string(nodes_.size()), "/", parameters.arguments()));
    mitigations_.push_back(std::make_unique<easynav::AdvanceRecovery>());
    mitigations_.back()->initialize(*nodes_.back(), "advance");
    return *mitigations_.back();
  }

  // One that never reaches its distance: only the time ends it.
  easynav::AdvanceRecovery & make_endless(Parameters parameters = Parameters())
  {
    return make(parameters.set("advance.advance_distance", 100.0));
  }

  // A whole activation that ends at once: started at `start`, stopped at `stop`.
  void activation(easynav::AdvanceRecovery & mitigation, double start, double stop)
  {
    mitigation.internal_start(test_.at(start));
    mitigation.internal_stop(test_.at(stop));
  }

  double vx() const
  {
    return test_.actions.commands.empty() ? std::nan("") :
           test_.actions.commands.back().twist.linear.x;
  }

  int reported(const std::string & text, std::uint8_t level) const
  {
    int count = 0;
    for (const auto & told : test_.actions.reports) {
      count += (told.text == text && told.level == level && told.name == "advance") ? 1 : 0;
    }
    return count;
  }

  const std::string kGivingUp {
    "AdvanceRecovery [advance]: stuck episode has lasted over 15.000000 s in total, giving up"};

  easynav::testing::Domain domain_;
  recovery_testing::TestSituation test_;
  std::vector<std::unique_ptr<crom::Component>> nodes_;
  std::vector<std::unique_ptr<easynav::AdvanceRecovery>> mitigations_;
};

}  // namespace

TEST_F(AdvanceRecoveryTest, ItCommandsTheRobot)
{
  EXPECT_TRUE(make().requires_control());
}

TEST_F(AdvanceRecoveryTest, ItHandlesOnlyErrorsOfAStuckController)
{
  auto & mitigation = make();
  const std::string id = "controller_stuck";
  EXPECT_TRUE(mitigation.can_handle(status_of("x", DiagnosticStatus::ERROR, id)));
  EXPECT_TRUE(mitigation.can_handle(status_of("x", DiagnosticStatus::STALE, id)));
  EXPECT_FALSE(mitigation.can_handle(status_of("x", DiagnosticStatus::WARN, id)));
  EXPECT_FALSE(mitigation.can_handle(status_of("x", DiagnosticStatus::OK, id)));
  EXPECT_FALSE(mitigation.can_handle(status_of("x", DiagnosticStatus::ERROR, "planner")));
  EXPECT_FALSE(mitigation.can_handle(status_of("x", DiagnosticStatus::ERROR, "")));
  EXPECT_FALSE(mitigation.can_handle(status_of("controller_stuck", DiagnosticStatus::ERROR)));
}

TEST_F(AdvanceRecoveryTest, WhenItStartsItSaysHowFarItWillAdvance)
{
  auto & mitigation = make();
  test_.at(2.0);
  test_.set_pose(0.0, 0.0);
  mitigation.internal_start(test_.situation);
  ASSERT_EQ(test_.actions.reports.size(), 1u);
  EXPECT_EQ(test_.actions.reports[0].level, Log::WARN);
  EXPECT_EQ(test_.actions.reports[0].name, "advance");
  EXPECT_EQ(
    test_.actions.reports[0].text,
    "AdvanceRecovery [advance]: robot commanded to move but stuck, advancing 0.300000 m");
  EXPECT_TRUE(test_.actions.commands.empty());

  auto & other = make(Parameters().set("advance.advance_distance", 1.25));
  other.internal_start(test_.situation);
  EXPECT_EQ(
    test_.actions.reports.back().text,
    "AdvanceRecovery [advance]: robot commanded to move but stuck, advancing 1.250000 m");
}

TEST_F(AdvanceRecoveryTest, ItAdvancesForwardWhileItHasNotGoneTheDistance)
{
  auto & mitigation = make(Parameters().set("advance.advance_speed", 0.4));
  test_.at(4.0);
  test_.set_pose(0.0, 0.0);
  mitigation.internal_start(test_.situation);
  EXPECT_EQ(mitigation.internal_cycle(test_.at(4.25)), RecoveryStatus::RUNNING);
  ASSERT_EQ(test_.actions.commands.size(), 1u);
  const auto & cmd = test_.actions.commands[0];
  EXPECT_DOUBLE_EQ(cmd.twist.linear.x, 0.4);
  EXPECT_DOUBLE_EQ(cmd.twist.linear.y, 0.0);
  EXPECT_DOUBLE_EQ(cmd.twist.angular.z, 0.0);
  EXPECT_EQ(cmd.header.frame_id, "base_link");
  EXPECT_EQ(easynav::to_time(cmd.header.stamp), recovery_testing::at(4.25));
}

TEST_F(AdvanceRecoveryTest, ByDefaultItAdvancesSlowly)
{
  auto & mitigation = make();
  test_.set_pose(0.0, 0.0);
  mitigation.internal_start(test_.at(0.0));
  EXPECT_EQ(mitigation.internal_cycle(test_.at(0.1)), RecoveryStatus::RUNNING);
  EXPECT_DOUBLE_EQ(vx(), 0.1);
}

TEST_F(AdvanceRecoveryTest, ItSucceedsStoppedOnceItWentTheDistance)
{
  auto & mitigation = make(Parameters().set("advance.advance_distance", 0.2));
  test_.set_pose(0.0, 0.0);
  mitigation.internal_start(test_.at(0.0));
  test_.set_pose(0.25, 0.0);  // Past the distance.
  EXPECT_EQ(mitigation.internal_cycle(test_.at(1.0)), RecoveryStatus::SUCCEEDED);
  ASSERT_EQ(test_.actions.commands.size(), 1u);
  EXPECT_DOUBLE_EQ(vx(), 0.0);
  // It does not claim anything is fixed: it says nothing more.
  EXPECT_EQ(test_.actions.reports.size(), 1u);
}

TEST_F(AdvanceRecoveryTest, ExactlyTheDistanceIsEnough)
{
  auto & mitigation = make(Parameters().set("advance.advance_distance", 0.5));
  test_.set_pose(1.0, 2.0);
  mitigation.internal_start(test_.at(0.0));
  test_.set_pose(1.499, 2.0);
  EXPECT_EQ(mitigation.internal_cycle(test_.at(1.0)), RecoveryStatus::RUNNING);
  EXPECT_DOUBLE_EQ(vx(), 0.1);
  test_.set_pose(1.5, 2.0);
  EXPECT_EQ(mitigation.internal_cycle(test_.at(1.1)), RecoveryStatus::SUCCEEDED);
  EXPECT_DOUBLE_EQ(vx(), 0.0);
}

TEST_F(AdvanceRecoveryTest, TheDefaultDistanceIsThirtyCentimetres)
{
  auto & mitigation = make();
  test_.set_pose(0.0, 0.0);
  mitigation.internal_start(test_.at(0.0));
  test_.set_pose(0.29, 0.0);
  EXPECT_EQ(mitigation.internal_cycle(test_.at(1.0)), RecoveryStatus::RUNNING);
  test_.set_pose(0.31, 0.0);
  EXPECT_EQ(mitigation.internal_cycle(test_.at(1.1)), RecoveryStatus::SUCCEEDED);
}

TEST_F(AdvanceRecoveryTest, TheDistanceIsHowFarTheRobotIsFromWhereItStartedWhicheverWay)
{
  auto & mitigation = make(Parameters().set("advance.advance_distance", 0.625));
  test_.set_pose(1.0, 1.0, 2.0);
  mitigation.internal_start(test_.at(0.0));
  test_.set_pose(0.75, 0.75, -1.0);
  EXPECT_EQ(mitigation.internal_cycle(test_.at(1.0)), RecoveryStatus::RUNNING);
  test_.set_pose(0.625, 0.5);  // 0.375 and 0.5 away: 0.625 m.
  EXPECT_EQ(mitigation.internal_cycle(test_.at(1.1)), RecoveryStatus::SUCCEEDED);
}

TEST_F(AdvanceRecoveryTest, EachActivationMeasuresFromWhereItStarts)
{
  auto & mitigation = make();
  test_.set_pose(0.0, 0.0);
  mitigation.internal_start(test_.at(0.0));
  test_.set_pose(0.4, 0.0);
  ASSERT_EQ(mitigation.internal_cycle(test_.at(1.0)), RecoveryStatus::SUCCEEDED);
  mitigation.internal_stop(test_.at(1.0));

  mitigation.internal_start(test_.at(2.0));
  EXPECT_EQ(mitigation.internal_cycle(test_.at(2.1)), RecoveryStatus::RUNNING);
  EXPECT_DOUBLE_EQ(vx(), 0.1);
  test_.set_pose(0.71, 0.0);
  EXPECT_EQ(mitigation.internal_cycle(test_.at(2.2)), RecoveryStatus::SUCCEEDED);
}

TEST_F(AdvanceRecoveryTest, ItGivesUpWhenTheEpisodeHasLastedTooLong)
{
  auto & mitigation = make_endless();
  test_.set_pose(0.0, 0.0);
  mitigation.internal_start(test_.at(10.0));
  EXPECT_EQ(mitigation.internal_cycle(test_.at(24.999)), RecoveryStatus::RUNNING);
  EXPECT_DOUBLE_EQ(vx(), 0.1);
  EXPECT_EQ(reported(kGivingUp, Log::ERROR), 0);
  // Exactly 15 s, the default.
  EXPECT_EQ(mitigation.internal_cycle(test_.at(25.0)), RecoveryStatus::FAILED);
  EXPECT_DOUBLE_EQ(vx(), 0.0);
  EXPECT_EQ(test_.actions.commands.size(), 2u);
  EXPECT_EQ(reported(kGivingUp, Log::ERROR), 1);
}

TEST_F(AdvanceRecoveryTest, HowLongAnEpisodeMayLastIsAParameter)
{
  auto & mitigation = make_endless(Parameters().set("advance.escalate_after", 2.5));
  test_.set_pose(0.0, 0.0);
  mitigation.internal_start(test_.at(0.0));
  EXPECT_EQ(mitigation.internal_cycle(test_.at(2.499)), RecoveryStatus::RUNNING);
  EXPECT_EQ(mitigation.internal_cycle(test_.at(2.5)), RecoveryStatus::FAILED);
  EXPECT_EQ(
    reported(
      "AdvanceRecovery [advance]: stuck episode has lasted over 2.500000 s in total, giving up",
      Log::ERROR), 1);
}

TEST_F(AdvanceRecoveryTest, GivingUpComesBeforeHavingArrived)
{
  auto & mitigation = make();
  test_.set_pose(0.0, 0.0);
  mitigation.internal_start(test_.at(0.0));
  test_.set_pose(1.0, 0.0);
  EXPECT_EQ(mitigation.internal_cycle(test_.at(15.0)), RecoveryStatus::FAILED);
}

TEST_F(AdvanceRecoveryTest, TheTimeOfAnEpisodeAddsUpAcrossActivationsThatComeSoon)
{
  // The gap between the activations is shorter than episode_gap: the same episode, so the
  // second one sees the time since the very first.
  auto & mitigation = make_endless();
  test_.set_pose(0.0, 0.0);
  mitigation.internal_start(test_.at(0.0));
  ASSERT_EQ(mitigation.internal_cycle(test_.at(1.0)), RecoveryStatus::RUNNING);
  mitigation.internal_stop(test_.at(8.0));

  mitigation.internal_start(test_.at(14.0));
  EXPECT_EQ(mitigation.internal_cycle(test_.at(14.9)), RecoveryStatus::RUNNING);
  EXPECT_EQ(mitigation.internal_cycle(test_.at(15.0)), RecoveryStatus::FAILED);
  EXPECT_EQ(reported(kGivingUp, Log::ERROR), 1);
}

TEST_F(AdvanceRecoveryTest, AnActivationOfAnEpisodeAlreadyTooLongFailsInItsFirstCycle)
{
  auto & mitigation = make_endless();
  test_.set_pose(0.0, 0.0);
  activation(mitigation, 0.0, 8.0);
  // 9 s after it stopped: the same episode, which began 17 s ago.
  mitigation.internal_start(test_.at(17.0));
  EXPECT_EQ(mitigation.internal_cycle(test_.at(17.0)), RecoveryStatus::FAILED);
  EXPECT_DOUBLE_EQ(vx(), 0.0);
}

TEST_F(AdvanceRecoveryTest, AnAdvanceThatSucceedsDoesNotEndTheEpisode)
{
  auto & mitigation = make();
  test_.set_pose(0.0, 0.0);
  mitigation.internal_start(test_.at(0.0));
  test_.set_pose(0.3, 0.0);
  ASSERT_EQ(mitigation.internal_cycle(test_.at(5.0)), RecoveryStatus::SUCCEEDED);
  mitigation.internal_stop(test_.at(5.0));
  // Stuck again at once.
  mitigation.internal_start(test_.at(6.0));
  EXPECT_EQ(mitigation.internal_cycle(test_.at(14.999)), RecoveryStatus::RUNNING);
  EXPECT_EQ(mitigation.internal_cycle(test_.at(15.0)), RecoveryStatus::FAILED);
}

TEST_F(AdvanceRecoveryTest, ALongGapBetweenActivationsStartsANewEpisode)
{
  auto & mitigation = make_endless();
  test_.set_pose(0.0, 0.0);
  activation(mitigation, 0.0, 1.0);
  // More than the 10 s of episode_gap since it stopped.
  mitigation.internal_start(test_.at(11.125));
  // Had the episode gone on, it would be over (20 s since the first activation).
  EXPECT_EQ(mitigation.internal_cycle(test_.at(20.0)), RecoveryStatus::RUNNING);
  EXPECT_EQ(mitigation.internal_cycle(test_.at(26.0)), RecoveryStatus::RUNNING);
  EXPECT_EQ(mitigation.internal_cycle(test_.at(26.125)), RecoveryStatus::FAILED);
}

TEST_F(AdvanceRecoveryTest, AGapOfExactlyTheLimitIsStillTheSameEpisode)
{
  auto & mitigation = make_endless();
  test_.set_pose(0.0, 0.0);
  activation(mitigation, 0.0, 6.0);
  mitigation.internal_start(test_.at(16.0));
  EXPECT_EQ(mitigation.internal_cycle(test_.at(16.0)), RecoveryStatus::FAILED);
}

TEST_F(AdvanceRecoveryTest, TheGapIsAParameterAndCountsFromTheLastStop)
{
  auto & mitigation = make_endless(Parameters().set("advance.episode_gap", 2.0));
  test_.set_pose(0.0, 0.0);
  activation(mitigation, 0.0, 14.0);
  mitigation.internal_start(test_.at(16.0));  // 2 s after the stop: the same episode.
  EXPECT_EQ(mitigation.internal_cycle(test_.at(16.0)), RecoveryStatus::FAILED);

  auto & other = make_endless(Parameters().set("advance.episode_gap", 2.0));
  activation(other, 0.0, 14.0);
  other.internal_start(test_.at(16.5));  // 16.5 s after the start, but 2.5 s after the stop.
  EXPECT_EQ(other.internal_cycle(test_.at(16.5)), RecoveryStatus::RUNNING);
}

TEST_F(AdvanceRecoveryTest, AfterGivingUpTheNextActivationIsANewEpisode)
{
  auto & mitigation = make_endless();
  test_.set_pose(0.0, 0.0);
  mitigation.internal_start(test_.at(0.0));
  ASSERT_EQ(mitigation.internal_cycle(test_.at(15.0)), RecoveryStatus::FAILED);
  mitigation.internal_stop(test_.at(15.0));
  // At once: no gap at all.
  mitigation.internal_start(test_.at(15.5));
  EXPECT_EQ(mitigation.internal_cycle(test_.at(15.75)), RecoveryStatus::RUNNING);
  EXPECT_DOUBLE_EQ(vx(), 0.1);
  EXPECT_EQ(mitigation.internal_cycle(test_.at(30.0)), RecoveryStatus::RUNNING);
  EXPECT_EQ(mitigation.internal_cycle(test_.at(30.5)), RecoveryStatus::FAILED);
  EXPECT_EQ(reported(kGivingUp, Log::ERROR), 2);
}

TEST_F(AdvanceRecoveryTest, WithoutARobotPoseItDoesNotStartAndFailsStopped)
{
  auto & mitigation = make();
  {
    easynav::testing::LogCapture log;
    mitigation.internal_start(test_.at(1.0));
    EXPECT_EQ(log.count({"on_start() of mitigation [advance]", "no robot pose"}, "ERROR"), 1u);
  }
  EXPECT_TRUE(test_.actions.reports.empty()) << "it advances nothing: it does not say it will";
  EXPECT_EQ(mitigation.internal_cycle(test_.at(1.1)), RecoveryStatus::FAILED);
  ASSERT_EQ(test_.actions.commands.size(), 1u);
  EXPECT_DOUBLE_EQ(vx(), 0.0);
  EXPECT_EQ(test_.actions.commands[0].header.frame_id, "base_link");
  mitigation.internal_stop(test_.at(1.1));

  // With a pose, it works as ever.
  test_.at(2.0);
  test_.set_pose(3.0, 0.0);
  mitigation.internal_start(test_.situation);
  EXPECT_EQ(mitigation.internal_cycle(test_.at(2.1)), RecoveryStatus::RUNNING);
  EXPECT_DOUBLE_EQ(vx(), 0.1);
  test_.set_pose(3.5, 0.0);
  EXPECT_EQ(mitigation.internal_cycle(test_.at(2.2)), RecoveryStatus::SUCCEEDED);
}

TEST_F(AdvanceRecoveryTest, AStartWithoutAPoseForgetsThePositionOfTheLastActivation)
{
  auto & mitigation = make();
  test_.set_pose(0.0, 0.0);
  mitigation.internal_start(test_.at(0.0));
  ASSERT_EQ(mitigation.internal_cycle(test_.at(0.1)), RecoveryStatus::RUNNING);
  mitigation.internal_stop(test_.at(0.2));

  test_.situation.robot_pose = nullptr;
  mitigation.internal_start(test_.at(1.0));
  // Even if a pose comes later, this activation has nowhere to measure from.
  test_.set_pose(0.1, 0.0);
  EXPECT_EQ(mitigation.internal_cycle(test_.at(1.1)), RecoveryStatus::FAILED);
  EXPECT_DOUBLE_EQ(vx(), 0.0);
}

TEST_F(AdvanceRecoveryTest, ACycleWithoutHavingStartedFailsStopped)
{
  auto & mitigation = make();
  test_.set_pose(0.0, 0.0);
  EXPECT_EQ(mitigation.internal_cycle(test_.at(1.0)), RecoveryStatus::FAILED);
  ASSERT_EQ(test_.actions.commands.size(), 1u);
  EXPECT_DOUBLE_EQ(vx(), 0.0);
}

TEST_F(AdvanceRecoveryTest, IfThePoseIsLostWhileAdvancingItFailsStopped)
{
  auto & mitigation = make();
  test_.set_pose(0.0, 0.0);
  mitigation.internal_start(test_.at(0.0));
  ASSERT_EQ(mitigation.internal_cycle(test_.at(0.1)), RecoveryStatus::RUNNING);
  test_.situation.robot_pose = nullptr;
  EXPECT_EQ(mitigation.internal_cycle(test_.at(0.2)), RecoveryStatus::FAILED);
  EXPECT_DOUBLE_EQ(vx(), 0.0);
}

TEST_F(AdvanceRecoveryTest, IfTheTimeStartsAgainBetweenActivationsANewEpisodeStarts)
{
  auto & mitigation = make_endless();
  test_.set_pose(0.0, 0.0);
  activation(mitigation, 100.0, 110.0);
  // The time started again: 5 s is before both the episode and its last stop.
  mitigation.internal_start(test_.at(5.0));
  EXPECT_EQ(mitigation.internal_cycle(test_.at(5.1)), RecoveryStatus::RUNNING);
  EXPECT_DOUBLE_EQ(vx(), 0.1);
  // The episode counts from the new start.
  EXPECT_EQ(mitigation.internal_cycle(test_.at(19.999)), RecoveryStatus::RUNNING);
  EXPECT_EQ(mitigation.internal_cycle(test_.at(20.0)), RecoveryStatus::FAILED);
}

TEST_F(AdvanceRecoveryTest, IfTheTimeStartsAgainAfterTheEpisodeBeganButNotAfterItsStop)
{
  // Stopped at 2 s of the new time; the episode began at 100 s of the old one.
  auto & mitigation = make_endless();
  test_.set_pose(0.0, 0.0);
  mitigation.internal_start(test_.at(100.0));
  mitigation.internal_stop(test_.at(2.0));
  mitigation.internal_start(test_.at(3.0));
  EXPECT_EQ(mitigation.internal_cycle(test_.at(17.9)), RecoveryStatus::RUNNING);
  EXPECT_EQ(mitigation.internal_cycle(test_.at(18.0)), RecoveryStatus::FAILED);
}

TEST_F(AdvanceRecoveryTest, IfTheTimeStartsAgainWhileAdvancingTheEpisodeStartsAgain)
{
  auto & mitigation = make_endless();
  test_.set_pose(0.0, 0.0);
  mitigation.internal_start(test_.at(100.0));
  ASSERT_EQ(mitigation.internal_cycle(test_.at(101.0)), RecoveryStatus::RUNNING);
  EXPECT_EQ(mitigation.internal_cycle(test_.at(3.0)), RecoveryStatus::RUNNING);
  EXPECT_DOUBLE_EQ(vx(), 0.1);
  EXPECT_EQ(mitigation.internal_cycle(test_.at(17.999)), RecoveryStatus::RUNNING);
  EXPECT_EQ(mitigation.internal_cycle(test_.at(18.0)), RecoveryStatus::FAILED);
  EXPECT_EQ(reported(kGivingUp, Log::ERROR), 1);
}
