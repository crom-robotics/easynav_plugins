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
/// \brief What a cycle of the mitigations that command the robot allocates once warm:
/// nothing. They run in the real-time loop.

#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <random>
#include <string>
#include <vector>

#include "gtest/gtest.h"

#include "easynav_common/RobotGeometry.hpp"
#include "easynav_common/testing/Allocations.hpp"
#include "easynav_diagnostic_recovery/ObstacleProximity.hpp"
#include "easynav_diagnostic_recovery/mitigations/AdvanceRecovery.hpp"
#include "easynav_diagnostic_recovery/mitigations/HumanAssistanceRecovery.hpp"
#include "easynav_diagnostic_recovery/mitigations/RotateRecovery.hpp"
#include "easynav_diagnostic_recovery/mitigations/SafeRetreatRecovery.hpp"
#include "easynav_diagnostic_recovery/mitigations/ShutdownRecovery.hpp"
#include "easynav_diagnostic_recovery/testing/RecoveryTesting.hpp"

using easynav::NavState;
using easynav::testing::allocations_of;
using easynav_diagnostic_recovery::RecoveryMitigationBase;
using easynav_diagnostic_recovery::RecoveryStatus;
using recovery_testing::DiagnosticStatus;
using recovery_testing::Parameters;

namespace
{

constexpr std::uint64_t kWarmUp = 20;
constexpr std::uint64_t kCycles = 200;

class MitigationsRtAllocationTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    easynav::TFInfo frames;
    frames.robot_frame = "base_link";
    easynav::set_tf_info(frames);
  }
  void TearDown() override
  {
    easynav::set_tf_info(easynav::TFInfo());
    easynav::RobotGeometryRegistry::getInstance()->set_geometry(easynav::RobotGeometry());
  }

  // The mitigation "mitigation" with these parameters, started.
  void start(RecoveryMitigationBase & mitigation, const Parameters & parameters = Parameters())
  {
    node_ = std::make_unique<crom::Component>("recovery_node", "/", parameters.arguments());
    mitigation.initialize(*node_, "mitigation");
    test_.run_rt(*node_, [&](NavState & nav_state) {mitigation.internal_start(nav_state);});
  }

  // Allocations of on_cycle() in `cycles` real-time cycles, all of which must be RUNNING.
  // One more runs first, and is not counted: a run of cycles of the component starts its
  // own things (its trace). Only the hook is counted, not what the test does around it.
  std::size_t allocations_in(RecoveryMitigationBase & mitigation, std::uint64_t cycles)
  {
    std::size_t counted = 0;
    bool first = true;
    easynav::testing::in_rt_cycles(
      *node_, [&](crom::Cycle & cycle) {
        const easynav::CycleInProgress in_progress(cycle);
        NavState & nav_state = test_.recovery().begin_rt();
        RecoveryStatus status = RecoveryStatus::FAILED;
        const auto made = allocations_of([&] {status = mitigation.internal_cycle(nav_state);});
        counted += first ? 0 : made;
        first = false;
        EXPECT_EQ(status, RecoveryStatus::RUNNING);
        test_.collect();
      }, cycles + 1);
    return counted;
  }

  // Allocations of a cycle once warm, as the navigation state is now.
  std::size_t once_warm(RecoveryMitigationBase & mitigation)
  {
    allocations_in(mitigation, kWarmUp);
    const std::size_t before = test_.commands.size();
    const std::size_t counted = allocations_in(mitigation, kCycles);
    EXPECT_EQ(test_.commands.size(), before + kCycles + 1) << "a command in every cycle";
    return counted;
  }

  easynav::testing::Domain domain_;
  recovery_testing::TestState test_;
  std::unique_ptr<crom::Component> node_;
};

}  // namespace

TEST_F(MitigationsRtAllocationTest, TheCounterSeesAllocations)
{
  EXPECT_GE(
    allocations_of(
      [] {auto text = std::make_unique<std::string>("longer than what a string keeps inside");}),
    2u) << "the string and its text";
}

TEST_F(MitigationsRtAllocationTest, AdvanceAllocatesNothingWhileItAdvances)
{
  easynav::AdvanceRecovery mitigation;
  test_.at(1.0);
  test_.set_pose(0.0, 0.0);
  start(mitigation);
  test_.at(2.0);
  test_.set_pose(0.1, 0.0);
  EXPECT_EQ(once_warm(mitigation), 0u);
  EXPECT_DOUBLE_EQ(test_.commands.back().twist.linear.x, 0.1);
}

TEST_F(MitigationsRtAllocationTest, RotateAllocatesNothingWhileItTurnsNorWhileItStandsStill)
{
  easynav::RotateRecovery mitigation;
  test_.at(1.0);
  test_.set_pose(0.0, 0.0, 0.0);
  start(mitigation);
  test_.at(2.0);
  test_.set_pose(0.0, 0.0, 1.0);
  EXPECT_EQ(once_warm(mitigation), 0u) << "turning";
  EXPECT_DOUBLE_EQ(test_.commands.back().twist.angular.z, 0.5);

  // The rest of the turn, in steps: then it stands still for the planner.
  for (const double yaw : {2.5, -2.3, -0.8, 0.7, 2.2}) {
    test_.set_pose(0.0, 0.0, yaw);
    allocations_in(mitigation, 0);
  }
  EXPECT_EQ(once_warm(mitigation), 0u) << "standing still";
  EXPECT_DOUBLE_EQ(test_.commands.back().twist.angular.z, 0.0);
}

TEST_F(MitigationsRtAllocationTest, SafeRetreatAllocatesNothingWhileItRetreats)
{
  easynav::SafeRetreatRecovery mitigation;
  test_.at(1.0);
  // A wall ahead, and things beside and behind that are not in the way.
  auto around = [](int half) {
      std::vector<std::array<float, 3>> points;
      for (int i = -half; i <= half; ++i) {
        const float y = 0.5f * static_cast<float>(i) / static_cast<float>(half);
        points.push_back({0.4f, y, 0.2f});
        points.push_back({-2.0f, y, 0.2f});
        points.push_back({y, 1.0f, 0.2f});
      }
      return points;
    };
  test_.set_points("laser", "base_link", around(50));
  test_.set_points("camera", "base_link", around(50));
  start(mitigation);
  EXPECT_EQ(once_warm(mitigation), 0u);
  EXPECT_DOUBLE_EQ(test_.commands.back().twist.linear.x, -0.15);

  // Many more points than before: it grows once.
  test_.set_points("laser", "base_link", around(2000));
  allocations_in(mitigation, 1);
  EXPECT_EQ(allocations_in(mitigation, kCycles), 0u);
  test_.set_points("laser", "base_link", around(50));
  EXPECT_EQ(allocations_in(mitigation, kCycles), 0u);
  test_.set_points("laser", "base_link", around(1900));
  EXPECT_EQ(allocations_in(mitigation, kCycles), 0u);
  EXPECT_DOUBLE_EQ(test_.commands.back().twist.linear.x, -0.15);
}

TEST_F(MitigationsRtAllocationTest, TheTransformsOfSafeRetreatAreMadeWhenItIsInitialized)
{
  easynav::SafeRetreatRecovery mitigation;
  crom::Component node("recovery_node", "/", Parameters().arguments());
  mitigation.initialize(node, "mitigation");
  EXPECT_EQ(allocations_of([&] {(void)mitigation.get_rt_tf();}), 0u);
}

TEST_F(MitigationsRtAllocationTest, TheQueriesGiveTheSameWithMemoryOfTheirOwnOrKept)
{
  easynav::SafeRetreatRecovery mitigation;
  test_.at(1.0);
  start(mitigation);
  easynav_diagnostic_recovery::ProximityMemory memory;
  easynav::PointPerceptionsReader reader {easynav::PointPerceptionsReader::by_type()};
  std::mt19937 random(2);
  std::uniform_real_distribution<float> at(-2.0f, 2.0f);
  for (int round = 0; round < 50; ++round) {
    std::vector<std::array<float, 3>> points(random() % 60);
    for (auto & point : points) {
      point = {at(random), at(random), at(random)};
    }
    test_.set_points("laser", "base_link", points);
    easynav::testing::in_rt_cycles(
      *node_, [&](crom::Cycle & cycle) {
        const easynav::CycleInProgress in_progress(cycle);
        const auto & seen = reader.read(test_.recovery().begin_rt());
        auto & tf = mitigation.get_rt_tf();
        const auto own = easynav_diagnostic_recovery::compute_nearest_obstacle(seen, tf, 0.0, 0.5);
        const auto kept =
        easynav_diagnostic_recovery::compute_nearest_obstacle(seen, tf, 0.0, 0.5, memory);
        EXPECT_EQ(own.perceived, kept.perceived);
        EXPECT_EQ(own.distance, kept.distance);
        EXPECT_EQ(own.bearing, kept.bearing);
        for (const int direction : {-1, 1}) {
          EXPECT_EQ(
            easynav_diagnostic_recovery::free_distance_along_x(seen, tf, direction, 0.3, 0.0, 0.5),
            easynav_diagnostic_recovery::free_distance_along_x(
              seen, tf, direction, 0.3, 0.0, 0.5, memory));
        }
      });
  }
}

TEST_F(MitigationsRtAllocationTest, HumanAssistanceAllocatesNothingWhileItWaits)
{
  easynav::HumanAssistanceRecovery mitigation;
  test_.at(1.0);
  test_.say("localizer", DiagnosticStatus::ERROR, "localizer.amcl", "diverged");
  test_.say("recovery_manager.graph", DiagnosticStatus::ERROR, "ros_graph", "miswired");
  test_.say("planner", DiagnosticStatus::OK, "planner");
  start(mitigation);
  // Its first cycle says it waits; the following ones, within the 10 s, say nothing.
  EXPECT_EQ(once_warm(mitigation), 0u);
  EXPECT_DOUBLE_EQ(test_.commands.back().twist.linear.x, 0.0);
}

TEST_F(MitigationsRtAllocationTest, HumanAssistanceWithATimeoutAllocatesNothingWhileItWaits)
{
  easynav::HumanAssistanceRecovery mitigation;
  test_.at(1.0);
  test_.say("localizer", DiagnosticStatus::ERROR, "localizer.amcl", "diverged");
  start(mitigation, Parameters().set("mitigation.timeout", 100.0));
  test_.at(50.0);
  EXPECT_EQ(once_warm(mitigation), 0u);
}

TEST_F(MitigationsRtAllocationTest, ShutdownAllocatesNothingWhileItHoldsTheRobot)
{
  easynav::ShutdownRecovery mitigation;
  test_.at(1.0);
  test_.say("recovery_manager.graph", DiagnosticStatus::ERROR, "ros_graph", "miswired");
  test_.set_goals(1);
  start(mitigation);
  ASSERT_EQ(test_.shutdowns.size(), 1u);
  EXPECT_EQ(once_warm(mitigation), 0u);
  EXPECT_DOUBLE_EQ(test_.commands.back().twist.linear.x, 0.0);
}
