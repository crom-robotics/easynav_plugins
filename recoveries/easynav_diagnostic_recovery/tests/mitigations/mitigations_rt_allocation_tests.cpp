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
#include <cerrno>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <memory>
#include <string>
#include <vector>

#include "gtest/gtest.h"

#include "easynav_common/RobotGeometry.hpp"
#include "easynav_diagnostic_recovery/ObstacleProximity.hpp"
#include "easynav_diagnostic_recovery/mitigations/AdvanceRecovery.hpp"
#include "easynav_diagnostic_recovery/mitigations/HumanAssistanceRecovery.hpp"
#include "easynav_diagnostic_recovery/mitigations/RotateRecovery.hpp"
#include "easynav_diagnostic_recovery/mitigations/SafeRetreatRecovery.hpp"
#include "easynav_diagnostic_recovery/mitigations/ShutdownRecovery.hpp"
#include "easynav_diagnostic_recovery/testing/RecoveryTesting.hpp"

namespace
{
// Of the thread that runs the mitigation: the middleware has threads of its own.
thread_local bool counting = false;
thread_local std::size_t allocations = 0;
}  // namespace

// Every allocation of the process goes through these (glibc). Counted while counting is on.
extern "C"
{
void * __libc_malloc(size_t size);
void * __libc_calloc(size_t count, size_t size);
void * __libc_realloc(void * p, size_t size);
void * __libc_memalign(size_t alignment, size_t size);
void __libc_free(void * p);

void * malloc(size_t size)
{
  if (counting) {++allocations;}
  return __libc_malloc(size);
}

void * calloc(size_t count, size_t size)
{
  if (counting) {++allocations;}
  return __libc_calloc(count, size);
}

void * realloc(void * p, size_t size)
{
  if (counting) {++allocations;}
  return __libc_realloc(p, size);
}

void * memalign(size_t alignment, size_t size)
{
  if (counting) {++allocations;}
  return __libc_memalign(alignment, size);
}

void * aligned_alloc(size_t alignment, size_t size)
{
  if (counting) {++allocations;}
  return __libc_memalign(alignment, size);
}

int posix_memalign(void ** out, size_t alignment, size_t size)
{
  if (counting) {++allocations;}
  void * p = __libc_memalign(alignment, size);
  if (p == nullptr) {return ENOMEM;}
  *out = p;
  return 0;
}

void free(void * p) {__libc_free(p);}
}  // extern "C"

using easynav::NavState;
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
        allocations = 0;
        counting = !first;
        const RecoveryStatus status = mitigation.internal_cycle(nav_state);
        counting = false;
        counted += allocations;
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
  allocations = 0;
  counting = true;
  auto text = std::make_unique<std::string>("longer than the small string buffer of a string");
  counting = false;
  EXPECT_GE(allocations, 2u) << "the string and its text";
  EXPECT_EQ(text->size(), 47u);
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

TEST_F(MitigationsRtAllocationTest, SafeRetreatAllocatesOnlyWhatItsTwoObstacleQueriesDo)
{
  // The queries of ObstacleProximity fuse the points of the sensors into a cloud of their
  // own each time they are asked: of the algorithm, not of the mitigation, which adds nothing.
  easynav::SafeRetreatRecovery mitigation;
  test_.at(1.0);
  // A wall ahead, and things beside and behind that are not in the way.
  std::vector<std::array<float, 3>> points;
  for (int i = -50; i <= 50; ++i) {
    points.push_back({0.4f, 0.01f * static_cast<float>(i), 0.2f});
    points.push_back({-2.0f, 0.01f * static_cast<float>(i), 0.2f});
    points.push_back({0.01f * static_cast<float>(i), 1.0f, 0.2f});
  }
  test_.set_points("laser", "base_link", points);
  test_.set_points("camera", "base_link", points);
  start(mitigation);
  const std::size_t retreating = once_warm(mitigation);
  EXPECT_DOUBLE_EQ(test_.commands.back().twist.linear.x, -0.15);

  // The same two queries alone: how near the obstacle is, and whether the way is clear.
  easynav::PointPerceptionsReader reader {easynav::PointPerceptionsReader::by_type()};
  std::size_t queries = 0;
  bool first = true;
  easynav::testing::in_rt_cycles(
    *node_, [&](crom::Cycle & cycle) {
      const easynav::CycleInProgress in_progress(cycle);
      const auto & seen = reader.read(test_.recovery().begin_rt());
      allocations = 0;
      counting = !first;
      const auto nearest = easynav_diagnostic_recovery::compute_nearest_obstacle(
        seen, mitigation.get_rt_tf(), 0.0, 0.5);
      const double free = easynav_diagnostic_recovery::free_distance_along_x(
        seen, mitigation.get_rt_tf(), -1, 0.3, 0.0, 0.5);
      counting = false;
      queries += allocations;
      first = false;
      EXPECT_NEAR(nearest.distance, 0.4, 1e-6);
      EXPECT_GT(free, 1.0);
    }, kCycles + 1);

  EXPECT_EQ(retreating, queries) << "the mitigation itself allocates nothing";
  const double per_cycle = static_cast<double>(retreating) / kCycles;
  std::printf("allocations per cycle of SafeRetreatRecovery, all in its queries: %.1f\n",
    per_cycle);
  RecordProperty("allocations_retreating", std::to_string(per_cycle));
  EXPECT_LE(per_cycle, 20.0) << "bounded, so that it is seen if it gets worse";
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
