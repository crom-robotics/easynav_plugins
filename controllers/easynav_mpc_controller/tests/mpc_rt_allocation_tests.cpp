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
/// \brief What update_rt() of the MPC controller allocates once warm: nothing where it only
/// reads the navigation state and leaves its command, and a bounded amount where it solves.

#include <cerrno>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <memory>
#include <string>

#include "gtest/gtest.h"

#include "easynav_common/testing/Domain.hpp"
#include "easynav_sensors/testing/Sensors.hpp"
#include "easynav_sensors/types/PointPerception.hpp"

#include "mpc_fixture.hpp"

namespace
{
// Of the thread that runs the controller: the middleware has threads of its own.
thread_local bool counting = false;
thread_local std::size_t allocations = 0;
}  // namespace

// Every allocation of the process goes through these (glibc): those of operator new, of
// Eigen (aligned malloc) and of the middleware. Counted while counting is on.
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

using easynav::testing::Parameters;
using mpc_test::Navigation;
using mpc_test::robot_at;
using mpc_test::straight_path;

namespace
{

// The controller, counted only while it updates: not what the test does around it.
class CountedMpc : public mpc_test::TestMpc
{
public:
  // Allocations of update_rt() in `cycles` real-time cycles. One more runs first, and is
  // not counted: a run of cycles of the component starts its own things (its trace).
  std::size_t allocations_in(std::uint64_t cycles)
  {
    std::size_t counted = 0;
    bool first = true;
    easynav::testing::in_rt_cycles(
      get_component(), [&](crom::Cycle & cycle) {
        view().begin_cycle();
        allocations = 0;
        counting = !first;
        internal_update_rt(cycle, view());
        counting = false;
        counted += allocations;
        first = false;
      }, cycles + 1);
    return counted;
  }
};

constexpr std::uint64_t kWarmUp = 20;
constexpr std::uint64_t kCycles = 200;

}  // namespace

class MpcRtAllocationTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    easynav::set_tf_info(easynav::TFInfo());
    node_ = std::make_unique<crom::Component>("controller_node", "/", Parameters().arguments());
    mpc_.set_robot_limits_provider(&owner_);
    mpc_.initialize(*node_, "mpc");
    mpc_.use(state_);
  }

  // Allocations per cycle once warm, as the navigation state is now.
  double per_cycle()
  {
    mpc_.allocations_in(kWarmUp);
    return static_cast<double>(mpc_.allocations_in(kCycles)) / kCycles;
  }

  easynav::testing::Domain domain_;
  mpc_test::LimitsOwner owner_;
  std::unique_ptr<crom::Component> node_;
  CountedMpc mpc_;
  easynav::NavState state_;
  mpc_test::Plan plan_ {state_};
  Navigation navigation_ {state_};
  mpc_test::Pose pose_ {state_};
  easynav::testing::Sensors sensors_ {state_};
};

TEST_F(MpcRtAllocationTest, TheCounterSeesAllocations)
{
  allocations = 0;
  counting = true;
  auto text = std::make_unique<std::string>("longer than the small string buffer of a string");
  Eigen::VectorXd vector = Eigen::VectorXd::Zero(64);
  counting = false;
  EXPECT_GE(allocations, 3u) << "the string, its text and the vector of Eigen";
  EXPECT_EQ(text->size() + vector.size(), 47u + 64u);
}

TEST_F(MpcRtAllocationTest, WithNothingToFollowItAllocatesNothing)
{
  mpc_.allocations_in(kWarmUp);
  EXPECT_EQ(mpc_.allocations_in(kCycles), 0u) << "an empty navigation state";
  pose_.set(robot_at(0.0, 0.0, 0.0));
  EXPECT_EQ(mpc_.allocations_in(kCycles), 0u) << "a robot pose, but no path";
}

TEST_F(MpcRtAllocationTest, StoppedWithoutAMissionItAllocatesNothingOnceWarm)
{
  plan_.set(straight_path(5.0));
  pose_.set(robot_at(0.0, 0.0, 0.0));
  navigation_.tell(Navigation::State::IDLE);
  EXPECT_EQ(per_cycle(), 0.0);
}

TEST_F(MpcRtAllocationTest, StoppedByAnEmptyPathItAllocatesNothingOnceWarm)
{
  plan_.set(crom::nav_msgs::msg::Path());
  pose_.set(robot_at(0.0, 0.0, 0.0));
  navigation_.tell(Navigation::State::ACTIVE, 0.1, 0.1);
  EXPECT_EQ(per_cycle(), 0.0);
}

TEST_F(MpcRtAllocationTest, AtTheGoalOnlyAskingTheRobotLimitsAllocates)
{
  // ControllerMethodBase::get_robot_limits() makes three strings (names of limits longer
  // than the small string buffer) each time it is asked: the plugin itself makes nothing.
  plan_.set(straight_path(2.0));
  navigation_.tell(Navigation::State::ACTIVE, 0.1, 0.1);
  pose_.set(robot_at(2.0, 0.0, 0.0));
  EXPECT_LE(per_cycle(), 3.0) << "there, stopped";
  pose_.set(robot_at(2.0, 0.0, 1.0));
  EXPECT_LE(per_cycle(), 3.0) << "there, turning to the heading of the goal";
}

TEST_F(MpcRtAllocationTest, WhatItAllocatesWhileItSolvesIsOfTheAlgorithmAndBounded)
{
  // The reference, the obstacles and the QP are built anew in every cycle: vectors of the
  // algorithm, not of the data path (the path and the clouds of the navigation state are
  // read where they are). Told here, and bounded so that it is seen if it gets worse.
  plan_.set(straight_path(8.0));
  navigation_.tell(Navigation::State::ACTIVE, 0.1, 0.1);
  pose_.set(robot_at(0.0, 0.0, 2.5));
  const double turning = per_cycle();
  pose_.set(robot_at(0.0, 0.0, 0.0));
  const double solving = per_cycle();
  EXPECT_EQ(mpc_.last_result().status, easynav::mpc::QPStatus::Solved);

  const auto tf_info = easynav::get_tf_info();
  mpc_.get_rt_tf().set_static(
    tf_info.map_frame, tf_info.robot_frame, crom::Transform::from_translation(0.0, 0.0, 0.0));
  easynav::PointPerception perception;
  perception.frame_id = tf_info.map_frame;
  perception.stamp = node_->now();
  perception.valid = true;
  for (int i = 0; i < 200; ++i) {
    perception.data.push_back(pcl::PointXYZ(-2.5f + 0.025f * i, 1.5f, 0.3f));
  }
  sensors_.tell("points", perception);
  const double avoiding = per_cycle();
  EXPECT_GT(mpc_.obstacles(), 0u);

  std::printf(
    "allocations per cycle of update_rt(): turning in place %.1f, solving %.1f, "
    "solving with obstacles %.1f\n", turning, solving, avoiding);
  RecordProperty("allocations_turning_in_place", std::to_string(turning));
  RecordProperty("allocations_solving", std::to_string(solving));
  RecordProperty("allocations_solving_with_obstacles", std::to_string(avoiding));
  EXPECT_LT(turning, 300.0);
  EXPECT_LT(solving, 2000.0);
  EXPECT_LT(avoiding, 3200.0);
}
