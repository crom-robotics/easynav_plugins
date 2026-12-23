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
/// \brief update_rt() of the MPC controller allocates nothing once warm: stopped, turning or
/// solving, with obstacles or without, looked at or not.

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>

#include "gtest/gtest.h"

#include "easynav_common/testing/Allocations.hpp"
#include "easynav_common/testing/Domain.hpp"
#include "easynav_mpc_controller/QPSolver.hpp"
#include "easynav_sensors/testing/Sensors.hpp"
#include "easynav_sensors/types/PointPerception.hpp"

#include "mpc_fixture.hpp"

using easynav::testing::allocations_of;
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
        const auto made = allocations_of([&] {internal_update_rt(cycle, view());});
        counted += first ? 0 : made;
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
  EXPECT_GE(
    allocations_of(
      [] {
        auto text = std::make_unique<std::string>("longer than what a string keeps inside it");
        Eigen::VectorXd vector = Eigen::VectorXd::Zero(64);
        EXPECT_EQ(text->size() + vector.size(), 41u + 64u);
      }), 3u) << "the string, its text and the vector of Eigen";
}

TEST_F(MpcRtAllocationTest, ItsTransformsAreMadeWhenItIsInitialized)
{
  EXPECT_EQ(allocations_of([&] {(void)mpc_.get_rt_tf();}), 0u);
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

TEST_F(MpcRtAllocationTest, AtTheGoalItAllocatesNothing)
{
  plan_.set(straight_path(2.0));
  navigation_.tell(Navigation::State::ACTIVE, 0.1, 0.1);
  pose_.set(robot_at(2.0, 0.0, 0.0));
  EXPECT_EQ(per_cycle(), 0.0) << "there, stopped";
  pose_.set(robot_at(2.0, 0.0, 1.0));
  EXPECT_EQ(per_cycle(), 0.0) << "there, turning to the heading of the goal";
}

// The QP itself needs the memory of the solver: see QPSolver::is_memory_kept().
class MpcSolvingAllocationTest : public MpcRtAllocationTest
{
protected:
  void SetUp() override
  {
    MpcRtAllocationTest::SetUp();
    if (!easynav::mpc::QPSolver::is_memory_kept()) {
      GTEST_SKIP() << "this build has no static OSQP: it allocates its workspace";
    }
    put_the_robot();
    navigation_.tell(Navigation::State::ACTIVE, 0.1, 0.1);
    plan_.set(straight_path(8.0));
    pose_.set(robot_at(0.0, 0.0, 0.0));
  }

  void TearDown() override {easynav::set_tf_info(easynav::TFInfo());}

  void put_the_robot()
  {
    const auto tf_info = easynav::get_tf_info();
    mpc_.get_rt_tf().set_static(
      tf_info.map_frame, tf_info.robot_frame, crom::Transform::from_translation(0.0, 0.0, 0.0));
  }

  // A wall of `points` points beside the robot, `away` metres from the path.
  void wall(int points, double away = 1.5)
  {
    easynav::PointPerception perception;
    perception.frame_id = easynav::get_tf_info().map_frame;
    perception.stamp = node_->now();
    perception.valid = true;
    for (int i = 0; i < points; ++i) {
      perception.data.push_back(pcl::PointXYZ(-2.5f + 5.0f * i / points, away, 0.3f));
    }
    sensors_.tell("points", perception);
  }

  void expect_solved()
  {
    EXPECT_EQ(mpc_.last_result().status, easynav::mpc::QPStatus::Solved);
  }
};

TEST_F(MpcSolvingAllocationTest, TurningInPlaceItAllocatesNothing)
{
  pose_.set(robot_at(0.0, 0.0, 2.5));
  EXPECT_EQ(per_cycle(), 0.0);
  EXPECT_GT(std::abs(mpc_test::command(mpc_).angular.z), 0.1);
}

TEST_F(MpcSolvingAllocationTest, SolvingItAllocatesNothing)
{
  EXPECT_EQ(per_cycle(), 0.0);
  expect_solved();
}

TEST_F(MpcSolvingAllocationTest, SolvingWithObstaclesItAllocatesNothing)
{
  wall(200);
  EXPECT_EQ(per_cycle(), 0.0);
  EXPECT_GT(mpc_.obstacles(), 0u);
  expect_solved();
}

TEST_F(MpcSolvingAllocationTest, WithTheRobotMovingItAllocatesNothing)
{
  // The coefficients that are zero, and how many obstacles count, change in every cycle.
  wall(300, 0.8);
  auto drive = [&] {
      std::size_t made = 0;
      for (int i = 0; i < 60; ++i) {
        pose_.set(robot_at(0.05 * i, 0.1 * std::sin(0.3 * i),
        i % 7 == 0 ? 0.0 : 0.2 * std::cos(i)));
        made += mpc_.allocations_in(1);
      }
      return made;
    };
  drive();
  EXPECT_EQ(drive(), 0u);
}

TEST_F(MpcSolvingAllocationTest, MoreObstaclesThanBeforeMakeItGrowOnlyOnce)
{
  wall(20);
  EXPECT_EQ(per_cycle(), 0.0);
  wall(3000, 1.0);
  mpc_.allocations_in(3);
  EXPECT_EQ(mpc_.allocations_in(kCycles), 0u) << "once";
  wall(20);
  EXPECT_EQ(mpc_.allocations_in(kCycles), 0u) << "with fewer again";
  wall(2900, 1.0);
  EXPECT_EQ(mpc_.allocations_in(kCycles), 0u) << "and with as many as before";
}

TEST_F(MpcSolvingAllocationTest, ALongerPathMakesItGrowOnlyOnce)
{
  EXPECT_EQ(per_cycle(), 0.0);
  plan_.set(straight_path(60.0));
  mpc_.allocations_in(3);
  EXPECT_EQ(mpc_.allocations_in(kCycles), 0u);
  // A new plan each time, as a planner that replans.
  for (int i = 0; i < 20; ++i) {
    plan_.set(straight_path(59.0 - i));
    ASSERT_EQ(mpc_.allocations_in(3), 0u) << "plan " << i;
  }
}

TEST_F(MpcSolvingAllocationTest, LookedAtItAllocatesNothing)
{
  // What it publishes for people: the horizon, its reference and the obstacles.
  crom::Component viewer("viewer", "/", Parameters().arguments());
  auto predicted = viewer.connect_in<crom::nav_msgs::msg::Path>(mpc_.predicted().topic());
  auto reference = viewer.connect_in<crom::nav_msgs::msg::Path>(mpc_.reference().topic());
  auto obstacles =
    viewer.connect_in<crom::sensor_msgs::msg::PointCloud2>(mpc_.obstacles_out().topic());
  wall(200);
  EXPECT_EQ(per_cycle(), 0.0);
  ASSERT_NE(predicted.get(), nullptr);
  EXPECT_EQ(predicted.get()->poses.size(), static_cast<std::size_t>(mpc_.horizon()) + 1);
  ASSERT_NE(reference.get(), nullptr);
  ASSERT_NE(obstacles.get(), nullptr);
  EXPECT_EQ(obstacles.get()->width, mpc_.obstacles());
}

TEST_F(MpcSolvingAllocationTest, WithLimitsThatChangeItAllocatesNothing)
{
  // A safely limited speed: other limits every few cycles.
  EXPECT_EQ(per_cycle(), 0.0);
  for (int i = 0; i < 10; ++i) {
    owner_.limits.max_linear_vel = 0.2 + 0.05 * (i % 5);
    ASSERT_EQ(mpc_.allocations_in(2), 0u) << "change " << i;
    EXPECT_DOUBLE_EQ(mpc_.limits().max_linear_vel, owner_.limits.max_linear_vel);
  }
}

TEST_F(MpcSolvingAllocationTest, WithFramesOfALongNameItAllocatesNothing)
{
  easynav::TFInfo frames;
  frames.tf_prefix = "the_robot_number_one";
  easynav::set_tf_info(frames);
  put_the_robot();
  plan_.set(straight_path(8.0));
  pose_.set(robot_at(0.0, 0.0, 0.0));
  wall(200);
  EXPECT_EQ(per_cycle(), 0.0);
  EXPECT_GT(mpc_.obstacles(), 0u);
}

TEST_F(MpcSolvingAllocationTest, InitializedAgainItWarmsUpAgain)
{
  wall(200);
  EXPECT_EQ(per_cycle(), 0.0);
  mpc_.initialize(*node_, "mpc");
  put_the_robot();
  EXPECT_EQ(per_cycle(), 0.0);
  expect_solved();
}
