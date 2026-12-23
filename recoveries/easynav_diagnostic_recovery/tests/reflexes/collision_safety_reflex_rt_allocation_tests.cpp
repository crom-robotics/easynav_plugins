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
/// \brief What the collision safety reflex allocates in a real-time cycle once warm: nothing,
/// but the text of its warning while it brakes.

#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "gtest/gtest.h"

#include "pcl/point_types.h"

#include "crom/crom.hpp"
#include "crom/geometry_msgs/msg/twist_stamped.hpp"

#include "easynav_common/Cycles.hpp"
#include "easynav_common/NodeNavState.hpp"
#include "easynav_common/RobotGeometry.hpp"
#include "easynav_common/TFInfo.hpp"
#include "easynav_common/testing/Allocations.hpp"
#include "easynav_common/testing/Domain.hpp"
#include "easynav_common/types/NavState.hpp"
#include "easynav_core/VelocityCommand.hpp"
#include "easynav_diagnostic_recovery/reflexes/CollisionSafetyReflex.hpp"
#include "easynav_sensors/testing/Sensors.hpp"
#include "easynav_sensors/types/PointPerception.hpp"

namespace
{

using easynav::NavState;
using easynav::VelocitySource;
using easynav::testing::allocations_of;
using easynav::testing::Parameters;
using TwistStamped = crom::geometry_msgs::msg::TwistStamped;
using Points = std::vector<std::array<float, 3>>;

constexpr std::uint64_t kWarmUp = 50;
constexpr std::uint64_t kCycles = 500;

// Robot radius 0.3, height 0.5; the reflex "collision" on the navigation state of a whole
// EasyNav, whose controller and sensors the test plays.
class CollisionSafetyReflexAllocationTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    easynav::TFInfo frames;
    frames.robot_frame = "base_link";
    easynav::set_tf_info(frames);
    easynav::RobotGeometryRegistry::getInstance()->set_geometry({0.3, 0.3, 0.5});
    recovery_.use(state_);
    reflex_.initialize(node_, "collision");
  }

  void TearDown() override
  {
    easynav::RobotGeometryRegistry::getInstance()->set_geometry(easynav::RobotGeometry{});
    easynav::set_tf_info(easynav::TFInfo());
  }

  // What the controller proposes in every cycle from now on.
  void command(double vx, double wz = 0.0)
  {
    command_.twist.linear.x = vx;
    command_.twist.angular.z = wz;
    commanded_ = true;
  }

  // What a sensor sees from now on.
  void points(const std::string & sensor, const Points & seen, bool valid = true)
  {
    easynav::PointPerception perception;
    perception.frame_id = "base_link";
    perception.stamp = node_.now();
    perception.valid = valid;
    for (const auto & p : seen) {
      perception.data.push_back(pcl::PointXYZ(p[0], p[1], p[2]));
    }
    sensors_.tell(sensor, perception);
  }

  // Real-time cycles as the system runs them: the controller proposes, the reflex checks,
  // the controller node takes what was proposed. Only the reflex is counted.
  // How many of them the reflex intervened in.
  std::uint64_t run(std::uint64_t cycles, bool count)
  {
    std::uint64_t interventions = 0;
    bool first = true;
    easynav::testing::in_rt_cycles(
      node_, [&](crom::Cycle & cycle) {
        if (commanded_) {
          easynav::velocity_command::propose(controller_, VelocitySource::CONTROLLER, command_);
        }
        {
          const easynav::CycleInProgress in_progress(cycle);
          NavState & nav_state = recovery_.begin_rt();
          bool intervened = false;
          const auto made = allocations_of(
            [&] {intervened = reflex_.internal_check_and_mitigate(nav_state);});
          // The first cycle of a run is not counted: the run starts its own things (its trace).
          allocations_ += count && !first ? made : 0;
          first = false;
          interventions += intervened ? 1 : 0;
        }
        controller_.begin_cycle();
        (void)easynav::velocity_command::take(controller_, VelocitySource::OVERRIDE);
        (void)easynav::velocity_command::take(controller_, VelocitySource::CONTROLLER);
      }, cycles);
    return interventions;
  }

  // The allocations of the reflex in this many cycles, after warming up.
  std::size_t allocations_once_warm(std::uint64_t & interventions, std::uint64_t cycles = kCycles)
  {
    run(kWarmUp, false);
    allocations_ = 0;
    interventions = run(cycles, true);
    return allocations_;
  }

  easynav::testing::Domain domain_;
  crom::Component node_ {"recovery_node", "/", Parameters().arguments()};
  NavState state_;
  easynav::NodeNavState recovery_ {"recovery_node"};
  NavState controller_ {state_.view("controller_node")};
  easynav::testing::Sensors sensors_ {state_};
  easynav::CollisionSafetyReflex reflex_;
  TwistStamped command_;
  bool commanded_ {false};
  std::size_t allocations_ {0};
};

}  // namespace

TEST_F(CollisionSafetyReflexAllocationTest, ItsTransformsAreMadeWhenItIsInitialized)
{
  EXPECT_EQ(allocations_of([&] {(void)reflex_.get_rt_tf();}), 0u);
}

TEST_F(CollisionSafetyReflexAllocationTest, WithoutACommandItAllocatesNothing)
{
  points("laser", {{0.5f, 0.0f, 0.2f}});
  std::uint64_t interventions = 0;
  EXPECT_EQ(allocations_once_warm(interventions), 0u);
  EXPECT_EQ(interventions, 0u);
}

TEST_F(CollisionSafetyReflexAllocationTest, RotatingInPlaceWithoutPerceptionsItAllocatesNothing)
{
  command(0.0, 1.0);
  points("laser", {{0.5f, 0.0f, 0.2f}}, false);
  std::uint64_t interventions = 0;
  EXPECT_EQ(allocations_once_warm(interventions), 0u);
  EXPECT_EQ(interventions, 0u);
}

TEST_F(CollisionSafetyReflexAllocationTest, BrakingWithoutPerceptionsOnlyItsWarningAllocates)
{
  // The stop and the diagnostic allocate nothing. The warning that it brakes does, once a
  // second: the text of a log line is made when it is said.
  constexpr std::uint64_t kMoreThanASecond = 1200;
  command(0.5);
  std::uint64_t interventions = 0;
  const auto start = std::chrono::steady_clock::now();
  const std::size_t of_the_reflex = allocations_once_warm(interventions, kMoreThanASecond);
  const auto seconds = std::chrono::duration_cast<std::chrono::seconds>(
    std::chrono::steady_clock::now() - start).count();
  EXPECT_EQ(interventions, kMoreThanASecond) << "it brakes in every cycle";
  EXPECT_LE(of_the_reflex, static_cast<std::size_t>(seconds) + 1) << "one for each warning";
}

TEST_F(CollisionSafetyReflexAllocationTest, CheckingPointsItAllocatesNothing)
{
  command(0.5);
  points("laser", {{1.5f, 0.0f, 0.2f}, {0.5f, 0.35f, 0.2f}, {0.0f, 2.0f, 0.2f}});
  points("camera", {{-0.35f, 0.0f, 0.2f}});
  std::uint64_t interventions = 0;
  EXPECT_EQ(allocations_once_warm(interventions), 0u);
  EXPECT_EQ(interventions, 0u) << "the path is clear";
}

TEST_F(CollisionSafetyReflexAllocationTest, WithMorePointsThanBeforeItGrowsOnlyOnce)
{
  // The scan of a laser of 360 rays; then a camera with many more points, and without them.
  command(0.5);
  Points scan, dense;
  for (int i = 0; i < 360; ++i) {
    scan.push_back({static_cast<float>(2.0 * std::cos(i)), static_cast<float>(2.0 * std::sin(i)),
        0.2f});
  }
  for (int i = 0; i < 20000; ++i) {
    dense.push_back({2.0f + 0.001f * i, 0.0f, 0.3f});
  }
  points("laser", scan);
  std::uint64_t interventions = 0;
  EXPECT_EQ(allocations_once_warm(interventions), 0u);
  points("camera", dense);
  EXPECT_EQ(allocations_once_warm(interventions), 0u) << "it grew while it warmed up";
  points("camera", {{3.0f, 0.0f, 0.3f}});
  allocations_ = 0;
  run(kCycles, true);
  points("camera", dense);
  interventions += run(kCycles, true);
  EXPECT_EQ(allocations_, 0u) << "it keeps what it grew";
  EXPECT_EQ(interventions, 0u);
}

TEST_F(CollisionSafetyReflexAllocationTest, BrakingBeforeAnObstacleOnlyItsWarningAllocates)
{
  command(0.5);
  points("laser", {{1.5f, 0.0f, 0.2f}, {0.5f, 0.0f, 0.2f}, {0.0f, 2.0f, 0.2f}});
  points("camera", {{-0.35f, 0.0f, 0.2f}});
  std::uint64_t interventions = 0;
  const auto start = std::chrono::steady_clock::now();
  const std::size_t of_the_reflex = allocations_once_warm(interventions);
  const auto seconds = std::chrono::duration_cast<std::chrono::seconds>(
    std::chrono::steady_clock::now() - start).count();
  EXPECT_EQ(interventions, kCycles) << "it brakes in every cycle";
  EXPECT_LE(of_the_reflex, static_cast<std::size_t>(seconds) + 1) << "one for each warning";
}

TEST_F(CollisionSafetyReflexAllocationTest, InitializedAgainItWarmsUpAgain)
{
  command(0.5);
  points("laser", {{1.5f, 0.0f, 0.2f}});
  std::uint64_t interventions = 0;
  EXPECT_EQ(allocations_once_warm(interventions), 0u);
  reflex_.initialize(node_, "collision");
  EXPECT_EQ(allocations_once_warm(interventions), 0u);
  EXPECT_EQ(interventions, 0u);
}
