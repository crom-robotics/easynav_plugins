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
/// \brief What the collision safety reflex allocates in a real-time cycle once warm: nothing
/// of its own. With points to check, only what its view of them does.

#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <memory>
#include <new>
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
#include "easynav_common/testing/Domain.hpp"
#include "easynav_common/types/NavState.hpp"
#include "easynav_core/VelocityCommand.hpp"
#include "easynav_diagnostic_recovery/reflexes/CollisionSafetyReflex.hpp"
#include "easynav_sensors/testing/Sensors.hpp"
#include "easynav_sensors/types/PointPerception.hpp"

namespace
{
std::atomic<bool> counting {false};
std::atomic<std::size_t> allocations {0};
}  // namespace

// Counts every allocation made while counting is on (this test binary only).
void * operator new(std::size_t size)
{
  if (counting) {++allocations;}
  if (void * p = std::malloc(size ? size : 1)) {return p;}
  throw std::bad_alloc();
}
// GCC (-O2) doesn't see that the replaced operator new uses malloc
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wmismatched-new-delete"
void operator delete(void * p) noexcept {std::free(p);}
void operator delete(void * p, std::size_t) noexcept {std::free(p);}
#pragma GCC diagnostic pop

namespace
{

using easynav::NavState;
using easynav::VelocitySource;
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
    easynav::testing::in_rt_cycles(
      node_, [&](crom::Cycle & cycle) {
        if (commanded_) {
          easynav::velocity_command::propose(controller_, VelocitySource::CONTROLLER, command_);
        }
        {
          const easynav::CycleInProgress in_progress(cycle);
          NavState & nav_state = recovery_.begin_rt();
          counting = count;
          const bool intervened = reflex_.internal_check_and_mitigate(nav_state);
          counting = false;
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
    allocations = 0;
    interventions = run(cycles, true);
    return allocations.load();
  }

  // The allocations, in kCycles cycles, of a view of the points as the reflex makes it for a
  // robot commanded 0.5 m/s forward: each sensor downsampled, all in the robot frame, the
  // box around the robot and its stopping distance.
  std::size_t allocations_of_the_view()
  {
    const std::vector<double> min {-0.4, -0.4, 0.0};
    const std::vector<double> max {0.65, 0.4, 0.5};
    const std::string robot_frame {"base_link"};
    NavState reader = state_.view("test");
    auto points = easynav::PointPerceptionsReader::by_type();
    crom::Tf tf {node_.tf()};
    std::size_t seen = 0;
    const auto look = [&](bool count) {
        reader.begin_cycle();
        const auto & perceptions = points.read(reader);
        counting = count;
        {
          auto view = easynav::PointPerceptionsOpsView(perceptions);
          view.downsample(0.1).fuse(tf, robot_frame).filter(min, max);
          (void)view.get_latest_stamp();
          const auto & cloud = view.as_points();
          seen += cloud.points.size();
        }
        counting = false;
      };
    easynav::testing::in_rt_cycles(node_, [&](crom::Cycle &) {look(false);}, kWarmUp);
    allocations = 0;
    easynav::testing::in_rt_cycles(node_, [&](crom::Cycle &) {look(true);}, kCycles);
    EXPECT_GT(seen, 0u) << "it looked at something";
    return allocations.load();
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
};

}  // namespace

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

TEST_F(CollisionSafetyReflexAllocationTest, CheckingPointsItAllocatesOnlyWhatItsViewOfThemDoes)
{
  // The view of the points (easynav_sensors) makes its lists of indices, its voxels and the
  // cloud it gives in every cycle: the reflex adds nothing to that.
  command(0.5);
  points("laser", {{1.5f, 0.0f, 0.2f}, {0.5f, 0.35f, 0.2f}, {0.0f, 2.0f, 0.2f}});
  points("camera", {{-0.35f, 0.0f, 0.2f}});
  std::uint64_t interventions = 0;
  const std::size_t of_the_reflex = allocations_once_warm(interventions);
  EXPECT_EQ(interventions, 0u) << "the path is clear";
  EXPECT_EQ(of_the_reflex, allocations_of_the_view());
}

TEST_F(CollisionSafetyReflexAllocationTest, BrakingBeforeAnObstacleItAllocatesNoMoreThanItsView)
{
  // It stops looking at the first point it would hit, and the stop itself allocates nothing.
  command(0.5);
  points("laser", {{1.5f, 0.0f, 0.2f}, {0.5f, 0.0f, 0.2f}, {0.0f, 2.0f, 0.2f}});
  points("camera", {{-0.35f, 0.0f, 0.2f}});
  std::uint64_t interventions = 0;
  const std::size_t of_the_reflex = allocations_once_warm(interventions);
  EXPECT_EQ(interventions, kCycles) << "it brakes in every cycle";
  EXPECT_EQ(of_the_reflex, allocations_of_the_view());
}
