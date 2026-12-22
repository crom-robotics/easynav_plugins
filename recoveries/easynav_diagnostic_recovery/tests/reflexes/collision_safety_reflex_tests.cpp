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
/// \brief The collision safety reflex: when it brakes, what it looks at and what it says.

#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "gtest/gtest.h"

#include "crom/visualization_msgs/msg/marker_array.hpp"

#include "easynav_common/RobotGeometry.hpp"
#include "easynav_core/VelocityCommand.hpp"
#include "easynav_diagnostic_recovery/reflexes/CollisionSafetyReflex.hpp"
#include "easynav_diagnostic_recovery/testing/RecoveryTesting.hpp"
#include "easynav_sensors/types/PointPerception.hpp"

using easynav::NavState;
using recovery_testing::DiagnosticStatus;
using recovery_testing::Parameters;
using recovery_testing::TwistStamped;
using Marker = crom::visualization_msgs::msg::Marker;
using MarkerArray = crom::visualization_msgs::msg::MarkerArray;

namespace
{

using Names = std::vector<std::string>;
using Points = std::vector<std::array<float, 3>>;
const char kCollisionReflex[] = "easynav_diagnostic_recovery/CollisionSafetyReflex";
// Behind a robot that moves forward, within what it looks at.
const std::array<float, 3> kBehind {-0.3f, 0.0f, 0.2f};

// Robot radius 0.3, height 0.5 (robot_geometry); brake_acc 0.5; points and commands in the
// robot frame.
class CollisionSafetyReflexTest : public ::testing::Test
{
protected:
  struct SeenMarkers
  {
    MarkerArray array;
    std::uint64_t seq {0};
  };

  void SetUp() override
  {
    easynav::TFInfo frames;
    frames.robot_frame = "base_link";
    easynav::set_tf_info(frames);
    easynav::RobotGeometryRegistry::getInstance()->set_geometry({0.3, 0.3, 0.5});
  }

  void TearDown() override
  {
    reflex_.reset();
    test_.reset();
    node_.reset();
    easynav::RobotGeometryRegistry::getInstance()->set_geometry(easynav::RobotGeometry{});
    easynav::set_tf_info(easynav::TFInfo());
  }

  // A reflex "collision" in a component of its own, with a navigation state at second 10
  // with no command and no perception.
  void make_reflex(const Parameters & parameters = Parameters())
  {
    reflex_.reset();
    test_.reset();
    node_.reset();
    command_.reset();
    takeover_.reset();
    node_ = std::make_unique<crom::Component>("recovery_node", "/", parameters.arguments());
    test_.emplace();
    reflex_ = std::make_shared<easynav::CollisionSafetyReflex>();
    reflex_->initialize(*node_, "collision");
    time(10.0);
  }

  void time(double seconds) {test_->at(seconds);}

  // What the only sensor sees now.
  void obstacle_at(double x, double y, double z = 0.2) {obstacles({{fl(x), fl(y), fl(z)}});}

  void obstacles(const Points & points)
  {
    test_->clear_points();
    test_->add_points("base_link", points);
  }

  // What the controller proposes in every cycle from now on.
  void command(double vx, double vy = 0.0, double wz = 0.0)
  {
    command_ = std::array<double, 3>{vx, vy, wz};
  }

  // The controller proposes nothing from now on.
  void no_command() {command_.reset();}

  // What a mitigation proposes in every cycle from now on.
  void takeover(double vx, double wz = 0.0)
  {
    takeover_ = std::array<double, 3>{vx, 0.0, wz};
  }

  // The mitigation is over.
  void no_takeover() {takeover_.reset();}

  // One real-time cycle of a reflex, with what is commanded in it; whether it intervened.
  bool cycle(easynav::CollisionSafetyReflex & reflex)
  {
    if (command_) {
      test_->propose_controller_command((*command_)[0], (*command_)[1], (*command_)[2]);
    }
    if (takeover_) {
      test_->propose_takeover(test_->twist((*takeover_)[0], (*takeover_)[1], (*takeover_)[2]));
    }
    const auto taken_before = test_->commands.size();
    const bool intervened = test_->run_rt(
      *node_, [&](NavState & nav_state) {return reflex.internal_check_and_mitigate(nav_state);});
    // What the mitigation proposed is taken with the rest: it is not the reflex's.
    EXPECT_EQ(test_->commands.size(), taken_before + (takeover_ ? 1u : 0u))
      << "an override, not a takeover";
    return intervened;
  }

  // Whether it brakes this cycle (an override of zero).
  bool brakes()
  {
    auto & overrides = test_->overrides;
    const auto before = overrides.size();
    const bool intervened = cycle(*reflex_);
    EXPECT_EQ(overrides.size(), before + (intervened ? 1u : 0u));
    if (overrides.size() > before) {
      const auto & stop = overrides.back();
      EXPECT_DOUBLE_EQ(stop.twist.linear.x, 0.0);
      EXPECT_DOUBLE_EQ(stop.twist.linear.y, 0.0);
      EXPECT_DOUBLE_EQ(stop.twist.angular.z, 0.0);
      EXPECT_EQ(stop.header.frame_id, "base_link");
      EXPECT_EQ(stop.header.stamp, easynav::to_stamp(test_->now()));
    }
    return intervened;
  }

  // Somebody who looks at the markers.
  crom::In<MarkerArray> viewer() {return viewer_.connect_in<MarkerArray>("/collision_area");}

  // The last markers that came since the last call.
  static std::optional<SeenMarkers> last(crom::In<MarkerArray> & in)
  {
    std::optional<SeenMarkers> seen;
    in.drain(
      [&](const MarkerArray & array, const crom::SampleInfo & info) {
        seen = SeenMarkers{array, info.seq};
      });
    return seen;
  }

  static float fl(double value) {return static_cast<float>(value);}

  easynav::testing::Domain domain_;
  crom::Component viewer_ {"viewer", "/", Parameters().arguments()};
  std::unique_ptr<crom::Component> node_;
  std::optional<recovery_testing::TestState> test_;
  std::shared_ptr<easynav::CollisionSafetyReflex> reflex_;
  // vx, vy, wz of what is proposed in every cycle; none, nothing.
  std::optional<std::array<double, 3>> command_;
  std::optional<std::array<double, 3>> takeover_;
};

Parameters markers_on() {return Parameters().set("collision.debug_markers", true);}

class CollisionSafetyReflexInTheManagerTest : public recovery_testing::ManagerTest
{
protected:
  void SetUp() override
  {
    easynav::TFInfo frames;
    frames.robot_frame = "base_link";
    easynav::set_tf_info(frames);
    easynav::RobotGeometryRegistry::getInstance()->set_geometry({0.3, 0.3, 0.5});
  }

  void TearDown() override
  {
    recovery_testing::ManagerTest::TearDown();
    easynav::RobotGeometryRegistry::getInstance()->set_geometry(easynav::RobotGeometry{});
  }

  // What the controller proposes in the next real-time cycle.
  void command(double vx) {world_.propose_controller_command(vx);}

  // What the only sensor sees now.
  void obstacle_at(float x, float y, float z = 0.2f)
  {
    world_.set_points("laser", "base_link", {{x, y, z}});
  }
};

}  // namespace

// ─── Without a command ───────────────────────────────────────────────────────────────────

TEST_F(CollisionSafetyReflexTest, InitializeTwiceOnSameNodeDoesNotThrow)
{
  crom::Component node("recovery_node", "/", Parameters().arguments());
  auto reflex1 = std::make_shared<easynav::CollisionSafetyReflex>();
  ASSERT_NO_THROW(reflex1->initialize(node, "collision"));

  auto reflex2 = std::make_shared<easynav::CollisionSafetyReflex>();
  ASSERT_NO_THROW(reflex2->initialize(node, "collision"));
}

TEST_F(CollisionSafetyReflexTest, InitializedAgainItMakesItsMarkersAgain)
{
  // As happens when the component that loads it is configured again.
  make_reflex(markers_on());
  ASSERT_NO_THROW(reflex_->initialize(*node_, "collision"));
  auto in = viewer();
  command(0.5);
  obstacle_at(0.5, 0.0);
  EXPECT_TRUE(brakes());
  EXPECT_TRUE(last(in));
}

TEST_F(CollisionSafetyReflexTest, DoesNotInterveneWithoutCommandedMotion)
{
  make_reflex();
  EXPECT_FALSE(brakes()) << "nobody commands anything";

  command(0.0);
  EXPECT_FALSE(brakes());
}

TEST_F(CollisionSafetyReflexTest, WithoutACommandAnObstacleInsideTheRobotDoesNotMatter)
{
  make_reflex();
  obstacle_at(0.1, 0.0);
  EXPECT_FALSE(brakes());
}

TEST_F(CollisionSafetyReflexTest, ACommandAlreadySentIsNoCommand)
{
  // What counts is what is proposed in this cycle: once taken, it moves the robot no more.
  make_reflex();
  test_->propose_controller_command(0.5);
  EXPECT_TRUE(brakes()) << "no perception: fail safe";
  EXPECT_FALSE(brakes()) << "nobody proposed in this cycle, even with no perception";
  obstacle_at(0.5, 0.0);
  EXPECT_FALSE(brakes());

  test_->propose_controller_command(0.5);  // A new one
  EXPECT_TRUE(brakes());
  EXPECT_FALSE(brakes());
}

TEST_F(CollisionSafetyReflexTest, TheLastCommandOfTheControllerIsNotWhatItChecks)
{
  // "cmd_vel" is what the controller last computed, however old: not what goes out now.
  make_reflex();
  test_->set_controller_command(0.5);
  EXPECT_FALSE(brakes());
  obstacle_at(0.5, 0.0);
  EXPECT_FALSE(brakes());
  command(0.5);
  EXPECT_TRUE(brakes());
}

TEST_F(CollisionSafetyReflexTest, ACommandIsCheckedWhateverItsStamp)
{
  make_reflex();
  obstacle_at(0.5, 0.0);
  time(5.0);
  test_->propose_controller_command(0.5);  // Stamped long ago
  time(10.0);
  EXPECT_TRUE(brakes());
  time(20.0);
  test_->propose_controller_command(0.5);  // Stamped ahead of now
  time(10.0);
  EXPECT_TRUE(brakes());
}

// ─── When it brakes ──────────────────────────────────────────────────────────────────────

TEST_F(CollisionSafetyReflexTest, BrakesBeforeAnObstacleInItsPath)
{
  make_reflex();
  command(0.5);  // Stops in 0.25 m
  obstacle_at(0.5, 0.0);
  EXPECT_TRUE(brakes());
}

TEST_F(CollisionSafetyReflexTest, IgnoresObstaclesBeyondItsStoppingDistance)
{
  make_reflex();
  command(0.5);
  obstacle_at(1.5, 0.0);
  EXPECT_FALSE(brakes());
}

TEST_F(CollisionSafetyReflexTest, StoppingDistanceGrowsWithSpeedAndShrinksWithBraking)
{
  make_reflex(Parameters().set("collision.brake_acc", 0.1));  // 0.5 m/s stops in 1.25 m
  command(0.5);
  obstacle_at(0.9, 0.0);
  EXPECT_TRUE(brakes());

  make_reflex(Parameters().set("collision.brake_acc", 2.0));  // 0.5 m/s stops in 0.06 m
  command(0.5);
  obstacle_at(0.9, 0.0);
  EXPECT_FALSE(brakes());

  make_reflex();  // 0.5: 1.0 m/s stops in 1 m, 0.5 m/s in 0.25 m
  obstacle_at(0.9, 0.0);
  command(1.0);
  EXPECT_TRUE(brakes());
  command(0.5);
  EXPECT_FALSE(brakes());
}

TEST_F(CollisionSafetyReflexTest, IgnoresObstaclesBehindWhenMovingForward)
{
  make_reflex();
  command(0.5);
  obstacle_at(-0.35, 0.0);
  EXPECT_FALSE(brakes());
}

TEST_F(CollisionSafetyReflexTest, BrakesWhenReversingIntoAnObstacle)
{
  make_reflex();
  command(-0.5);
  obstacle_at(-0.35, 0.0);
  EXPECT_TRUE(brakes());
}

TEST_F(CollisionSafetyReflexTest, ReversingLooksAsFarAsItsStoppingDistance)
{
  // Behind, beyond robot_radius + safety_margin but within the reverse braking distance.
  make_reflex(Parameters().set("collision.brake_acc", 0.1));  // 0.5 m/s stops in 1.25 m
  command(-0.5);
  obstacle_at(-1.2, 0.0);
  EXPECT_TRUE(brakes());

  command(0.5);  // Moving away from it
  EXPECT_FALSE(brakes());
}

TEST_F(CollisionSafetyReflexTest, LooksBeyondTwoMetersWhenItsStoppingDistanceDoes)
{
  // No fixed range limit: what matters is the stopping distance.
  make_reflex(Parameters().set("collision.brake_acc", 0.1));  // 0.8 m/s stops in 3.2 m
  command(0.8);
  obstacle_at(2.8, 0.0);
  EXPECT_TRUE(brakes());
}

TEST_F(CollisionSafetyReflexTest, IgnoresObstaclesBesideItsPath)
{
  make_reflex();
  command(0.5);
  obstacle_at(0.5, 0.35);  // Passes 0.35 m from the robot's center: radius 0.3
  EXPECT_FALSE(brakes());
  obstacle_at(0.5, -0.35);
  EXPECT_FALSE(brakes());
}

TEST_F(CollisionSafetyReflexTest, UsesTheRobotRadius)
{
  easynav::RobotGeometryRegistry::getInstance()->set_geometry({0.4, 0.4, 0.5}, {"radius"});
  make_reflex();
  command(0.5);
  obstacle_at(0.5, 0.35);  // Within radius 0.4 now
  EXPECT_TRUE(brakes());
}

TEST_F(CollisionSafetyReflexTest, UsesTheRobotHeight)
{
  make_reflex();
  command(0.5);
  obstacle_at(0.5, 0.0, 0.8);  // Above height 0.5
  EXPECT_FALSE(brakes());

  easynav::RobotGeometryRegistry::getInstance()->set_geometry({0.3, 0.3, 1.0}, {"height"});
  make_reflex();
  command(0.5);
  obstacle_at(0.5, 0.0, 0.8);
  EXPECT_TRUE(brakes());
}

TEST_F(CollisionSafetyReflexTest, IgnoresPointsBelowZMin)
{
  make_reflex(Parameters().set("collision.z_min_filter", 0.1));
  command(0.5);
  obstacle_at(0.5, 0.0, 0.05);  // E.g. the floor
  EXPECT_FALSE(brakes());
}

TEST_F(CollisionSafetyReflexTest, StoppedRobotNeverBrakes)
{
  make_reflex();
  command(0.0);
  obstacle_at(0.35, 0.0);
  EXPECT_FALSE(brakes());
  obstacle_at(0.1, 0.0);  // Even inside it
  EXPECT_FALSE(brakes());
}

TEST_F(CollisionSafetyReflexTest, BrakesEveryCycleWhileTheDangerLasts)
{
  make_reflex();
  obstacle_at(0.5, 0.0);
  for (int i = 0; i < 3; ++i) {
    command(0.5);
    EXPECT_TRUE(brakes()) << i;
  }
  obstacle_at(1.5, 0.0);
  command(0.5);
  EXPECT_FALSE(brakes()) << "the obstacle went away";
  obstacle_at(0.5, 0.0);
  EXPECT_TRUE(brakes()) << "and came back";
}

// ─── Which way it moves ──────────────────────────────────────────────────────────────────

TEST_F(CollisionSafetyReflexTest, MovingSidewaysItLooksToThatSide)
{
  make_reflex();
  command(0.0, 0.5);
  obstacle_at(0.0, 0.5);
  EXPECT_TRUE(brakes());
  obstacle_at(0.0, -0.35);
  EXPECT_FALSE(brakes()) << "on the other side";
  obstacle_at(0.35, 0.5);
  EXPECT_FALSE(brakes()) << "beside its path";

  command(0.0, -0.5);
  obstacle_at(0.0, -0.5);
  EXPECT_TRUE(brakes());
  obstacle_at(0.0, 0.35);
  EXPECT_FALSE(brakes());
}

TEST_F(CollisionSafetyReflexTest, MovingSidewaysItLooksAsFarAsItsStoppingDistance)
{
  make_reflex(Parameters().set("collision.brake_acc", 0.1));  // 0.5 m/s stops in 1.25 m
  command(0.0, 0.5);
  obstacle_at(0.0, 1.2);
  EXPECT_TRUE(brakes());
  command(0.0, -0.5);
  EXPECT_FALSE(brakes());
  obstacle_at(0.0, -1.2);
  EXPECT_TRUE(brakes());
}

TEST_F(CollisionSafetyReflexTest, MovingDiagonallyItLooksAlongTheDiagonal)
{
  // 0.3 m/s on each axis: 0.42 m/s, which keeps going for 0.85 s.
  make_reflex();
  command(0.3, 0.3);
  obstacle_at(0.25, 0.25);  // Reached in 0.83 s
  EXPECT_TRUE(brakes());
  obstacle_at(0.3, 0.3);  // In 1 s: stopped before
  EXPECT_FALSE(brakes());
  obstacle_at(-0.25, -0.25);
  EXPECT_FALSE(brakes()) << "behind";
  obstacle_at(0.25, -0.25);
  EXPECT_FALSE(brakes()) << "beside: it passes 0.35 m away";
}

TEST_F(CollisionSafetyReflexTest, TurningItLooksWhereTheTurnTakesIt)
{
  make_reflex(Parameters().set("collision.brake_acc", 0.25));  // 0.5 m/s keeps going for 2 s
  obstacle_at(0.2, 0.35);  // To the left, beside a straight path
  command(0.5);
  EXPECT_FALSE(brakes());
  command(0.5, 0.0, 1.0);  // Turning left, into it
  EXPECT_TRUE(brakes());
  command(0.5, 0.0, -1.0);  // Turning right, away from it
  EXPECT_FALSE(brakes());
}

TEST_F(CollisionSafetyReflexTest, RotatingInPlaceOnlyWhatIsInsideTheRobotBrakes)
{
  make_reflex();
  command(0.0, 0.0, 1.0);
  obstacle_at(0.35, 0.0);
  EXPECT_FALSE(brakes()) << "a round robot rotating in place does not reach it";
  obstacle_at(0.2, 0.0);
  EXPECT_TRUE(brakes()) << "inside its radius";
  command(0.0, 0.0, -1.0);
  EXPECT_TRUE(brakes());
}

// ─── The limits of what it looks at ──────────────────────────────────────────────────────

TEST_F(CollisionSafetyReflexTest, APointThatPassesExactlyAtTheRadiusBrakes)
{
  // 0.25: the same number as a point (float) and as a radius (double).
  easynav::RobotGeometryRegistry::getInstance()->set_geometry({0.25, 0.25, 0.5});
  make_reflex();
  command(0.5);
  obstacle_at(0.5, 0.25);
  EXPECT_TRUE(brakes());
  obstacle_at(0.5, -0.25);
  EXPECT_TRUE(brakes());
  obstacle_at(0.5, 0.2501);
  EXPECT_FALSE(brakes()) << "just outside";
  obstacle_at(0.5, -0.2501);
  EXPECT_FALSE(brakes());
}

TEST_F(CollisionSafetyReflexTest, APointReachedOnlyAfterItHasStoppedDoesNotBrake)
{
  // 0.5 m/s braking at 0.5 m/s2 keeps going for 1 s: what is 0.5 m ahead is reached then.
  make_reflex();
  command(0.5);
  obstacle_at(0.5, 0.0);
  EXPECT_TRUE(brakes()) << "reached exactly when it stops";
  obstacle_at(0.5001, 0.0);
  EXPECT_FALSE(brakes()) << "an instant later: it is stopped by then";
  obstacle_at(0.6, 0.0);
  EXPECT_FALSE(brakes());
}

TEST_F(CollisionSafetyReflexTest, APointBesideTheRobotAndInsideItBrakes)
{
  make_reflex();
  command(0.5);
  obstacle_at(0.0, 0.2);  // At its closest right now
  EXPECT_TRUE(brakes());
  obstacle_at(-0.01, 0.2);  // Already moving away from it
  EXPECT_FALSE(brakes());
  obstacle_at(0.0, 0.0);
  EXPECT_TRUE(brakes()) << "at its very center";
}

TEST_F(CollisionSafetyReflexTest, ItLooksNoFurtherThanItsBoxTheRobotWithItsMarginAndStopDistance)
{
  // Radius 0.25, margin 0.25; 1 m/s stops in 1 m: the box ends 1.5 m ahead, though it would
  // keep going for 2 s.
  easynav::RobotGeometryRegistry::getInstance()->set_geometry({0.25, 0.25, 0.5});
  make_reflex(Parameters().set("collision.safety_margin", 0.25));
  command(1.0);
  obstacle_at(1.5, 0.0);
  EXPECT_TRUE(brakes()) << "exactly at the end of the box";
  obstacle_at(1.5001, 0.0);
  EXPECT_FALSE(brakes()) << "just outside the box";

  command(-1.0);
  obstacle_at(-1.5, 0.0);
  EXPECT_TRUE(brakes());
  obstacle_at(-1.5001, 0.0);
  EXPECT_FALSE(brakes());
}

TEST_F(CollisionSafetyReflexTest, TheSafetyMarginWidensTheBoxNotTheRobot)
{
  easynav::RobotGeometryRegistry::getInstance()->set_geometry({0.25, 0.25, 0.5});
  make_reflex(Parameters().set("collision.safety_margin", 0.0));  // The box ends at 1.25 m
  command(1.0);
  obstacle_at(1.5, 0.0);
  EXPECT_FALSE(brakes());
  obstacle_at(1.25, 0.0);
  EXPECT_TRUE(brakes());

  make_reflex(Parameters().set("collision.safety_margin", 1.0));
  command(1.0);
  obstacle_at(1.5, 0.0);
  EXPECT_TRUE(brakes());
  obstacle_at(1.0, 0.3);
  EXPECT_FALSE(brakes()) << "in the box, but it passes outside the radius";
}

TEST_F(CollisionSafetyReflexTest, ANegativeSafetyMarginNarrowsTheBox)
{
  make_reflex(Parameters().set("collision.safety_margin", -0.2));  // 0.1 m to each side
  command(0.5);
  obstacle_at(0.3, 0.2);  // Within the radius, outside the box
  EXPECT_FALSE(brakes());
  obstacle_at(0.3, 0.05);
  EXPECT_TRUE(brakes());
}

TEST_F(CollisionSafetyReflexTest, ByDefaultTheMarginIsTenCentimeters)
{
  // 1 m/s stops in 1 m: the box ends at 0.3 + 0.1 + 1 m.
  make_reflex();
  command(1.0);
  obstacle_at(1.39, 0.0);
  EXPECT_TRUE(brakes());
  obstacle_at(1.41, 0.0);
  EXPECT_FALSE(brakes());
}

TEST_F(CollisionSafetyReflexTest, BrakeAccHasAFloor)
{
  // At the floor (0.001 m/s2), 0.05 m/s stops in 1.25 m: the box ends at 1.65 m.
  for (const double brake_acc : {1e-3, 1e-4, 0.0, -1.0}) {
    make_reflex(Parameters().set("collision.brake_acc", brake_acc));
    command(0.05);
    obstacle_at(1.5, 0.0);
    EXPECT_TRUE(brakes()) << brake_acc;
    obstacle_at(1.7, 0.0);
    EXPECT_FALSE(brakes()) << brake_acc;
  }

  make_reflex(Parameters().set("collision.brake_acc", 2e-3));  // Stops in 0.625 m
  command(0.05);
  obstacle_at(1.5, 0.0);
  EXPECT_FALSE(brakes()) << "above the floor it is used as it is";
}

TEST_F(CollisionSafetyReflexTest, PointsAtTheLimitsOfTheHeightsCount)
{
  make_reflex(Parameters().set("collision.z_min_filter", 0.125));
  command(0.5);
  obstacle_at(0.5, 0.0, 0.125);
  EXPECT_TRUE(brakes()) << "exactly at z_min_filter";
  obstacle_at(0.5, 0.0, 0.1249);
  EXPECT_FALSE(brakes());
  obstacle_at(0.5, 0.0, 0.5);
  EXPECT_TRUE(brakes()) << "exactly at the height of the robot";
  obstacle_at(0.5, 0.0, 0.5001);
  EXPECT_FALSE(brakes());
}

TEST_F(CollisionSafetyReflexTest, ByDefaultItLooksFromTheGroundUp)
{
  make_reflex();
  command(0.5);
  obstacle_at(0.5, 0.0, 0.0);
  EXPECT_TRUE(brakes());
  obstacle_at(0.5, 0.0, -0.001);
  EXPECT_FALSE(brakes());
}

TEST_F(CollisionSafetyReflexTest, ANegativeZMinLooksBelowTheRobotFrame)
{
  make_reflex(Parameters().set("collision.z_min_filter", -0.5));
  command(0.5);
  obstacle_at(0.5, 0.0, -0.4);
  EXPECT_TRUE(brakes());
}

TEST_F(CollisionSafetyReflexTest, PointsThatAreNotNumbersAreIgnored)
{
  make_reflex();
  command(0.5);
  const float nan = std::numeric_limits<float>::quiet_NaN();
  const float inf = std::numeric_limits<float>::infinity();
  obstacles({{nan, 0.0f, 0.2f}, {0.5f, nan, 0.2f}, {0.5f, 0.0f, nan}, {inf, 0.0f, 0.2f}});
  EXPECT_FALSE(brakes());
  obstacles({{nan, 0.0f, 0.2f}, {0.5f, 0.0f, 0.2f}});
  EXPECT_TRUE(brakes()) << "the others still count";
}

// ─── Downsampling ────────────────────────────────────────────────────────────────────────

TEST_F(CollisionSafetyReflexTest, OnePointIsKeptOfEachCellOfTheDownsampling)
{
  // Both in the same cell of 0.5 m: only the first one is looked at.
  const Points clear_first {{0.5f, 0.45f, 0.2f}, {0.5f, 0.1f, 0.2f}};
  const Points hit_first {{0.5f, 0.1f, 0.2f}, {0.5f, 0.45f, 0.2f}};

  make_reflex(Parameters().set("collision.downsample_leaf_size", 0.5));
  command(0.5);
  obstacles(clear_first);
  EXPECT_FALSE(brakes());
  obstacles(hit_first);
  EXPECT_TRUE(brakes());

  make_reflex();  // 0.1 m: each one in its cell
  command(0.5);
  obstacles(clear_first);
  EXPECT_TRUE(brakes());
}

TEST_F(CollisionSafetyReflexTest, ALeafSizeOfZeroOrLessKeepsEveryPoint)
{
  for (const double leaf : {0.0, -1.0}) {
    make_reflex(markers_on().set("collision.downsample_leaf_size", leaf));
    auto in = viewer();
    command(0.5);
    obstacles({{-0.3f, 0.0f, 0.2f}, {-0.3f, 0.001f, 0.2f}, {-0.3f, 0.002f, 0.2f}});
    EXPECT_FALSE(brakes());
    const auto seen = last(in);
    ASSERT_TRUE(seen) << leaf;
    EXPECT_EQ(seen->array.markers[2].points.size(), 3u) << leaf;
  }
}

TEST_F(CollisionSafetyReflexTest, EachSensorIsDownsampledOnItsOwn)
{
  make_reflex(Parameters().set("collision.downsample_leaf_size", 0.5));
  command(0.5);
  test_->add_points("base_link", {{0.5f, 0.45f, 0.2f}});
  test_->add_points("base_link", {{0.5f, 0.1f, 0.2f}});  // Same cell, another sensor
  EXPECT_TRUE(brakes());
}

// ─── Without perceptions ─────────────────────────────────────────────────────────────────

TEST_F(CollisionSafetyReflexTest, WithoutPerceptionsItBrakesWhenMoving)
{
  make_reflex();
  command(0.5);
  EXPECT_TRUE(brakes()) << "nothing to check against: fail safe";
  command(-0.2);
  EXPECT_TRUE(brakes());
  command(0.0, 0.2);
  EXPECT_TRUE(brakes()) << "sideways too";
  command(0.0, -0.2, 1.0);
  EXPECT_TRUE(brakes());
}

TEST_F(CollisionSafetyReflexTest, WithoutPerceptionsItLetsTheRobotRotateInPlace)
{
  make_reflex();
  command(0.0, 0.0, 1.0);
  EXPECT_FALSE(brakes()) << "a round robot rotating in place cannot hit anything";
  command(0.0, 0.0, -3.0);
  EXPECT_FALSE(brakes());
}

TEST_F(CollisionSafetyReflexTest, WithoutPerceptionsASpeedOfAMicrometerPerSecondIsNoMotion)
{
  make_reflex();
  command(1e-6, 0.0, 1.0);
  EXPECT_FALSE(brakes());
  command(0.0, -1e-6, 1.0);
  EXPECT_FALSE(brakes());
  command(2e-6, 0.0, 1.0);
  EXPECT_TRUE(brakes());
  command(1e-6, 1e-6);
  EXPECT_TRUE(brakes()) << "what counts is the speed, not each axis";
}

TEST_F(CollisionSafetyReflexTest, InvalidPerceptionsCountAsNone)
{
  make_reflex();
  // Far away: it would not brake if the data were valid. As a sensor leaves data too old.
  test_->add_points("base_link", {{5.0f, 0.0f, 0.2f}}, false);
  command(0.5);
  EXPECT_TRUE(brakes());
  command(0.0, 0.0, 1.0);
  EXPECT_FALSE(brakes()) << "rotating in place is still allowed";
}

TEST_F(CollisionSafetyReflexTest, ASensorLeftWithoutDataCountsAsNone)
{
  make_reflex();
  test_->set_points("front", "base_link", {{5.0f, 0.0f, 0.2f}});
  test_->clear_points();  // Its key stays in the state, with nothing usable
  command(0.5);
  EXPECT_TRUE(brakes());

  test_->set_points("rear", "base_link", {{5.0f, 0.0f, 0.2f}});
  EXPECT_FALSE(brakes()) << "the one that has data sees the path clear";
}

TEST_F(CollisionSafetyReflexTest, WhatIsNotAPointPerceptionIsNotLookedAt)
{
  make_reflex();
  // Other things the state has, under any name.
  test_->set_pose(0.5, 0.0);
  test_->set_goals(1);
  command(0.5);
  EXPECT_TRUE(brakes()) << "still no perception";
  obstacle_at(5.0, 0.0);
  EXPECT_FALSE(brakes());
}

TEST_F(CollisionSafetyReflexTest, ASensorThatAppearsLaterIsLookedAt)
{
  // The sensors it reads are looked up again when the state has a new key.
  make_reflex();
  command(0.5);
  test_->set_points("front", "base_link", {{5.0f, 0.0f, 0.2f}});
  for (int i = 0; i < 3; ++i) {
    EXPECT_FALSE(brakes());
  }
  test_->set_points("rear", "base_link", {{0.5f, 0.0f, 0.2f}});
  EXPECT_TRUE(brakes());
}

TEST_F(CollisionSafetyReflexTest, ItLooksAtEverySensorWhateverItsGroup)
{
  make_reflex();
  command(0.5);
  test_->set_points("front", "base_link", {{5.0f, 0.0f, 0.2f}});
  test_->set_points("bumper", "base_link", {{0.5f, 0.0f, 0.2f}});
  easynav::testing::Sensors(test_->state()).group("low", {"bumper"});
  EXPECT_TRUE(brakes());
}

TEST_F(CollisionSafetyReflexTest, OneValidPerceptionIsEnough)
{
  make_reflex();
  test_->add_points("base_link", {{5.0f, 0.0f, 0.2f}});
  // Would brake if it were used.
  test_->add_points("base_link", {{0.35f, 0.0f, 0.2f}}, false);
  command(0.5);
  EXPECT_FALSE(brakes()) << "the valid scan sees the path clear; the stale one is ignored";
}

TEST_F(CollisionSafetyReflexTest, AValidScanWithNoPointsIsAFreePath)
{
  make_reflex();
  test_->add_points("base_link", {});
  command(0.5);
  EXPECT_FALSE(brakes());
}

TEST_F(CollisionSafetyReflexTest, ItMovesAgainWhenFreshDataArrives)
{
  make_reflex();
  command(0.5);
  ASSERT_TRUE(brakes());
  obstacle_at(5.0, 0.0);
  command(0.5);
  EXPECT_FALSE(brakes());

  test_->clear_points();  // And it is lost again
  EXPECT_TRUE(brakes());
}

// ─── Several sensors ─────────────────────────────────────────────────────────────────────

TEST_F(CollisionSafetyReflexTest, AnObstacleSeenByAnySensorBrakes)
{
  make_reflex();
  command(0.5);
  test_->add_points("base_link", {{5.0f, 0.0f, 0.2f}});
  test_->add_points("base_link", {{-2.0f, 0.0f, 0.2f}, {0.0f, 3.0f, 0.2f}});
  EXPECT_FALSE(brakes());

  test_->add_points("base_link", {{0.5f, 0.0f, 0.2f}});
  EXPECT_TRUE(brakes()) << "the third one sees it";

  test_->set_points("sensor_2", "base_link", {{0.5f, 0.0f, 0.2f}}, false);
  EXPECT_FALSE(brakes()) << "it does not count any more";
}

// ─── Whose command ───────────────────────────────────────────────────────────────────────

TEST_F(CollisionSafetyReflexTest, ChecksTheCommandAboutToBeSent)
{
  // A takeover (a mitigation driving) is what will be sent, not the controller's command.
  make_reflex();
  obstacle_at(0.5, 0.0);
  command(0.0);
  takeover(0.5);
  EXPECT_TRUE(brakes());

  command(0.5);
  takeover(-0.1);  // Backing away
  EXPECT_FALSE(brakes());

  no_takeover();
  EXPECT_TRUE(brakes()) << "the controller's again";
}

TEST_F(CollisionSafetyReflexTest, ATakeoverIsCheckedThoughTheControllerSaysNothing)
{
  make_reflex();
  obstacle_at(0.5, 0.0);
  takeover(0.5);
  EXPECT_TRUE(brakes()) << "the controller never commanded";

  test_->set_controller_command(0.5);  // What it last computed, not proposed in this cycle
  EXPECT_TRUE(brakes());
  takeover(0.0);
  EXPECT_FALSE(brakes());
}

TEST_F(CollisionSafetyReflexTest, ATakeoverWithoutPerceptionsFailsSafeToo)
{
  make_reflex();
  takeover(0.2);
  EXPECT_TRUE(brakes());
  takeover(0.0, 0.5);
  EXPECT_FALSE(brakes()) << "rotating in place";
}

// ─── What it says ────────────────────────────────────────────────────────────────────────

TEST_F(CollisionSafetyReflexTest, ItsDiagnosticIsSaidWhenItStartsAndStopsBraking)
{
  make_reflex();
  auto & said = test_->said;
  obstacle_at(1.5, 0.0);
  command(0.5);
  for (int i = 0; i < 3; ++i) {
    EXPECT_FALSE(brakes());
  }
  ASSERT_EQ(said.size(), 1u);
  EXPECT_EQ(said[0].name, "collision");
  EXPECT_EQ(said[0].hardware_id, "safety_reflex");
  EXPECT_EQ(said[0].level, DiagnosticStatus::OK);
  EXPECT_EQ(said[0].message, "not triggered");

  obstacle_at(0.5, 0.0);
  for (int i = 0; i < 3; ++i) {
    EXPECT_TRUE(brakes());
  }
  ASSERT_EQ(said.size(), 2u);
  EXPECT_EQ(said[1].name, "collision");
  EXPECT_EQ(said[1].hardware_id, "safety_reflex");
  EXPECT_EQ(said[1].level, DiagnosticStatus::WARN);
  EXPECT_EQ(said[1].message, "triggered");

  test_->clear_points();  // Another reason to brake: the same diagnostic
  EXPECT_TRUE(brakes());
  EXPECT_EQ(said.size(), 2u);

  obstacle_at(1.5, 0.0);
  EXPECT_FALSE(brakes());
  ASSERT_EQ(said.size(), 3u);
  EXPECT_EQ(said[2].level, DiagnosticStatus::OK);

  obstacle_at(0.5, 0.0);
  EXPECT_TRUE(brakes());
  ASSERT_EQ(said.size(), 4u);
  EXPECT_EQ(said[3].level, DiagnosticStatus::WARN);
  EXPECT_EQ(test_->overrides.size(), 5u) << "a stop in each cycle it braked";
  const auto now = test_->diagnostic("collision");
  ASSERT_TRUE(now);
  EXPECT_EQ(now->level, DiagnosticStatus::WARN);
  EXPECT_EQ(
    test_->state().get_group_keys("diagnostics"),
    std::vector<std::string>{"diagnostics.collision"});
}

TEST_F(CollisionSafetyReflexTest, ItWarnsOfACollisionOnceASecondNotInEveryCycle)
{
  make_reflex();
  obstacle_at(0.5, 0.0);
  command(0.5);
  easynav::testing::LogCapture log;
  for (int i = 0; i < 5; ++i) {
    EXPECT_TRUE(brakes());
  }
  EXPECT_EQ(log.count({"CollisionSafetyReflex [collision]: imminent collision, stopping"}), 1u);
  EXPECT_EQ(log.count({"stopping"}, ""), 1u);
}

TEST_F(CollisionSafetyReflexTest, ItWarnsThatThereIsNoPerceptionToCheckAgainst)
{
  make_reflex();
  command(0.5);
  easynav::testing::LogCapture log;
  for (int i = 0; i < 5; ++i) {
    EXPECT_TRUE(brakes());
  }
  EXPECT_EQ(
    log.count(
      {"CollisionSafetyReflex [collision]: no valid point perception to check against, "
        "stopping"}), 1u);
  EXPECT_EQ(log.count({"stopping"}, ""), 1u);
}

TEST_F(CollisionSafetyReflexTest, ItSaysNothingWhileItDoesNotBrake)
{
  make_reflex();
  easynav::testing::LogCapture log;
  EXPECT_FALSE(brakes());
  command(0.5);
  obstacle_at(1.5, 0.0);
  EXPECT_FALSE(brakes());
  command(0.0, 0.0, 1.0);
  test_->clear_points();
  EXPECT_FALSE(brakes());
  EXPECT_EQ(log.count({"CollisionSafetyReflex"}, ""), 0u);
}

TEST_F(CollisionSafetyReflexTest, EachReflexWarnsOnItsOwn)
{
  make_reflex();
  easynav::CollisionSafetyReflex other;
  other.initialize(*node_, "rear");
  command(0.5);
  easynav::testing::LogCapture log;
  EXPECT_TRUE(brakes());
  EXPECT_TRUE(cycle(other));
  EXPECT_EQ(log.count({"CollisionSafetyReflex [collision]:"}), 1u);
  EXPECT_EQ(log.count({"CollisionSafetyReflex [rear]:"}), 1u);
}

// ─── Its markers ─────────────────────────────────────────────────────────────────────────

TEST_F(CollisionSafetyReflexTest, WithoutDebugMarkersItShowsNothing)
{
  make_reflex();
  auto in = viewer();
  command(0.5);
  obstacle_at(0.5, 0.0);
  EXPECT_TRUE(brakes());
  obstacle_at(1.5, 0.0);
  EXPECT_FALSE(brakes());
  EXPECT_FALSE(last(in));
}

TEST_F(CollisionSafetyReflexTest, ItShowsWhatItLooksAtInGreenWhileThePathIsClear)
{
  make_reflex(markers_on());
  auto in = viewer();
  time(12.5);
  command(0.5);
  // The second one is outside the box.
  obstacles({{-0.3f, 0.25f, 0.125f}, {1.5f, 0.0f, 0.2f}});
  EXPECT_FALSE(brakes());

  const auto seen = last(in);
  ASSERT_TRUE(seen);
  const auto & markers = seen->array.markers;
  ASSERT_EQ(markers.size(), 3u);
  for (const auto & marker : markers) {
    EXPECT_EQ(marker.header.frame_id, "base_link");
    EXPECT_EQ(marker.header.stamp, easynav::to_stamp(recovery_testing::at(12.5)))
      << "that of the points";
    EXPECT_EQ(marker.ns, "collision_zone");
  }

  EXPECT_EQ(markers[0].id, 0);
  EXPECT_EQ(markers[0].action, Marker::DELETEALL);

  // The box: 0.4 m around the robot and 0.25 m more ahead, from the ground to its height.
  const auto & box = markers[1];
  EXPECT_EQ(box.id, 1);
  EXPECT_EQ(box.type, Marker::CUBE);
  EXPECT_EQ(box.action, Marker::ADD);
  EXPECT_NEAR(box.pose.position.x, 0.125, 1e-9);
  EXPECT_NEAR(box.pose.position.y, 0.0, 1e-9);
  EXPECT_NEAR(box.pose.position.z, 0.25, 1e-9);
  EXPECT_DOUBLE_EQ(box.pose.orientation.w, 1.0);
  EXPECT_NEAR(box.scale.x, 1.05, 1e-9);
  EXPECT_NEAR(box.scale.y, 0.8, 1e-9);
  EXPECT_NEAR(box.scale.z, 0.5, 1e-9);
  EXPECT_EQ(box.lifetime.sec, 0);
  EXPECT_EQ(box.lifetime.nanosec, 200000000u);
  EXPECT_TRUE(box.points.empty());

  const auto & points = markers[2];
  EXPECT_EQ(points.id, 2);
  EXPECT_EQ(points.type, Marker::SPHERE_LIST);
  EXPECT_EQ(points.action, Marker::ADD);
  EXPECT_DOUBLE_EQ(points.pose.orientation.w, 1.0);
  EXPECT_FLOAT_EQ(points.scale.x, 0.03f);
  EXPECT_FLOAT_EQ(points.scale.y, 0.03f);
  EXPECT_FLOAT_EQ(points.scale.z, 0.03f);
  EXPECT_EQ(points.lifetime.sec, 0);
  EXPECT_EQ(points.lifetime.nanosec, 200000000u);
  ASSERT_EQ(points.points.size(), 1u) << "only what is in the box";
  EXPECT_DOUBLE_EQ(points.points[0].x, -0.3f);
  EXPECT_DOUBLE_EQ(points.points[0].y, 0.25);
  EXPECT_DOUBLE_EQ(points.points[0].z, 0.125);

  for (const auto * marker : {&box, &points}) {
    EXPECT_FLOAT_EQ(marker->color.r, 0.0f);
    EXPECT_FLOAT_EQ(marker->color.g, 1.0f);
    EXPECT_FLOAT_EQ(marker->color.b, 0.0f);
    EXPECT_FLOAT_EQ(marker->color.a, 0.25f);
  }
}

TEST_F(CollisionSafetyReflexTest, ItShowsThemInRedWhenACollisionIsImminent)
{
  make_reflex(markers_on());
  auto in = viewer();
  command(-0.5);
  obstacle_at(-0.35, 0.0);
  EXPECT_TRUE(brakes());

  const auto seen = last(in);
  ASSERT_TRUE(seen);
  const auto & markers = seen->array.markers;
  ASSERT_EQ(markers.size(), 3u);
  for (const auto * marker : {&markers[1], &markers[2]}) {
    EXPECT_FLOAT_EQ(marker->color.r, 1.0f);
    EXPECT_FLOAT_EQ(marker->color.g, 0.0f);
    EXPECT_FLOAT_EQ(marker->color.b, 0.0f);
    EXPECT_FLOAT_EQ(marker->color.a, 0.25f);
  }
  // Reversing: the box grows backwards.
  EXPECT_NEAR(markers[1].pose.position.x, -0.125, 1e-9);
  EXPECT_NEAR(markers[1].scale.x, 1.05, 1e-9);
  EXPECT_EQ(markers[2].points.size(), 1u);

  obstacle_at(-1.5, 0.0);
  EXPECT_FALSE(brakes());
  const auto after = last(in);
  ASSERT_TRUE(after);
  EXPECT_FLOAT_EQ(after->array.markers[1].color.g, 1.0f) << "green again";
  EXPECT_TRUE(after->array.markers[2].points.empty());
}

TEST_F(CollisionSafetyReflexTest, TheBoxOfTheMarkersFollowsASidewaysCommandAndTheParameters)
{
  easynav::RobotGeometryRegistry::getInstance()->set_geometry({0.25, 0.25, 1.0});
  make_reflex(
    markers_on().set("collision.safety_margin", 0.25).set("collision.z_min_filter", 0.5)
    .set("collision.brake_acc", 0.25));
  auto in = viewer();
  command(0.0, -0.5);  // Stops in 0.5 m
  obstacle_at(0.0, 5.0);
  EXPECT_FALSE(brakes());
  const auto seen = last(in);
  ASSERT_TRUE(seen);
  const auto & box = seen->array.markers[1];
  EXPECT_DOUBLE_EQ(box.pose.position.x, 0.0);
  EXPECT_DOUBLE_EQ(box.pose.position.y, -0.25);
  EXPECT_DOUBLE_EQ(box.pose.position.z, 0.75);
  EXPECT_DOUBLE_EQ(box.scale.x, 1.0);
  EXPECT_DOUBLE_EQ(box.scale.y, 1.5);
  EXPECT_DOUBLE_EQ(box.scale.z, 0.5);
}

TEST_F(CollisionSafetyReflexTest, ItShowsItsMarkersInEveryCycleItChecks)
{
  make_reflex(markers_on());
  auto in = viewer();
  command(0.5);
  obstacle_at(1.5, 0.0);
  EXPECT_FALSE(brakes());
  const auto first = last(in);
  ASSERT_TRUE(first);
  EXPECT_FALSE(brakes());
  EXPECT_FALSE(brakes());
  const auto third = last(in);
  ASSERT_TRUE(third);
  EXPECT_EQ(third->seq, first->seq + 2);
}

TEST_F(CollisionSafetyReflexTest, ItShowsNoMarkersWhenThereIsNothingToCheck)
{
  make_reflex(markers_on());
  auto in = viewer();
  obstacle_at(0.5, 0.0);
  EXPECT_FALSE(brakes()) << "no command";
  test_->clear_points();
  command(0.5);
  EXPECT_TRUE(brakes()) << "no perception";
  EXPECT_FALSE(last(in));
}

TEST_F(CollisionSafetyReflexTest, ItMakesItsMarkersOnlyWhileSomebodyLooks)
{
  make_reflex(markers_on());
  command(0.5);
  obstacle_at(0.5, 0.0);
  for (int i = 0; i < 3; ++i) {
    EXPECT_TRUE(brakes());
  }
  {
    auto in = viewer();
    EXPECT_FALSE(last(in)) << "nothing was written while nobody looked";
    EXPECT_TRUE(brakes());
    const auto seen = last(in);
    ASSERT_TRUE(seen);
    EXPECT_EQ(seen->seq, 1u) << "the first ones ever written";
  }
  // Nobody looks any more.
  EXPECT_TRUE(brakes());
  auto again = viewer();
  EXPECT_TRUE(brakes());
  const auto seen = last(again);
  ASSERT_TRUE(seen);
  EXPECT_EQ(seen->seq, 2u);
}

TEST_F(CollisionSafetyReflexTest, ItsMarkersNeverHaveMorePointsThanTheirOutputHasRoomFor)
{
  // Every point is kept (no downsampling), behind a robot that moves forward.
  make_reflex(markers_on().set("collision.downsample_leaf_size", 0.0));
  auto in = viewer();
  command(0.5);
  const auto most = easynav::CollisionSafetyReflex::kMaxMarkerPoints;
  obstacles(Points(most, kBehind));
  EXPECT_FALSE(brakes());
  auto seen = last(in);
  ASSERT_TRUE(seen);
  EXPECT_EQ(seen->array.markers[2].points.size(), most);

  obstacles(Points(most + 1000, kBehind));
  EXPECT_FALSE(brakes());
  seen = last(in);
  ASSERT_TRUE(seen) << "it still fits";
  EXPECT_EQ(seen->array.markers[2].points.size(), most);

  // Those it does not show are still checked.
  Points hidden(most, kBehind);
  hidden.push_back({0.5f, 0.0f, 0.2f});
  obstacles(hidden);
  EXPECT_TRUE(brakes());
  seen = last(in);
  ASSERT_TRUE(seen);
  EXPECT_EQ(seen->array.markers[2].points.size(), most);
  EXPECT_FLOAT_EQ(seen->array.markers[1].color.r, 1.0f);
}

TEST_F(CollisionSafetyReflexTest, ItsMarkersFitWithALongNameOfTheRobotFrame)
{
  easynav::TFInfo frames;
  frames.robot_frame = std::string(600, 'r');
  easynav::set_tf_info(frames);
  make_reflex(markers_on().set("collision.downsample_leaf_size", 0.0));
  auto in = viewer();
  command(0.5);
  test_->add_points(
    frames.robot_frame,
    Points(easynav::CollisionSafetyReflex::kMaxMarkerPoints, kBehind));
  EXPECT_FALSE(brakes());
  const auto seen = last(in);
  ASSERT_TRUE(seen);
  EXPECT_EQ(seen->array.markers[2].header.frame_id, frames.robot_frame);
}

TEST_F(CollisionSafetyReflexTest, PointsThatAreNotNumbersAreNotShown)
{
  make_reflex(markers_on());
  auto in = viewer();
  command(0.5);
  const float nan = std::numeric_limits<float>::quiet_NaN();
  obstacles({{nan, 0.0f, 0.2f}, {-0.3f, 0.0f, 0.2f}, {-0.3f, nan, 0.2f}});
  EXPECT_FALSE(brakes());
  const auto seen = last(in);
  ASSERT_TRUE(seen);
  ASSERT_EQ(seen->array.markers[2].points.size(), 1u);
  EXPECT_DOUBLE_EQ(seen->array.markers[2].points[0].x, -0.3f);
}

// ─── In the manager ──────────────────────────────────────────────────────────────────────

TEST_F(CollisionSafetyReflexInTheManagerTest, TheManagerLoadsItByItsNameAndItStopsTheRobot)
{
  start(
    Parameters().set("recovery_manager.safety_reflex_types", Names{"collision"})
    .set("recovery_manager.collision.plugin", kCollisionReflex));

  EXPECT_FALSE(rt()) << "no command yet";
  EXPECT_FALSE(override_command());

  command(0.5);
  EXPECT_TRUE(rt()) << "no perception: fail safe";
  auto stop = override_command();
  ASSERT_TRUE(stop);
  EXPECT_DOUBLE_EQ(stop->twist.linear.x, 0.0);
  EXPECT_DOUBLE_EQ(stop->twist.angular.z, 0.0);
  EXPECT_EQ(stop->header.frame_id, "base_link");
  decide();
  auto diagnostic = said("recovery_manager.collision");
  ASSERT_TRUE(diagnostic);
  EXPECT_EQ(diagnostic->level, DiagnosticStatus::WARN);
  EXPECT_EQ(diagnostic->message, "triggered");
  EXPECT_EQ(diagnostic->hardware_id, "safety_reflex");

  command(0.5);
  obstacle_at(1.5f, 0.0f);
  EXPECT_FALSE(rt()) << "the path is clear";
  EXPECT_FALSE(override_command());
  decide();
  diagnostic = said("recovery_manager.collision");
  ASSERT_TRUE(diagnostic);
  EXPECT_EQ(diagnostic->level, DiagnosticStatus::OK);
  EXPECT_EQ(diagnostic->message, "not triggered");

  command(0.5);
  obstacle_at(0.5f, 0.0f);
  EXPECT_TRUE(rt()) << "an obstacle in its path";
  stop = override_command();
  ASSERT_TRUE(stop);
  EXPECT_DOUBLE_EQ(stop->twist.linear.x, 0.0);
  EXPECT_FALSE(takeover()) << "an override, not a takeover";
  decide();
  diagnostic = said("recovery_manager.collision");
  ASSERT_TRUE(diagnostic);
  EXPECT_EQ(diagnostic->level, DiagnosticStatus::WARN);

  command(-0.5);
  EXPECT_FALSE(rt()) << "backing away from it";
  EXPECT_FALSE(override_command());
}

TEST_F(CollisionSafetyReflexInTheManagerTest, ItsParametersAreThoseUnderItsNameInTheManager)
{
  start(
    Parameters().set("recovery_manager.safety_reflex_types", Names{"collision"})
    .set("recovery_manager.collision.plugin", kCollisionReflex)
    .set("recovery_manager.collision.brake_acc", 0.1)
    .set("recovery_manager.collision.debug_markers", true));
  auto markers = easynav_.connect_in<MarkerArray>("/collision_area");

  command(0.5);  // Stops in 1.25 m
  obstacle_at(0.9f, 0.0f);
  EXPECT_TRUE(rt());
  EXPECT_TRUE(override_command());
  const auto * seen = markers.get();
  ASSERT_NE(seen, nullptr);
  ASSERT_EQ(seen->markers.size(), 3u);
  EXPECT_FLOAT_EQ(seen->markers[1].color.r, 1.0f);
  EXPECT_EQ(seen->markers[2].points.size(), 1u);
}
