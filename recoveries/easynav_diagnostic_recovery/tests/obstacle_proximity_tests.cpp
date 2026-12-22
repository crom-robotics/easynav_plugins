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
/// \brief How close the nearest obstacle is, and how far the robot can move straight.

#include <array>
#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "gtest/gtest.h"

#include "easynav_diagnostic_recovery/ObstacleProximity.hpp"
#include "easynav_diagnostic_recovery/testing/RecoveryTesting.hpp"

using easynav_diagnostic_recovery::compute_nearest_obstacle;
using easynav_diagnostic_recovery::free_distance_along_x;
using recovery_testing::Parameters;

namespace
{

// The points of the sensors as a plugin gets them, and the transforms of its loop.
struct Scene
{
  explicit Scene(crom::Component & component)
  : tf(component.tf()) {}

  /// One more sensor with these points (x, y, z) in `frame`.
  void add_points(
    const std::string & frame, const std::vector<std::array<float, 3>> & points,
    bool valid = true)
  {
    auto perception = std::make_shared<easynav::PointPerception>();
    perception->frame_id = frame;
    perception->valid = valid;
    for (const auto & p : points) {
      perception->data.push_back(pcl::PointXYZ(p[0], p[1], p[2]));
    }
    pts.push_back(perception);
  }

  easynav::PointPerceptions pts;
  crom::Tf tf;
};

class ObstacleProximityTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    easynav::TFInfo frames;
    frames.robot_frame = "base_link";
    easynav::set_tf_info(frames);
  }
  void TearDown() override {easynav::set_tf_info(easynav::TFInfo());}

  easynav::testing::Domain domain_;
  crom::Component node_ {"recovery_node", "/", Parameters().arguments()};
  // Points in the frame of the robot: no transform is looked up.
  Scene s_ {node_};
};

}  // namespace

TEST_F(ObstacleProximityTest, WithoutPerceptionsNothingIsPerceived)
{
  const auto result = compute_nearest_obstacle(s_.pts, s_.tf);
  EXPECT_FALSE(result.perceived);
  EXPECT_FALSE(std::isfinite(result.distance));
  EXPECT_DOUBLE_EQ(free_distance_along_x(s_.pts, s_.tf, 1, 0.3), 0.0)
    << "nothing says the way is clear";
}

TEST_F(ObstacleProximityTest, FindsNearestPointAheadOfTheRobot)
{
  s_.add_points("base_link", {{3.0, 0.0, 0.0}, {1.0, 0.0, 0.0}});
  const auto result = compute_nearest_obstacle(s_.pts, s_.tf);
  EXPECT_TRUE(result.perceived);
  ASSERT_TRUE(std::isfinite(result.distance));
  EXPECT_NEAR(result.distance, 1.0, 1e-6);
  EXPECT_NEAR(result.bearing, 0.0, 1e-6);  // Straight ahead
}

TEST_F(ObstacleProximityTest, ReportsBearingForAnObstacleBehindTheRobot)
{
  s_.add_points("base_link", {{-1.0, 0.0, 0.0}});
  const auto result = compute_nearest_obstacle(s_.pts, s_.tf);
  ASSERT_TRUE(std::isfinite(result.distance));
  EXPECT_NEAR(result.distance, 1.0, 1e-6);
  EXPECT_NEAR(std::abs(result.bearing), M_PI, 1e-6);  // Behind: bearing near +-pi
}

TEST_F(ObstacleProximityTest, TheBearingFollowsAtan2)
{
  struct Case
  {
    float x, y;
    double distance, bearing;
  };
  for (const auto & c : {Case{0.0, 2.0, 2.0, M_PI_2}, Case{0.0, -2.0, 2.0, -M_PI_2},
      Case{1.0, 1.0, std::sqrt(2.0), M_PI_4}, Case{-1.0, -1.0, std::sqrt(2.0), -3.0 * M_PI_4},
      Case{3.0, -4.0, 5.0, std::atan2(-4.0, 3.0)}})
  {
    s_.pts.clear();
    s_.add_points("base_link", {{c.x, c.y, 0.0}});
    const auto result = compute_nearest_obstacle(s_.pts, s_.tf);
    EXPECT_NEAR(result.distance, c.distance, 1e-6) << c.x << ", " << c.y;
    EXPECT_NEAR(result.bearing, c.bearing, 1e-6) << c.x << ", " << c.y;
  }
}

TEST_F(ObstacleProximityTest, TheDistanceIsInThePlaneWhateverTheHeight)
{
  s_.add_points("base_link", {{3.0, 4.0, 7.0}});
  EXPECT_NEAR(compute_nearest_obstacle(s_.pts, s_.tf).distance, 5.0, 1e-6);
}

TEST_F(ObstacleProximityTest, APointOnTheRobotIsAtNoDistance)
{
  s_.add_points("base_link", {{0.0, 0.0, 0.2}, {1.0, 0.0, 0.2}});
  const auto result = compute_nearest_obstacle(s_.pts, s_.tf);
  EXPECT_TRUE(result.perceived);
  EXPECT_DOUBLE_EQ(result.distance, 0.0);
  EXPECT_DOUBLE_EQ(result.bearing, 0.0);
}

TEST_F(ObstacleProximityTest, NotPerceivedWithoutPerceptionsOrData)
{
  EXPECT_FALSE(compute_nearest_obstacle(s_.pts, s_.tf).perceived);

  s_.add_points("base_link", {{1.0, 0.0, 0.2}}, false);  // Before its first data
  const auto result = compute_nearest_obstacle(s_.pts, s_.tf);
  EXPECT_FALSE(result.perceived);
  EXPECT_FALSE(std::isfinite(result.distance));
  EXPECT_DOUBLE_EQ(result.bearing, 0.0);
  EXPECT_DOUBLE_EQ(free_distance_along_x(s_.pts, s_.tf, 1, 0.3), 0.0);
  EXPECT_DOUBLE_EQ(free_distance_along_x(s_.pts, s_.tf, -1, 0.3), 0.0);
}

TEST_F(ObstacleProximityTest, ASensorThatIsNotThereIsNoPerception)
{
  s_.pts.push_back(nullptr);
  EXPECT_FALSE(compute_nearest_obstacle(s_.pts, s_.tf).perceived);
  EXPECT_DOUBLE_EQ(free_distance_along_x(s_.pts, s_.tf, 1, 0.3), 0.0);

  // With one that is, it is left out.
  s_.add_points("base_link", {{2.0, 0.0, 0.0}});
  const auto result = compute_nearest_obstacle(s_.pts, s_.tf);
  EXPECT_TRUE(result.perceived);
  EXPECT_NEAR(result.distance, 2.0, 1e-6);
  EXPECT_NEAR(free_distance_along_x(s_.pts, s_.tf, 1, 0.3), 1.7, 1e-6);
}

TEST_F(ObstacleProximityTest, PerceivedButNothingInRangeIsAClearScene)
{
  s_.add_points("base_link", {});
  const auto result = compute_nearest_obstacle(s_.pts, s_.tf);
  EXPECT_TRUE(result.perceived);
  EXPECT_FALSE(std::isfinite(result.distance));
  EXPECT_TRUE(std::isinf(free_distance_along_x(s_.pts, s_.tf, 1, 0.3)));
  EXPECT_TRUE(std::isinf(free_distance_along_x(s_.pts, s_.tf, -1, 0.3)));
}

TEST_F(ObstacleProximityTest, ThePointsOfAnInvalidPerceptionDoNotCount)
{
  s_.add_points("base_link", {{0.2, 0.0, 0.0}}, false);
  s_.add_points("base_link", {{2.0, 0.0, 0.0}});
  s_.add_points("base_link", {{-0.3, 0.0, 0.0}}, false);
  const auto result = compute_nearest_obstacle(s_.pts, s_.tf);
  EXPECT_TRUE(result.perceived) << "one valid sensor is enough";
  EXPECT_NEAR(result.distance, 2.0, 1e-6);
  EXPECT_NEAR(free_distance_along_x(s_.pts, s_.tf, 1, 0.3), 1.7, 1e-6);
  EXPECT_TRUE(std::isinf(free_distance_along_x(s_.pts, s_.tf, -1, 0.3)));
}

TEST_F(ObstacleProximityTest, TheNearestOfSeveralSensorsCounts)
{
  s_.add_points("base_link", {{3.0, 0.0, 0.0}, {2.5, 0.0, 0.0}});
  s_.add_points("base_link", {{0.0, 1.5, 0.0}});
  s_.add_points("base_link", {{-4.0, 0.0, 0.0}, {-2.0, 0.1, 0.0}});
  const auto result = compute_nearest_obstacle(s_.pts, s_.tf);
  EXPECT_NEAR(result.distance, 1.5, 1e-6);
  EXPECT_NEAR(result.bearing, M_PI_2, 1e-6);
  EXPECT_NEAR(free_distance_along_x(s_.pts, s_.tf, 1, 0.3), 2.2, 1e-6);
  EXPECT_NEAR(free_distance_along_x(s_.pts, s_.tf, -1, 0.3), 2.0 - std::sqrt(0.08), 1e-6);
}

TEST_F(ObstacleProximityTest, ThePointsOfASensorElsewhereAreSeenFromTheRobot)
{
  ASSERT_TRUE(
    s_.tf.set_static("base_link", "laser", crom::Transform::from_translation(1.0, 0.0, 0.3)));
  s_.add_points("laser", {{0.5, 0.0, 0.0}});
  const auto result = compute_nearest_obstacle(s_.pts, s_.tf);
  EXPECT_TRUE(result.perceived);
  EXPECT_NEAR(result.distance, 1.5, 1e-6);
  EXPECT_NEAR(result.bearing, 0.0, 1e-6);
  EXPECT_NEAR(free_distance_along_x(s_.pts, s_.tf, 1, 0.3), 1.2, 1e-6);
  // Its height is the one in the frame of the robot: 0.3.
  EXPECT_NEAR(compute_nearest_obstacle(s_.pts, s_.tf, 0.25, 0.35).distance, 1.5, 1e-6);
  EXPECT_FALSE(std::isfinite(compute_nearest_obstacle(s_.pts, s_.tf, -0.1, 0.1).distance));
  EXPECT_TRUE(std::isinf(free_distance_along_x(s_.pts, s_.tf, 1, 0.3, -0.1, 0.1)));
}

TEST_F(ObstacleProximityTest, PointsThatAreNotNumbersAreLeftOut)
{
  const float nan = std::numeric_limits<float>::quiet_NaN();
  const float inf = std::numeric_limits<float>::infinity();
  s_.add_points(
    "base_link", {{nan, 0.0, 0.0}, {0.1f, nan, 0.0}, {0.1f, 0.0, nan}, {inf, 0.0, 0.0},
      {0.1f, -inf, 0.0}, {0.1f, 0.0, inf}, {nan, nan, nan}});
  auto result = compute_nearest_obstacle(s_.pts, s_.tf);
  EXPECT_TRUE(result.perceived);
  EXPECT_FALSE(std::isfinite(result.distance)) << "none of them is a point";
  EXPECT_DOUBLE_EQ(result.bearing, 0.0);
  EXPECT_TRUE(std::isinf(free_distance_along_x(s_.pts, s_.tf, 1, 0.3)));

  s_.add_points("base_link", {{nan, nan, nan}, {1.0, 0.0, 0.0}, {inf, 0.0, 0.0}});
  result = compute_nearest_obstacle(s_.pts, s_.tf);
  EXPECT_NEAR(result.distance, 1.0, 1e-6);
  EXPECT_NEAR(free_distance_along_x(s_.pts, s_.tf, 1, 0.3), 0.7, 1e-6);
}

TEST_F(ObstacleProximityTest, IgnoresPointsOutsideTheHeightRange)
{
  // E.g. the ground seen by a 3D lidar, and a ceiling above the robot.
  s_.add_points("base_link", {{0.3, 0.0, -0.2}, {0.4, 0.0, 2.5}, {1.5, 0.0, 0.5}});

  const auto all = compute_nearest_obstacle(s_.pts, s_.tf);
  EXPECT_NEAR(all.distance, 0.3, 1e-6) << "no range: every point counts";

  const auto in_range = compute_nearest_obstacle(s_.pts, s_.tf, 0.0, 1.0);
  EXPECT_TRUE(in_range.perceived);
  EXPECT_NEAR(in_range.distance, 1.5, 1e-6);

  const auto none = compute_nearest_obstacle(s_.pts, s_.tf, 0.6, 1.0);
  EXPECT_TRUE(none.perceived);
  EXPECT_FALSE(std::isfinite(none.distance));
}

TEST_F(ObstacleProximityTest, HeightRangeIsInclusive)
{
  s_.add_points("base_link", {{1.0, 0.0, 0.0}, {2.0, 0.0, 1.0}});
  EXPECT_NEAR(compute_nearest_obstacle(s_.pts, s_.tf, 0.0, 1.0).distance, 1.0, 1e-6)
    << "a 2D laser at the robot frame's height counts";
}

TEST_F(ObstacleProximityTest, TheHeightRangeAtItsExactLimits)
{
  // Heights a float holds exactly; the range is [0.25, 0.5].
  const float below = std::nextafter(0.25f, 0.0f);
  const float above = std::nextafter(0.5f, 1.0f);
  struct Case
  {
    float z;
    bool counts;
  };
  for (const auto & c : {Case{below, false}, Case{0.25f, true}, Case{0.375f, true},
      Case{0.5f, true}, Case{above, false}})
  {
    s_.pts.clear();
    s_.add_points("base_link", {{1.0, 0.0, c.z}});
    const auto nearest = compute_nearest_obstacle(s_.pts, s_.tf, 0.25, 0.5);
    const double ahead = free_distance_along_x(s_.pts, s_.tf, 1, 0.3, 0.25, 0.5);
    EXPECT_TRUE(nearest.perceived);
    if (c.counts) {
      EXPECT_NEAR(nearest.distance, 1.0, 1e-6) << c.z;
      EXPECT_NEAR(ahead, 0.7, 1e-6) << c.z;
    } else {
      EXPECT_FALSE(std::isfinite(nearest.distance)) << c.z;
      EXPECT_TRUE(std::isinf(ahead)) << c.z;
    }
  }
}

TEST_F(ObstacleProximityTest, OnlyOneLimitOfTheHeightCanBeGiven)
{
  const double inf = std::numeric_limits<double>::infinity();
  s_.add_points("base_link", {{1.0, 0.0, -5.0}, {2.0, 0.0, 0.0}, {3.0, 0.0, 5.0}});
  EXPECT_NEAR(compute_nearest_obstacle(s_.pts, s_.tf, -1.0).distance, 2.0, 1e-6);
  EXPECT_NEAR(compute_nearest_obstacle(s_.pts, s_.tf, 1.0).distance, 3.0, 1e-6);
  EXPECT_NEAR(compute_nearest_obstacle(s_.pts, s_.tf, -inf, -1.0).distance, 1.0, 1e-6);
  EXPECT_NEAR(free_distance_along_x(s_.pts, s_.tf, 1, 0.3, 1.0), 2.7, 1e-6);
  EXPECT_NEAR(free_distance_along_x(s_.pts, s_.tf, 1, 0.3, -1.0, 1.0), 1.7, 1e-6);
  // A range with nothing in it, and one that is upside down.
  EXPECT_FALSE(std::isfinite(compute_nearest_obstacle(s_.pts, s_.tf, 6.0).distance));
  EXPECT_FALSE(std::isfinite(compute_nearest_obstacle(s_.pts, s_.tf, 1.0, -1.0).distance));
  EXPECT_TRUE(std::isinf(free_distance_along_x(s_.pts, s_.tf, 1, 0.3, 1.0, -1.0)));
}

// ---------------------------------------------------------------------------------------
// free_distance_along_x

TEST_F(ObstacleProximityTest, FreeDistanceToAPointStraightAhead)
{
  s_.add_points("base_link", {{1.0, 0.0, 0.0}});
  EXPECT_NEAR(free_distance_along_x(s_.pts, s_.tf, 1, 0.3), 0.7, 1e-6);
  EXPECT_TRUE(std::isinf(free_distance_along_x(s_.pts, s_.tf, -1, 0.3))) << "behind is clear";
}

TEST_F(ObstacleProximityTest, FreeDistanceToAPointStraightBehind)
{
  s_.add_points("base_link", {{-2.0, 0.0, 0.0}});
  EXPECT_NEAR(free_distance_along_x(s_.pts, s_.tf, -1, 0.5), 1.5, 1e-6);
  EXPECT_TRUE(std::isinf(free_distance_along_x(s_.pts, s_.tf, 1, 0.5))) << "ahead is clear";
}

TEST_F(ObstacleProximityTest, FreeDistanceToAPointOffTheAxis)
{
  // The disk touches it when its centre is sqrt(0.3^2 - 0.2^2) short of it.
  s_.add_points("base_link", {{1.0, 0.2, 0.0}});
  EXPECT_NEAR(free_distance_along_x(s_.pts, s_.tf, 1, 0.3), 1.0 - std::sqrt(0.05), 1e-6);
  // The same on the other side, and backwards.
  s_.pts.clear();
  s_.add_points("base_link", {{-1.0, -0.2, 0.0}});
  EXPECT_NEAR(free_distance_along_x(s_.pts, s_.tf, -1, 0.3), 1.0 - std::sqrt(0.05), 1e-6);
}

TEST_F(ObstacleProximityTest, PointsOutsideTheCorridorDoNotCount)
{
  s_.add_points("base_link", {{0.5, 0.3, 0.0}, {0.5, -0.35, 0.0}});
  EXPECT_TRUE(std::isinf(free_distance_along_x(s_.pts, s_.tf, 1, 0.3)));
}

TEST_F(ObstacleProximityTest, APointExactlyAtTheEdgeOfTheCorridorDoesNotCount)
{
  // 0.5 is held exactly by a float: as far to the side as the radius of the robot.
  s_.add_points("base_link", {{1.0, 0.5, 0.0}, {1.5, -0.5, 0.0}, {-1.0, 0.5, 0.0}});
  EXPECT_TRUE(std::isinf(free_distance_along_x(s_.pts, s_.tf, 1, 0.5)));
  EXPECT_TRUE(std::isinf(free_distance_along_x(s_.pts, s_.tf, -1, 0.5)));

  // Just inside it, the robot barely grazes it: nearly all the way to it is free.
  const float inside = std::nextafter(0.5f, 0.0f);
  s_.pts.clear();
  s_.add_points("base_link", {{1.0, inside, 0.0}, {-1.0, -inside, 0.0}});
  const double ahead = free_distance_along_x(s_.pts, s_.tf, 1, 0.5);
  EXPECT_TRUE(std::isfinite(ahead));
  EXPECT_NEAR(ahead, 1.0, 1e-3);
  EXPECT_LT(ahead, 1.0);
  EXPECT_NEAR(free_distance_along_x(s_.pts, s_.tf, -1, 0.5), ahead, 1e-9);
  // A wider robot is stopped by it sooner.
  EXPECT_NEAR(free_distance_along_x(s_.pts, s_.tf, 1, 1.0), 1.0 - std::sqrt(0.75), 1e-6);
}

TEST_F(ObstacleProximityTest, APointBesideTheRobotIsNotInTheWayEitherWay)
{
  // Neither ahead nor behind: x = 0.
  s_.add_points("base_link", {{0.0, 0.1, 0.0}, {0.0, -0.2, 0.0}, {0.0, 0.0, 0.0}});
  EXPECT_TRUE(std::isinf(free_distance_along_x(s_.pts, s_.tf, 1, 0.3)));
  EXPECT_TRUE(std::isinf(free_distance_along_x(s_.pts, s_.tf, -1, 0.3)));
}

TEST_F(ObstacleProximityTest, APointAlreadyTouchingLeavesNoFreeDistance)
{
  s_.add_points("base_link", {{-0.2, 0.0, 0.0}});
  EXPECT_DOUBLE_EQ(free_distance_along_x(s_.pts, s_.tf, -1, 0.3), 0.0);
  EXPECT_TRUE(std::isinf(free_distance_along_x(s_.pts, s_.tf, 1, 0.3)));
}

TEST_F(ObstacleProximityTest, TouchingIsNoFreeDistanceWhereverThePointIsInsideTheRobot)
{
  struct Case
  {
    float x, y;
  };
  // Inside the disk of 0.5 m, on its rim, and off the axis; ahead and behind.
  for (const auto & c : {Case{0.5, 0.0}, Case{0.25, 0.0}, Case{0.001f, 0.0}, Case{0.3, 0.4},
      Case{0.1f, -0.45f}})
  {
    for (const int direction : {1, -1}) {
      s_.pts.clear();
      s_.add_points("base_link", {{direction * c.x, c.y, 0.0}});
      EXPECT_NEAR(free_distance_along_x(s_.pts, s_.tf, direction, 0.5), 0.0, 1e-6)
        << c.x << ", " << c.y << " towards " << direction;
      EXPECT_GE(free_distance_along_x(s_.pts, s_.tf, direction, 0.5), 0.0);
      EXPECT_TRUE(std::isinf(free_distance_along_x(s_.pts, s_.tf, -direction, 0.5)))
        << c.x << ", " << c.y << " away from " << direction;
    }
  }
  // Never negative, however deep inside.
  s_.pts.clear();
  s_.add_points("base_link", {{0.01f, 0.0, 0.0}});
  EXPECT_DOUBLE_EQ(free_distance_along_x(s_.pts, s_.tf, 1, 5.0), 0.0);
}

TEST_F(ObstacleProximityTest, TheNearestPointInTheWayCounts)
{
  s_.add_points("base_link", {{2.0, 0.0, 0.0}, {0.8, 0.1, 0.0}, {-0.5, 0.0, 0.0}});
  EXPECT_NEAR(free_distance_along_x(s_.pts, s_.tf, 1, 0.3), 0.8 - std::sqrt(0.08), 1e-6);
  EXPECT_NEAR(free_distance_along_x(s_.pts, s_.tf, -1, 0.3), 0.2, 1e-6);
}

TEST_F(ObstacleProximityTest, ANearerPointOffTheAxisMayLeaveMoreRoomThanOneOnIt)
{
  // The one at 0.9 m is nearly at the edge of the corridor: the robot gets closer to it.
  s_.add_points("base_link", {{1.0, 0.0, 0.0}, {0.9, 0.29, 0.0}});
  EXPECT_NEAR(free_distance_along_x(s_.pts, s_.tf, 1, 0.3), 0.7, 1e-6);
}

TEST_F(ObstacleProximityTest, WithoutPerceptionNothingIsClear)
{
  EXPECT_DOUBLE_EQ(free_distance_along_x(s_.pts, s_.tf, 1, 0.3), 0.0);
  EXPECT_DOUBLE_EQ(free_distance_along_x(s_.pts, s_.tf, -1, 0.3), 0.0);
}

TEST_F(ObstacleProximityTest, FreeDistanceIgnoresPointsOutsideTheHeightRange)
{
  s_.add_points("base_link", {{0.5, 0.0, 0.0}});  // Ground
  EXPECT_TRUE(std::isinf(free_distance_along_x(s_.pts, s_.tf, 1, 0.3, 0.1, 0.5)));
  EXPECT_NEAR(free_distance_along_x(s_.pts, s_.tf, 1, 0.3, 0.0, 0.5), 0.2, 1e-6);
}

// ---------------------------------------------------------------------------------------
// With the navigation state: every point perception in it, whatever its group

TEST_F(ObstacleProximityTest, ReturnsInfiniteDistanceWithNoPerceptions)
{
  easynav::NavState nav_state;
  const auto result = compute_nearest_obstacle(nav_state, s_.tf);
  EXPECT_FALSE(result.perceived);
  EXPECT_FALSE(std::isfinite(result.distance));
  EXPECT_DOUBLE_EQ(free_distance_along_x(nav_state, s_.tf, 1, 0.3), 0.0);
}

TEST_F(ObstacleProximityTest, ThePerceptionsOfTheNavigationStateAreThoseOfEverySensor)
{
  recovery_testing::TestState state;
  state.set_points("front", "base_link", {{3.0, 0.0, 0.0}, {1.0, 0.0, 0.0}});
  state.set_points("rear", "base_link", {{-0.6, 0.0, 0.0}});
  // In a group or not, a sensor counts.
  easynav::testing::Sensors(state.state()).group("lasers", {"rear"});
  const easynav::NavState view = state.state().view("recovery_node");

  const auto result = compute_nearest_obstacle(view, s_.tf);
  EXPECT_TRUE(result.perceived);
  EXPECT_NEAR(result.distance, 0.6, 1e-6);
  EXPECT_NEAR(std::abs(result.bearing), M_PI, 1e-6);
  EXPECT_NEAR(free_distance_along_x(view, s_.tf, 1, 0.3), 0.7, 1e-6);
  EXPECT_NEAR(free_distance_along_x(view, s_.tf, -1, 0.3), 0.3, 1e-6);
  EXPECT_NEAR(compute_nearest_obstacle(view, s_.tf, -0.1, 0.1).distance, 0.6, 1e-6);

  // A sensor without data any more is no perception: with none left, nothing is perceived.
  state.clear_points();
  const easynav::NavState later = state.state().view("recovery_node");
  EXPECT_FALSE(compute_nearest_obstacle(later, s_.tf).perceived);
  EXPECT_DOUBLE_EQ(free_distance_along_x(later, s_.tf, 1, 0.3), 0.0);
}
