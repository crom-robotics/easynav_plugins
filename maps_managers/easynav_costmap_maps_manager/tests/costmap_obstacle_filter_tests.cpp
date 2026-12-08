// Copyright 2026 Intelligent Robotics Lab
//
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
/// \brief ObstacleFilter: "min_height" (points below it are floor hits and are not marked) and
/// "update_distance" (only the square around the robot updates the map).

#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <optional>
#include <utility>
#include <stdexcept>
#include <string>
#include <vector>

#include "gtest/gtest.h"

#include "crom/crom.hpp"

#include "easynav_common/TFInfo.hpp"
#include "easynav_common/testing/Domain.hpp"
#include "easynav_common/testing/LogCapture.hpp"
#include "easynav_common/types/NavState.hpp"
#include "easynav_costmap_common/costmap_2d.hpp"
#include "easynav_costmap_common/cost_values.hpp"
#include "easynav_costmap_maps_manager/filters/ObstacleFilter.hpp"
#include "easynav_sensors/types/PointPerception.hpp"
#include "nav_msgs/msg/odometry.hpp"

using easynav::testing::Parameters;

// What a localizer gives: the robot's pose on "/odometry/filtered".
class Localizer
{
public:
  Localizer()
  : node_("localizer_node", "/", easynav::testing::Parameters().arguments()),
    out_(node_.connect_out<nav_msgs::msg::Odometry>("/odometry/filtered"))
  {}

  void tell(const nav_msgs::msg::Odometry & pose) {out_.set(pose);}

private:
  crom::Component node_;
  crom::Out<nav_msgs::msg::Odometry> out_;
};

class CostmapObstacleFilterTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    easynav::set_tf_info(easynav::TFInfo{});
  }

  // One update of the filter, in a cycle of its component. Returns the time of that cycle.
  static std::int64_t update(
    crom::Component & node, crom::Tf & tf, easynav::ObstacleFilter & filter,
    easynav::NavState & nav_state)
  {
    std::int64_t now = 0;
    easynav::testing::in_cycles(
      node, [&](crom::Cycle & cycle) {
        now = cycle.now_ns();
        filter.update(cycle, tf, nav_state);
      });
    return now;
  }

  static easynav::PointPerception perception_of(
    const std::vector<pcl::PointXYZ> & points, const std::string & frame, std::int64_t stamp)
  {
    easynav::PointPerception perception;
    perception.frame_id = frame;
    perception.stamp = stamp;
    perception.valid = true;
    for (const auto & point : points) {
      perception.data.push_back(point);
    }
    return perception;
  }

  static bool is_marked(const easynav::Costmap2D & map, double x, double y)
  {
    unsigned int mx, my;
    EXPECT_TRUE(map.worldToMap(x, y, mx, my));
    return map.getCost(mx, my) == easynav::LETHAL_OBSTACLE;
  }

  static unsigned int marked_cells(const easynav::Costmap2D & map)
  {
    unsigned int count = 0;
    for (unsigned int i = 0; i < map.getSizeInCellsX(); ++i) {
      for (unsigned int j = 0; j < map.getSizeInCellsY(); ++j) {
        count += map.getCost(i, j) == easynav::LETHAL_OBSTACLE ? 1 : 0;
      }
    }
    return count;
  }

  // Runs the filter on a free 2 x 2 m map (0.1 m cells) with one point per given height,
  // each at its own (x, y): (0.25 + 0.5 i, 0.25 + 0.5 i). Returns whether each was marked.
  static std::vector<bool> marked(
    const std::vector<float> & heights, const Parameters & overrides = Parameters(),
    double * min_height = nullptr)
  {
    crom::Component node("maps_manager_node", "/", overrides.arguments());
    auto tf = node.tf();

    easynav::ObstacleFilter filter;
    filter.initialize(node, "costmap.obstacles");
    if (min_height) {
      *min_height = node.param("costmap.obstacles.min_height", 0.1).get();
    }

    easynav::NavState nav_state;
    nav_state.set("map", easynav::Costmap2D(20, 20, 0.1, 0.0, 0.0, easynav::FREE_SPACE));

    std::vector<pcl::PointXYZ> points;
    for (std::size_t i = 0; i < heights.size(); ++i) {
      const float xy = 0.25f + 0.5f * static_cast<float>(i);
      points.push_back(pcl::PointXYZ(xy, xy, heights[i]));
    }
    nav_state.set("scan", perception_of(points, "map", node.now_ns()));

    update(node, tf, filter, nav_state);

    const auto & map = nav_state.get<easynav::Costmap2D>("map");
    std::vector<bool> result;
    for (std::size_t i = 0; i < heights.size(); ++i) {
      const double xy = 0.25 + 0.5 * static_cast<double>(i);
      result.push_back(is_marked(map, xy, xy));
    }
    return result;
  }

  // Runs the filter on a free 40 x 40 m map (0.1 m cells, origin at -20, -20) with the given
  // points, and the robot at `robot` (no robot_pose if unset). Returns whether each was marked.
  static std::vector<bool> marked_around(
    const std::vector<pcl::PointXYZ> & points,
    std::optional<std::pair<double, double>> robot,
    const Parameters & overrides = Parameters(), double * update_distance = nullptr)
  {
    crom::Component node("maps_manager_around_node", "/", overrides.arguments());
    auto tf = node.tf();

    easynav::ObstacleFilter filter;
    filter.initialize(node, "costmap.obstacles");
    if (update_distance) {
      *update_distance = node.param("costmap.obstacles.update_distance", 5.0).get();
    }

    easynav::NavState nav_state;
    nav_state.set("map", easynav::Costmap2D(400, 400, 0.1, -20.0, -20.0, easynav::FREE_SPACE));
    std::optional<Localizer> localizer;
    if (robot) {
      localizer.emplace();
      nav_msgs::msg::Odometry pose;
      pose.header.frame_id = "map";
      pose.pose.pose.position.x = robot->first;
      pose.pose.pose.position.y = robot->second;
      pose.pose.pose.orientation.w = 1.0;
      localizer->tell(pose);
    }

    nav_state.set("scan", perception_of(points, "map", node.now_ns()));

    update(node, tf, filter, nav_state);

    const auto & map = nav_state.get<easynav::Costmap2D>("map");
    std::vector<bool> result;
    for (const auto & point : points) {
      result.push_back(is_marked(map, point.x, point.y));
    }
    return result;
  }

  easynav::testing::Domain domain_;
};

TEST_F(CostmapObstacleFilterTest, DefaultIgnoresPointsBelowTenCentimeters)
{
  double min_height = 0.0;
  const auto result = marked({0.05f, 0.08f, 0.20f}, {}, &min_height);
  EXPECT_DOUBLE_EQ(min_height, 0.1);
  EXPECT_EQ(result, (std::vector<bool>{false, false, true}));
}

TEST_F(CostmapObstacleFilterTest, LowerMinHeightKeepsALowLaser)
{
  // A laser 8 cm above the floor (e.g. TIAGo's base laser): kept with min_height 0.07
  double min_height = 0.0;
  const auto result = marked(
    {0.05f, 0.08f, 0.20f}, Parameters().set("costmap.obstacles.min_height", 0.07),
    &min_height);
  EXPECT_DOUBLE_EQ(min_height, 0.07);
  EXPECT_EQ(result, (std::vector<bool>{false, true, true}));
}

TEST_F(CostmapObstacleFilterTest, HigherMinHeightIgnoresMore)
{
  const auto result = marked(
    {0.05f, 0.08f, 0.20f}, Parameters().set("costmap.obstacles.min_height", 0.3));
  EXPECT_EQ(result, (std::vector<bool>{false, false, false}));
}

TEST_F(CostmapObstacleFilterTest, NegativeMinHeightKeepsEverything)
{
  // Points below the map plane (e.g. a ramp down): kept only when allowed explicitly
  const auto result = marked(
    {-0.2f, 0.0f, 0.08f}, Parameters().set("costmap.obstacles.min_height", -0.5));
  EXPECT_EQ(result, (std::vector<bool>{true, true, true}));
}


namespace
{

/// A point 0.3 m high, an obstacle for the default min_height.
pcl::PointXYZ P(float x, float y)
{
  return pcl::PointXYZ(x, y, 0.3f);
}

}  // namespace

TEST_F(CostmapObstacleFilterTest, ByDefaultOnlyTheFiveMetersAroundTheRobotUpdate)
{
  double update_distance = 0.0;
  // Robot at (2, 3): along x, along y, on the diagonal of the square, and outside it.
  const auto result = marked_around(
    {P(3.0f, 3.0f), P(6.9f, 3.0f), P(7.2f, 3.0f), P(2.0f, -1.9f), P(2.0f, -2.2f),
      P(6.5f, 7.5f), P(-2.5f, -1.5f), P(15.0f, 15.0f)},
    std::make_pair(2.0, 3.0), {}, &update_distance);
  EXPECT_DOUBLE_EQ(update_distance, 5.0);
  EXPECT_EQ(result, (std::vector<bool>{true, true, false, true, false, true, true, false}));
}

TEST_F(CostmapObstacleFilterTest, UpdateDistanceIsConfigurable)
{
  const std::vector<pcl::PointXYZ> points{P(0.5f, 0.0f), P(1.4f, 0.0f), P(1.6f, 0.0f),
    P(0.0f, -1.6f), P(12.0f, 0.0f)};
  EXPECT_EQ(
    marked_around(
      points, std::make_pair(0.0, 0.0),
      Parameters().set("costmap.obstacles.update_distance", 1.5)),
    (std::vector<bool>{true, true, false, false, false}));
  EXPECT_EQ(
    marked_around(
      points, std::make_pair(0.0, 0.0),
      Parameters().set("costmap.obstacles.update_distance", 15.0)),
    (std::vector<bool>{true, true, true, true, true}));
}

TEST_F(CostmapObstacleFilterTest, ZeroOrNegativeUpdateDistanceKeepsEveryPoint)
{
  const std::vector<pcl::PointXYZ> points{P(0.5f, 0.0f), P(12.0f, -15.0f)};
  for (const double distance : {0.0, -1.0}) {
    EXPECT_EQ(
      marked_around(
        points, std::make_pair(0.0, 0.0),
        Parameters().set("costmap.obstacles.update_distance", distance)),
      (std::vector<bool>{true, true})) << "update_distance " << distance;
  }
}

TEST_F(CostmapObstacleFilterTest, WithoutRobotPoseEveryPointUpdates)
{
  // No localization yet: nothing to center the square on.
  EXPECT_EQ(
    marked_around({P(0.5f, 0.0f), P(12.0f, -15.0f)}, std::nullopt),
    (std::vector<bool>{true, true}));
}

TEST_F(CostmapObstacleFilterTest, TheSquareMovesWithTheRobot)
{
  const std::vector<pcl::PointXYZ> points{P(-10.0f, -10.0f), P(10.0f, 10.0f)};
  EXPECT_EQ(
    marked_around(points, std::make_pair(-9.0, -11.0)), (std::vector<bool>{true, false}));
  EXPECT_EQ(
    marked_around(points, std::make_pair(12.0, 8.5)), (std::vector<bool>{false, true}));
}

TEST_F(CostmapObstacleFilterTest, MinHeightStillAppliesInsideTheSquare)
{
  // A floor hit next to the robot is not an obstacle.
  EXPECT_EQ(
    marked_around(
      {pcl::PointXYZ(1.0f, 0.0f, 0.05f), pcl::PointXYZ(-1.0f, 0.0f, 0.20f)},
      std::make_pair(0.0, 0.0)),
    (std::vector<bool>{false, true}));
}

namespace
{

// What the tests below need of a filter on a free 4 x 4 m map (0.1 m cells, origin at 0, 0).
struct FilterBench
{
  explicit FilterBench(const Parameters & parameters = Parameters())
  : node("maps_manager_bench_node", "/", parameters.arguments()), tf(node.tf())
  {
    filter.initialize(node, "costmap.obstacles");
    reset_map();
  }

  void reset_map()
  {
    nav_state.set("map", easynav::Costmap2D(40, 40, 0.1, 0.0, 0.0, easynav::FREE_SPACE));
  }

  const easynav::Costmap2D & map() const {return nav_state.get<easynav::Costmap2D>("map");}

  crom::Component node;
  crom::Tf tf;
  easynav::ObstacleFilter filter;
  easynav::NavState nav_state;
  Localizer localizer;
};

}  // namespace

TEST_F(CostmapObstacleFilterTest, APerceptionInASensorFrameIsMarkedWhereItsTransformSays)
{
  FilterBench bench;
  // The laser at (1.02, 0.52) looking along y: what it sees 0.5 m ahead is at (1.02, 1.02).
  ASSERT_TRUE(
    bench.tf.set_static("map", "laser", crom::Transform::from_xy_yaw(1.02, 0.52, M_PI / 2.0)));
  bench.nav_state.set(
    "scan", perception_of({pcl::PointXYZ(0.5f, 0.0f, 0.3f)}, "laser", bench.node.now_ns()));

  const std::int64_t now = update(bench.node, bench.tf, bench.filter, bench.nav_state);

  EXPECT_TRUE(is_marked(bench.map(), 1.02, 1.02));
  EXPECT_FALSE(is_marked(bench.map(), 0.5, 0.0));
  EXPECT_EQ(marked_cells(bench.map()), 1u);
  // A transform that holds at every instant has no stamp: the map is of this cycle.
  EXPECT_EQ(bench.nav_state.get<std::int64_t>("map_time"), now);
}

TEST_F(CostmapObstacleFilterTest, TheHeightIsTheOneInTheMapFrame)
{
  FilterBench bench;
  // A sensor 1 m high: what it sees 0.95 m below itself is a floor hit.
  crom::Transform high = crom::Transform::from_translation(1.0, 1.0, 1.0);
  ASSERT_TRUE(bench.tf.set_static("map", "camera", high));
  bench.nav_state.set(
    "scan", perception_of(
      {pcl::PointXYZ(0.52f, 0.02f, -0.95f), pcl::PointXYZ(1.02f, 0.02f, -0.5f)}, "camera",
      bench.node.now_ns()));

  update(bench.node, bench.tf, bench.filter, bench.nav_state);

  EXPECT_FALSE(is_marked(bench.map(), 1.52, 1.02));
  EXPECT_TRUE(is_marked(bench.map(), 2.02, 1.02));
}

TEST_F(CostmapObstacleFilterTest, AMovingTransformGivesItsStampToTheMap)
{
  FilterBench bench;
  const std::int64_t told = bench.node.now_ns() - 10'000'000;
  ASSERT_TRUE(bench.tf.set("map", "laser", told, crom::Transform::from_xy_yaw(1.02, 1.02, 0.0)));
  bench.nav_state.set(
    "scan", perception_of({pcl::PointXYZ(0.5f, 0.0f, 0.3f)}, "laser", bench.node.now_ns()));

  update(bench.node, bench.tf, bench.filter, bench.nav_state);

  EXPECT_TRUE(is_marked(bench.map(), 1.52, 1.02));
  EXPECT_EQ(bench.nav_state.get<std::int64_t>("map_time"), told);
}

TEST_F(CostmapObstacleFilterTest, WithoutItsTransformAPerceptionMarksNothingUntilItIsTold)
{
  FilterBench bench;
  bench.nav_state.set(
    "scan", perception_of({pcl::PointXYZ(0.5f, 0.0f, 0.3f)}, "laser", bench.node.now_ns()));

  for (int i = 0; i < 3; ++i) {
    const std::int64_t now = update(bench.node, bench.tf, bench.filter, bench.nav_state);
    EXPECT_EQ(marked_cells(bench.map()), 0u) << "cycle " << i;
    EXPECT_FALSE(bench.nav_state.has("map.obstacle_bounds"));
    EXPECT_EQ(bench.nav_state.get<std::int64_t>("map_time"), now);
  }

  ASSERT_TRUE(bench.tf.set_static("map", "laser", crom::Transform::from_xy_yaw(1.02, 1.02, 0.0)));
  update(bench.node, bench.tf, bench.filter, bench.nav_state);
  EXPECT_TRUE(is_marked(bench.map(), 1.52, 1.02));
  EXPECT_EQ(marked_cells(bench.map()), 1u);
}

TEST_F(CostmapObstacleFilterTest, PerceptionsOfSeveralSensorsAreFused)
{
  FilterBench bench;
  ASSERT_TRUE(bench.tf.set_static("map", "front", crom::Transform::from_xy_yaw(1.02, 1.02, 0.0)));
  ASSERT_TRUE(
    bench.tf.set_static("map", "back", crom::Transform::from_xy_yaw(3.02, 3.02, M_PI)));
  const auto stamp = bench.node.now_ns();
  bench.nav_state.set("front", perception_of({pcl::PointXYZ(0.5f, 0.0f, 0.3f)}, "front", stamp));
  bench.nav_state.set("back", perception_of({pcl::PointXYZ(0.5f, 0.0f, 0.3f)}, "back", stamp));
  bench.nav_state.set("here", perception_of({pcl::PointXYZ(0.52f, 3.52f, 0.3f)}, "map", stamp));
  // One whose transform nobody tells does not keep the others out.
  bench.nav_state.set("lost", perception_of({pcl::PointXYZ(0.5f, 0.0f, 0.3f)}, "nowhere", stamp));

  update(bench.node, bench.tf, bench.filter, bench.nav_state);

  EXPECT_TRUE(is_marked(bench.map(), 1.52, 1.02));
  EXPECT_TRUE(is_marked(bench.map(), 2.52, 3.02));
  EXPECT_TRUE(is_marked(bench.map(), 0.52, 3.52));
  EXPECT_EQ(marked_cells(bench.map()), 3u);
}

TEST_F(CostmapObstacleFilterTest, APerceptionThatIsNotValidMarksNothing)
{
  FilterBench bench;
  auto perception = perception_of({pcl::PointXYZ(1.02f, 1.02f, 0.3f)}, "map", 0);
  perception.valid = false;
  bench.nav_state.set("scan", perception);
  bench.nav_state.set("empty", perception_of({}, "map", bench.node.now_ns()));

  EXPECT_NO_THROW(update(bench.node, bench.tf, bench.filter, bench.nav_state));
  EXPECT_EQ(marked_cells(bench.map()), 0u);
  EXPECT_FALSE(bench.nav_state.has("map.obstacle_bounds"));
}

TEST_F(CostmapObstacleFilterTest, PointsThatAreNowhereOrOutsideTheMapAreLeftOut)
{
  const float nan = std::numeric_limits<float>::quiet_NaN();
  const float inf = std::numeric_limits<float>::infinity();
  // With and without the square around the robot: both ways of going through the points.
  for (const double distance : {5.0, 0.0}) {
    FilterBench bench(Parameters().set("costmap.obstacles.update_distance", distance));
    nav_msgs::msg::Odometry pose;
    pose.pose.pose.position.x = 2.0;
    pose.pose.pose.position.y = 2.0;
    bench.localizer.tell(pose);
    bench.nav_state.set(
      "scan", perception_of(
        {pcl::PointXYZ(nan, 1.0f, 0.3f), pcl::PointXYZ(1.0f, nan, 0.3f),
          pcl::PointXYZ(inf, 1.0f, 0.3f), pcl::PointXYZ(1.0f, -inf, 0.3f),
          pcl::PointXYZ(1.0f, 1.0f, nan), pcl::PointXYZ(1e30f, 1.0f, 0.3f),
          pcl::PointXYZ(-1e30f, -1e30f, 0.3f), pcl::PointXYZ(-0.05f, 1.0f, 0.3f),
          pcl::PointXYZ(4.05f, 1.0f, 0.3f), pcl::PointXYZ(1.0f, 4.05f, 0.3f),
          pcl::PointXYZ(2.52f, 2.52f, 0.3f)},
        "map", bench.node.now_ns()));

    EXPECT_NO_THROW(update(bench.node, bench.tf, bench.filter, bench.nav_state));
    EXPECT_TRUE(is_marked(bench.map(), 2.52, 2.52)) << "update_distance " << distance;
    EXPECT_EQ(marked_cells(bench.map()), 1u) << "update_distance " << distance;

    // The bounds are of points that are somewhere.
    ASSERT_TRUE(bench.nav_state.has("map.obstacle_bounds"));
    const auto & bounds = bench.nav_state.get<easynav::ObstacleBounds>("map.obstacle_bounds");
    for (const double bound : {bounds.min_x, bounds.min_y, bounds.max_x, bounds.max_y}) {
      EXPECT_TRUE(std::isfinite(bound)) << "update_distance " << distance;
    }
    EXPECT_LE(bounds.min_x, bounds.max_x);
    EXPECT_LE(bounds.min_y, bounds.max_y);
  }
}

TEST_F(CostmapObstacleFilterTest, TheBoundsAreThoseOfThePointsThatUpdate)
{
  FilterBench bench;
  bench.nav_state.set(
    "scan", perception_of(
      {pcl::PointXYZ(1.02f, 2.52f, 0.3f), pcl::PointXYZ(3.02f, 0.52f, 0.3f),
        pcl::PointXYZ(2.02f, 2.02f, 0.3f), pcl::PointXYZ(2.02f, 2.02f, 0.01f)},
      "map", bench.node.now_ns()));

  update(bench.node, bench.tf, bench.filter, bench.nav_state);

  ASSERT_TRUE(bench.nav_state.has("map.obstacle_bounds"));
  const auto & bounds = bench.nav_state.get<easynav::ObstacleBounds>("map.obstacle_bounds");
  // Of the voxels the points fall in: within one cell of the points.
  EXPECT_NEAR(bounds.min_x, 1.02, 0.1);
  EXPECT_NEAR(bounds.max_x, 3.02, 0.1);
  EXPECT_NEAR(bounds.min_y, 0.52, 0.1);
  EXPECT_NEAR(bounds.max_y, 2.52, 0.1);
  EXPECT_EQ(marked_cells(bench.map()), 3u);
}

TEST_F(CostmapObstacleFilterTest, ARobotThatIsNowhereHasNoSquareAroundIt)
{
  FilterBench bench;
  nav_msgs::msg::Odometry pose;
  pose.pose.pose.position.x = std::numeric_limits<double>::quiet_NaN();
  pose.pose.pose.position.y = std::numeric_limits<double>::infinity();
  bench.localizer.tell(pose);
  bench.nav_state.set(
    "scan", perception_of(
      {pcl::PointXYZ(0.52f, 0.52f, 0.3f), pcl::PointXYZ(3.52f, 3.52f, 0.3f)}, "map",
      bench.node.now_ns()));

  EXPECT_NO_THROW(update(bench.node, bench.tf, bench.filter, bench.nav_state));
  EXPECT_EQ(marked_cells(bench.map()), 2u);
}

TEST_F(CostmapObstacleFilterTest, WithoutPerceptionsTheMapIsLeftAloneAndItIsToldOnce)
{
  FilterBench bench;
  easynav::testing::LogCapture log;
  for (int i = 0; i < 3; ++i) {
    EXPECT_NO_THROW(update(bench.node, bench.tf, bench.filter, bench.nav_state));
  }
  EXPECT_EQ(marked_cells(bench.map()), 0u);
  EXPECT_FALSE(bench.nav_state.has("map_time"));
  EXPECT_FALSE(bench.nav_state.has("map.obstacle_bounds"));
  // Three cycles in a row, a millisecond apart: one warning.
  EXPECT_EQ(log.count({"costmap.obstacles", "There are no points perceptions"}), 1u);
}

TEST_F(CostmapObstacleFilterTest, WithoutAMapNothingIsDoneAndItIsToldOnce)
{
  crom::Component node("maps_manager_node", "/", Parameters().arguments());
  auto tf = node.tf();
  easynav::ObstacleFilter filter;
  filter.initialize(node, "costmap.obstacles");
  easynav::NavState nav_state;
  nav_state.set("scan", perception_of({pcl::PointXYZ(1.0f, 1.0f, 0.3f)}, "map", node.now_ns()));

  easynav::testing::LogCapture log;
  for (int i = 0; i < 3; ++i) {
    EXPECT_NO_THROW(update(node, tf, filter, nav_state));
  }
  EXPECT_FALSE(nav_state.has("map"));
  EXPECT_FALSE(nav_state.has("map_time"));
  EXPECT_EQ(log.count({"costmap.obstacles", "There is no map in NavState"}), 1u);
}

TEST_F(CostmapObstacleFilterTest, AMapWithoutCellsIsLeftAlone)
{
  FilterBench bench;
  bench.nav_state.set("map", easynav::Costmap2D());
  bench.nav_state.set(
    "scan", perception_of({pcl::PointXYZ(1.0f, 1.0f, 0.3f)}, "map", bench.node.now_ns()));

  EXPECT_NO_THROW(update(bench.node, bench.tf, bench.filter, bench.nav_state));
  EXPECT_EQ(bench.map().getSizeInCellsX(), 0u);
  EXPECT_FALSE(bench.nav_state.has("map.obstacle_bounds"));
}

TEST_F(CostmapObstacleFilterTest, EveryCycleMarksWhatIsSeenThen)
{
  // The filter keeps nothing between cycles: the maps manager gives it a map to mark.
  FilterBench bench;
  for (int i = 0; i < 5; ++i) {
    bench.reset_map();
    const float x = 0.52f + 0.5f * static_cast<float>(i);
    bench.nav_state.set(
      "scan", perception_of({pcl::PointXYZ(x, 1.02f, 0.3f)}, "map", bench.node.now_ns()));
    update(bench.node, bench.tf, bench.filter, bench.nav_state);
    EXPECT_TRUE(is_marked(bench.map(), x, 1.02)) << "cycle " << i;
    EXPECT_EQ(marked_cells(bench.map()), 1u) << "cycle " << i;
  }
}

TEST_F(CostmapObstacleFilterTest, AParameterThatIsNotANumberIsRefused)
{
  for (const std::string name : {"min_height", "update_distance"}) {
    crom::Component node(
      "maps_manager_node", "/",
      {"test", "--ros-args", "-p", "costmap.obstacles." + name + ":=.nan"});
    easynav::ObstacleFilter filter;
    EXPECT_THROW(filter.initialize(node, "costmap.obstacles"), std::runtime_error) << name;
  }
}

TEST_F(CostmapObstacleFilterTest, AParameterOfAnotherKindIsRefused)
{
  crom::Component node(
    "maps_manager_node", "/", Parameters().set("costmap.obstacles.min_height", "low").arguments());
  easynav::ObstacleFilter filter;
  EXPECT_THROW(filter.initialize(node, "costmap.obstacles"), crom::Error);
}

TEST_F(CostmapObstacleFilterTest, AFilterThatWasNotInitializedSaysSo)
{
  crom::Component node("maps_manager_node", "/", Parameters().arguments());
  auto tf = node.tf();
  easynav::ObstacleFilter filter;
  easynav::NavState nav_state;
  // Nothing to warn with: an exception its maps manager contains, not a crash.
  easynav::testing::in_cycles(
    node, [&](crom::Cycle & cycle) {
      EXPECT_THROW(filter.update(cycle, tf, nav_state), std::runtime_error);
    });
}
