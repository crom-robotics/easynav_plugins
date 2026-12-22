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
/// \brief The inflation filter's inscribed radius is the robot's ("robot_geometry"); its own
/// "inscribed_radius" is deprecated but still applies.

#include <cmath>
#include <limits>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "gtest/gtest.h"

#include "crom/crom.hpp"

#include "easynav_common/Cycles.hpp"
#include "easynav_common/RobotGeometry.hpp"
#include "easynav_common/testing/Domain.hpp"
#include "easynav_common/testing/LogCapture.hpp"
#include "easynav_common/types/NavState.hpp"
#include "easynav_costmap_common/cost_values.hpp"
#include "easynav_costmap_common/costmap_2d.hpp"
#include "easynav_costmap_maps_manager/filters/InflationFilter.hpp"

using easynav::testing::Parameters;

namespace
{

class TestInflationFilter : public easynav::InflationFilter
{
public:
  double inscribed_radius() const {return inscribed_radius_;}
  unsigned int cell_inflation_radius() const {return cell_inflation_radius_;}
};

}  // namespace

class CostmapInflationGeometryTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    registry()->set_geometry(easynav::RobotGeometry{});
  }

  void TearDown() override
  {
    registry()->set_geometry(easynav::RobotGeometry{});
  }

  static easynav::RobotGeometryRegistry * registry()
  {
    return easynav::RobotGeometryRegistry::getInstance();
  }

  static double inscribed_radius(const std::vector<std::string> & arguments)
  {
    crom::Component node("maps_manager_node", "/", arguments);
    TestInflationFilter filter;
    filter.initialize(node, "costmap.inflation");
    return filter.inscribed_radius();
  }

  static double inscribed_radius(const Parameters & overrides = Parameters())
  {
    return inscribed_radius(overrides.arguments());
  }

  easynav::testing::Domain domain_;
};

TEST_F(CostmapInflationGeometryTest, UsesTheRobotInscribedRadius)
{
  registry()->set_geometry({0.5, 0.4, 1.0}, {"radius", "inscribed_radius"});
  EXPECT_DOUBLE_EQ(inscribed_radius(), 0.4);
}

TEST_F(CostmapInflationGeometryTest, DefaultsToTheRobotGeometry)
{
  EXPECT_DOUBLE_EQ(inscribed_radius(), easynav::RobotGeometry{}.inscribed_radius);
}

TEST_F(CostmapInflationGeometryTest, DeprecatedInscribedRadiusStillApplies)
{
  EXPECT_DOUBLE_EQ(inscribed_radius(Parameters().set("costmap.inflation.inscribed_radius", 0.25)),
    0.25);
}

TEST_F(CostmapInflationGeometryTest, RobotGeometryTakesPrecedence)
{
  registry()->set_geometry({0.5, 0.4, 1.0}, {"radius", "inscribed_radius"});
  EXPECT_DOUBLE_EQ(inscribed_radius(Parameters().set("costmap.inflation.inscribed_radius", 0.25)),
    0.4);
}

TEST_F(CostmapInflationGeometryTest, OnlyTheRadiusConfiguredKeepsTheDeprecatedOne)
{
  // A robot_geometry.radius alone does not configure the inscribed radius.
  registry()->set_geometry({0.5, 0.5, 1.0}, {"radius"});
  EXPECT_DOUBLE_EQ(inscribed_radius(Parameters().set("costmap.inflation.inscribed_radius", 0.25)),
    0.25);
  EXPECT_DOUBLE_EQ(inscribed_radius(), 0.5);
}

TEST_F(CostmapInflationGeometryTest, LegacyParamsFileStillConfiguresIt)
{
  // A real parameter file from before robot_geometry (easynav_indoor_testcase).
  EXPECT_DOUBLE_EQ(
    inscribed_radius(
      {"test", "--ros-args", "--params-file",
        std::string(TEST_DATA_DIR) + "/legacy_costmap.rpp.params.yaml"}),
    0.25);
}

TEST_F(CostmapInflationGeometryTest, WarnsAboutTheDeprecatedInscribedRadius)
{
  {
    easynav::testing::LogCapture log;
    inscribed_radius(Parameters().set("costmap.inflation.inscribed_radius", 0.25));
    EXPECT_EQ(
      log.count(
        {"'costmap.inflation.inscribed_radius' is deprecated: configure",
          "system_node.robot_geometry.inscribed_radius"}), 1u);
  }
  {
    registry()->set_geometry({0.5, 0.4, 1.0}, {"inscribed_radius"});
    easynav::testing::LogCapture log;
    inscribed_radius(Parameters().set("costmap.inflation.inscribed_radius", 0.25));
    EXPECT_EQ(
      log.count(
        {"'costmap.inflation.inscribed_radius' is deprecated and ignored", "takes precedence"}),
      1u);
  }
  {
    easynav::testing::LogCapture log;
    inscribed_radius();
    EXPECT_EQ(log.count({"deprecated"}), 0u);
  }
}

namespace
{

// A filter on a free 4 x 4 m map (0.1 m cells, origin at 0, 0) that is its own base map.
struct InflationBench
{
  explicit InflationBench(const Parameters & parameters = Parameters())
  : node("maps_manager_node", "/", parameters.arguments()), tf(node.tf())
  {
    filter.initialize(node, "costmap.inflation");
    set_maps(easynav::Costmap2D(40, 40, 0.1, 0.0, 0.0, easynav::FREE_SPACE));
  }

  void set_maps(const easynav::Costmap2D & base)
  {
    this->base = base;
    map = base;
  }

  // Marks a cell of the dynamic map, as the obstacle filter does.
  void mark(unsigned int x, unsigned int y)
  {
    map.setCost(x, y, easynav::LETHAL_OBSTACLE);
  }

  // One update, with the maps and the bounds of the obstacles as they are.
  void update()
  {
    easynav::testing::in_cycles(
      node, [&](crom::Cycle & cycle) {
        const easynav::CycleInProgress in_progress(cycle);
        nav_state.begin_cycle();
        easynav::CostmapLayers layers{base, map, crom::Time(), std::nullopt};
        layers.obstacle_bounds = bounds;
        filter.internal_update(nav_state, tf, layers);
      });
  }

  unsigned char cost(unsigned int x, unsigned int y) const
  {
    return map.getCost(x, y);
  }

  crom::Component node;
  crom::Tf tf;
  TestInflationFilter filter;
  easynav::Costmap2D base;
  easynav::Costmap2D map;
  std::optional<easynav::ObstacleBounds> bounds;  // Unknown: the whole map.
  easynav::NavState state;
  easynav::NavState nav_state {state.view("maps_manager_node")};
};

}  // namespace

TEST_F(CostmapInflationGeometryTest, CostsFallOffWithTheDistanceToAnObstacle)
{
  registry()->set_geometry({0.2, 0.2, 1.0}, {"radius", "inscribed_radius"});
  InflationBench bench(Parameters().set("costmap.inflation.inflation_radius", 0.5));
  bench.mark(20, 20);
  bench.update();

  EXPECT_EQ(bench.cost(20, 20), easynav::LETHAL_OBSTACLE);
  // Within the inscribed radius (0.2 m, two cells): the robot would touch it.
  EXPECT_EQ(bench.cost(21, 20), easynav::INSCRIBED_INFLATED_OBSTACLE);
  EXPECT_EQ(bench.cost(20, 18), easynav::INSCRIBED_INFLATED_OBSTACLE);
  // Beyond it, less and less up to the inflation radius (0.5 m, five cells).
  EXPECT_LT(bench.cost(23, 20), easynav::INSCRIBED_INFLATED_OBSTACLE);
  EXPECT_GT(bench.cost(23, 20), bench.cost(24, 20));
  EXPECT_GT(bench.cost(24, 20), bench.cost(25, 20));
  EXPECT_GT(bench.cost(25, 20), easynav::FREE_SPACE);
  EXPECT_EQ(bench.cost(26, 20), easynav::FREE_SPACE);
  EXPECT_EQ(bench.cost(20, 27), easynav::FREE_SPACE);
  // The same in every direction.
  EXPECT_EQ(bench.cost(17, 20), bench.cost(23, 20));
  EXPECT_EQ(bench.cost(20, 17), bench.cost(20, 23));
}

TEST_F(CostmapInflationGeometryTest, ObstaclesAtTheEdgesOfTheMapAreInflatedInsideIt)
{
  InflationBench bench(Parameters().set("costmap.inflation.inflation_radius", 0.5));
  for (const auto & [x, y] : {std::pair{0u, 0u}, {39u, 0u}, {0u, 39u}, {39u, 39u}}) {
    bench.mark(x, y);
  }
  EXPECT_NO_THROW(bench.update());
  EXPECT_EQ(bench.cost(0, 0), easynav::LETHAL_OBSTACLE);
  EXPECT_EQ(bench.cost(39, 39), easynav::LETHAL_OBSTACLE);
  EXPECT_EQ(bench.cost(1, 0), easynav::INSCRIBED_INFLATED_OBSTACLE);
  EXPECT_EQ(bench.cost(38, 39), easynav::INSCRIBED_INFLATED_OBSTACLE);
  EXPECT_EQ(bench.cost(20, 20), easynav::FREE_SPACE);
}

TEST_F(CostmapInflationGeometryTest, TheBaseMapIsInflatedOnceAndAgainWhenItChanges)
{
  InflationBench bench(Parameters().set("costmap.inflation.inflation_radius", 0.5));
  easynav::Costmap2D base(40, 40, 0.1, 0.0, 0.0, easynav::FREE_SPACE);
  base.setCost(10, 10, easynav::LETHAL_OBSTACLE);
  bench.set_maps(base);
  bench.update();
  EXPECT_EQ(bench.cost(11, 10), easynav::INSCRIBED_INFLATED_OBSTACLE);

  // In the cycles that follow the dynamic map starts from the base map again.
  for (int i = 0; i < 3; ++i) {
    bench.map = base;
    bench.update();
    EXPECT_EQ(bench.cost(11, 10), easynav::INSCRIBED_INFLATED_OBSTACLE) << "cycle " << i;
    EXPECT_EQ(bench.cost(30, 30), easynav::FREE_SPACE) << "cycle " << i;
  }

  // Another base map: what the first one inflated is gone.
  easynav::Costmap2D other(40, 40, 0.1, 0.0, 0.0, easynav::FREE_SPACE);
  other.setCost(30, 30, easynav::LETHAL_OBSTACLE);
  other.setCost(30, 31, easynav::LETHAL_OBSTACLE);
  ASSERT_NE(other.getLastModifiedStamp(), base.getLastModifiedStamp());
  bench.set_maps(other);
  bench.update();
  EXPECT_EQ(bench.cost(11, 10), easynav::FREE_SPACE);
  EXPECT_EQ(bench.cost(31, 30), easynav::INSCRIBED_INFLATED_OBSTACLE);
}

TEST_F(CostmapInflationGeometryTest, ABaseMapOfAnotherSizeOrResolutionIsTakenAsItComes)
{
  InflationBench bench(Parameters().set("costmap.inflation.inflation_radius", 0.5));
  bench.mark(20, 20);
  bench.update();
  EXPECT_EQ(bench.filter.cell_inflation_radius(), 5u);

  // Bigger, with cells half the size: the radius is twice as many cells.
  easynav::Costmap2D bigger(100, 60, 0.05, -1.0, -1.0, easynav::FREE_SPACE);
  bigger.setCost(99, 59, easynav::LETHAL_OBSTACLE);
  bench.set_maps(bigger);
  EXPECT_NO_THROW(bench.update());
  EXPECT_EQ(bench.filter.cell_inflation_radius(), 10u);
  EXPECT_EQ(bench.cost(99, 59), easynav::LETHAL_OBSTACLE);
  EXPECT_GT(bench.cost(91, 59), easynav::FREE_SPACE);
  EXPECT_EQ(bench.cost(88, 59), easynav::FREE_SPACE);

  // And smaller again.
  easynav::Costmap2D smaller(5, 3, 0.1, 0.0, 0.0, easynav::FREE_SPACE);
  smaller.setCost(0, 0, easynav::LETHAL_OBSTACLE);
  bench.set_maps(smaller);
  EXPECT_NO_THROW(bench.update());
  EXPECT_EQ(bench.cost(0, 0), easynav::LETHAL_OBSTACLE);
  EXPECT_GT(bench.cost(4, 2), easynav::FREE_SPACE);
}

TEST_F(CostmapInflationGeometryTest, OnlyAroundTheBoundsOfTheObstaclesIsInflated)
{
  InflationBench bench(Parameters().set("costmap.inflation.inflation_radius", 0.5));
  bench.mark(10, 10);
  bench.mark(30, 30);
  // Whoever marked says where: only (10, 10) is inside.
  bench.bounds = easynav::ObstacleBounds{1.02, 1.02, 1.08, 1.08};
  bench.update();
  EXPECT_EQ(bench.cost(11, 10), easynav::INSCRIBED_INFLATED_OBSTACLE);
  EXPECT_EQ(bench.cost(31, 30), easynav::FREE_SPACE);
}

TEST_F(CostmapInflationGeometryTest, BoundsThatMakeNoSenseOrLeaveTheMapAreContained)
{
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  const std::vector<easynav::ObstacleBounds> all {
    {nan, nan, nan, nan}, {-inf, -inf, inf, inf}, {-1e300, -1e300, 1e300, 1e300},
    {3.0, 3.0, 1.0, 1.0}, {-50.0, -50.0, -40.0, -40.0}, {100.0, 100.0, 200.0, 200.0},
    {-1.0, 1.0, 1.5, 100.0}};
  for (std::size_t i = 0; i < all.size(); ++i) {
    InflationBench bench(Parameters().set("costmap.inflation.inflation_radius", 0.5));
    bench.mark(10, 10);
    bench.bounds = all[i];
    EXPECT_NO_THROW(bench.update()) << "bounds " << i;
    EXPECT_EQ(bench.cost(10, 10), easynav::LETHAL_OBSTACLE) << "bounds " << i;
    EXPECT_EQ(bench.cost(39, 0), easynav::FREE_SPACE) << "bounds " << i;
  }
}

TEST_F(CostmapInflationGeometryTest, NoObstaclesInAnUpdateMeansNothingNewToInflate)
{
  // The obstacle filter says where this update's obstacles are; none, nothing to do there.
  InflationBench bench;
  bench.mark(20, 20);
  bench.bounds = easynav::ObstacleBounds::none();
  bench.update();
  EXPECT_EQ(bench.cost(20, 20), easynav::LETHAL_OBSTACLE);
  EXPECT_EQ(bench.cost(21, 20), easynav::FREE_SPACE) << "not inflated: none were said";

  // Not said at all (no obstacle filter before it): the whole map, as always.
  bench.bounds.reset();
  bench.update();
  EXPECT_GT(bench.cost(21, 20), easynav::FREE_SPACE);
  EXPECT_LT(bench.cost(21, 20), easynav::LETHAL_OBSTACLE);
}

TEST_F(CostmapInflationGeometryTest, MapsWithoutCellsAreLeftAlone)
{
  InflationBench bench;
  bench.set_maps(easynav::Costmap2D());
  EXPECT_NO_THROW(bench.update());
  EXPECT_EQ(bench.map.getSizeInCellsX(), 0u);

  // The map arrives later.
  easynav::Costmap2D base(40, 40, 0.1, 0.0, 0.0, easynav::FREE_SPACE);
  base.setCost(10, 10, easynav::LETHAL_OBSTACLE);
  bench.set_maps(base);
  bench.update();
  EXPECT_EQ(bench.cost(11, 10), easynav::INSCRIBED_INFLATED_OBSTACLE);
}

TEST_F(CostmapInflationGeometryTest, ADynamicMapThatIsNotTheGridOfTheBaseMapIsStillInflated)
{
  InflationBench bench(Parameters().set("costmap.inflation.inflation_radius", 0.5));
  easynav::Costmap2D base(40, 40, 0.1, 0.0, 0.0, easynav::FREE_SPACE);
  base.setCost(5, 5, easynav::LETHAL_OBSTACLE);
  bench.base = base;
  bench.map = easynav::Costmap2D(80, 20, 0.1, 0.0, 0.0, easynav::FREE_SPACE);
  bench.mark(70, 10);

  easynav::testing::LogCapture log;
  EXPECT_NO_THROW(bench.update());
  EXPECT_NO_THROW(bench.update());
  EXPECT_EQ(bench.cost(71, 10), easynav::INSCRIBED_INFLATED_OBSTACLE);
  // The base map cannot be merged cell by cell: said, not guessed.
  EXPECT_EQ(bench.cost(5, 5), easynav::FREE_SPACE);
  EXPECT_EQ(log.count({"costmap.inflation", "are not the same grid"}), 1u);
}

TEST_F(CostmapInflationGeometryTest, ZeroInflationRadiusLeavesTheMapAsItIs)
{
  InflationBench bench(Parameters().set("costmap.inflation.inflation_radius", 0.0));
  bench.mark(20, 20);
  EXPECT_NO_THROW(bench.update());
  EXPECT_EQ(bench.cost(20, 20), easynav::LETHAL_OBSTACLE);
  EXPECT_EQ(bench.cost(21, 20), easynav::FREE_SPACE);
}

TEST_F(CostmapInflationGeometryTest, AnInflationRadiusOfTooManyCellsIsLimitedAndTold)
{
  // A kilometer in cells of 10 cm: the caches would not fit in memory.
  InflationBench bench(Parameters().set("costmap.inflation.inflation_radius", 1000.0));
  bench.mark(20, 20);
  easynav::testing::LogCapture log;
  EXPECT_NO_THROW(bench.update());
  EXPECT_EQ(
    bench.filter.cell_inflation_radius(), easynav::InflationFilter::kMaxCellInflationRadius);
  EXPECT_EQ(bench.cost(20, 20), easynav::LETHAL_OBSTACLE);
  // A meter away: free with any radius of this size of map.
  EXPECT_GT(bench.cost(10, 20), easynav::FREE_SPACE);
  EXPECT_EQ(log.count({"costmap.inflation", "limited to"}), 1u);
}

TEST_F(CostmapInflationGeometryTest, ParametersOutOfRangeAreRefused)
{
  for (const std::string name : {"inflation_radius", "cost_scaling_factor"}) {
    for (const std::string value : {"-0.1", ".nan", ".inf", "-.inf"}) {
      crom::Component node(
        "maps_manager_node", "/",
        {"test", "--ros-args", "-p", "costmap.inflation." + name + ":=" + value});
      easynav::InflationFilter filter;
      EXPECT_THROW(filter.initialize(node, "costmap.inflation"), std::runtime_error) <<
        name << " " << value;
    }
  }
}

TEST_F(CostmapInflationGeometryTest, ARobotGeometryThatMakesNoSenseIsRefused)
{
  registry()->set_geometry({0.5, -0.4, 1.0}, {"radius", "inscribed_radius"});
  crom::Component node("maps_manager_node", "/", Parameters().arguments());
  easynav::InflationFilter filter;
  EXPECT_THROW(filter.initialize(node, "costmap.inflation"), std::runtime_error);
}

TEST_F(CostmapInflationGeometryTest, AParameterOfAnotherKindIsRefused)
{
  crom::Component node(
    "maps_manager_node", "/",
    Parameters().set("costmap.inflation.inflation_radius", "wide").arguments());
  easynav::InflationFilter filter;
  EXPECT_THROW(filter.initialize(node, "costmap.inflation"), crom::Error);
}
