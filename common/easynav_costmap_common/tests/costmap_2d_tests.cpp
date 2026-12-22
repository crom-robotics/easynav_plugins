// Copyright 2025 Intelligent Robotics Lab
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

#include <gtest/gtest.h>

#include <limits>
#include <stdexcept>

#include "easynav_costmap_common/cost_values.hpp"
#include "easynav_costmap_common/costmap_2d.hpp"
#include "easynav_common/Time.hpp"
#include "crom/nav_msgs/msg/occupancy_grid.hpp"

using easynav::Costmap2D;

class Costmap2DTest : public ::testing::Test
{
protected:
  void SetUp() override {}
  void TearDown() override {}
};

TEST_F(Costmap2DTest, BasicInitialization)
{
  Costmap2D map(5, 6, 0.2, -1.0, -2.0, 127);

  EXPECT_EQ(map.getSizeInCellsX(), 5u);
  EXPECT_EQ(map.getSizeInCellsY(), 6u);
  EXPECT_FLOAT_EQ(map.getResolution(), 0.2);
  EXPECT_FLOAT_EQ(map.getOriginX(), -1.0);
  EXPECT_FLOAT_EQ(map.getOriginY(), -2.0);

  for (unsigned int x = 0; x < 5; ++x) {
    for (unsigned int y = 0; y < 6; ++y) {
      EXPECT_EQ(map.getCost(x, y), 127u);
    }
  }
}

TEST_F(Costmap2DTest, SetAndGetCost)
{
  Costmap2D map(3, 3, 1.0, 0.0, 0.0, 0);

  map.setCost(1, 1, 255);
  EXPECT_EQ(map.getCost(1, 1), 255u);

  map.setCost(0, 2, 42);
  EXPECT_EQ(map.getCost(0, 2), 42u);
}

TEST_F(Costmap2DTest, WorldToMapAndMapToWorld)
{
  Costmap2D map(10, 10, 1.0, -5.0, -5.0, 0);

  unsigned int mx, my;
  EXPECT_TRUE(map.worldToMap(-4.6, -4.6, mx, my));
  EXPECT_EQ(mx, 0u);
  EXPECT_EQ(my, 0u);

  double wx, wy;
  map.mapToWorld(0, 0, wx, wy);
  EXPECT_NEAR(wx, -4.5, 1e-6);
  EXPECT_NEAR(wy, -4.5, 1e-6);
}

TEST_F(Costmap2DTest, OutOfBoundsDetection)
{
  Costmap2D map(5, 5, 1.0, 0.0, 0.0, 0);

  EXPECT_FALSE(map.inBounds(5, 0));
  EXPECT_FALSE(map.inBounds(0, 5));
  EXPECT_FALSE(map.inBounds(5, 5));
  EXPECT_TRUE(map.inBounds(4, 4));
}

TEST_F(Costmap2DTest, ClearMap)
{
  Costmap2D map(4, 4, 0.5, 0.0, 0.0, 100);

  map.setCost(2, 2, 250);
  map.resetMap(0, 0, 4, 4);  // clears to default value

  for (unsigned int x = 0; x < 4; ++x) {
    for (unsigned int y = 0; y < 4; ++y) {
      EXPECT_EQ(map.getCost(x, y), 100u);
    }
  }
}

TEST_F(Costmap2DTest, OccupancyGridConversion)
{
  Costmap2D map(4, 3, 0.2, -1.0, -0.6, 0);
  map.setCost(0, 0, 100);
  map.setCost(1, 1, 100);
  map.setCost(3, 2, 100);

  crom::nav_msgs::msg::OccupancyGrid grid;
  map.toOccupancyGridMsg(grid);

  EXPECT_EQ(grid.info.width, 4u);
  EXPECT_EQ(grid.info.height, 3u);
  EXPECT_NEAR(grid.info.resolution, 0.2, 1e-6);
  EXPECT_NEAR(grid.info.origin.position.x, -1.0, 1e-6);
  EXPECT_NEAR(grid.info.origin.position.y, -0.6, 1e-6);

  std::vector<int> expected_indices = {
    0 * 4 + 0,
    1 * 4 + 1,
    2 * 4 + 3
  };

  for (size_t i = 0; i < grid.data.size(); ++i) {
    bool expected = std::find(
      expected_indices.begin(),
      expected_indices.end(), i) != expected_indices.end();
    EXPECT_EQ(grid.data[i], expected ? 39 : 0);
  }
}

TEST_F(Costmap2DTest, OccupancyGridConversionPreservesSpecialCostValues)
{
  Costmap2D map(7, 1, 0.2, 0.0, 0.0, easynav::FREE_SPACE);
  map.setCost(1, 0, 1);
  map.setCost(2, 0, 128);
  map.setCost(3, 0, easynav::MAX_NON_OBSTACLE);
  map.setCost(4, 0, easynav::INSCRIBED_INFLATED_OBSTACLE);
  map.setCost(5, 0, easynav::LETHAL_OBSTACLE);
  map.setCost(6, 0, easynav::NO_INFORMATION);

  crom::nav_msgs::msg::OccupancyGrid grid;
  map.toOccupancyGridMsg(grid);

  EXPECT_EQ(grid.data[0], 0);
  EXPECT_EQ(grid.data[1], 1);
  EXPECT_EQ(grid.data[2], 50);
  EXPECT_EQ(grid.data[3], 98);
  EXPECT_EQ(grid.data[4], 99);
  EXPECT_EQ(grid.data[5], 100);
  EXPECT_EQ(grid.data[6], -1);
}

TEST_F(Costmap2DTest, TimestampFromOccupancyGridConstructor)
{
  crom::nav_msgs::msg::OccupancyGrid in;
  in.header.stamp.sec = 123;
  in.header.stamp.nanosec = 456u;

  in.info.width = 2u;
  in.info.height = 3u;
  in.info.resolution = 0.5;
  in.info.origin.position.x = 1.0;
  in.info.origin.position.y = -2.0;
  in.data.assign(in.info.width * in.info.height, 0);

  Costmap2D map(in);
  EXPECT_EQ(map.getLastModifiedStamp(), crom::Time::from_nanoseconds(123'000'000'456));

  crom::nav_msgs::msg::OccupancyGrid out;
  map.toOccupancyGridMsg(out);

  EXPECT_EQ(out.header.stamp.sec, in.header.stamp.sec);
  EXPECT_EQ(out.header.stamp.nanosec, in.header.stamp.nanosec);
}

TEST_F(Costmap2DTest, TimestampFromCopyConstructor)
{
  crom::nav_msgs::msg::OccupancyGrid in;
  in.header.stamp.sec = 10;
  in.header.stamp.nanosec = 20u;
  in.info.width = 1u;
  in.info.height = 1u;
  in.info.resolution = 1.0;
  in.info.origin.position.x = 0.0;
  in.info.origin.position.y = 0.0;
  in.data.assign(1u, 0);

  Costmap2D original(in);
  Costmap2D copy(original);

  EXPECT_EQ(copy.getLastModifiedStamp(), crom::Time::from_nanoseconds(10'000'000'020));

  crom::nav_msgs::msg::OccupancyGrid out;
  copy.toOccupancyGridMsg(out);
  EXPECT_EQ(out.header.stamp.sec, in.header.stamp.sec);
  EXPECT_EQ(out.header.stamp.nanosec, in.header.stamp.nanosec);
}

TEST_F(Costmap2DTest, TimestampUpdatedBySetCost)
{
  crom::nav_msgs::msg::OccupancyGrid in;
  in.header.stamp.sec = 7;
  in.header.stamp.nanosec = 8u;
  in.info.width = 3u;
  in.info.height = 3u;
  in.info.resolution = 1.0;
  in.info.origin.position.x = 0.0;
  in.info.origin.position.y = 0.0;
  in.data.assign(in.info.width * in.info.height, 0);

  Costmap2D map(in);
  // A change moves the stamp one nanosecond.
  const crom::Time expected = crom::Time::from_nanoseconds(7'000'000'009);

  map.setCost(1, 1, 100);
  EXPECT_EQ(map.getLastModifiedStamp(), expected);

  // Setting the same value should not change the stamp.
  map.setCost(1, 1, 100);
  EXPECT_EQ(map.getLastModifiedStamp(), expected);

  crom::nav_msgs::msg::OccupancyGrid out;
  map.toOccupancyGridMsg(out);
  EXPECT_EQ(easynav::to_time(out.header.stamp), expected);
}

// ─── Copies: what setting a map by value in the navigation state costs ──────────────────────

TEST_F(Costmap2DTest, ACopyOntoAMapOfTheSameSizeReusesItsCells)
{
  easynav::Costmap2D source(30, 20, 0.05, -1.0, 2.0, easynav::FREE_SPACE);
  source.setCost(3, 4, easynav::LETHAL_OBSTACLE);
  easynav::Costmap2D target(30, 20, 1.0, 0.0, 0.0, easynav::NO_INFORMATION);
  const unsigned char * const cells = target.getCharMap();

  for (int i = 0; i < 3; ++i) {
    source.setCost(5, 5, static_cast<unsigned char>(i + 1));
    target = source;
    EXPECT_EQ(target.getCharMap(), cells) << "no new cells, copy " << i;
    EXPECT_EQ(target.getCost(5, 5), i + 1);
  }
  EXPECT_EQ(target.getCost(3, 4), easynav::LETHAL_OBSTACLE);
  EXPECT_EQ(target.getCost(0, 0), easynav::FREE_SPACE);
  EXPECT_DOUBLE_EQ(target.getResolution(), 0.05);
  EXPECT_DOUBLE_EQ(target.getOriginX(), -1.0);
  EXPECT_DOUBLE_EQ(target.getOriginY(), 2.0);
  EXPECT_EQ(target.getDefaultValue(), easynav::FREE_SPACE);
  EXPECT_EQ(target.getLastModifiedStamp(), source.getLastModifiedStamp());

  // Its own cells: neither changes the other.
  target.setCost(0, 0, easynav::LETHAL_OBSTACLE);
  EXPECT_EQ(source.getCost(0, 0), easynav::FREE_SPACE);
  source.setCost(1, 1, easynav::LETHAL_OBSTACLE);
  EXPECT_EQ(target.getCost(1, 1), easynav::FREE_SPACE);
}

TEST_F(Costmap2DTest, ACopyOntoAMapOfAnotherSizeTakesTheSizeOfTheSource)
{
  easynav::Costmap2D source(8, 4, 0.5, 0.0, 0.0, easynav::FREE_SPACE);
  source.setCost(7, 3, easynav::LETHAL_OBSTACLE);

  // Same number of cells, another shape: not the same map.
  easynav::Costmap2D turned(4, 8, 0.5, 0.0, 0.0, easynav::NO_INFORMATION);
  turned = source;
  EXPECT_EQ(turned.getSizeInCellsX(), 8u);
  EXPECT_EQ(turned.getSizeInCellsY(), 4u);
  EXPECT_EQ(turned.getCost(7, 3), easynav::LETHAL_OBSTACLE);

  easynav::Costmap2D larger(100, 100, 0.5, 0.0, 0.0, easynav::NO_INFORMATION);
  larger = source;
  EXPECT_EQ(larger.getSizeInCellsX(), 8u);
  EXPECT_EQ(larger.getSizeInCellsY(), 4u);
  EXPECT_EQ(larger.getCost(7, 3), easynav::LETHAL_OBSTACLE);
  EXPECT_EQ(larger.getCost(0, 0), easynav::FREE_SPACE);

  // From no map at all, and back to none.
  easynav::Costmap2D none;
  easynav::Costmap2D from_none;
  from_none = source;
  EXPECT_EQ(from_none.getSizeInCellsX(), 8u);
  EXPECT_EQ(from_none.getCost(7, 3), easynav::LETHAL_OBSTACLE);
  from_none = none;
  EXPECT_EQ(from_none.getSizeInCellsX(), 0u);
  EXPECT_EQ(from_none.getSizeInCellsY(), 0u);
  from_none = none;
  EXPECT_EQ(from_none.getSizeInCellsX(), 0u);
  unsigned int mx, my;
  EXPECT_FALSE(from_none.worldToMap(0.0, 0.0, mx, my));
}

TEST_F(Costmap2DTest, AMapCopiedOntoItselfIsLeftAsItIs)
{
  easynav::Costmap2D map(5, 5, 0.1, 0.0, 0.0, easynav::FREE_SPACE);
  map.setCost(2, 2, easynav::LETHAL_OBSTACLE);
  const auto stamp = map.getLastModifiedStamp();
  const unsigned char * const cells = map.getCharMap();
  const easynav::Costmap2D & same = map;
  map = same;
  EXPECT_EQ(map.getCharMap(), cells);
  EXPECT_EQ(map.getCost(2, 2), easynav::LETHAL_OBSTACLE);
  EXPECT_EQ(map.getLastModifiedStamp(), stamp);
}
