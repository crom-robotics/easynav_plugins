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
#include "easynav_interfaces/msg/costmap.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"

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

  nav_msgs::msg::OccupancyGrid grid;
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

  nav_msgs::msg::OccupancyGrid grid;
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
  nav_msgs::msg::OccupancyGrid in;
  in.header.stamp.sec = 123;
  in.header.stamp.nanosec = 456u;

  in.info.width = 2u;
  in.info.height = 3u;
  in.info.resolution = 0.5;
  in.info.origin.position.x = 1.0;
  in.info.origin.position.y = -2.0;
  in.data.assign(in.info.width * in.info.height, 0);

  Costmap2D map(in);
  const int64_t expected_ns = 123LL * 1000000000LL + 456LL;
  EXPECT_EQ(map.getLastModifiedStamp(), expected_ns);

  nav_msgs::msg::OccupancyGrid out;
  map.toOccupancyGridMsg(out);

  EXPECT_EQ(out.header.stamp.sec, in.header.stamp.sec);
  EXPECT_EQ(out.header.stamp.nanosec, in.header.stamp.nanosec);
}

TEST_F(Costmap2DTest, TimestampFromCopyConstructor)
{
  nav_msgs::msg::OccupancyGrid in;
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

  const int64_t expected_ns = 10LL * 1000000000LL + 20LL;
  EXPECT_EQ(copy.getLastModifiedStamp(), expected_ns);

  nav_msgs::msg::OccupancyGrid out;
  copy.toOccupancyGridMsg(out);
  EXPECT_EQ(out.header.stamp.sec, in.header.stamp.sec);
  EXPECT_EQ(out.header.stamp.nanosec, in.header.stamp.nanosec);
}

TEST_F(Costmap2DTest, TimestampUpdatedBySetCost)
{
  nav_msgs::msg::OccupancyGrid in;
  in.header.stamp.sec = 7;
  in.header.stamp.nanosec = 8u;
  in.info.width = 3u;
  in.info.height = 3u;
  in.info.resolution = 1.0;
  in.info.origin.position.x = 0.0;
  in.info.origin.position.y = 0.0;
  in.data.assign(in.info.width * in.info.height, 0);

  Costmap2D map(in);
  const int64_t expected_ns = 7LL * 1000000000LL + 8LL;

  map.setCost(1, 1, 100);
  EXPECT_EQ(map.getLastModifiedStamp(), expected_ns + 1);

  // Setting the same value should not change the stamp.
  map.setCost(1, 1, 100);
  EXPECT_EQ(map.getLastModifiedStamp(), expected_ns + 1);

  nav_msgs::msg::OccupancyGrid out;
  map.toOccupancyGridMsg(out);

  const int64_t out_ns =
    static_cast<int64_t>(out.header.stamp.sec) * 1000000000LL +
    static_cast<int64_t>(out.header.stamp.nanosec);
  EXPECT_EQ(out_ns, expected_ns + 1);
}

// ─── The costmap as a message, with its exact costs ─────────────────────────────────────────

TEST_F(Costmap2DTest, EveryCostSurvivesTheTripThroughAMessage)
{
  // All 256 values, OccupancyGrid would keep 100 of them.
  easynav::Costmap2D map(16, 16, 0.25, -1.5, 2.0);
  for (unsigned int i = 0; i < 256; ++i) {
    map.setCost(i % 16, i / 16, static_cast<unsigned char>(i));
  }
  map.touch();
  easynav_interfaces::msg::Costmap msg;
  map.toCostmapMsg(msg);
  EXPECT_EQ(msg.width, 16u);
  EXPECT_EQ(msg.height, 16u);
  EXPECT_DOUBLE_EQ(msg.resolution, 0.25);
  EXPECT_DOUBLE_EQ(msg.origin.position.x, -1.5);
  EXPECT_DOUBLE_EQ(msg.origin.position.y, 2.0);
  EXPECT_DOUBLE_EQ(msg.origin.orientation.w, 1.0);
  EXPECT_EQ(easynav::to_ns(msg.header.stamp), map.getLastModifiedStamp());
  ASSERT_EQ(msg.data.size(), 256u);

  const easynav::Costmap2D back(msg);
  EXPECT_EQ(back.getSizeInCellsX(), 16u);
  EXPECT_EQ(back.getSizeInCellsY(), 16u);
  EXPECT_DOUBLE_EQ(back.getResolution(), 0.25);
  EXPECT_DOUBLE_EQ(back.getOriginX(), -1.5);
  EXPECT_DOUBLE_EQ(back.getOriginY(), 2.0);
  EXPECT_EQ(back.getLastModifiedStamp(), map.getLastModifiedStamp());
  for (unsigned int i = 0; i < 256; ++i) {
    EXPECT_EQ(back.getCost(i % 16, i / 16), i) << "cell " << i;
  }
  // The same world to cell, as the planner needs.
  unsigned int mx, my;
  ASSERT_TRUE(back.worldToMap(-1.5 + 0.25 * 3.5, 2.0 + 0.25 * 7.5, mx, my));
  EXPECT_EQ(mx, 3u);
  EXPECT_EQ(my, 7u);
}

TEST_F(Costmap2DTest, AMessageThatIsNoCostmapIsRefused)
{
  easynav::Costmap2D map(4, 3, 0.1, 0.0, 0.0);
  easynav_interfaces::msg::Costmap good;
  map.toCostmapMsg(good);
  EXPECT_NO_THROW(easynav::Costmap2D{good});

  auto fewer = good;
  fewer.data.pop_back();
  EXPECT_THROW(easynav::Costmap2D{fewer}, std::invalid_argument);
  auto more = good;
  more.data.push_back(0);
  EXPECT_THROW(easynav::Costmap2D{more}, std::invalid_argument);
  auto wider = good;
  wider.width = 5;
  EXPECT_THROW(easynav::Costmap2D{wider}, std::invalid_argument);
  // Sizes that overflow 32 bits when multiplied are not a small map either.
  auto huge = good;
  huge.width = 65536;
  huge.height = 65536;
  EXPECT_THROW(easynav::Costmap2D{huge}, std::invalid_argument);

  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  for (const double resolution : {0.0, -0.1, nan, inf}) {
    auto bad = good;
    bad.resolution = resolution;
    EXPECT_THROW(easynav::Costmap2D{bad}, std::invalid_argument) << resolution;
  }
  for (const double origin : {nan, inf, -inf}) {
    auto bad_x = good;
    bad_x.origin.position.x = origin;
    EXPECT_THROW(easynav::Costmap2D{bad_x}, std::invalid_argument) << origin;
    auto bad_y = good;
    bad_y.origin.position.y = origin;
    EXPECT_THROW(easynav::Costmap2D{bad_y}, std::invalid_argument) << origin;
  }
}

TEST_F(Costmap2DTest, AnEmptyCostmapIsAMessageAndBack)
{
  easynav_interfaces::msg::Costmap empty;
  empty.resolution = 0.05;
  const easynav::Costmap2D map(empty);
  EXPECT_EQ(map.getSizeInCellsX(), 0u);
  EXPECT_EQ(map.getSizeInCellsY(), 0u);
  easynav_interfaces::msg::Costmap again;
  map.toCostmapMsg(again);
  EXPECT_TRUE(again.data.empty());

  // No map at all (a default costmap, resolution 0): said, and taken, as no cells.
  easynav_interfaces::msg::Costmap none;
  easynav::Costmap2D().toCostmapMsg(none);
  EXPECT_EQ(none.width, 0u);
  EXPECT_DOUBLE_EQ(none.resolution, 0.0);
  const easynav::Costmap2D taken(none);
  EXPECT_EQ(taken.getSizeInCellsX(), 0u);
  unsigned int mx, my;
  EXPECT_FALSE(taken.worldToMap(0.0, 0.0, mx, my)) << "nowhere to plan";
  // Whatever its resolution and origin say: there is nothing to place.
  none.resolution = std::numeric_limits<double>::quiet_NaN();
  none.origin.position.x = std::numeric_limits<double>::infinity();
  EXPECT_NO_THROW(easynav::Costmap2D{none});
  // A row with no columns is no cells either; cells with no row count are not.
  none.width = 5;
  EXPECT_NO_THROW(easynav::Costmap2D{none});
  none.data.assign(5, 0);
  EXPECT_THROW(easynav::Costmap2D{none}, std::invalid_argument);
}

TEST_F(Costmap2DTest, TheCostmapMadeFromAMessageIsItsOwn)
{
  easynav::Costmap2D map(3, 3, 1.0, 0.0, 0.0, easynav::FREE_SPACE);
  easynav_interfaces::msg::Costmap msg;
  map.toCostmapMsg(msg);
  easynav::Costmap2D copy(msg);
  msg.data[4] = easynav::LETHAL_OBSTACLE;
  EXPECT_EQ(copy.getCost(1, 1), easynav::FREE_SPACE);
  copy.setCost(0, 0, easynav::LETHAL_OBSTACLE);
  EXPECT_EQ(msg.data[0], easynav::FREE_SPACE);
  // And a copy of it, as any costmap.
  const easynav::Costmap2D copied = copy;
  EXPECT_EQ(copied.getCost(0, 0), easynav::LETHAL_OBSTACLE);
}
