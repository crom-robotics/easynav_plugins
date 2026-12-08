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
/// \brief AMCLLocalizer "min_height": points below it are floor hits, not used to correct.
/// And what the correction does when it has nothing to correct with.

#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "gtest/gtest.h"

#include "easynav_sensors/testing/Sensors.hpp"
#include "easynav_common/TFInfo.hpp"
#include "easynav_common/testing/LogCapture.hpp"
#include "easynav_common/types/NavState.hpp"
#include "easynav_sensors/types/PointPerception.hpp"
#include "easynav_costmap_localizer/AMCLLocalizer.hpp"
#include "easynav_costmap_common/costmap_2d.hpp"

#include "localizer_test_utils.hpp"

using easynav::testing::LogCapture;
using easynav::testing::Parameters;

class CostmapAMCLMinHeightTest : public localizer_testing::LocalizerTest
{
protected:
  // Corrects once with points at the given heights (robot footprint frame, 1 m ahead) and
  // returns whether the localizer found no points to correct with. min_height < 0: default.
  bool no_points_to_correct(
    const std::vector<float> & heights, double min_height_param, double * min_height = nullptr)
  {
    Parameters parameters;
    if (min_height_param >= 0.0) {
      parameters.set("test_localizer.min_height", min_height_param);
    }
    auto localizer = make(parameters, "test_localizer");
    if (min_height) {
      *min_height = localizer->min_height();
    }

    easynav::NavState nav_state;
    easynav::Costmap2D map(80, 80, 0.05, -2.0, -2.0);
    map_server_.tell(map);

    easynav::PointPerception perception;
    perception.frame_id = easynav::get_tf_info().robot_footprint_frame;
    perception.stamp = node_->now_ns();
    perception.valid = true;
    for (std::size_t i = 0; i < heights.size(); ++i) {
      perception.data.push_back(pcl::PointXYZ(1.0f, 0.2f * static_cast<float>(i), heights[i]));
    }
    sensors_.tell("scan", perception);

    LogCapture log;
    localizer->correct(nav_state);
    return log.count({"No points to correct"}) > 0;
  }
};

TEST_F(CostmapAMCLMinHeightTest, DefaultIgnoresPointsBelowTenCentimeters)
{
  double min_height = 0.0;
  EXPECT_TRUE(no_points_to_correct({0.08f}, -1.0, &min_height));
  EXPECT_DOUBLE_EQ(min_height, 0.1);
  EXPECT_FALSE(no_points_to_correct({0.08f, 0.2f}, -1.0));
}

TEST_F(CostmapAMCLMinHeightTest, LowerMinHeightUsesALowLaser)
{
  // A laser 8 cm above the floor (e.g. TIAGo's base laser) corrects with min_height 0.07
  double min_height = 0.0;
  EXPECT_FALSE(no_points_to_correct({0.08f}, 0.07, &min_height));
  EXPECT_DOUBLE_EQ(min_height, 0.07);
}

TEST_F(CostmapAMCLMinHeightTest, PointsBelowMinHeightAreStillIgnored)
{
  EXPECT_TRUE(no_points_to_correct({0.05f}, 0.07));
  EXPECT_TRUE(no_points_to_correct({0.2f}, 0.3));
}

TEST_F(CostmapAMCLMinHeightTest, WithoutPerceptionsNothingIsCorrectedAndItIsSaidOnce)
{
  auto localizer = make();
  easynav::NavState nav_state;
  map_server_.tell(easynav::Costmap2D(80, 80, 0.05, -2.0, -2.0));
  LogCapture log;
  for (int i = 0; i < 20; ++i) {
    localizer->correct(nav_state);
  }
  EXPECT_EQ(log.count({"There are no points perceptions"}), 1u) << "not in every cycle";
  EXPECT_FALSE(localizer->quality_.has_data());
  for (const auto & p : localizer->particles_) {
    EXPECT_EQ(p.possible_hits, 0);
  }
}

TEST_F(CostmapAMCLMinHeightTest, WithoutMapNothingIsCorrected)
{
  auto localizer = make();
  easynav::NavState nav_state;
  sensors_.tell("scan", wall_ahead());
  LogCapture log;
  for (int i = 0; i < 20; ++i) {
    localizer->correct(nav_state);
  }
  EXPECT_EQ(log.count({"There is no map on /map yet"}), 1u);
  EXPECT_FALSE(localizer->quality_.has_data());
}

TEST_F(CostmapAMCLMinHeightTest, AMapOnMapThatMakesNoSenseIsNotTakenAndTheOneThereWasIsKept)
{
  auto localizer = make();
  easynav::NavState nav_state;
  sensors_.tell("scan", wall_ahead());
  map_server_.tell(easynav::Costmap2D(80, 80, 0.05, -2.0, -2.0));
  localizer->correct(nav_state);
  ASSERT_TRUE(localizer->quality_.has_data()) << "the map is taken";

  // Fewer cells than its size says, a resolution that is no length, an origin nowhere.
  std::vector<nav_msgs::msg::OccupancyGrid> nonsense(3);
  for (auto & grid : nonsense) {
    easynav::Costmap2D(10, 10, 0.05, 0.0, 0.0).toOccupancyGridMsg(grid);
    grid.header.frame_id = "map";
  }
  nonsense[0].data.pop_back();
  nonsense[1].info.resolution = -0.05f;
  nonsense[2].info.origin.position.x = std::numeric_limits<double>::quiet_NaN();
  for (const auto & grid : nonsense) {
    map_server_.tell(grid);
    LogCapture log;
    localizer->quality_ = decltype(localizer->quality_)();
    EXPECT_NO_THROW(localizer->correct(nav_state));
    EXPECT_LE(log.count({"A map on /map that makes no sense", "the one there was is kept"}), 1u);
    EXPECT_EQ(log.count({"There is no map on /map yet"}), 0u);
    EXPECT_TRUE(localizer->quality_.has_data()) << "still corrected with the 80 x 80 one";
  }
}

TEST_F(CostmapAMCLMinHeightTest, AnEmptyMapCorrectsNothing)
{
  auto localizer = make();
  easynav::NavState nav_state;
  sensors_.tell("scan", wall_ahead());
  map_server_.tell(easynav::Costmap2D());
  LogCapture log;
  localizer->correct(nav_state);
  EXPECT_EQ(log.count({"The map on /map is empty"}), 1u);
  EXPECT_FALSE(localizer->quality_.has_data());
  // Nor does a whole update with it, reseed included
  update(nav_state, 3);
  for (const auto & p : localizer->particles_) {
    ASSERT_TRUE(p.pose.matrix().allFinite());
    ASSERT_TRUE(std::isfinite(p.weight));
  }
}

TEST_F(CostmapAMCLMinHeightTest, AnEmptyOrInvalidPerceptionGivesNoPoints)
{
  auto localizer = make();
  easynav::NavState nav_state;
  map_server_.tell(easynav::Costmap2D(80, 80, 0.05, -2.0, -2.0));
  easynav::PointPerception perception;
  perception.frame_id = easynav::get_tf_info().robot_footprint_frame;
  perception.valid = true;
  sensors_.tell("scan", perception);
  {
    LogCapture log;
    localizer->correct(nav_state);
    EXPECT_EQ(log.count({"No points to correct"}), 1u);
  }
  EXPECT_FALSE(localizer->quality_.has_data());
}

TEST_F(CostmapAMCLMinHeightTest, PointsInAFrameNobodyToldAboutAreLeftOut)
{
  auto localizer = make();
  easynav::NavState nav_state;
  map_server_.tell(easynav::Costmap2D(80, 80, 0.05, -2.0, -2.0));
  auto perception = wall_ahead();
  perception.frame_id = "a_laser_without_transform";
  sensors_.tell("scan", perception);
  localizer->correct(nav_state);
  EXPECT_FALSE(localizer->quality_.has_data());

  // Once its transform is known (to the cycles that correct), they are used: 0.5 m higher
  ASSERT_TRUE(
    localizer->get_tf().set_static(
      easynav::get_tf_info().robot_footprint_frame, "a_laser_without_transform",
      crom::Transform::from_translation(0.0, 0.0, 0.5)));
  localizer->correct(nav_state);
  EXPECT_TRUE(localizer->quality_.has_data());
}
