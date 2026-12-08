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
/// \brief Tests of the files of a map: what is saved is what is loaded.

#include <unistd.h>

#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "gtest/gtest.h"

#include "easynav_common/Time.hpp"
#include "easynav_common/Transforms.hpp"
#include "easynav_costmap_maps_manager/map_io.hpp"

#include "nav_msgs/msg/occupancy_grid.hpp"

using nav_msgs::msg::OccupancyGrid;

class MapIoTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    char pattern[] = "/tmp/easynav-map-io-XXXXXX";
    ASSERT_NE(mkdtemp(pattern), nullptr);
    dir_ = pattern;
  }

  void TearDown() override
  {
    std::filesystem::remove_all(dir_);
  }

  std::string path(const std::string & name) const {return (dir_ / name).string();}

  // 6 x 4 cells, each row different from the others and from its mirror image.
  static OccupancyGrid make_grid()
  {
    OccupancyGrid grid;
    grid.info.width = 6;
    grid.info.height = 4;
    grid.info.resolution = 0.05f;
    grid.info.origin.position.x = -1.5;
    grid.info.origin.position.y = 2.25;
    grid.info.origin.orientation.w = 1.0;
    grid.data = {
      100, 0, 0, 0, 0, -1,
      0, 100, 0, 0, -1, 0,
      0, 0, 100, 100, 0, 0,
      -1, -1, 0, 0, 0, 100};
    return grid;
  }

  static easynav::SaveParameters parameters(
    const std::string & file, easynav::MapMode mode, const std::string & format)
  {
    easynav::SaveParameters save;
    save.map_file_name = file;
    save.image_format = format;
    save.mode = mode;
    save.free_thresh = 0.25;
    save.occupied_thresh = 0.65;
    return save;
  }

  void write_yaml(const std::string & name, const std::string & text) const
  {
    std::ofstream(dir_ / name) << text;
  }

  std::filesystem::path dir_;
};

TEST_F(MapIoTest, ATrinaryMapIsLoadedAsItWasSaved)
{
  const auto grid = make_grid();
  ASSERT_TRUE(
    easynav::saveMapToFile(grid, parameters(path("room"), easynav::MapMode::Trinary, "pgm")));
  ASSERT_TRUE(std::filesystem::exists(path("room.pgm")));
  ASSERT_TRUE(std::filesystem::exists(path("room.yaml")));

  const std::int64_t before = std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::system_clock::now().time_since_epoch()).count();
  OccupancyGrid loaded;
  ASSERT_EQ(easynav::loadMapFromYaml(path("room.yaml"), loaded), easynav::LOAD_MAP_SUCCESS);
  EXPECT_EQ(loaded.info.width, 6u);
  EXPECT_EQ(loaded.info.height, 4u);
  EXPECT_FLOAT_EQ(loaded.info.resolution, 0.05f);
  EXPECT_DOUBLE_EQ(loaded.info.origin.position.x, -1.5);
  EXPECT_DOUBLE_EQ(loaded.info.origin.position.y, 2.25);
  EXPECT_DOUBLE_EQ(loaded.info.origin.position.z, 0.0);
  // Row by row and cell by cell: neither upside down nor mirrored.
  EXPECT_EQ(loaded.data, grid.data);
  EXPECT_EQ(loaded.header.frame_id, "map");
  // Loaded now, by the clock of the system.
  EXPECT_GE(easynav::to_ns(loaded.header.stamp), before);
  EXPECT_EQ(loaded.info.map_load_time, loaded.header.stamp);
}

TEST_F(MapIoTest, TheYawOfTheOriginIsSavedAndLoaded)
{
  for (const double yaw : {0.0, 0.7, -1.2, 3.0, -3.0}) {
    auto grid = make_grid();
    grid.info.origin.orientation = easynav::quaternion_from_yaw(yaw);
    ASSERT_TRUE(
      easynav::saveMapToFile(grid, parameters(path("turned"), easynav::MapMode::Trinary, "pgm")));

    // In the file, the third number of the origin (three digits).
    const auto in_file = easynav::loadMapYaml(path("turned.yaml"));
    ASSERT_EQ(in_file.origin.size(), 3u);
    EXPECT_NEAR(in_file.origin[2], yaw, 5e-3) << "yaw " << yaw;

    OccupancyGrid loaded;
    ASSERT_EQ(easynav::loadMapFromYaml(path("turned.yaml"), loaded), easynav::LOAD_MAP_SUCCESS);
    EXPECT_NEAR(easynav::get_yaw(loaded.info.origin.orientation), yaw, 5e-3) << "yaw " << yaw;
    EXPECT_NEAR(loaded.info.origin.orientation.x, 0.0, 1e-12);
    EXPECT_NEAR(loaded.info.origin.orientation.y, 0.0, 1e-12);
  }
}

TEST_F(MapIoTest, AnOrientationThatIsNoneIsSavedAsNoYaw)
{
  // All zeros: what a message nobody filled carries.
  auto grid = make_grid();
  grid.info.origin.orientation.w = 0.0;
  ASSERT_TRUE(
    easynav::saveMapToFile(grid, parameters(path("plain"), easynav::MapMode::Trinary, "pgm")));
  const auto in_file = easynav::loadMapYaml(path("plain.yaml"));
  EXPECT_DOUBLE_EQ(in_file.origin[2], 0.0);
}

TEST_F(MapIoTest, AScaleMapKeepsItsDegrees)
{
  auto grid = make_grid();
  grid.data[1] = 30;
  grid.data[2] = 50;
  grid.data[3] = 60;
  ASSERT_TRUE(
    easynav::saveMapToFile(grid, parameters(path("shades"), easynav::MapMode::Scale, "png")));
  const auto in_file = easynav::loadMapYaml(path("shades.yaml"));
  EXPECT_EQ(in_file.mode, easynav::MapMode::Scale);

  OccupancyGrid loaded;
  ASSERT_EQ(easynav::loadMapFromYaml(path("shades.yaml"), loaded), easynav::LOAD_MAP_SUCCESS);
  ASSERT_EQ(loaded.data.size(), grid.data.size());
  for (std::size_t i = 0; i < grid.data.size(); ++i) {
    if (grid.data[i] == -1 || grid.data[i] == 0 || grid.data[i] == 100) {
      EXPECT_EQ(loaded.data[i], grid.data[i]) << "cell " << i;
    } else {
      // Between the thresholds the degrees are stretched: still in between, and in order.
      EXPECT_GT(loaded.data[i], 0) << "cell " << i;
      EXPECT_LT(loaded.data[i], 100) << "cell " << i;
    }
  }
  EXPECT_LT(loaded.data[1], loaded.data[2]);
}

TEST_F(MapIoTest, ARawMapKeepsItsValues)
{
  auto grid = make_grid();
  grid.data[1] = 30;
  grid.data[2] = 77;
  ASSERT_TRUE(easynav::saveMapToFile(grid, parameters(path("raw"), easynav::MapMode::Raw, "pgm")));
  OccupancyGrid loaded;
  ASSERT_EQ(easynav::loadMapFromYaml(path("raw.yaml"), loaded), easynav::LOAD_MAP_SUCCESS);
  EXPECT_EQ(loaded.data, grid.data);
}

TEST_F(MapIoTest, MapsThatCannotBeSavedAreRefused)
{
  const auto good = parameters(path("refused"), easynav::MapMode::Trinary, "pgm");

  // No cells, a cell short, cells to spare, sizes that overflow.
  EXPECT_FALSE(easynav::saveMapToFile(OccupancyGrid(), good));
  auto grid = make_grid();
  grid.data.pop_back();
  EXPECT_FALSE(easynav::saveMapToFile(grid, good));
  grid = make_grid();
  grid.data.push_back(0);
  EXPECT_FALSE(easynav::saveMapToFile(grid, good));
  grid = make_grid();
  grid.info.width = 0;
  EXPECT_FALSE(easynav::saveMapToFile(grid, good));
  grid = make_grid();
  grid.info.width = 4294967295u;
  grid.info.height = 4294967295u;
  EXPECT_FALSE(easynav::saveMapToFile(grid, good));
  EXPECT_FALSE(std::filesystem::exists(path("refused.yaml")));
  EXPECT_FALSE(std::filesystem::exists(path("refused.pgm")));

  // Thresholds that make no sense.
  auto wrong = good;
  wrong.occupied_thresh = 1.5;
  EXPECT_FALSE(easynav::saveMapToFile(make_grid(), wrong));
  wrong = good;
  wrong.free_thresh = -0.5;
  EXPECT_FALSE(easynav::saveMapToFile(make_grid(), wrong));
  wrong = good;
  wrong.free_thresh = 0.8;
  EXPECT_FALSE(easynav::saveMapToFile(make_grid(), wrong));

  // Nowhere to write.
  EXPECT_FALSE(
    easynav::saveMapToFile(
      make_grid(), parameters(path("no/such/directory/map"), easynav::MapMode::Trinary, "pgm")));
}

TEST_F(MapIoTest, FilesThatAreNotAMapSayWhatIsWrong)
{
  OccupancyGrid map;
  EXPECT_EQ(easynav::loadMapFromYaml("", map), easynav::MAP_DOES_NOT_EXIST);
  EXPECT_EQ(easynav::loadMapFromYaml(path("missing.yaml"), map), easynav::INVALID_MAP_METADATA);

  const std::string rest = "resolution: 0.1\norigin: [0, 0, 0]\nnegate: 0\n"
    "occupied_thresh: 0.65\nfree_thresh: 0.25\n";
  const std::vector<std::string> wrong {
    "",                                                         // Nothing
    "image: [not: closed\n",                                    // Not YAML
    rest,                                                       // No image
    "image: \"\"\n" + rest,                                     // An image without a name
    "image: map.pgm\norigin: [0, 0, 0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n",
    "image: map.pgm\nresolution: fine\norigin: [0, 0, 0]\nnegate: 0\n"
    "occupied_thresh: 0.65\nfree_thresh: 0.25\n",
    "image: map.pgm\nresolution: 0.1\norigin: [0, 0]\nnegate: 0\n"
    "occupied_thresh: 0.65\nfree_thresh: 0.25\n",
    "image: map.pgm\nmode: colourful\n" + rest,
    "image: map.pgm\nresolution: 0.1\norigin: [0, 0, 0]\nnegate: maybe\n"
    "occupied_thresh: 0.65\nfree_thresh: 0.25\n"};
  for (std::size_t i = 0; i < wrong.size(); ++i) {
    write_yaml("wrong.yaml", wrong[i]);
    EXPECT_EQ(easynav::loadMapFromYaml(path("wrong.yaml"), map), easynav::INVALID_MAP_METADATA) <<
      "file " << i;
  }

  // Good metadata of an image that is not there, and of one that is not an image.
  write_yaml("no_image.yaml", "image: nothing.pgm\n" + rest);
  EXPECT_EQ(easynav::loadMapFromYaml(path("no_image.yaml"), map), easynav::INVALID_MAP_DATA);
  write_yaml("text.pgm", "this is not an image\n");
  write_yaml("not_image.yaml", "image: text.pgm\n" + rest);
  EXPECT_EQ(easynav::loadMapFromYaml(path("not_image.yaml"), map), easynav::INVALID_MAP_DATA);
  // Nothing was given for a map.
  EXPECT_TRUE(map.data.empty());
}

TEST_F(MapIoTest, TheImageOfAMapMayBeGivenByItsFullPath)
{
  const auto grid = make_grid();
  ASSERT_TRUE(
    easynav::saveMapToFile(grid, parameters(path("room"), easynav::MapMode::Trinary, "pgm")));
  std::filesystem::create_directories(dir_ / "elsewhere");
  write_yaml(
    "elsewhere/room.yaml", "image: " + path("room.pgm") + "\nresolution: 0.05\n"
    "origin: [0, 0, 0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n");
  OccupancyGrid loaded;
  ASSERT_EQ(
    easynav::loadMapFromYaml(path("elsewhere/room.yaml"), loaded), easynav::LOAD_MAP_SUCCESS);
  EXPECT_EQ(loaded.data, grid.data);
}

TEST_F(MapIoTest, MapModesHaveNames)
{
  for (const auto mode : {easynav::MapMode::Trinary, easynav::MapMode::Scale,
      easynav::MapMode::Raw})
  {
    EXPECT_EQ(easynav::map_mode_from_string(easynav::map_mode_to_string(mode)), mode);
  }
  EXPECT_EQ(easynav::map_mode_from_string("TRINARY"), easynav::MapMode::Trinary);
  EXPECT_THROW(easynav::map_mode_from_string("colourful"), std::invalid_argument);
  EXPECT_THROW(easynav::map_mode_from_string(""), std::invalid_argument);
  EXPECT_THROW(easynav::map_mode_to_string(static_cast<easynav::MapMode>(42)),
    std::invalid_argument);
}

TEST_F(MapIoTest, TheHomeOfTheUserIsExpandedOnlyWhereItIsMeant)
{
  EXPECT_EQ(easynav::expand_user_home_dir_if_needed("~/maps/a.yaml", "/home/me"),
    "/home/me/maps/a.yaml");
  EXPECT_EQ(easynav::expand_user_home_dir_if_needed("/maps/~/a.yaml", "/home/me"),
    "/maps/~/a.yaml");
  EXPECT_EQ(easynav::expand_user_home_dir_if_needed("~a.yaml", "/home/me"), "~a.yaml");
  EXPECT_EQ(easynav::expand_user_home_dir_if_needed("~", "/home/me"), "~");
  EXPECT_EQ(easynav::expand_user_home_dir_if_needed("", "/home/me"), "");
  // No home to expand to: left as it is.
  EXPECT_EQ(easynav::expand_user_home_dir_if_needed("~/maps/a.yaml", ""), "~/maps/a.yaml");
}
