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

#include <unistd.h>

#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <limits>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include "crom/crom.hpp"

#include "easynav_sensors/testing/Sensors.hpp"
#include "easynav_common/RobotGeometry.hpp"
#include "easynav_common/TFInfo.hpp"
#include "easynav_common/Time.hpp"
#include "easynav_common/testing/Domain.hpp"
#include "easynav_common/testing/LogCapture.hpp"

#include "easynav_costmap_common/costmap_2d.hpp"
#include "easynav_costmap_common/cost_values.hpp"
#include "easynav_costmap_maps_manager/CostmapMapsManager.hpp"
#include "easynav_costmap_maps_manager/map_io.hpp"
#include "easynav_sensors/types/PointPerception.hpp"

#include "crom/nav_msgs/msg/occupancy_grid.hpp"
#include "crom/std_srvs/srv/trigger.hpp"

using easynav::testing::Parameters;
using crom::nav_msgs::msg::OccupancyGrid;
using crom::std_srvs::srv::Trigger;
using namespace std::chrono_literals;

namespace
{

constexpr char kObstaclesFilter[] =
  "easynav_costmap_maps_manager/CostmapMapsManager/ObstaclesFilter";
constexpr char kInflationFilter[] =
  "easynav_costmap_maps_manager/CostmapMapsManager/InflationFilter";

class TestableMapsManager : public easynav::CostmapMapsManager
{
public:
  using CostmapMapsManager::update;

  // One update, in a cycle of its component. Returns the time of that cycle.
  crom::Time update()
  {
    crom::Time now;
    easynav::testing::in_cycles(
      get_component(), [&](crom::Cycle & cycle) {
        now = cycle.now();
        CostmapMapsManager::update(cycle);
      });
    return now;
  }

  const std::string & map_path() const {return map_path_;}

  // A filter more, the first one.
  void add_first_filter(std::shared_ptr<easynav::CostmapFilter> filter)
  {
    const std::string name = filter->get_plugin_name();
    costmap_filters_.emplace_front(std::move(filter), name);
  }
  void set_map_path(const std::string & path) {map_path_ = path;}
};

// A free map of 4 x 4 m (0.1 m cells, origin at 0, 0) of the instant `stamp`.
easynav::Costmap2D free_map(crom::Time stamp)
{
  OccupancyGrid grid;
  grid.header.stamp = easynav::to_stamp(stamp);
  grid.info.width = 40;
  grid.info.height = 40;
  grid.info.resolution = 0.1f;
  grid.data.assign(1600, 0);
  return easynav::Costmap2D(grid);
}

// A filter that fails in every update.
class FailingFilter : public easynav::CostmapFilter
{
public:
  void on_initialize() override {}
  void update(
    crom::Cycle &, crom::Tf &, easynav::CostmapLayers & layers) override
  {
    layers.map.setCost(0, 0, easynav::LETHAL_OBSTACLE);  // Half done, then it fails.
    throw std::runtime_error("broken on purpose");
  }
};

OccupancyGrid make_grid(
  int width, int height, int occ_x, int occ_y, crom::Time stamp = crom::Time())
{
  OccupancyGrid grid;
  grid.header.frame_id = "map";
  grid.header.stamp = easynav::to_stamp(stamp);

  grid.info.width = static_cast<uint32_t>(width);
  grid.info.height = static_cast<uint32_t>(height);
  grid.info.resolution = 0.2f;
  grid.info.origin.position.x = -1.0;
  grid.info.origin.position.y = -1.0;
  grid.data.assign(static_cast<size_t>(width * height), 0);

  if (occ_x >= 0 && occ_y >= 0 && occ_x < width && occ_y < height) {
    grid.data[static_cast<size_t>(occ_y * width + occ_x)] = 100;
  }

  return grid;
}

}  // namespace

class CostmapMapsManagerTest : public ::testing::Test
{
protected:
  static constexpr std::size_t kCapacity = 16 * 1024 * 1024;

  void SetUp() override
  {
    easynav::set_tf_info(easynav::TFInfo{});
    easynav::RobotGeometryRegistry::getInstance()->set_geometry(easynav::RobotGeometry{});

    // A place of its own for the files of each test, and a package to find maps in.
    char pattern[] = "/tmp/easynav-maps-XXXXXX";
    ASSERT_NE(mkdtemp(pattern), nullptr);
    dir_ = pattern;
    std::filesystem::create_directories(dir_ / "share/ament_index/resource_index/packages");
    std::ofstream(dir_ / "share/ament_index/resource_index/packages/maps_of_the_test");
    std::filesystem::create_directories(share() / "maps");
    const char * prefixes = std::getenv("AMENT_PREFIX_PATH");
    saved_prefixes_ = prefixes ? std::optional<std::string>(prefixes) : std::nullopt;
    setenv(
      "AMENT_PREFIX_PATH", (dir_.string() + (prefixes ? ":" + *saved_prefixes_ : "")).c_str(), 1);
  }

  void TearDown() override
  {
    manager_.reset();
    node_.reset();
    if (saved_prefixes_) {
      setenv("AMENT_PREFIX_PATH", saved_prefixes_->c_str(), 1);
    } else {
      unsetenv("AMENT_PREFIX_PATH");
    }
    std::filesystem::remove_all(dir_);
  }

  std::filesystem::path share() const {return dir_ / "share/maps_of_the_test";}

  // A maps manager "test" in a component "maps_manager_node", saving in the place of the test.
  void make_manager(const Parameters & parameters = Parameters())
  {
    manager_.reset();
    node_ = std::make_unique<crom::Component>("maps_manager_node", "/", parameters.arguments());
    manager_ = std::make_unique<TestableMapsManager>();
    manager_->initialize(*node_, "test");
    if (manager_->map_path() == "/tmp/default.map.yaml") {
      manager_->set_map_path((dir_ / "saved").string());
    }
  }

  // The files of a map of the package of the test: maps/<name>.yaml and its image.
  void write_map(const std::string & name, const OccupancyGrid & grid)
  {
    easynav::SaveParameters parameters;
    parameters.map_file_name = (share() / "maps" / name).string();
    parameters.image_format = "pgm";
    parameters.free_thresh = 0.25;
    parameters.occupied_thresh = 0.65;
    ASSERT_TRUE(easynav::saveMapToFile(grid, parameters));
  }

  // A reader of an occupancy grid the manager publishes: "/map" or "/global_costmap/costmap".
  crom::In<OccupancyGrid> reader_of(crom::Component & viewer, const std::string & topic)
  {
    return viewer.connect_in<OccupancyGrid>(topic, crom::Options::with_capacity(kCapacity));
  }

  crom::Out<OccupancyGrid> incoming_from(crom::Component & mapper)
  {
    auto options = crom::Options::with_capacity(kCapacity);
    options.depth = 1;
    options.transient_local = true;
    return mapper.connect_out<OccupancyGrid>("maps_manager_node/test/incoming_map", options);
  }

  // The base map, as the last on "/map" says it.
  easynav::Costmap2D base()
  {
    const auto * grid = map_in_.get();
    EXPECT_NE(grid, nullptr) << "nothing on /map";
    return grid ? easynav::Costmap2D(*grid) : easynav::Costmap2D();
  }

  // The costmap, as the last on "/global_costmap/costmap_raw" says it.
  easynav::Costmap2D dynamic()
  {
    const auto * costmap = costmap_in_.get();
    EXPECT_NE(costmap, nullptr) << "nothing on /global_costmap/costmap_raw";
    return costmap ? easynav::Costmap2D(*costmap) : easynav::Costmap2D();
  }

  static crom::Options latched()
  {
    auto options = crom::Options::with_capacity(kCapacity);
    options.transient_local = true;
    return options;
  }

  easynav::testing::Domain domain_;
  std::filesystem::path dir_;
  std::optional<std::string> saved_prefixes_;
  std::unique_ptr<crom::Component> node_;
  std::unique_ptr<TestableMapsManager> manager_;
  easynav::testing::Sensors sensors_;
  // What the localizer and the planner read.
  crom::Component viewer_ {"viewer_node", "/", Parameters().arguments()};
  crom::In<OccupancyGrid> map_in_ {viewer_.connect_in<OccupancyGrid>("/map", latched())};
  crom::In<crom::easynav_interfaces::msg::Costmap> costmap_in_ {
    viewer_.connect_in<crom::easynav_interfaces::msg::Costmap>(
      "/global_costmap/costmap_raw", crom::Options::with_capacity(kCapacity))};
};

TEST_F(CostmapMapsManagerTest, TheBaseMapGoesOnMapAndTheCostmapIsMadeOfIt)
{
  make_manager();
  const crom::Time stamp = crom::Time() + 10s;
  manager_->set_base_map(easynav::Costmap2D(make_grid(10, 10, 2, 2, stamp)));
  EXPECT_EQ(base().getCost(2, 2), easynav::LETHAL_OBSTACLE);
  EXPECT_EQ(base().getCost(1, 1), easynav::FREE_SPACE);
  EXPECT_EQ(base().getLastModifiedStamp(), stamp);

  const crom::Time now = manager_->update();
  ASSERT_TRUE(costmap_in_.updated());
  EXPECT_EQ(costmap_in_.get()->header.frame_id, "map");
  const auto made = dynamic();
  EXPECT_EQ(made.getCost(2, 2), easynav::LETHAL_OBSTACLE);
  EXPECT_EQ(made.getCost(1, 1), easynav::FREE_SPACE);
  // Without filters that say more, the costmap is of the cycle that made it.
  EXPECT_EQ(made.getLastModifiedStamp(), now);

  // Another base map: the next costmap is made of it.
  manager_->set_base_map(easynav::Costmap2D(make_grid(10, 10, 3, 3, crom::Time() + 20s)));
  manager_->update();
  EXPECT_EQ(dynamic().getCost(3, 3), easynav::LETHAL_OBSTACLE);
  EXPECT_EQ(dynamic().getCost(2, 2), easynav::FREE_SPACE);
}

TEST_F(CostmapMapsManagerTest, IncomingMapTopicUpdatesTheBaseMapAndTheCostmap)
{
  make_manager();

  crom::Component mapper("mapper", "/", Parameters().arguments());
  auto incoming = incoming_from(mapper);
  incoming.set(make_grid(10, 10, 5, 5, crom::Time() + 123s));

  // Taken in the update, not when it arrives.
  const crom::Time now = manager_->update();

  EXPECT_EQ(base().getCost(5, 5), easynav::LETHAL_OBSTACLE);
  // The map is of the cycle that took it, whatever its stamp said.
  EXPECT_EQ(base().getLastModifiedStamp(), now);
  EXPECT_EQ(dynamic().getCost(5, 5), easynav::LETHAL_OBSTACLE);
}

TEST_F(CostmapMapsManagerTest, WithoutAMapItStillRunsAndSaysSo)
{
  make_manager();
  for (int i = 0; i < 3; ++i) {
    EXPECT_NO_THROW(manager_->update()) << "cycle " << i;
    ASSERT_TRUE(costmap_in_.updated()) << "a costmap in every cycle";
    EXPECT_EQ(dynamic().getSizeInCellsX(), 0u) << "with no cells: nothing to plan on";
  }
  EXPECT_EQ(map_in_.get(), nullptr) << "no base map to tell";
}

TEST_F(CostmapMapsManagerTest, WithoutAMapItsFiltersStillRun)
{
  make_manager(
    Parameters().set("test.filters", std::vector<std::string>{"obstacles", "inflation"})
    .set("test.obstacles.plugin", kObstaclesFilter)
    .set("test.inflation.plugin", kInflationFilter));
  easynav::PointPerception perception;
  perception.stamp = node_->now();  // Of now: older ones are not used.
  perception.frame_id = "map";
  perception.valid = true;
  perception.data.push_back(pcl::PointXYZ(0.52f, 0.52f, 0.3f));
  sensors_.tell("scan", perception);

  for (int i = 0; i < 3; ++i) {
    EXPECT_NO_THROW(manager_->update()) << "cycle " << i;
  }
  EXPECT_EQ(dynamic().getSizeInCellsX(), 0u);

  // The map arrives later: from then on it is filtered.
  manager_->set_base_map(free_map(crom::Time() + 10ns));
  manager_->update();
  EXPECT_EQ(dynamic().getCost(5, 5), easynav::LETHAL_OBSTACLE);
  EXPECT_EQ(dynamic().getCost(6, 5), easynav::INSCRIBED_INFLATED_OBSTACLE);
}

TEST_F(CostmapMapsManagerTest, ItsFiltersGoBeforeTheLibrariesTheyComeFrom)
{
  make_manager(
    Parameters().set("test.filters", std::vector<std::string>{"obstacles", "inflation"})
    .set("test.obstacles.plugin", kObstaclesFilter)
    .set("test.inflation.plugin", kInflationFilter));
  manager_->set_base_map(free_map(crom::Time() + 10ns));
  manager_->update();
  easynav::testing::LogCapture log;
  manager_.reset();
  EXPECT_EQ(log.count({"unload library while objects"}, ""), 0u);
}

TEST_F(CostmapMapsManagerTest, TheCostmapKeepsTheCostsAnOccupancyGridCannotSay)
{
  make_manager(
    Parameters().set("test.filters", std::vector<std::string>{"obstacles", "inflation"})
    .set("test.obstacles.plugin", kObstaclesFilter)
    .set("test.inflation.plugin", kInflationFilter));
  manager_->set_base_map(free_map(crom::Time() + 10ns));
  easynav::PointPerception perception;
  perception.stamp = node_->now();  // Of now: older ones are not used.
  perception.frame_id = "map";
  perception.valid = true;
  perception.data.push_back(pcl::PointXYZ(0.52f, 0.52f, 0.3f));
  sensors_.tell("scan", perception);
  manager_->update();

  // Inscribed is 253; as an occupancy grid it would be 99, and the rest of the slope, 1-98.
  const auto * raw = costmap_in_.get();
  ASSERT_NE(raw, nullptr);
  ASSERT_EQ(raw->width, 40u);
  EXPECT_EQ(raw->data[5 * 40 + 6], easynav::INSCRIBED_INFLATED_OBSTACLE);
  EXPECT_EQ(raw->data[5 * 40 + 5], easynav::LETHAL_OBSTACLE);
  // Every cost of the map the manager made, exactly.
  bool some_slope = false;
  for (const auto cost : raw->data) {
    some_slope = some_slope ||
      (cost > easynav::FREE_SPACE && cost < easynav::INSCRIBED_INFLATED_OBSTACLE);
  }
  EXPECT_TRUE(some_slope) << "the inflation slope is there, cost by cost";
}

TEST_F(CostmapMapsManagerTest, ACostmapThatDoesNotFitGoesOutEmptyNotOld)
{
  // 1024 bytes: a costmap of 40 x 40 cells (1600) does not fit.
  make_manager(Parameters().set("test.map_capacity", 1024));
  manager_->set_base_map(easynav::Costmap2D(make_grid(10, 10, 5, 5, crom::Time() + 10ns)));
  manager_->update();
  ASSERT_EQ(dynamic().getSizeInCellsX(), 10u) << "one of 100 cells fits";

  manager_->set_base_map(free_map(crom::Time() + 20ns));
  easynav::testing::LogCapture log;
  const crom::Time now = manager_->update();
  ASSERT_TRUE(costmap_in_.updated());
  const auto * raw = costmap_in_.get();
  EXPECT_EQ(raw->width, 0u) << "the planner must not plan on the old one as if it were new";
  EXPECT_TRUE(raw->data.empty());
  EXPECT_EQ(raw->header.frame_id, "map");
  EXPECT_EQ(easynav::to_time(raw->header.stamp), now);
  EXPECT_EQ(log.count({"costmap of 40 x 40 cells not published", "empty"}, "ERROR"), 1u);
}

TEST_F(CostmapMapsManagerTest, TheBaseMapIsThereForWhoeverArrivesLater)
{
  easynav::TFInfo tf_info;
  tf_info.tf_prefix = "robot1";
  easynav::set_tf_info(tf_info);
  make_manager();
  const crom::Time stamp = crom::Time() + 10s;
  manager_->set_base_map(easynav::Costmap2D(make_grid(10, 8, 1, 2, stamp)));

  crom::Component viewer("viewer", "/", Parameters().arguments());
  auto maps = viewer.connect_in<OccupancyGrid>("/map", latched());
  const auto * seen = maps.get();
  ASSERT_TRUE(seen);
  EXPECT_EQ(seen->header.frame_id, "robot1/map");
  EXPECT_EQ(easynav::to_time(seen->header.stamp), stamp);
  EXPECT_EQ(seen->info.width, 10u);
  EXPECT_EQ(seen->info.height, 8u);
  EXPECT_FLOAT_EQ(seen->info.resolution, 0.2f);
  EXPECT_DOUBLE_EQ(seen->info.origin.position.x, -1.0);
  ASSERT_EQ(seen->data.size(), 80u);
  EXPECT_EQ(seen->data[2 * 10 + 1], 100);
  EXPECT_EQ(seen->data[0], 0);

  // Nothing new until the base map changes: an update does not publish it again.
  manager_->update();
  EXPECT_FALSE(maps.updated());

  // A new base map is told as well.
  manager_->set_base_map(easynav::Costmap2D(make_grid(4, 4, 3, 3, crom::Time() + 20s)));
  ASSERT_TRUE(maps.updated());
  seen = maps.get();
  ASSERT_TRUE(seen);
  EXPECT_EQ(seen->info.width, 4u);
  EXPECT_EQ(easynav::to_time(seen->header.stamp), crom::Time() + 20s);
  EXPECT_EQ(seen->data[3 * 4 + 3], 100);
}

TEST_F(CostmapMapsManagerTest, TheCostmapForPeopleIsPublishedInEveryCycleForWhoeverLooks)
{
  make_manager();
  manager_->set_base_map(easynav::Costmap2D(make_grid(10, 10, 5, 5, crom::Time() + 10ns)));

  // Nobody looks: nothing is published.
  manager_->update();
  crom::Component viewer("viewer", "/", Parameters().arguments());
  auto maps = reader_of(viewer, "/global_costmap/costmap");
  EXPECT_EQ(maps.get(), nullptr);

  for (int i = 0; i < 3; ++i) {
    const crom::Time now = manager_->update();
    ASSERT_TRUE(maps.updated()) << "cycle " << i;
    const auto * seen = maps.get();
    ASSERT_TRUE(seen);
    EXPECT_EQ(seen->header.frame_id, "map");
    // Stamped with the time of the map: here, of its cycle.
    EXPECT_EQ(easynav::to_time(seen->header.stamp), now);
    ASSERT_EQ(seen->data.size(), 100u);
    EXPECT_EQ(seen->data[5 * 10 + 5], 100);
    EXPECT_EQ(seen->data[0], 0);
  }
}

TEST_F(CostmapMapsManagerTest, IncomingMapsAreTakenOneAfterAnotherAndEachOnlyOnce)
{
  make_manager();
  crom::Component mapper("mapper", "/", Parameters().arguments());
  auto incoming = incoming_from(mapper);

  incoming.set(make_grid(10, 10, 1, 1));
  const crom::Time first = manager_->update();
  EXPECT_EQ(base().getCost(1, 1), easynav::LETHAL_OBSTACLE);
  EXPECT_EQ(base().getLastModifiedStamp(), first);

  // The same map is not taken again in the cycles that follow.
  for (int i = 0; i < 3; ++i) {
    manager_->update();
    EXPECT_EQ(base().getLastModifiedStamp(), first) << "cycle " << i;
  }

  // Of several between two cycles, the last one is the map.
  incoming.set(make_grid(10, 10, 2, 2));
  incoming.set(make_grid(6, 4, 3, 3));
  const crom::Time second = manager_->update();
  EXPECT_GT(second, first);
  EXPECT_EQ(base().getSizeInCellsX(), 6u);
  EXPECT_EQ(base().getSizeInCellsY(), 4u);
  EXPECT_EQ(base().getCost(3, 3), easynav::LETHAL_OBSTACLE);
  EXPECT_EQ(base().getLastModifiedStamp(), second);
  EXPECT_EQ(dynamic().getSizeInCellsX(), 6u);
}

TEST_F(CostmapMapsManagerTest, AnIncomingMapIsPublishedAsTheBaseMapInTheMapFrame)
{
  make_manager();
  crom::Component mapper("mapper", "/", Parameters().arguments());
  auto incoming = incoming_from(mapper);
  crom::Component viewer("viewer", "/", Parameters().arguments());
  auto maps = reader_of(viewer, "/map");

  auto grid = make_grid(10, 10, 5, 5);
  grid.header.frame_id = "somewhere_else";
  incoming.set(grid);
  const crom::Time now = manager_->update();

  const auto * seen = maps.get();
  ASSERT_TRUE(seen);
  EXPECT_EQ(seen->header.frame_id, "map");
  EXPECT_EQ(easynav::to_time(seen->header.stamp), now);
  EXPECT_EQ(seen->data, grid.data);
}

TEST_F(CostmapMapsManagerTest, AMapThatWasThereBeforeTheManagerIsTaken)
{
  crom::Component mapper("mapper", "/", Parameters().arguments());
  auto incoming = incoming_from(mapper);
  incoming.set(make_grid(10, 10, 7, 7));

  make_manager();
  manager_->update();
  EXPECT_EQ(base().getCost(7, 7), easynav::LETHAL_OBSTACLE);
}

TEST_F(CostmapMapsManagerTest, IncomingMapsThatMakeNoSenseAreRefusedAndTheMapIsKept)
{
  make_manager();
  crom::Component mapper("mapper", "/", Parameters().arguments());
  auto incoming = incoming_from(mapper);

  incoming.set(make_grid(10, 10, 1, 1));
  const crom::Time first = manager_->update();

  std::vector<OccupancyGrid> wrong;
  wrong.push_back(OccupancyGrid());                         // Nothing at all
  wrong.push_back(make_grid(10, 10, 2, 2));
  wrong.back().data.resize(99);                             // A cell short
  wrong.push_back(make_grid(10, 10, 2, 2));
  wrong.back().data.resize(1000);                           // Cells to spare
  wrong.push_back(make_grid(10, 10, 2, 2));
  wrong.back().info.width = 0;
  wrong.push_back(make_grid(10, 10, 2, 2));
  wrong.back().info.width = std::numeric_limits<std::uint32_t>::max();  // Sizes that overflow
  wrong.back().info.height = std::numeric_limits<std::uint32_t>::max();
  wrong.push_back(make_grid(10, 10, 2, 2));
  wrong.back().info.width = 65536;                          // 2^32 cells: zero in 32 bits
  wrong.back().info.height = 65536;
  wrong.back().data.clear();
  for (const float resolution : {0.0f, -0.1f, std::numeric_limits<float>::quiet_NaN(),
      std::numeric_limits<float>::infinity()})
  {
    wrong.push_back(make_grid(10, 10, 2, 2));
    wrong.back().info.resolution = resolution;
  }
  wrong.push_back(make_grid(10, 10, 2, 2));
  wrong.back().info.origin.position.x = std::numeric_limits<double>::quiet_NaN();
  wrong.push_back(make_grid(10, 10, 2, 2));
  wrong.back().info.origin.position.y = std::numeric_limits<double>::infinity();

  for (std::size_t i = 0; i < wrong.size(); ++i) {
    incoming.set(wrong[i]);
    EXPECT_NO_THROW(manager_->update()) << "map " << i;
    EXPECT_EQ(base().getLastModifiedStamp(), first) << "map " << i;
    EXPECT_EQ(base().getSizeInCellsX(), 10u) << "map " << i;
    EXPECT_EQ(base().getCost(1, 1), easynav::LETHAL_OBSTACLE) << "map " << i;
    EXPECT_EQ(base().getCost(2, 2), easynav::FREE_SPACE) << "map " << i;
  }

  // A good one after them is taken.
  incoming.set(make_grid(10, 10, 3, 3));
  manager_->update();
  EXPECT_EQ(base().getCost(3, 3), easynav::LETHAL_OBSTACLE);
}

TEST_F(CostmapMapsManagerTest, ARefusedIncomingMapIsToldWithWhatIsWrong)
{
  make_manager();
  crom::Component mapper("mapper", "/", Parameters().arguments());
  auto incoming = incoming_from(mapper);
  auto grid = make_grid(10, 10, 2, 2);
  grid.data.resize(99);
  incoming.set(grid);

  easynav::testing::LogCapture log;
  manager_->update();
  EXPECT_EQ(log.count({"[test] incoming map refused", "10 x 10 cells and carries 99"}), 1u);
}

TEST_F(CostmapMapsManagerTest, ValidGridSaysWhatIsWrong)
{
  std::string why = "unset";
  EXPECT_TRUE(easynav::CostmapMapsManager::valid_grid(make_grid(1, 1, 0, 0), why));
  EXPECT_TRUE(why.empty());
  EXPECT_TRUE(easynav::CostmapMapsManager::valid_grid(make_grid(1000, 1, 0, 0), why));

  EXPECT_FALSE(easynav::CostmapMapsManager::valid_grid(OccupancyGrid(), why));
  EXPECT_NE(why.find("no cells"), std::string::npos) << why;

  auto grid = make_grid(10, 10, 0, 0);
  grid.info.resolution = 0.0f;
  EXPECT_FALSE(easynav::CostmapMapsManager::valid_grid(grid, why));
  EXPECT_NE(why.find("resolution"), std::string::npos) << why;

  grid = make_grid(10, 10, 0, 0);
  grid.info.origin.position.x = std::numeric_limits<double>::infinity();
  EXPECT_FALSE(easynav::CostmapMapsManager::valid_grid(grid, why));
  EXPECT_NE(why.find("origin"), std::string::npos) << why;

  grid = make_grid(10, 10, 0, 0);
  grid.info.width = 50000;
  grid.info.height = 50000;
  EXPECT_FALSE(easynav::CostmapMapsManager::valid_grid(grid, why));
  EXPECT_NE(why.find("too many cells"), std::string::npos) << why;
}

TEST_F(CostmapMapsManagerTest, SavingTheMapIsAttendedInTheUpdateAndWritesItsFiles)
{
  make_manager();
  auto grid = make_grid(10, 8, 5, 5, crom::Time() + 10ns);
  grid.data[0] = -1;
  crom::Component mapper("mapper", "/", Parameters().arguments());
  auto incoming = incoming_from(mapper);
  incoming.set(grid);
  manager_->update();

  crom::Component asker("asker", "/", Parameters().arguments());
  auto save = asker.client<Trigger>("maps_manager_node/test/savemap");
  ASSERT_TRUE(save.server_ready());
  const auto number = save.call(Trigger::Request());

  // Nothing happens until the maps manager runs.
  EXPECT_FALSE(save.take().has_value());
  EXPECT_FALSE(std::filesystem::exists(manager_->map_path() + ".yaml"));

  manager_->update();
  const auto answer = save.take();
  ASSERT_TRUE(answer.has_value());
  EXPECT_EQ(answer->first, number);
  EXPECT_TRUE(answer->second.success);
  EXPECT_EQ(answer->second.message, "Map successfully saved to: " + manager_->map_path());

  // What was saved is the map: loading it gives the same cells.
  OccupancyGrid loaded;
  ASSERT_EQ(
    easynav::loadMapFromYaml(manager_->map_path() + ".yaml", loaded), easynav::LOAD_MAP_SUCCESS);
  EXPECT_EQ(loaded.info.width, 10u);
  EXPECT_EQ(loaded.info.height, 8u);
  EXPECT_FLOAT_EQ(loaded.info.resolution, 0.2f);
  EXPECT_DOUBLE_EQ(loaded.info.origin.position.x, -1.0);
  EXPECT_DOUBLE_EQ(loaded.info.origin.position.y, -1.0);
  EXPECT_EQ(loaded.data, grid.data);

  // No more answers than requests.
  manager_->update();
  EXPECT_FALSE(save.take().has_value());
}

TEST_F(CostmapMapsManagerTest, EveryRequestToSaveGetsItsAnswer)
{
  make_manager();
  manager_->set_base_map(easynav::Costmap2D(make_grid(10, 10, 5, 5, crom::Time() + 10ns)));

  crom::Component asker("asker", "/", Parameters().arguments());
  auto one = asker.client<Trigger>("maps_manager_node/test/savemap");
  crom::Component other_asker("other_asker", "/", Parameters().arguments());
  auto other = other_asker.client<Trigger>("maps_manager_node/test/savemap");

  const auto first = one.call(Trigger::Request());
  const auto second = one.call(Trigger::Request());
  const auto third = other.call(Trigger::Request());
  manager_->update();

  auto answer = one.take();
  ASSERT_TRUE(answer.has_value());
  EXPECT_EQ(answer->first, first);
  EXPECT_TRUE(answer->second.success);
  answer = one.take();
  ASSERT_TRUE(answer.has_value());
  EXPECT_EQ(answer->first, second);
  EXPECT_TRUE(answer->second.success);
  EXPECT_FALSE(one.take().has_value());

  answer = other.take();
  ASSERT_TRUE(answer.has_value());
  EXPECT_EQ(answer->first, third);
  EXPECT_TRUE(answer->second.success);
}

TEST_F(CostmapMapsManagerTest, SavingWithoutAMapOrWhereItCannotBeWrittenSaysSo)
{
  make_manager();
  crom::Component asker("asker", "/", Parameters().arguments());
  auto save = asker.client<Trigger>("maps_manager_node/test/savemap");

  // No map yet.
  save.call(Trigger::Request());
  manager_->update();
  auto answer = save.take();
  ASSERT_TRUE(answer.has_value());
  EXPECT_FALSE(answer->second.success);
  EXPECT_NE(answer->second.message.find("There is no map to save"), std::string::npos) <<
    answer->second.message;
  EXPECT_FALSE(std::filesystem::exists(manager_->map_path() + ".yaml"));

  // A map, and nowhere to write it.
  manager_->set_base_map(easynav::Costmap2D(make_grid(10, 10, 5, 5, crom::Time() + 10ns)));
  manager_->set_map_path((dir_ / "no/such/directory/map").string());
  save.call(Trigger::Request());
  EXPECT_NO_THROW(manager_->update());
  answer = save.take();
  ASSERT_TRUE(answer.has_value());
  EXPECT_FALSE(answer->second.success);
  EXPECT_EQ(answer->second.message, "Failed to save map to: " + manager_->map_path());

  // And it goes on: the next one, to a place that exists, is saved.
  manager_->set_map_path((dir_ / "saved").string());
  save.call(Trigger::Request());
  manager_->update();
  answer = save.take();
  ASSERT_TRUE(answer.has_value());
  EXPECT_TRUE(answer->second.success);
  EXPECT_TRUE(std::filesystem::exists(manager_->map_path() + ".yaml"));
  EXPECT_TRUE(std::filesystem::exists(manager_->map_path() + ".pgm"));
}

TEST_F(CostmapMapsManagerTest, TheMapOfAPackageIsLoadedAndPublished)
{
  auto grid = make_grid(12, 9, 4, 6);
  grid.data[3] = -1;
  write_map("room", grid);

  const crom::Time before = crom::Component("clock", "/", Parameters().arguments()).now();
  make_manager(
    Parameters().set("test.package", "maps_of_the_test").set("test.map_path_file",
    "maps/room.yaml"));
  EXPECT_EQ(manager_->map_path(), (share() / "maps/room.yaml").string());

  // Published when it was loaded.
  crom::Component viewer("viewer", "/", Parameters().arguments());
  auto maps = reader_of(viewer, "/map");
  const auto * seen = maps.get();
  ASSERT_TRUE(seen);
  EXPECT_EQ(seen->header.frame_id, "map");
  EXPECT_GE(easynav::to_time(seen->header.stamp), before);
  EXPECT_LE(easynav::to_time(seen->header.stamp), node_->now());
  // Its load time too is by the clock of the domain, not the system's.
  EXPECT_EQ(seen->info.map_load_time, seen->header.stamp);
  EXPECT_EQ(seen->info.width, 12u);
  EXPECT_EQ(seen->info.height, 9u);
  EXPECT_EQ(seen->data, grid.data);

  manager_->update();
  EXPECT_EQ(base().getSizeInCellsX(), 12u);
  EXPECT_EQ(base().getSizeInCellsY(), 9u);
  EXPECT_DOUBLE_EQ(base().getResolution(), static_cast<double>(0.2f));
  EXPECT_DOUBLE_EQ(base().getOriginX(), -1.0);
  EXPECT_EQ(base().getCost(4, 6), easynav::LETHAL_OBSTACLE);
  EXPECT_EQ(base().getCost(3, 0), easynav::NO_INFORMATION);
  EXPECT_EQ(base().getCost(0, 0), easynav::FREE_SPACE);
  EXPECT_EQ(base().getLastModifiedStamp(), easynav::to_time(seen->header.stamp));
  EXPECT_EQ(dynamic().getCost(4, 6), easynav::LETHAL_OBSTACLE);
}

TEST_F(CostmapMapsManagerTest, AMapFileThatIsNotThereOrIsNotAMapIsRefused)
{
  write_map("room", make_grid(12, 9, 4, 6));
  auto with = [](const std::string & package, const std::string & file) {
      return Parameters().set("test.package", package).set("test.map_path_file", file);
    };

  EXPECT_THROW(make_manager(with("no_such_package_anywhere", "maps/room.yaml")),
    std::runtime_error);
  EXPECT_THROW(make_manager(with("maps_of_the_test", "maps/missing.yaml")), std::runtime_error);

  std::ofstream(share() / "maps/garbage.yaml") << "image: [this is: not a map\n";
  EXPECT_THROW(make_manager(with("maps_of_the_test", "maps/garbage.yaml")), std::runtime_error);

  std::ofstream(share() / "maps/empty.yaml");
  EXPECT_THROW(make_manager(with("maps_of_the_test", "maps/empty.yaml")), std::runtime_error);

  std::ofstream(share() / "maps/no_image.yaml") <<
    "image: nothing.pgm\nresolution: 0.1\norigin: [0, 0, 0]\nnegate: 0\n"
    "occupied_thresh: 0.65\nfree_thresh: 0.25\n";
  EXPECT_THROW(make_manager(with("maps_of_the_test", "maps/no_image.yaml")), std::runtime_error);

  // An image that is one, with a resolution that is not a length.
  for (const std::string resolution : {"0.0", "-0.1", ".nan"}) {
    std::ofstream(share() / "maps/flat.yaml") <<
      "image: room.pgm\nresolution: " << resolution << "\norigin: [0, 0, 0]\nnegate: 0\n"
      "occupied_thresh: 0.65\nfree_thresh: 0.25\n";
    EXPECT_THROW(make_manager(with("maps_of_the_test", "maps/flat.yaml")), std::runtime_error) <<
      resolution;
  }

  // Only one of the two given: no file, as before.
  EXPECT_NO_THROW(make_manager(Parameters().set("test.package", "maps_of_the_test")));
  EXPECT_NO_THROW(make_manager(Parameters().set("test.map_path_file", "maps/room.yaml")));
  // And the good one still loads.
  EXPECT_NO_THROW(make_manager(with("maps_of_the_test", "maps/room.yaml")));
}

TEST_F(CostmapMapsManagerTest, MapCapacityOutOfRangeIsRefused)
{
  for (const std::int64_t capacity : {std::int64_t{0}, std::int64_t{-1}, std::int64_t{1023},
      easynav::CostmapMapsManager::kMaxMapCapacity + 1,
      std::numeric_limits<std::int64_t>::max(), std::numeric_limits<std::int64_t>::min()})
  {
    crom::Component node(
      "maps_manager_node", "/",
      {"test", "--ros-args", "-p", "test.map_capacity:=" + std::to_string(capacity)});
    easynav::CostmapMapsManager manager;
    EXPECT_THROW(manager.initialize(node, "test"), std::runtime_error) << capacity;
  }
  // Not a number of bytes.
  crom::Component node(
    "maps_manager_node", "/", Parameters().set("test.map_capacity", 1.5).arguments());
  easynav::CostmapMapsManager manager;
  EXPECT_THROW(manager.initialize(node, "test"), crom::Error);
}

TEST_F(CostmapMapsManagerTest, AMapThatDoesNotFitIsNotPublishedAndNobodyUsesAWrongOne)
{
  // Room for 60 x 60 cells, not for 100 x 100. Who navigates has what is published: the
  // localizer has no map, the planner an empty costmap; nobody one that is not the map.
  make_manager(Parameters().set("test.map_capacity", 4096));
  crom::Component viewer("viewer", "/", Parameters().arguments());
  auto dynamic_maps = reader_of(viewer, "/global_costmap/costmap");

  easynav::testing::LogCapture log;
  manager_->set_base_map(easynav::Costmap2D(make_grid(100, 100, 50, 50, crom::Time() + 10ns)));
  for (int i = 0; i < 3; ++i) {
    EXPECT_NO_THROW(manager_->update()) << "cycle " << i;
    ASSERT_NE(costmap_in_.get(), nullptr);
    EXPECT_EQ(costmap_in_.get()->width, 0u) << "cycle " << i;
  }
  EXPECT_EQ(map_in_.get(), nullptr);
  EXPECT_EQ(dynamic_maps.get(), nullptr);
  // Each told why, once.
  EXPECT_EQ(
    log.count({"[test] base map of 100 x 100 cells not published", "map_capacity is 4096"}), 1u);
  EXPECT_EQ(
    log.count(
      {"[test] costmap of 100 x 100 cells not published", "map_capacity is 4096"}, "ERROR"), 1u);
  EXPECT_EQ(
    log.count({"[test] dynamic map of 100 x 100 cells not published", "map_capacity is 4096"}),
    1u);

  // One that fits is published, everywhere.
  manager_->set_base_map(easynav::Costmap2D(make_grid(60, 60, 5, 5, crom::Time() + 20ns)));
  manager_->update();
  ASSERT_NE(map_in_.get(), nullptr);
  EXPECT_EQ(map_in_.get()->info.width, 60u);
  EXPECT_EQ(dynamic().getCost(5, 5), easynav::LETHAL_OBSTACLE);
  const auto * seen = dynamic_maps.get();
  ASSERT_TRUE(seen);
  EXPECT_EQ(seen->data[5 * 60 + 5], 100);
}

TEST_F(CostmapMapsManagerTest, AnIncomingMapLargerThanTheCapacityOfTheManagerIsNotPassedOn)
{
  // Whoever writes the topic sizes it; the manager cannot pass it on, and says so.
  make_manager(Parameters().set("test.map_capacity", 4096));
  crom::Component mapper("mapper", "/", Parameters().arguments());
  auto incoming = incoming_from(mapper);
  incoming.set(make_grid(100, 100, 50, 50));

  easynav::testing::LogCapture log;
  EXPECT_NO_THROW(manager_->update());
  EXPECT_EQ(map_in_.get(), nullptr);
  EXPECT_EQ(costmap_in_.get()->width, 0u) << "an empty costmap, not one of another map";
  EXPECT_EQ(log.count({"[test] base map of 100 x 100 cells not published"}), 1u);
}

TEST_F(CostmapMapsManagerTest, FiltersThatCannotBeMadeAreRefused)
{
  auto filters = [](const std::vector<std::string> & names) {
      return Parameters().set("test.filters", names);
    };

  // No plugin given, and one that does not exist.
  EXPECT_THROW(make_manager(filters({"obstacles"})), std::runtime_error);
  EXPECT_THROW(
    make_manager(filters({"obstacles"}).set("test.obstacles.plugin", "no_such/Filter")),
    std::runtime_error);
  // Names that are no names.
  EXPECT_THROW(
    make_manager(filters({"obstacles", "obstacles"}).set("test.obstacles.plugin",
    kObstaclesFilter)),
    std::runtime_error);
  EXPECT_THROW(
    make_manager(filters({"obstacles", ""}).set("test.obstacles.plugin", kObstaclesFilter)),
    std::runtime_error);
  // A filter that refuses its parameters.
  try {
    make_manager(
      filters({"inflation"}).set("test.inflation.plugin", kInflationFilter)
      .set("test.inflation.inflation_radius", -1.0));
    FAIL() << "a negative inflation radius was taken";
  } catch (const std::runtime_error & e) {
    EXPECT_NE(std::string(e.what()).find("Unable to initialize"), std::string::npos) << e.what();
    EXPECT_NE(std::string(e.what()).find("inflation_radius"), std::string::npos) << e.what();
  }
}

TEST_F(CostmapMapsManagerTest, ObstaclesSeenThroughTheTransformsOfTheCycleAreMarkedAndInflated)
{
  make_manager(
    Parameters().set("test.filters", std::vector<std::string>{"obstacles", "inflation"})
    .set("test.obstacles.plugin", kObstaclesFilter)
    .set("test.inflation.plugin", kInflationFilter)
    .set("test.inflation.inflation_radius", 0.5));
  manager_->set_base_map(free_map(crom::Time() + 10ns));

  // The transforms of the cycles that run update(): the ones the filters are given.
  const crom::Time told = node_->now() - 10ms;
  ASSERT_TRUE(
    manager_->get_tf().set("map", "laser", told, crom::Transform::from_xy_yaw(1.02, 1.02, 0.0)));

  easynav::PointPerception perception;
  perception.frame_id = "laser";
  perception.stamp = told;
  perception.valid = true;
  perception.data.push_back(pcl::PointXYZ(1.0f, 0.0f, 0.3f));
  sensors_.tell("scan", perception);

  crom::Component viewer("viewer", "/", Parameters().arguments());
  auto dynamic_maps = reader_of(viewer, "/global_costmap/costmap");

  manager_->update();

  EXPECT_EQ(dynamic().getCost(20, 10), easynav::LETHAL_OBSTACLE);
  EXPECT_EQ(dynamic().getCost(21, 10), easynav::INSCRIBED_INFLATED_OBSTACLE);
  EXPECT_GT(dynamic().getCost(24, 10), easynav::FREE_SPACE);
  EXPECT_EQ(dynamic().getCost(30, 30), easynav::FREE_SPACE);
  // What is seen is not part of the base map.
  EXPECT_EQ(base().getCost(20, 10), easynav::FREE_SPACE);
  // The map is of the instant of what it was made with, and is published with it.
  EXPECT_EQ(easynav::to_time(costmap_in_.get()->header.stamp), told);
  const auto * seen = dynamic_maps.get();
  ASSERT_TRUE(seen);
  EXPECT_EQ(easynav::to_time(seen->header.stamp), told);
  EXPECT_EQ(seen->data[10 * 40 + 20], 100);
  EXPECT_EQ(seen->data[10 * 40 + 21], 99);

  // The obstacle moves: the dynamic map is made again from the base map in every cycle.
  perception.data.clear();
  perception.data.push_back(pcl::PointXYZ(2.0f, 1.0f, 0.3f));
  sensors_.tell("scan", perception);
  manager_->update();
  EXPECT_EQ(dynamic().getCost(20, 10), easynav::FREE_SPACE);
  EXPECT_EQ(dynamic().getCost(21, 10), easynav::FREE_SPACE);
  EXPECT_EQ(dynamic().getCost(30, 20), easynav::LETHAL_OBSTACLE);
  EXPECT_EQ(dynamic().getCost(30, 21), easynav::INSCRIBED_INFLATED_OBSTACLE);
}

TEST_F(CostmapMapsManagerTest, TheObstaclesOfTheBaseMapAreInflatedToo)
{
  make_manager(
    Parameters().set("test.filters", std::vector<std::string>{"inflation"})
    .set("test.inflation.plugin", kInflationFilter));
  crom::Component mapper("mapper", "/", Parameters().arguments());
  auto incoming = incoming_from(mapper);
  incoming.set(make_grid(20, 20, 10, 10));
  manager_->update();
  EXPECT_EQ(dynamic().getCost(10, 10), easynav::LETHAL_OBSTACLE);
  EXPECT_EQ(dynamic().getCost(11, 10), easynav::INSCRIBED_INFLATED_OBSTACLE);
  // The base map stays as it came.
  EXPECT_EQ(base().getCost(11, 10), easynav::FREE_SPACE);

  // Another map: nothing of the first one is left.
  incoming.set(make_grid(20, 20, 3, 3));
  manager_->update();
  EXPECT_EQ(dynamic().getCost(10, 10), easynav::FREE_SPACE);
  EXPECT_EQ(dynamic().getCost(11, 10), easynav::FREE_SPACE);
  EXPECT_EQ(dynamic().getCost(4, 3), easynav::INSCRIBED_INFLATED_OBSTACLE);
}

TEST_F(CostmapMapsManagerTest, AFilterThatFailsDoesNotKeepTheOthersNorTheMapFromBeingTold)
{
  make_manager(
    Parameters().set("test.filters", std::vector<std::string>{"obstacles"})
    .set("test.obstacles.plugin", kObstaclesFilter));
  auto failing = std::make_shared<FailingFilter>();
  failing->initialize(*node_, "test.failing");
  manager_->add_first_filter(failing);
  manager_->set_base_map(free_map(crom::Time() + 10ns));

  easynav::PointPerception perception;
  perception.stamp = node_->now();  // Of now: older ones are not used.
  perception.frame_id = "map";
  perception.valid = true;
  perception.data.push_back(pcl::PointXYZ(1.02f, 1.02f, 0.3f));
  sensors_.tell("scan", perception);

  crom::Component viewer("viewer", "/", Parameters().arguments());
  auto dynamic_maps = reader_of(viewer, "/global_costmap/costmap");

  easynav::testing::LogCapture log;
  for (int i = 0; i < 3; ++i) {
    EXPECT_NO_THROW(manager_->update()) << "cycle " << i;
    // The one after it still marks what is seen, and the map is still told.
    EXPECT_EQ(dynamic().getCost(10, 10), easynav::LETHAL_OBSTACLE) << "cycle " << i;
    ASSERT_TRUE(dynamic_maps.updated()) << "cycle " << i;
    const auto * seen = dynamic_maps.get();
    ASSERT_TRUE(seen);
    EXPECT_EQ(seen->data[10 * 40 + 10], 100);
  }
  // Told about once.
  EXPECT_EQ(log.count({"[test] filter [test.failing] failed", "broken on purpose"}, "ERROR"), 1u);
}

TEST_F(CostmapMapsManagerTest, InitializedAgainItStartsFromScratch)
{
  const auto parameters =
    Parameters().set("test.filters", std::vector<std::string>{"inflation"})
    .set("test.inflation.plugin", kInflationFilter);
  make_manager(parameters);
  manager_->set_base_map(easynav::Costmap2D(make_grid(20, 20, 10, 10, crom::Time() + 10ns)));
  manager_->update();
  EXPECT_EQ(dynamic().getCost(11, 10), easynav::INSCRIBED_INFLATED_OBSTACLE);

  // The same plugin, initialized again on its component: no map, and one filter, not two.
  ASSERT_NO_THROW(manager_->initialize(*node_, "test"));
  easynav::testing::LogCapture log;
  manager_->update();
  EXPECT_EQ(dynamic().getSizeInCellsX(), 0u) << "no map";
  EXPECT_EQ(log.count({"failed"}, ""), 0u);

  manager_->set_base_map(easynav::Costmap2D(make_grid(20, 20, 3, 3, crom::Time() + 20ns)));
  manager_->update();
  EXPECT_EQ(dynamic().getCost(4, 3), easynav::INSCRIBED_INFLATED_OBSTACLE);
  EXPECT_EQ(dynamic().getCost(11, 10), easynav::FREE_SPACE);
}

TEST_F(CostmapMapsManagerTest, ABaseMapSetBeforeItIsInitializedIsKept)
{
  node_ = std::make_unique<crom::Component>("maps_manager_node", "/", Parameters().arguments());
  manager_ = std::make_unique<TestableMapsManager>();
  // Nothing to publish it on yet: no crash.
  const auto grid = make_grid(10, 10, 5, 5, crom::Time() + 10ns);
  EXPECT_NO_THROW(manager_->set_base_map(easynav::Costmap2D(grid)));
}
