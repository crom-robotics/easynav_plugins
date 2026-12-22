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
#include "easynav_common/types/NavState.hpp"

#include "easynav_costmap_common/costmap_2d.hpp"
#include "easynav_costmap_common/cost_values.hpp"
#include "easynav_costmap_maps_manager/CostmapMapsManager.hpp"
#include "easynav_costmap_maps_manager/map_io.hpp"
#include "easynav_sensors/types/PointPerception.hpp"

#include "crom/nav_msgs/msg/occupancy_grid.hpp"
#include "crom/nav_msgs/msg/odometry.hpp"
#include "crom/std_srvs/srv/trigger.hpp"

using easynav::NavState;
using easynav::testing::Parameters;
using crom::nav_msgs::msg::OccupancyGrid;
using crom::std_srvs::srv::Trigger;
using namespace std::chrono_literals;

namespace
{

constexpr char kMapTopic[] = "/maps_manager_node/test/map";
constexpr char kDynamicMapTopic[] = "/maps_manager_node/test/dynamic_map";

constexpr char kObstaclesFilter[] =
  "easynav_costmap_maps_manager/CostmapMapsManager/ObstaclesFilter";
constexpr char kInflationFilter[] =
  "easynav_costmap_maps_manager/CostmapMapsManager/InflationFilter";

class TestableMapsManager : public easynav::CostmapMapsManager
{
public:
  using CostmapMapsManager::update;

  // One update as its node runs it: a new cycle of its view of the navigation state, in a
  // cycle of its component. Returns the time of that cycle.
  crom::Time update()
  {
    crom::Time now;
    easynav::testing::in_cycles(
      get_component(), [&](crom::Cycle & cycle) {
        now = cycle.now();
        nav_state->begin_cycle();
        internal_update(cycle, *nav_state);
      });
    return now;
  }

  // The view of its node: "maps_manager_node".
  NavState * nav_state {nullptr};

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
  void update(NavState &, easynav::CostmapLayers & layers) override
  {
    layers.map.setCost(0, 0, easynav::LETHAL_OBSTACLE);  // Half done, then it fails.
    throw std::runtime_error("broken on purpose");
  }
};

// A filter that says what it is given, and tries what a filter must not do.
class ProbeFilter : public easynav::CostmapFilter
{
public:
  void on_initialize() override {}
  void update(NavState & nav_state, easynav::CostmapLayers & layers) override
  {
    ++updates;
    now = cycle().now();
    tf = &get_tf();
    owner = nav_state.owner();
    had_map = nav_state.has("map");
    sees_pose = nav_state.has("robot_pose");
    base_cells = layers.base.getSizeInCellsX();
    if (layers.map.getSizeInCellsX() > 0) {
      layers.map.setCost(0, 0, 77);
    }
  }
  using CostmapFilter::get_tf;

  int updates {0};
  crom::Time now;
  crom::Tf * tf {nullptr};
  std::string owner;
  bool had_map {false};
  bool sees_pose {false};
  unsigned int base_cells {0};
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
    manager_->nav_state = &mine_;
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

  // A reader of an occupancy grid the manager publishes: kMapTopic or kDynamicMapTopic.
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

  // The base map, as the last on the topic of the manager says it (for people and tools).
  easynav::Costmap2D base()
  {
    const auto * grid = map_in_.get();
    EXPECT_NE(grid, nullptr) << "nothing on " << kMapTopic;
    return grid ? easynav::Costmap2D(*grid) : easynav::Costmap2D();
  }

  // What another node (the planner) reads in a new cycle of its own: "map.base", "map" and
  // "map_time" of the navigation state.
  easynav::Costmap2D nav_base()
  {
    planner_.begin_cycle();
    EXPECT_TRUE(planner_.has("map.base")) << "no map.base in the navigation state";
    return planner_.has("map.base") ? planner_.get<easynav::Costmap2D>("map.base") :
           easynav::Costmap2D();
  }

  easynav::Costmap2D dynamic()
  {
    planner_.begin_cycle();
    EXPECT_TRUE(planner_.has("map")) << "no map in the navigation state";
    return planner_.has("map") ? planner_.get<easynav::Costmap2D>("map") : easynav::Costmap2D();
  }

  crom::Time map_time()
  {
    planner_.begin_cycle();
    EXPECT_TRUE(planner_.has("map_time")) << "no map_time in the navigation state";
    return planner_.has("map_time") ? planner_.get<crom::Time>("map_time") : crom::Time();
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
  // The navigation state all the nodes share, as each one sees it.
  NavState state_;
  NavState mine_ {state_.view("maps_manager_node")};
  NavState planner_ {state_.view("planner_node")};
  easynav::testing::Sensors sensors_ {state_};
  // What people and tools look at.
  crom::Component viewer_ {"viewer_node", "/", Parameters().arguments()};
  crom::In<OccupancyGrid> map_in_ {viewer_.connect_in<OccupancyGrid>(kMapTopic, latched())};
};

TEST_F(CostmapMapsManagerTest, TheBaseMapGoesOnMapAndTheCostmapIsMadeOfIt)
{
  make_manager();
  const crom::Time stamp = crom::Time() + 10s;
  manager_->set_base_map(easynav::Costmap2D(make_grid(10, 10, 2, 2, stamp)));
  EXPECT_EQ(base().getCost(2, 2), easynav::LETHAL_OBSTACLE);
  EXPECT_EQ(base().getCost(1, 1), easynav::FREE_SPACE);
  EXPECT_EQ(base().getLastModifiedStamp(), stamp);

  // Nothing in the navigation state until the manager runs.
  EXPECT_FALSE(planner_.has("map.base"));
  EXPECT_FALSE(planner_.has("map"));
  EXPECT_FALSE(planner_.has("map_time"));

  const crom::Time now = manager_->update();
  EXPECT_EQ(state_.changes("map"), 1u);
  const auto made = dynamic();
  EXPECT_EQ(made.getCost(2, 2), easynav::LETHAL_OBSTACLE);
  EXPECT_EQ(made.getCost(1, 1), easynav::FREE_SPACE);
  EXPECT_EQ(made.getSizeInCellsX(), 10u);
  EXPECT_DOUBLE_EQ(made.getResolution(), static_cast<double>(0.2f));
  EXPECT_DOUBLE_EQ(made.getOriginX(), -1.0);
  // Without filters that say more, the map is of the cycle that made it.
  EXPECT_EQ(map_time(), now);
  EXPECT_EQ(nav_base().getCost(2, 2), easynav::LETHAL_OBSTACLE);
  EXPECT_EQ(nav_base().getLastModifiedStamp(), stamp);

  // Another base map: the next map is made of it.
  manager_->set_base_map(easynav::Costmap2D(make_grid(10, 10, 3, 3, crom::Time() + 20s)));
  manager_->update();
  EXPECT_EQ(dynamic().getCost(3, 3), easynav::LETHAL_OBSTACLE);
  EXPECT_EQ(dynamic().getCost(2, 2), easynav::FREE_SPACE);
  EXPECT_EQ(nav_base().getCost(3, 3), easynav::LETHAL_OBSTACLE);
  EXPECT_EQ(nav_base().getCost(2, 2), easynav::FREE_SPACE);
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
  EXPECT_EQ(nav_base().getCost(5, 5), easynav::LETHAL_OBSTACLE);
  EXPECT_EQ(nav_base().getLastModifiedStamp(), now);
  EXPECT_EQ(dynamic().getCost(5, 5), easynav::LETHAL_OBSTACLE);
}

TEST_F(CostmapMapsManagerTest, WithoutAMapItStillRunsAndSaysSo)
{
  make_manager();
  for (int i = 0; i < 3; ++i) {
    EXPECT_NO_THROW(manager_->update()) << "cycle " << i;
    EXPECT_EQ(state_.changes("map"), static_cast<std::uint64_t>(i + 1)) << "a map in every cycle";
    EXPECT_EQ(dynamic().getSizeInCellsX(), 0u) << "with no cells: nothing to plan on";
    EXPECT_EQ(nav_base().getSizeInCellsX(), 0u) << "nor to localize in";
  }
  EXPECT_EQ(state_.changes("map.base"), 1u) << "the base map, only when it changes";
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

TEST_F(CostmapMapsManagerTest, TheMapKeepsTheCostsAnOccupancyGridCannotSay)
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
  const auto made = dynamic();
  ASSERT_EQ(made.getSizeInCellsX(), 40u);
  EXPECT_EQ(made.getCost(6, 5), easynav::INSCRIBED_INFLATED_OBSTACLE);
  EXPECT_EQ(made.getCost(5, 5), easynav::LETHAL_OBSTACLE);
  // Every cost of the map the manager made, exactly.
  bool some_slope = false;
  for (unsigned int i = 0; i < 1600; ++i) {
    const auto cost = made.getCost(i);
    some_slope = some_slope ||
      (cost > easynav::FREE_SPACE && cost < easynav::INSCRIBED_INFLATED_OBSTACLE);
  }
  EXPECT_TRUE(some_slope) << "the inflation slope is there, cost by cost";
}

TEST_F(CostmapMapsManagerTest, TheMapsOfTheNavStateHaveNoCapacity)
{
  // 1024 bytes for the topics: a map of 40 x 40 cells (1600) does not fit there. The
  // navigation state has it all the same: who navigates never works on an old one.
  make_manager(Parameters().set("test.map_capacity", 1024));
  manager_->set_base_map(easynav::Costmap2D(make_grid(10, 10, 5, 5, crom::Time() + 10ns)));
  manager_->update();
  ASSERT_EQ(dynamic().getSizeInCellsX(), 10u);

  manager_->set_base_map(free_map(crom::Time() + 20ns));
  easynav::testing::LogCapture log;
  const crom::Time now = manager_->update();
  EXPECT_EQ(dynamic().getSizeInCellsX(), 40u);
  EXPECT_EQ(nav_base().getSizeInCellsX(), 40u);
  EXPECT_EQ(map_time(), now);
  EXPECT_EQ(log.count({"not published"}, "ERROR"), 0u);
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
  auto maps = viewer.connect_in<OccupancyGrid>(kMapTopic, latched());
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
  auto maps = reader_of(viewer, kDynamicMapTopic);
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
  auto maps = reader_of(viewer, kMapTopic);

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
  auto maps = reader_of(viewer, kMapTopic);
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

TEST_F(CostmapMapsManagerTest, AMapThatDoesNotFitItsTopicsIsNotPublishedThereAndIsStillTheMap)
{
  // Room for 60 x 60 cells, not for 100 x 100, on the topics for people. Who navigates
  // reads the navigation state, and has the map.
  make_manager(Parameters().set("test.map_capacity", 4096));
  crom::Component viewer("viewer", "/", Parameters().arguments());
  auto dynamic_maps = reader_of(viewer, kDynamicMapTopic);

  easynav::testing::LogCapture log;
  manager_->set_base_map(easynav::Costmap2D(make_grid(100, 100, 50, 50, crom::Time() + 10ns)));
  for (int i = 0; i < 3; ++i) {
    EXPECT_NO_THROW(manager_->update()) << "cycle " << i;
    EXPECT_EQ(dynamic().getSizeInCellsX(), 100u) << "cycle " << i;
    EXPECT_EQ(dynamic().getCost(50, 50), easynav::LETHAL_OBSTACLE) << "cycle " << i;
    EXPECT_EQ(nav_base().getSizeInCellsX(), 100u) << "cycle " << i;
  }
  EXPECT_EQ(map_in_.get(), nullptr);
  EXPECT_EQ(dynamic_maps.get(), nullptr);
  // Each told why, once.
  EXPECT_EQ(
    log.count({"[test] base map of 100 x 100 cells not published", "map_capacity is 4096"}), 1u);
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
  // Whoever writes the topic sizes it; the manager cannot pass it on to its own, and says
  // so. It is the map all the same.
  make_manager(Parameters().set("test.map_capacity", 4096));
  crom::Component mapper("mapper", "/", Parameters().arguments());
  auto incoming = incoming_from(mapper);
  incoming.set(make_grid(100, 100, 50, 50));

  easynav::testing::LogCapture log;
  EXPECT_NO_THROW(manager_->update());
  EXPECT_EQ(map_in_.get(), nullptr);
  EXPECT_EQ(nav_base().getCost(50, 50), easynav::LETHAL_OBSTACLE);
  EXPECT_EQ(dynamic().getCost(50, 50), easynav::LETHAL_OBSTACLE);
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
  auto dynamic_maps = reader_of(viewer, kDynamicMapTopic);

  manager_->update();

  EXPECT_EQ(dynamic().getCost(20, 10), easynav::LETHAL_OBSTACLE);
  EXPECT_EQ(dynamic().getCost(21, 10), easynav::INSCRIBED_INFLATED_OBSTACLE);
  EXPECT_GT(dynamic().getCost(24, 10), easynav::FREE_SPACE);
  EXPECT_EQ(dynamic().getCost(30, 30), easynav::FREE_SPACE);
  // What is seen is not part of the base map.
  EXPECT_EQ(base().getCost(20, 10), easynav::FREE_SPACE);
  // The map is of the instant of what it was made with, and is published with it.
  EXPECT_EQ(map_time(), told);
  EXPECT_EQ(nav_base().getCost(20, 10), easynav::FREE_SPACE);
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
  auto dynamic_maps = reader_of(viewer, kDynamicMapTopic);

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

TEST_F(CostmapMapsManagerTest, InitializedAgainItGoesOnWithTheMapOfTheNavState)
{
  const auto parameters =
    Parameters().set("test.filters", std::vector<std::string>{"inflation"})
    .set("test.inflation.plugin", kInflationFilter);
  make_manager(parameters);
  manager_->set_base_map(easynav::Costmap2D(make_grid(20, 20, 10, 10, crom::Time() + 10ns)));
  manager_->update();
  EXPECT_EQ(dynamic().getCost(11, 10), easynav::INSCRIBED_INFLATED_OBSTACLE);

  // The same plugin, initialized again on its component: one filter, not two, and no map
  // of its own. The maps stay in the navigation state meanwhile.
  ASSERT_NO_THROW(manager_->initialize(*node_, "test"));
  EXPECT_EQ(nav_base().getCost(10, 10), easynav::LETHAL_OBSTACLE);
  EXPECT_EQ(dynamic().getCost(11, 10), easynav::INSCRIBED_INFLATED_OBSTACLE);

  // It has no newer map: the one of the navigation state is still the map.
  easynav::testing::LogCapture log;
  manager_->update();
  EXPECT_EQ(state_.changes("map.base"), 1u) << "not set again";
  EXPECT_EQ(nav_base().getCost(10, 10), easynav::LETHAL_OBSTACLE);
  EXPECT_EQ(dynamic().getCost(10, 10), easynav::LETHAL_OBSTACLE);
  EXPECT_EQ(dynamic().getCost(11, 10), easynav::INSCRIBED_INFLATED_OBSTACLE);
  EXPECT_EQ(base().getCost(10, 10), easynav::LETHAL_OBSTACLE) << "and told again on its topic";
  EXPECT_EQ(log.count({"failed"}, ""), 0u);

  manager_->set_base_map(easynav::Costmap2D(make_grid(20, 20, 3, 3, crom::Time() + 20ns)));
  manager_->update();
  EXPECT_EQ(dynamic().getCost(4, 3), easynav::INSCRIBED_INFLATED_OBSTACLE);
  EXPECT_EQ(dynamic().getCost(11, 10), easynav::FREE_SPACE);
  EXPECT_EQ(nav_base().getCost(3, 3), easynav::LETHAL_OBSTACLE);
}

TEST_F(CostmapMapsManagerTest, ABaseMapSetBeforeItIsInitializedIsKept)
{
  node_ = std::make_unique<crom::Component>("maps_manager_node", "/", Parameters().arguments());
  manager_ = std::make_unique<TestableMapsManager>();
  // Nothing to publish it on yet: no crash.
  const auto grid = make_grid(10, 10, 5, 5, crom::Time() + 10ns);
  EXPECT_NO_THROW(manager_->set_base_map(easynav::Costmap2D(grid)));
}

// ─── The maps in the navigation state ───────────────────────────────────────────────────────

TEST_F(CostmapMapsManagerTest, SyncBaseMapPrefersNewerNavStateMap)
{
  // Another writer of the base map (the system opened the key to it).
  state_.allow_any_writer("map.base");
  NavState mapper = state_.view("mapper_node");
  make_manager();

  const crom::Time older = crom::Time() + 10s;
  const crom::Time newer = crom::Time() + 20s;
  manager_->set_base_map(easynav::Costmap2D(make_grid(10, 10, 1, 1, older)));
  mapper.set("map.base", easynav::Costmap2D(make_grid(10, 10, 2, 2, newer)));

  manager_->update();

  EXPECT_EQ(nav_base().getLastModifiedStamp(), newer);
  EXPECT_EQ(state_.changes("map.base"), 1u) << "taken, not set again";
  const auto made = dynamic();
  EXPECT_EQ(made.getLastModifiedStamp(), newer);
  EXPECT_EQ(made.getCost(2, 2), easynav::LETHAL_OBSTACLE);
  EXPECT_EQ(made.getCost(1, 1), easynav::FREE_SPACE);
  // And told to people as the base map.
  EXPECT_EQ(base().getCost(2, 2), easynav::LETHAL_OBSTACLE);
  EXPECT_EQ(base().getLastModifiedStamp(), newer);

  // Later too: a newer one of the other writer is taken, an older one is replaced.
  mapper.set("map.base", easynav::Costmap2D(make_grid(10, 10, 6, 6, crom::Time() + 30s)));
  manager_->update();
  EXPECT_EQ(dynamic().getCost(6, 6), easynav::LETHAL_OBSTACLE);
  EXPECT_EQ(dynamic().getCost(2, 2), easynav::FREE_SPACE);
  mapper.set("map.base", easynav::Costmap2D(make_grid(10, 10, 7, 7, crom::Time() + 5s)));
  manager_->update();
  EXPECT_EQ(nav_base().getCost(6, 6), easynav::LETHAL_OBSTACLE);
  EXPECT_EQ(nav_base().getCost(7, 7), easynav::FREE_SPACE);
  EXPECT_EQ(dynamic().getCost(6, 6), easynav::LETHAL_OBSTACLE);
}

TEST_F(CostmapMapsManagerTest, SyncBaseMapPrefersNewerInternalMap)
{
  state_.allow_any_writer("map.base");
  NavState mapper = state_.view("mapper_node");
  make_manager();

  const crom::Time older = crom::Time() + 10s;
  const crom::Time newer = crom::Time() + 20s;
  manager_->set_base_map(easynav::Costmap2D(make_grid(10, 10, 3, 3, newer)));
  mapper.set("map.base", easynav::Costmap2D(make_grid(10, 10, 4, 4, older)));

  manager_->update();

  EXPECT_EQ(nav_base().getLastModifiedStamp(), newer);
  const auto made = dynamic();
  EXPECT_EQ(made.getLastModifiedStamp(), newer);
  EXPECT_EQ(made.getCost(3, 3), easynav::LETHAL_OBSTACLE);
  EXPECT_EQ(made.getCost(4, 4), easynav::FREE_SPACE);
}

TEST_F(CostmapMapsManagerTest, IncomingMapTopicUpdatesInternalAndNavState)
{
  make_manager();
  crom::Component mapper("mapper", "/", Parameters().arguments());
  auto incoming = incoming_from(mapper);
  incoming.set(make_grid(10, 10, 5, 5, crom::Time() + 123s));

  manager_->update();

  const auto base_after = nav_base();
  EXPECT_EQ(base_after.getCost(5, 5), easynav::LETHAL_OBSTACLE);
  EXPECT_GT(base_after.getLastModifiedStamp(), crom::Time());
  const auto made = dynamic();
  EXPECT_EQ(made.getCost(5, 5), easynav::LETHAL_OBSTACLE);
  EXPECT_EQ(made.getLastModifiedStamp(), base_after.getLastModifiedStamp());
}

TEST_F(CostmapMapsManagerTest, TheKeysAreTheOfficialOnesWithTheirTypes)
{
  make_manager(
    Parameters().set("test.filters", std::vector<std::string>{"obstacles", "inflation"})
    .set("test.obstacles.plugin", kObstaclesFilter)
    .set("test.inflation.plugin", kInflationFilter));
  manager_->set_base_map(free_map(crom::Time() + 10ns));
  easynav::PointPerception perception;
  perception.stamp = node_->now();
  perception.frame_id = "map";
  perception.valid = true;
  perception.data.push_back(pcl::PointXYZ(1.02f, 1.02f, 0.3f));
  sensors_.tell("scan", perception);
  manager_->update();

  EXPECT_EQ(
    state_.keys_of<easynav::Costmap2D>(), (std::vector<std::string>{"map", "map.base"}));
  EXPECT_EQ(state_.keys_of<crom::Time>(), std::vector<std::string>{"map_time"});
  // Where the obstacles are is between its filters: not a key.
  EXPECT_FALSE(planner_.has("map.obstacle_bounds"));
  EXPECT_TRUE(state_.keys_of<easynav::ObstacleBounds>().empty());

  // Shown as text for people.
  const std::string text = state_.debug_string();
  EXPECT_NE(text.find("map = Costmap2D of (40 x 40) with resolution 0.1"), std::string::npos) <<
    text;
  EXPECT_NE(text.find("map.base = Costmap2D of (40 x 40) with resolution 0.1"),
    std::string::npos) << text;
}

TEST_F(CostmapMapsManagerTest, OnlyTheMapsManagerNodeWritesTheMaps)
{
  make_manager();
  manager_->set_base_map(free_map(crom::Time() + 10ns));
  manager_->update();

  NavState other = state_.view("planner_node");
  EXPECT_THROW(other.set("map", free_map(crom::Time())), std::runtime_error);
  EXPECT_THROW(other.set("map.base", free_map(crom::Time())), std::runtime_error);
  EXPECT_THROW(other.set("map_time", crom::Time()), std::runtime_error);
  // And as what they are: a map of another type is not a map.
  EXPECT_THROW(mine_.set("map", 3), std::runtime_error);
  EXPECT_THROW((void)planner_.get<OccupancyGrid>("map"), std::runtime_error);

  // The manager goes on writing them.
  const crom::Time now = manager_->update();
  EXPECT_EQ(map_time(), now);
  EXPECT_EQ(state_.changes("map"), 2u);
}

TEST_F(CostmapMapsManagerTest, TheMapIsSetOnceInEveryUpdateAndTheBaseMapOnlyWhenItChanges)
{
  make_manager(
    Parameters().set("test.filters", std::vector<std::string>{"inflation"})
    .set("test.inflation.plugin", kInflationFilter));
  manager_->set_base_map(easynav::Costmap2D(make_grid(10, 10, 5, 5, crom::Time() + 10ns)));

  for (std::uint64_t i = 1; i <= 5; ++i) {
    const crom::Time now = manager_->update();
    EXPECT_EQ(state_.changes("map"), i);
    EXPECT_EQ(state_.changes("map_time"), i);
    EXPECT_EQ(state_.changes("map.base"), 1u) << "update " << i;
    EXPECT_EQ(map_time(), now);
  }

  // A base map of the same stamp, and another one: it changed all the same.
  manager_->set_base_map(easynav::Costmap2D(make_grid(10, 10, 2, 2, crom::Time() + 10ns)));
  manager_->update();
  EXPECT_EQ(state_.changes("map.base"), 2u);
  EXPECT_EQ(nav_base().getCost(2, 2), easynav::LETHAL_OBSTACLE);
  EXPECT_EQ(nav_base().getCost(5, 5), easynav::FREE_SPACE);

  // One of an older stamp is this manager's too: it is the base map now.
  manager_->set_base_map(easynav::Costmap2D(make_grid(10, 10, 8, 8, crom::Time() + 1ns)));
  manager_->update();
  EXPECT_EQ(state_.changes("map.base"), 3u);
  EXPECT_EQ(nav_base().getCost(8, 8), easynav::LETHAL_OBSTACLE);
  EXPECT_EQ(dynamic().getCost(8, 8), easynav::LETHAL_OBSTACLE);

  // One that arrives on its topic, as well.
  crom::Component mapper("mapper", "/", Parameters().arguments());
  auto incoming = incoming_from(mapper);
  incoming.set(make_grid(6, 6, 1, 1));
  manager_->update();
  manager_->update();
  EXPECT_EQ(state_.changes("map.base"), 4u);
  EXPECT_EQ(nav_base().getSizeInCellsX(), 6u);
}

TEST_F(CostmapMapsManagerTest, WhatAReaderHasHoldsStillInItsCycleWhileTheManagerGoesOn)
{
  make_manager(
    Parameters().set("test.filters", std::vector<std::string>{"obstacles", "inflation"})
    .set("test.obstacles.plugin", kObstaclesFilter)
    .set("test.inflation.plugin", kInflationFilter));
  manager_->set_base_map(free_map(crom::Time() + 10ns));
  easynav::PointPerception perception;
  perception.stamp = node_->now();
  perception.frame_id = "map";
  perception.valid = true;
  perception.data.push_back(pcl::PointXYZ(1.02f, 1.02f, 0.3f));
  sensors_.tell("scan", perception);
  const crom::Time first = manager_->update();

  // The cycle of a reader: the maps it has, not copies.
  planner_.begin_cycle();
  const easynav::Costmap2D & map = planner_.get<easynav::Costmap2D>("map");
  const easynav::Costmap2D & base_map = planner_.get<easynav::Costmap2D>("map.base");
  const crom::Time & time = planner_.get<crom::Time>("map_time");
  const easynav::Costmap2D snapshot = map;
  ASSERT_EQ(map.getCost(10, 10), easynav::LETHAL_OBSTACLE);
  ASSERT_EQ(map.getCost(11, 10), easynav::INSCRIBED_INFLATED_OBSTACLE);

  // The manager goes on: the obstacle moves in every update, and the base map changes.
  for (int i = 0; i < 40; ++i) {
    perception.data.clear();
    perception.data.push_back(pcl::PointXYZ(0.52f + 0.1f * static_cast<float>(i % 20), 3.02f,
      0.3f));
    sensors_.tell("scan", perception);
    if (i == 10) {
      manager_->set_base_map(easynav::Costmap2D(make_grid(10, 10, 5, 5, crom::Time() + 20s)));
    }
    manager_->update();

    ASSERT_EQ(&planner_.get<easynav::Costmap2D>("map"), &map) << "update " << i;
    ASSERT_EQ(map.getSizeInCellsX(), 40u) << "update " << i;
    ASSERT_EQ(map.getCost(10, 10), easynav::LETHAL_OBSTACLE) << "update " << i;
    ASSERT_EQ(map.getCost(11, 10), easynav::INSCRIBED_INFLATED_OBSTACLE) << "update " << i;
    ASSERT_EQ(base_map.getSizeInCellsX(), 40u) << "update " << i;
    ASSERT_EQ(base_map.getCost(10, 10), easynav::FREE_SPACE) << "update " << i;
    ASSERT_EQ(time, first) << "update " << i;
  }
  for (unsigned int i = 0; i < 1600; ++i) {
    ASSERT_EQ(map.getCost(i), snapshot.getCost(i)) << "cell " << i;
  }

  // Its next cycle: the latest ones, together.
  planner_.begin_cycle();
  const easynav::Costmap2D & latest = planner_.get<easynav::Costmap2D>("map");
  EXPECT_EQ(latest.getSizeInCellsX(), 10u);
  EXPECT_EQ(planner_.get<easynav::Costmap2D>("map.base").getSizeInCellsX(), 10u);
  EXPECT_GT(planner_.get<crom::Time>("map_time"), first);
}

TEST_F(CostmapMapsManagerTest, AMapKeptBeyondTheCycleIsACopyOfItsOwn)
{
  make_manager();
  manager_->set_base_map(easynav::Costmap2D(make_grid(10, 10, 5, 5, crom::Time() + 10ns)));
  manager_->update();

  planner_.begin_cycle();
  const std::shared_ptr<const easynav::Costmap2D> kept =
    planner_.get_ptr<easynav::Costmap2D>("map");
  EXPECT_NE(kept.get(), &planner_.get<easynav::Costmap2D>("map"));

  manager_->set_base_map(easynav::Costmap2D(make_grid(4, 4, 1, 1, crom::Time() + 20ns)));
  for (int i = 0; i < 5; ++i) {
    manager_->update();
    planner_.begin_cycle();
  }
  EXPECT_EQ(kept->getSizeInCellsX(), 10u);
  EXPECT_EQ(kept->getCost(5, 5), easynav::LETHAL_OBSTACLE);
  EXPECT_EQ(dynamic().getSizeInCellsX(), 4u);
}

TEST_F(CostmapMapsManagerTest, TheFiltersNeverTouchTheBaseMapOfTheNavState)
{
  make_manager(
    Parameters().set("test.filters", std::vector<std::string>{"obstacles", "inflation"})
    .set("test.obstacles.plugin", kObstaclesFilter)
    .set("test.inflation.plugin", kInflationFilter));
  manager_->set_base_map(free_map(crom::Time() + 10ns));
  easynav::PointPerception perception;
  perception.stamp = node_->now();
  perception.frame_id = "map";
  perception.valid = true;
  perception.data.push_back(pcl::PointXYZ(1.02f, 1.02f, 0.3f));
  sensors_.tell("scan", perception);

  for (int i = 0; i < 5; ++i) {
    manager_->update();
    const auto base_map = nav_base();
    for (unsigned int cell = 0; cell < 1600; ++cell) {
      ASSERT_EQ(base_map.getCost(cell), easynav::FREE_SPACE) << "update " << i << " cell " << cell;
    }
    EXPECT_EQ(base_map.getLastModifiedStamp(), crom::Time() + 10ns);
    EXPECT_EQ(dynamic().getCost(10, 10), easynav::LETHAL_OBSTACLE);
  }
  EXPECT_EQ(state_.changes("map.base"), 1u);
}

TEST_F(CostmapMapsManagerTest, TheMapsSurviveAManagerAndTheNextOneGoesOnWithThem)
{
  make_manager();
  manager_->set_base_map(easynav::Costmap2D(make_grid(10, 10, 5, 5, crom::Time() + 10s)));
  const crom::Time first = manager_->update();

  // The node is cleaned up: its plugin goes, the maps stay for who reads them.
  manager_.reset();
  EXPECT_EQ(nav_base().getCost(5, 5), easynav::LETHAL_OBSTACLE);
  EXPECT_EQ(dynamic().getCost(5, 5), easynav::LETHAL_OBSTACLE);
  EXPECT_EQ(map_time(), first);

  // Configured again with no map of its own: it goes on with the one there is.
  make_manager();
  EXPECT_EQ(dynamic().getCost(5, 5), easynav::LETHAL_OBSTACLE) << "still there before it runs";
  const crom::Time second = manager_->update();
  EXPECT_EQ(state_.changes("map.base"), 1u);
  EXPECT_EQ(nav_base().getCost(5, 5), easynav::LETHAL_OBSTACLE);
  EXPECT_EQ(dynamic().getCost(5, 5), easynav::LETHAL_OBSTACLE);
  EXPECT_EQ(map_time(), second);
  EXPECT_GT(second, first);

  // And a map of the new one, newer, is the map from then on.
  manager_->set_base_map(easynav::Costmap2D(make_grid(8, 8, 1, 1, crom::Time() + 20s)));
  manager_->update();
  EXPECT_EQ(nav_base().getSizeInCellsX(), 8u);
  EXPECT_EQ(dynamic().getCost(1, 1), easynav::LETHAL_OBSTACLE);
}

TEST_F(CostmapMapsManagerTest, AManagerConfiguredAgainWithItsMapFileReplacesTheMapThereWas)
{
  write_map("room", make_grid(12, 9, 4, 6));
  write_map("hall", make_grid(20, 5, 1, 1));
  auto with = [](const std::string & file) {
      return Parameters().set("test.package", "maps_of_the_test").set("test.map_path_file", file);
    };

  make_manager(with("maps/room.yaml"));
  manager_->update();
  EXPECT_EQ(nav_base().getSizeInCellsX(), 12u);
  EXPECT_EQ(dynamic().getCost(4, 6), easynav::LETHAL_OBSTACLE);

  // Loaded later: newer than the one in the navigation state.
  make_manager(with("maps/hall.yaml"));
  EXPECT_EQ(nav_base().getSizeInCellsX(), 12u) << "until it runs";
  manager_->update();
  EXPECT_EQ(nav_base().getSizeInCellsX(), 20u);
  EXPECT_EQ(nav_base().getSizeInCellsY(), 5u);
  EXPECT_EQ(dynamic().getSizeInCellsX(), 20u);
  EXPECT_EQ(dynamic().getCost(1, 1), easynav::LETHAL_OBSTACLE);
  EXPECT_EQ(state_.changes("map.base"), 2u);
}

TEST_F(CostmapMapsManagerTest, ItRunsAsThePluginOfItsNodeSeenByAnotherNode)
{
  // Several updates in a row of the same cycles of the component, as its node runs them.
  make_manager(
    Parameters().set("test.filters", std::vector<std::string>{"inflation"})
    .set("test.inflation.plugin", kInflationFilter));
  manager_->set_base_map(easynav::Costmap2D(make_grid(20, 20, 10, 10, crom::Time() + 10ns)));

  std::uint64_t seen_changes = 0;
  std::vector<crom::Time> times;
  easynav::testing::in_cycles(
    *node_, [&](crom::Cycle & cycle) {
      mine_.begin_cycle();
      manager_->internal_update(cycle, mine_);
      // The reader, in a cycle of its own after each one.
      planner_.begin_cycle();
      ASSERT_TRUE(planner_.has("map"));
      EXPECT_EQ(planner_.get<easynav::Costmap2D>("map").getCost(11, 10),
        easynav::INSCRIBED_INFLATED_OBSTACLE);
      EXPECT_EQ(planner_.get<crom::Time>("map_time"), cycle.now());
      EXPECT_EQ(state_.changes("map"), ++seen_changes);
      times.push_back(cycle.now());
    }, 10);
  ASSERT_EQ(times.size(), 10u);
  for (std::size_t i = 1; i < times.size(); ++i) {
    EXPECT_GT(times[i], times[i - 1]);
  }
}

TEST_F(CostmapMapsManagerTest, AFilterIsGivenTheNavStateTheCycleAndTheTransformsOfItsManager)
{
  make_manager();
  auto probe = std::make_shared<ProbeFilter>();
  probe->initialize(*node_, "test.probe");
  manager_->add_first_filter(probe);
  manager_->set_base_map(easynav::Costmap2D(make_grid(10, 10, 5, 5, crom::Time() + 10ns)));

  // Its transforms are those of an update: there are none outside one.
  EXPECT_THROW((void)probe->get_tf(), std::logic_error);

  const crom::Time first = manager_->update();
  EXPECT_EQ(probe->updates, 1);
  EXPECT_EQ(probe->now, first);
  EXPECT_EQ(probe->tf, &manager_->get_tf());
  EXPECT_EQ(probe->owner, "maps_manager_node");
  EXPECT_FALSE(probe->had_map) << "the map of the navigation state is the finished one";
  EXPECT_FALSE(probe->sees_pose);
  EXPECT_EQ(probe->base_cells, 10u);
  // What it paints is in the finished map, never in the base map.
  EXPECT_EQ(dynamic().getCost(0, 0), 77);
  EXPECT_EQ(nav_base().getCost(0, 0), easynav::FREE_SPACE);
  EXPECT_THROW((void)probe->get_tf(), std::logic_error);

  // What the others leave in the navigation state, it sees in its next update.
  NavState localizer = state_.view("localizer_node");
  localizer.set("robot_pose", crom::nav_msgs::msg::Odometry());
  const crom::Time second = manager_->update();
  EXPECT_EQ(probe->updates, 2);
  EXPECT_EQ(probe->now, second);
  EXPECT_TRUE(probe->sees_pose);
  EXPECT_TRUE(probe->had_map) << "the one of the update before";
}
