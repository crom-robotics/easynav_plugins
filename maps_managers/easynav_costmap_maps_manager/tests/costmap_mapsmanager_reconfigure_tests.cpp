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

/// \file
/// \brief Regression test: a plugin must tolerate initialize() being
/// called twice on the same node (as happens across a cleanup/reconfigure
/// cycle) without throwing.

#include <cstdint>
#include <map>
#include <memory>
#include <string>
#include <variant>
#include <vector>

#include "gtest/gtest.h"

#include "easynav_common/testing/Domain.hpp"
#include "easynav_common/types/NavState.hpp"
#include "easynav_costmap_common/costmap_2d.hpp"
#include "easynav_costmap_maps_manager/CostmapMapsManager.hpp"

using easynav::testing::Parameters;

class CostmapMapsManagerReconfigureTest : public ::testing::Test
{
protected:
  static Parameters with_filters()
  {
    return Parameters()
           .set("test_maps_manager.filters", std::vector<std::string>{"obstacles", "inflation"})
           .set(
      "test_maps_manager.obstacles.plugin",
      "easynav_costmap_maps_manager/CostmapMapsManager/ObstaclesFilter")
           .set(
      "test_maps_manager.inflation.plugin",
      "easynav_costmap_maps_manager/CostmapMapsManager/InflationFilter");
  }

  easynav::testing::Domain domain_;
};

TEST_F(CostmapMapsManagerReconfigureTest, InitializeTwiceOnSameNodeDoesNotThrow)
{
  crom::Component node("costmap_maps_manager_reconfigure_test", "/", with_filters().arguments());

  auto plugin1 = std::make_shared<easynav::CostmapMapsManager>();
  ASSERT_NO_THROW(plugin1->initialize(node, "test_maps_manager"));

  auto plugin2 = std::make_shared<easynav::CostmapMapsManager>();
  ASSERT_NO_THROW(plugin2->initialize(node, "test_maps_manager"));
}

TEST_F(CostmapMapsManagerReconfigureTest, InitializeAgainAfterTheFirstOneIsGone)
{
  crom::Component node("costmap_maps_manager_reconfigure_test", "/", with_filters().arguments());
  // The navigation state outlives each plugin, as in its node.
  easynav::NavState state;
  easynav::NavState mine = state.view("maps_manager_node");
  easynav::NavState planner = state.view("planner_node");
  for (std::uint64_t round = 0; round < 3; ++round) {
    auto plugin = std::make_shared<easynav::CostmapMapsManager>();
    ASSERT_NO_THROW(plugin->initialize(node, "test_maps_manager")) << "round " << round;

    // And it works: its topics and its service are its own again, and it writes the maps.
    easynav::testing::in_cycles(
      node, [&](crom::Cycle & cycle) {
        mine.begin_cycle();
        plugin->internal_update(cycle, mine);
      });
    EXPECT_EQ(state.changes("map"), round + 1) << "round " << round;
    EXPECT_EQ(state.changes("map_time"), round + 1) << "round " << round;
    // No map of its own in any round: the base map of the first one is still the one.
    EXPECT_EQ(state.changes("map.base"), 1u) << "round " << round;
    planner.begin_cycle();
    ASSERT_TRUE(planner.has("map"));
    EXPECT_EQ(planner.get<easynav::Costmap2D>("map").getSizeInCellsX(), 0u);
  }
}

TEST_F(CostmapMapsManagerReconfigureTest, InitializeWhenAnotherPluginLeftSomeOfItsParameters)
{
  // A plugin of another type under the same name may have left any of them declared.
  std::map<std::string, crom::ParamValue> all;
  {
    crom::Component node("costmap_maps_manager_reconfigure_test", "/", with_filters().arguments());
    easynav::CostmapMapsManager plugin;
    plugin.initialize(node, "test_maps_manager");
    all = node.param_values();
  }
  std::erase_if(all, [](const auto & one) {return !one.first.starts_with("test_maps_manager.");});
  for (const auto * known : {
    "test_maps_manager.map_path_file", "test_maps_manager.filters",
    "test_maps_manager.inflation.plugin", "test_maps_manager.freq"})
  {
    ASSERT_TRUE(all.contains(known)) << known;
  }

  for (const auto & [left, value] : all) {
    crom::Component node("costmap_maps_manager_reconfigure_test", "/", with_filters().arguments());
    std::visit([&, & name = left](const auto & v) {(void)node.param(name, v);}, value);
    easynav::CostmapMapsManager plugin;
    ASSERT_NO_THROW(plugin.initialize(node, "test_maps_manager")) << "left declared: " << left;
    const auto declared = node.param_values();
    for (const auto & one : all) {
      EXPECT_TRUE(declared.contains(one.first))
        << "left declared: " << left << ", missing: " << one.first;
    }
  }
}

TEST_F(CostmapMapsManagerReconfigureTest, AParameterOfAnotherKindUnderItsNameIsRefused)
{
  // Whatever was left declared with another type is not silently taken for its own.
  crom::Component node("costmap_maps_manager_reconfigure_test", "/", Parameters().arguments());
  (void)node.param("test_maps_manager.map_path_file", 3.0);
  easynav::CostmapMapsManager plugin;
  EXPECT_THROW(plugin.initialize(node, "test_maps_manager"), crom::Error);
}
