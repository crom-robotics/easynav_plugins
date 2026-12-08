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

#include <memory>
#include <string>
#include <vector>

#include "gtest/gtest.h"

#include "easynav_interfaces/msg/costmap.hpp"

#include "easynav_common/testing/Domain.hpp"
#include "easynav_common/types/NavState.hpp"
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
  crom::Component planner("planner_node", "/", Parameters().arguments());
  auto costmap = planner.connect<easynav_interfaces::msg::Costmap>("/global_costmap/costmap_raw");
  for (int round = 0; round < 3; ++round) {
    auto plugin = std::make_shared<easynav::CostmapMapsManager>();
    ASSERT_NO_THROW(plugin->initialize(node, "test_maps_manager")) << "round " << round;

    // And it works: its topics and its service are its own again.
    easynav::NavState nav_state;
    easynav::testing::in_cycles(
      node, [&](crom::Cycle & cycle) {plugin->internal_update(cycle, nav_state);});
    EXPECT_TRUE(costmap.updated()) << "round " << round;
    (void)costmap.get();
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
