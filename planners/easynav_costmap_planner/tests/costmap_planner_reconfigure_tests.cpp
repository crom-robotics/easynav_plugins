// Copyright 2025 Intelligent Robotics Lab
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
/// \brief Regression test: a plugin must tolerate initialize() being
/// called twice on the same node (as happens across a cleanup/reconfigure
/// cycle) without throwing.

#include <map>
#include <memory>
#include <string>
#include <variant>

#include "gtest/gtest.h"

#include "easynav_common/testing/Domain.hpp"
#include "easynav_costmap_planner/CostmapPlanner.hpp"

using easynav::testing::Parameters;

class CostmapPlannerReconfigureTest : public ::testing::Test
{
protected:
  easynav::testing::Domain domain_;
};

TEST_F(CostmapPlannerReconfigureTest, InitializeTwiceOnSameNodeDoesNotThrow)
{
  crom::Component node("costmap_planner_reconfigure_test", "/", Parameters().arguments());

  auto plugin1 = std::make_shared<easynav::CostmapPlanner>();
  ASSERT_NO_THROW(plugin1->initialize(node, "test_planner"));

  auto plugin2 = std::make_shared<easynav::CostmapPlanner>();
  ASSERT_NO_THROW(plugin2->initialize(node, "test_planner"));
}

TEST_F(CostmapPlannerReconfigureTest, InitializeAgainAfterTheFirstOneIsGone)
{
  crom::Component node("costmap_planner_reconfigure_test", "/", Parameters().arguments());
  for (int round = 0; round < 3; ++round) {
    auto plugin = std::make_shared<easynav::CostmapPlanner>();
    ASSERT_NO_THROW(plugin->initialize(node, "test_planner")) << "round " << round;
  }
}

TEST_F(CostmapPlannerReconfigureTest, InitializeWhenAnotherPluginLeftSomeOfItsParameters)
{
  // A plugin of another type under the same name may have left any of them declared.
  std::map<std::string, crom::ParamValue> all;
  {
    crom::Component node("costmap_planner_reconfigure_test", "/", Parameters().arguments());
    easynav::CostmapPlanner plugin;
    plugin.initialize(node, "test_planner");
    all = node.param_values();
  }
  std::erase_if(all, [](const auto & one) {return !one.first.starts_with("test_planner.");});
  for (const auto * known : {
    "test_planner.cost_factor", "test_planner.freq"})
  {
    ASSERT_TRUE(all.contains(known)) << known;
  }

  for (const auto & [left, value] : all) {
    crom::Component node("costmap_planner_reconfigure_test", "/", Parameters().arguments());
    std::visit([&, & name = left](const auto & v) {(void)node.param(name, v);}, value);
    easynav::CostmapPlanner plugin;
    ASSERT_NO_THROW(plugin.initialize(node, "test_planner")) << "left declared: " << left;
    const auto declared = node.param_values();
    for (const auto & one : all) {
      EXPECT_TRUE(declared.contains(one.first))
        << "left declared: " << left << ", missing: " << one.first;
    }
  }
}

TEST_F(CostmapPlannerReconfigureTest, AParameterOfAnotherKindUnderItsNameIsRefused)
{
  // Whatever was left declared with another type is not silently taken for its own.
  crom::Component node("costmap_planner_reconfigure_test", "/", Parameters().arguments());
  (void)node.param("test_planner.cost_factor", std::string("high"));
  easynav::CostmapPlanner plugin;
  EXPECT_THROW(plugin.initialize(node, "test_planner"), crom::Error);
}
