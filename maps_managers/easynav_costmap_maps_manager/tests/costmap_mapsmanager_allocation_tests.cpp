// Copyright 2026 Intelligent Robotics Lab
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
/// \brief What leaving the maps in the navigation state costs: no allocation in a steady
/// update, and the time of the copies of a map like the one of the playground.

#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <new>
#include <string>

#include "gtest/gtest.h"

#include "crom/crom.hpp"

#include "easynav_common/TFInfo.hpp"
#include "easynav_common/testing/Domain.hpp"
#include "easynav_common/types/NavState.hpp"
#include "easynav_costmap_common/cost_values.hpp"
#include "easynav_costmap_common/costmap_2d.hpp"
#include "easynav_costmap_maps_manager/CostmapMapsManager.hpp"

namespace
{
std::atomic<bool> counting {false};
std::atomic<size_t> allocations {0};
}  // namespace

// Counts every allocation made while counting is on (this test binary only).
void * operator new(std::size_t size)
{
  if (counting) {++allocations;}
  if (void * p = std::malloc(size ? size : 1)) {return p;}
  throw std::bad_alloc();
}
// GCC (-O2) doesn't see that the replaced operator new uses malloc
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wmismatched-new-delete"
void operator delete(void * p) noexcept {std::free(p);}
void operator delete(void * p, std::size_t) noexcept {std::free(p);}
#pragma GCC diagnostic pop

namespace
{

// The size of the map of the Kobuki playground (home2: 374 x 227 cells of 5 cm).
constexpr unsigned int kWidth = 374;
constexpr unsigned int kHeight = 227;

easynav::Costmap2D playground_map()
{
  easynav::Costmap2D map(kWidth, kHeight, 0.05, -9.39, -5.71, easynav::FREE_SPACE);
  for (unsigned int x = 0; x < kWidth; ++x) {
    map.setCost(x, 0, easynav::LETHAL_OBSTACLE);
    map.setCost(x, kHeight - 1, easynav::LETHAL_OBSTACLE);
  }
  return map;
}

}  // namespace

TEST(CostmapMapsManagerAllocationTest, ASteadyUpdateAllocatesNothing)
{
  easynav::testing::Domain domain;
  easynav::set_tf_info(easynav::TFInfo{});
  crom::Component node("maps_manager_node", "/", easynav::testing::Parameters().arguments());
  easynav::NavState state;
  easynav::NavState mine = state.view("maps_manager_node");
  easynav::NavState planner = state.view("planner_node");
  easynav::NavState localizer = state.view("localizer_node");

  // No filters: what is measured is the path of the maps, not what a filter computes.
  easynav::CostmapMapsManager manager;
  manager.initialize(node, "test");
  manager.set_base_map(playground_map());

  const std::string map_key {"map"};
  const std::string base_key {"map.base"};
  const std::string time_key {"map_time"};
  std::uint64_t cells_read = 0;
  // An update, and then a cycle of each of the nodes that read the maps.
  const auto step = [&](crom::Cycle & cycle) {
      mine.begin_cycle();
      manager.internal_update(cycle, mine);
      planner.begin_cycle();
      cells_read += planner.get<easynav::Costmap2D>(map_key).getCost(0, 0);
      (void)planner.get<crom::Time>(time_key);
      localizer.begin_cycle();
      cells_read += localizer.get<easynav::Costmap2D>(base_key).getCost(0, 0);
    };

  // Warm-up: every value of each key is made once.
  easynav::testing::in_cycles(node, step, 50);

  allocations = 0;
  easynav::testing::in_cycles(
    node, [&](crom::Cycle & cycle) {
      counting = true;
      step(cycle);
      counting = false;
    }, 500);

  EXPECT_EQ(allocations.load(), 0u) << "allocations in 500 steady updates and their readers";
  EXPECT_EQ(cells_read, 2u * 550u * easynav::LETHAL_OBSTACLE);
  EXPECT_EQ(state.changes(map_key), 550u);
  EXPECT_EQ(state.changes(base_key), 1u);
}

TEST(CostmapMapsManagerAllocationTest, SettingAMapByValueAllocatesNothingOnceWarm)
{
  easynav::NavState state;
  easynav::NavState writer = state.view("maps_manager_node");
  easynav::NavState reader = state.view("planner_node");
  const std::string key {"map"};
  easynav::Costmap2D map = playground_map();

  for (int i = 0; i < 50; ++i) {
    writer.set(key, map);
    reader.begin_cycle();
    (void)reader.get<easynav::Costmap2D>(key);
  }

  allocations = 0;
  counting = true;
  const auto start = std::chrono::steady_clock::now();
  constexpr int kSets = 2000;
  for (int i = 0; i < kSets; ++i) {
    map.setCost(1, 1, static_cast<unsigned char>(i % 250));
    writer.set(key, map);
    reader.begin_cycle();
    if (reader.get<easynav::Costmap2D>(key).getCost(1, 1) != i % 250) {
      counting = false;
      FAIL() << "set " << i;
    }
  }
  const auto elapsed = std::chrono::steady_clock::now() - start;
  counting = false;

  EXPECT_EQ(allocations.load(), 0u) << "allocations in " << kSets << " sets of a map by value";
  // For the record, not a limit: what a copy of the map of the playground takes.
  std::cout << "set by value of " << kWidth << " x " << kHeight << " cells: " <<
    std::chrono::duration<double, std::micro>(elapsed).count() / kSets << " us each\n";
}
