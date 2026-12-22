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
/// \brief The real-time update of AMCLLocalizer allocates nothing once warm.

#include <cstdint>
#include <cstdlib>
#include <new>
#include <string>

#include "gtest/gtest.h"

#include "crom/nav_msgs/msg/odometry.hpp"

#include "localizer_test_utils.hpp"

namespace
{
// Of the thread that runs the update only: the rest of the process is not its business.
thread_local bool counting = false;
thread_local std::size_t allocations = 0;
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

class AMCLRtAllocationTest : public localizer_testing::LocalizerTest
{
protected:
  /// Real-time updates, each with a new odometry; the allocations of the updates alone.
  std::size_t allocations_in(int cycles)
  {
    std::size_t counted = 0;
    easynav::testing::in_rt_cycles(
      *node_, [&](crom::Cycle & cycle) {
        ++step_;
        localizer_->on_odometry(
          localizer_testing::odometry_at(0.01 * step_, 0.0, 0.001 * step_, cycle.now()));
        easynav::NavState & nav_state = nav_state_.begin_rt();
        allocations = 0;
        counting = true;
        localizer_->internal_update_rt(cycle, nav_state);
        counting = false;
        counted += allocations;
      }, static_cast<std::uint64_t>(cycles));
    return counted;
  }

  int step_ {0};
};

TEST_F(AMCLRtAllocationTest, TheRealTimeUpdateDoesNotAllocateOnceWarm)
{
  make(easynav::testing::Parameters().set("test.num_particles", 500));
  (void)allocations_in(20);
  EXPECT_EQ(allocations_in(500), 0u) << "allocations in 500 real-time updates";
}

TEST_F(AMCLRtAllocationTest, NorWhileTheOtherUpdateWeighsAndReseeds)
{
  make(
    easynav::testing::Parameters()
    .set("test.num_particles", 500)
    .set("test.reseed_freq", 1e9));
  easynav::Costmap2D map(80, 80, 0.05, -2.0, -2.0);
  map_server_.tell(map);
  sensors_.tell("scan", wall_ahead());
  (void)allocations_in(20);
  std::size_t counted = 0;
  for (int round = 0; round < 20; ++round) {
    update();
    counted += allocations_in(10);
  }
  EXPECT_EQ(counted, 0u) << "allocations in 200 real-time updates between corrections";
}

}  // namespace
