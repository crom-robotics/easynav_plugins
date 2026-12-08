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
/// cycle) without throwing. And what its parameters accept.

#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "gtest/gtest.h"

#include "easynav_common/testing/Domain.hpp"
#include "easynav_costmap_localizer/AMCLLocalizer.hpp"

#include "localizer_test_utils.hpp"

using easynav::testing::Parameters;
using localizer_testing::TestAMCLLocalizer;

class CostmapLocalizerReconfigureTest : public ::testing::Test
{
protected:
  easynav::testing::Domain domain_;
};

TEST_F(CostmapLocalizerReconfigureTest, InitializeTwiceOnSameNodeDoesNotThrow)
{
  crom::Component node("localizer_node", "/", Parameters().arguments());

  auto plugin1 = std::make_shared<easynav::AMCLLocalizer>();
  ASSERT_NO_THROW(plugin1->initialize(node, "test_localizer"));

  auto plugin2 = std::make_shared<easynav::AMCLLocalizer>();
  ASSERT_NO_THROW(plugin2->initialize(node, "test_localizer"));
}

TEST_F(CostmapLocalizerReconfigureTest, InitializeAgainAfterTheFirstOneIsGone)
{
  crom::Component node("localizer_node", "/", Parameters().arguments());
  for (int round = 0; round < 3; ++round) {
    auto plugin = std::make_shared<easynav::AMCLLocalizer>();
    ASSERT_NO_THROW(plugin->initialize(node, "test_localizer")) << "round " << round;
  }
}

TEST_F(CostmapLocalizerReconfigureTest, TheSameOneCanBeInitializedAgainAndStartsAnew)
{
  crom::Component node("localizer_node", "/", Parameters().arguments());
  TestAMCLLocalizer plugin;
  plugin.initialize(node, "test_localizer");
  plugin.on_odometry(localizer_testing::odometry_at(1.0, 2.0, 0.3));
  EXPECT_TRUE(plugin.initialized_odom_);
  ASSERT_NO_THROW(plugin.initialize(node, "test_localizer"));
  EXPECT_FALSE(plugin.initialized_odom_) << "the odometry of its other life is forgotten";
  EXPECT_EQ(plugin.particles_.size(), 100u);
}

TEST_F(CostmapLocalizerReconfigureTest, InitializeWhenAnotherPluginLeftSomeOfItsParameters)
{
  // A plugin of the same kind under the same name may have left any of them declared.
  const std::vector<std::string> doubles = {
    "initial_pose.x", "initial_pose.y", "initial_pose.yaw", "initial_pose.std_dev_xy",
    "initial_pose.std_dev_yaw", "reseed_freq", "noise_translation", "noise_rotation",
    "noise_translation_to_rotation", "min_noise_xy", "min_noise_yaw", "min_height",
    "reset_refine_time", "reset_refine_noise", "recovery_alpha_slow", "recovery_alpha_fast",
    "random_particles_max_fraction", "estimate_cluster_radius", "rt_freq", "freq"};
  for (const auto & name : doubles) {
    crom::Component node("localizer_node", "/", Parameters().arguments());
    (void)node.param("test_localizer." + name, 0.25);
    easynav::AMCLLocalizer plugin;
    ASSERT_NO_THROW(plugin.initialize(node, "test_localizer")) << "left declared: " << name;
  }
  for (const auto & name : {"initial_pose.use_last_known", "compute_odom_from_tf"}) {
    crom::Component node("localizer_node", "/", Parameters().arguments());
    (void)node.param(std::string("test_localizer.") + name, true);
    easynav::AMCLLocalizer plugin;
    ASSERT_NO_THROW(plugin.initialize(node, "test_localizer")) << "left declared: " << name;
  }
  {
    crom::Component node("localizer_node", "/", Parameters().arguments());
    (void)node.param("test_localizer.num_particles", 37);
    TestAMCLLocalizer plugin;
    ASSERT_NO_THROW(plugin.initialize(node, "test_localizer"));
    EXPECT_EQ(plugin.particles_.size(), 37u) << "and its value is the one that was left";
  }
}

TEST_F(CostmapLocalizerReconfigureTest, AParameterOfAnotherKindUnderItsNameIsRefused)
{
  // Whatever was left declared with another type is not silently taken for its own.
  crom::Component node("localizer_node", "/", Parameters().arguments());
  (void)node.param("test_localizer.num_particles", std::string("many"));
  easynav::AMCLLocalizer plugin;
  EXPECT_THROW(plugin.initialize(node, "test_localizer"), crom::Error);
}

TEST_F(CostmapLocalizerReconfigureTest, TheNumberOfParticlesHasLimits)
{
  for (const int n : {0, -1, -100000, 100001, 2000000000}) {
    crom::Component node(
      "localizer_node", "/", Parameters().set("loc.num_particles", n).arguments());
    easynav::AMCLLocalizer plugin;
    EXPECT_THROW(plugin.initialize(node, "loc"), std::runtime_error) << n;
  }
  for (const int n : {1, 2, 3, 100000}) {
    crom::Component node(
      "localizer_node", "/", Parameters().set("loc.num_particles", n).arguments());
    TestAMCLLocalizer plugin;
    ASSERT_NO_THROW(plugin.initialize(node, "loc")) << n;
    EXPECT_EQ(plugin.particles_.size(), static_cast<std::size_t>(n));
    EXPECT_TRUE(plugin.getEstimatedPose().matrix().allFinite());
  }
}

TEST_F(CostmapLocalizerReconfigureTest, DeviationsMustBePositiveAndFinite)
{
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  for (const char * name : {"initial_pose.std_dev_xy", "initial_pose.std_dev_yaw",
      "noise_translation", "noise_rotation", "noise_translation_to_rotation", "min_noise_xy",
      "min_noise_yaw"})
  {
    for (const double bad : {0.0, -0.1, nan, inf, -inf}) {
      crom::Component node(
        "localizer_node", "/", Parameters().set(std::string("loc.") + name, bad).arguments());
      easynav::AMCLLocalizer plugin;
      EXPECT_THROW(plugin.initialize(node, "loc"), std::runtime_error) << name << " = " << bad;
    }
  }
}

TEST_F(CostmapLocalizerReconfigureTest, OtherParametersOutOfRangeAreRefused)
{
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  const std::vector<std::pair<std::string, double>> bad = {
    {"initial_pose.x", nan}, {"initial_pose.y", inf}, {"initial_pose.yaw", -inf},
    {"reseed_freq", -1.0}, {"reseed_freq", nan}, {"reseed_freq", inf},
    {"reset_refine_time", nan}, {"reset_refine_time", inf}, {"reset_refine_noise", nan},
    {"estimate_cluster_radius", -1.0}, {"estimate_cluster_radius", nan},
    {"random_particles_max_fraction", nan}, {"min_height", nan}};
  for (const auto & [name, value] : bad) {
    crom::Component node(
      "localizer_node", "/", Parameters().set("loc." + name, value).arguments());
    easynav::AMCLLocalizer plugin;
    EXPECT_THROW(plugin.initialize(node, "loc"), std::runtime_error) << name << " = " << value;
  }
}

TEST_F(CostmapLocalizerReconfigureTest, ValuesAtTheEdgeAreTaken)
{
  const double inf = std::numeric_limits<double>::infinity();
  const std::vector<std::pair<std::string, double>> good = {
    {"reseed_freq", 0.0}, {"reseed_freq", 1e6}, {"reset_refine_time", 0.0},
    {"reset_refine_noise", 0.0}, {"estimate_cluster_radius", 0.0},
    {"random_particles_max_fraction", -3.0}, {"random_particles_max_fraction", 7.0},
    {"min_height", -inf}, {"min_height", 0.0}, {"recovery_alpha_slow", -1.0},
    {"recovery_alpha_fast", 50.0}, {"initial_pose.yaw", 100.0}};
  for (const auto & [name, value] : good) {
    crom::Component node(
      "localizer_node", "/", Parameters().set("loc." + name, value).arguments());
    TestAMCLLocalizer plugin;
    ASSERT_NO_THROW(plugin.initialize(node, "loc")) << name << " = " << value;
    EXPECT_TRUE(plugin.getEstimatedPose().matrix().allFinite()) << name;
  }
}

TEST_F(CostmapLocalizerReconfigureTest, AReseedFrequencyOfZeroMeansNever)
{
  crom::Component node(
    "localizer_node", "/", Parameters().set("loc.reseed_freq", 0.0).arguments());
  TestAMCLLocalizer plugin;
  plugin.initialize(node, "loc");
  EXPECT_TRUE(std::isinf(plugin.reseed_time()));
}
