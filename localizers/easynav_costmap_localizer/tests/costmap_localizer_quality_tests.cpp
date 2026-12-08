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

/// \brief LocalizationQuality, and the AMCL's scores and random particles on a map.

#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "gtest/gtest.h"

#include "nav_msgs/msg/occupancy_grid.hpp"

#include "easynav_sensors/testing/Sensors.hpp"
#include "easynav_common/TFInfo.hpp"
#include "easynav_common/types/NavState.hpp"
#include "easynav_costmap_common/cost_values.hpp"
#include "easynav_costmap_common/costmap_2d.hpp"
#include "easynav_costmap_localizer/AMCLLocalizer.hpp"
#include "easynav_costmap_localizer/LocalizationQuality.hpp"
#include "easynav_sensors/types/PointPerception.hpp"

#include "localizer_test_utils.hpp"

namespace
{

using easynav::LocalizationQuality;

TEST(LocalizationQuality, NoDataMeansNoDrop)
{
  LocalizationQuality q;
  EXPECT_FALSE(q.has_data());
  EXPECT_DOUBLE_EQ(q.quality_ratio(), 1.0);
  EXPECT_DOUBLE_EQ(q.injection_probability(), 0.0);
}

TEST(LocalizationQuality, TheFirstScoresSetTheLevel)
{
  LocalizationQuality q(0.01, 0.2);
  q.add(0.4, 0.7);
  EXPECT_TRUE(q.has_data());
  EXPECT_DOUBLE_EQ(q.match_score(), 0.7);
  EXPECT_DOUBLE_EQ(q.slow(), 0.4);
  EXPECT_DOUBLE_EQ(q.fast(), 0.4);
  EXPECT_DOUBLE_EQ(q.quality_ratio(), 1.0);
}

TEST(LocalizationQuality, TheUnconvergedStartDoesNotSetTheLevel)
{
  LocalizationQuality q(0.001, 0.1);
  for (int i = 0; i < 5; ++i) {
    q.add(0.05, 0.1);  // the initial cloud, not yet on the map
  }
  for (int i = 0; i < 300; ++i) {
    q.add(0.5, 0.75);  // converged
  }
  // The slow average is the mean so far, not the first value: the ratio is near 1, not 10.
  EXPECT_NEAR(q.slow(), (5 * 0.05 + 300 * 0.5) / 305.0, 0.02);
  EXPECT_NEAR(q.quality_ratio(), 1.0, 0.05);
  // So a drop shows clearly.
  for (int i = 0; i < 20; ++i) {
    q.add(0.1, 0.25);
  }
  EXPECT_LT(q.quality_ratio(), 0.35);
}

TEST(LocalizationQuality, ASteadyMatchKeepsTheRatioAtOne)
{
  LocalizationQuality q(0.01, 0.2);
  for (int i = 0; i < 500; ++i) {
    q.add(0.4, 0.7);
  }
  EXPECT_NEAR(q.quality_ratio(), 1.0, 1e-9);
  EXPECT_NEAR(q.injection_probability(), 0.0, 1e-9);
  EXPECT_NEAR(q.match_score(), 0.7, 1e-9);
}

TEST(LocalizationQuality, ADropLowersTheRatioAndAskForRandomParticles)
{
  LocalizationQuality q(0.01, 0.2);
  for (int i = 0; i < 200; ++i) {
    q.add(0.4, 0.7);
  }
  for (int i = 0; i < 20; ++i) {
    q.add(0.05, 0.1);  // kidnapped
  }
  EXPECT_LT(q.quality_ratio(), 0.3);
  EXPECT_GT(q.injection_probability(), 0.7);
  EXPECT_LT(q.match_score(), 0.15);
  // If it stays there, the slow average follows: the drop is no longer news.
  for (int i = 0; i < 3000; ++i) {
    q.add(0.05, 0.1);
  }
  EXPECT_NEAR(q.quality_ratio(), 1.0, 0.01);
  EXPECT_LT(q.match_score(), 0.15) << "but the match is still low";
}

TEST(LocalizationQuality, ABetterMatchIsNoDrop)
{
  LocalizationQuality q(0.01, 0.2);
  q.add(0.2, 0.3);
  for (int i = 0; i < 20; ++i) {
    q.add(0.6, 0.9);
  }
  EXPECT_GT(q.quality_ratio(), 1.0);
  EXPECT_DOUBLE_EQ(q.injection_probability(), 0.0);
}

TEST(LocalizationQuality, ZeroAlphasDisableTheAverages)
{
  for (const auto & [slow, fast] : std::vector<std::pair<double, double>>{{0.0, 0.1},
      {0.01, 0.0}})
  {
    LocalizationQuality q(slow, fast);
    q.add(0.5, 0.8);
    q.add(0.01, 0.02);
    EXPECT_DOUBLE_EQ(q.quality_ratio(), 1.0);
    EXPECT_DOUBLE_EQ(q.injection_probability(), 0.0);
  }
}

TEST(LocalizationQuality, NonFiniteScoresAreIgnoredAndResetForgets)
{
  LocalizationQuality q;
  q.add(NAN, 0.5);
  EXPECT_FALSE(q.has_data());
  q.add(0.3, 0.6);
  q.add(0.3, INFINITY);
  EXPECT_DOUBLE_EQ(q.match_score(), 0.6);
  q.reset();
  EXPECT_FALSE(q.has_data());
  EXPECT_DOUBLE_EQ(q.quality_ratio(), 1.0);
}

using easynav::testing::Parameters;
using localizer_testing::TestAMCLLocalizer;

/// 4 x 4 m, free, with a wall along x = 1 m.
easynav::Costmap2D walled_map()
{
  // As maps are published, with the resolution of an occupancy grid (a float). The wall is
  // the two cells on either side of x = 1 m: points right on it fall in one or the other,
  // whatever the rounding.
  nav_msgs::msg::OccupancyGrid grid;
  easynav::Costmap2D(80, 80, 0.05, -2.0, -2.0).toOccupancyGridMsg(grid);
  easynav::Costmap2D map(grid);
  for (unsigned int cy = 0; cy < 80; ++cy) {
    for (const double x : {0.99, 1.01}) {
      unsigned int cx, unused;
      map.worldToMap(x, 0.0, cx, unused);
      map.setCost(cx, cy, easynav::LETHAL_OBSTACLE);
    }
  }
  return map;
}

class AMCLScoresTest : public localizer_testing::LocalizerTest
{
protected:
  std::shared_ptr<TestAMCLLocalizer> make_named(const std::string & name, int n = 100)
  {
    return make(Parameters().set(name + ".num_particles", n), name);
  }

  /// The wall seen 1 m ahead, from the robot footprint.
  void see_the_wall(easynav::NavState & nav_state)
  {
    sensors_.tell("scan", wall_ahead());
  }

  static void place_all(TestAMCLLocalizer & localizer, double x)
  {
    for (auto & p : localizer.particles_) {
      p.pose = easynav::isometry_from_xy_yaw(x, 0.0, 0.0);
    }
  }
};

TEST_F(AMCLScoresTest, TheScoresTellARightPoseFromAWrongOne)
{
  auto localizer = make(
    Parameters()
    .set("scores_localizer.num_particles", 100)
    .set("scores_localizer.random_particles_max_fraction", 0.25), "scores_localizer");
  easynav::NavState nav_state;
  map_server_.tell(walled_map());
  see_the_wall(nav_state);

  place_all(*localizer, 0.0);  // where the robot is: the wall 1 m ahead
  localizer->correct(nav_state);
  ASSERT_TRUE(localizer->quality_.has_data());
  EXPECT_GT(localizer->quality_.match_score(), 0.8);

  // All of them 0.5 m off, still a compact cloud: the scan misses the wall.
  place_all(*localizer, -0.5);
  for (int i = 0; i < 40; ++i) {
    localizer->correct(nav_state);
  }
  EXPECT_LT(localizer->quality_.match_score(), 0.1);
  EXPECT_LT(localizer->quality_.quality_ratio(), 0.5) << "a drop from the first level";
  EXPECT_GT(localizer->random_particles_to_inject(), 0u);
}

TEST_F(AMCLScoresTest, AReseedPlacesTheWorstAtRandomFreePoses)
{
  auto localizer = make_named("inject_localizer", 100);
  const auto map = walled_map();
  // Better half at x = 0, worse half at x = 0.5, told apart by their weights.
  for (std::size_t i = 0; i < localizer->particles_.size(); ++i) {
    auto & p = localizer->particles_[i];
    p.pose = easynav::isometry_from_xy_yaw(i < 50 ? 0.0 : 0.5, 0.0, 0.0);
    p.hits = i < 50 ? 30 : 1;
    p.possible_hits = 40;
    p.weight = i < 50 ? 0.019 : 0.001;
  }
  localizer->reseed(0, &map, 20);

  std::size_t far = 0;
  for (const auto & p : localizer->particles_) {
    const auto o = p.pose.translation();
    ASSERT_TRUE(std::isfinite(o.x()) && std::isfinite(o.y()));
    // Inside the map and never on the wall.
    EXPECT_GE(o.x(), -2.0);
    EXPECT_LT(o.x(), 2.0);
    EXPECT_GE(o.y(), -2.0);
    EXPECT_LT(o.y(), 2.0);
    unsigned int cx, cy;
    ASSERT_TRUE(map.worldToMap(o.x(), o.y(), cx, cy));
    EXPECT_LT(map.getCost(cx, cy), easynav::INSCRIBED_INFLATED_OBSTACLE);
    far += std::hypot(o.x(), o.y()) > 0.5;  // copies stay within a few cm of x = 0
  }
  EXPECT_EQ(localizer->particles_.size(), 100u) << "same population";
  EXPECT_GE(far, 15u) << "about the 20 random ones";
  EXPECT_LE(far, 22u);
  double total = 0.0;
  for (const auto & p : localizer->particles_) {
    total += p.weight;
  }
  EXPECT_NEAR(total, 1.0, 1e-9);
}

TEST_F(AMCLScoresTest, NeverMoreRandomOnesThanTheWorseHalf)
{
  auto localizer = make_named("cap_localizer", 40);
  const auto map = walled_map();
  for (auto & p : localizer->particles_) {
    p.pose = Eigen::Isometry3d::Identity();
    p.hits = 1;
    p.possible_hits = 40;
  }
  localizer->reseed(0, &map, 1000);
  std::size_t at_origin = 0;
  for (const auto & p : localizer->particles_) {
    at_origin += p.pose.translation().norm() < 0.3;
  }
  EXPECT_GE(at_origin, 20u) << "the better half is kept";
}

TEST_F(AMCLScoresTest, WithoutAMapOrADropNoneIsRandom)
{
  auto localizer = make_named("none_localizer", 50);
  for (auto & p : localizer->particles_) {
    p.pose = Eigen::Isometry3d::Identity();
    p.hits = 10;
    p.possible_hits = 40;
  }
  EXPECT_EQ(localizer->random_particles_to_inject(), 0u) << "no scores yet";
  localizer->reseed(0, nullptr, 10);
  for (const auto & p : localizer->particles_) {
    EXPECT_LT(p.pose.translation().norm(), 0.5);
  }
}

TEST_F(AMCLScoresTest, NoRandomParticlesByDefault)
{
  auto localizer = make_named("default_localizer", 100);
  localizer->quality_.add(0.5, 0.8);
  for (int i = 0; i < 50; ++i) {
    localizer->quality_.add(0.0, 0.0);
  }
  EXPECT_GT(localizer->quality_.injection_probability(), 0.5) << "the drop is still reported";
  EXPECT_EQ(localizer->random_particles_to_inject(), 0u);
}

TEST_F(AMCLScoresTest, FarParticlesDoNotDragTheEstimate)
{
  auto localizer = make_named("cluster_localizer", 100);
  // 90 particles around (1, 1), 10 heavier ones scattered 5-20 m away
  for (std::size_t i = 0; i < localizer->particles_.size(); ++i) {
    auto & p = localizer->particles_[i];
    if (i < 90) {
      p.pose = easynav::isometry_from_xy_yaw(1.0 + 0.01 * (i % 5), 1.0 + 0.01 * (i % 7), 0.0);
      p.weight = 0.009;
    } else {
      p.pose = easynav::isometry_from_xy_yaw(5.0 + 1.5 * (i - 90), -3.0 * (i - 90), 0.0);
      p.weight = 0.019;
    }
  }
  const Eigen::Vector3d est = localizer->getEstimatedPose().translation();
  EXPECT_NEAR(est.x(), 1.02, 0.05);
  EXPECT_NEAR(est.y(), 1.03, 0.05);
}

TEST_F(AMCLScoresTest, AManyParticlesPlaceWinsOverOneHeavyParticle)
{
  auto localizer = make_named("mode_localizer", 50);
  for (std::size_t i = 0; i < localizer->particles_.size(); ++i) {
    auto & p = localizer->particles_[i];
    p.pose = easynav::isometry_from_xy_yaw(i == 0 ? 10.0 : 0.0, 0.0, 0.0);
    p.weight = i == 0 ? 0.3 : 0.7 / 49.0;
  }
  EXPECT_NEAR(localizer->getEstimatedPose().translation().x(), 0.0, 1e-6);
}

TEST_F(AMCLScoresTest, PointsOutOfTheMapAreMisses)
{
  auto localizer = make_named("border_localizer", 10);
  easynav::NavState nav_state;
  map_server_.tell(walled_map());
  see_the_wall(nav_state);
  // 0.9 m beyond the map's +x border (2 m): every point is out of the map
  place_all(*localizer, 2.0);
  localizer->correct(nav_state);
  for (const auto & p : localizer->particles_) {
    EXPECT_GT(p.possible_hits, 0);
    EXPECT_EQ(p.hits, 0);
  }
  EXPECT_LT(localizer->quality_.match_score(), 0.01);
}

TEST_F(AMCLScoresTest, TheShareOfRandomOnesIsCapped)
{
  auto localizer = make(
    Parameters()
    .set("capped_localizer.num_particles", 100)
    .set("capped_localizer.random_particles_max_fraction", 0.1), "capped_localizer");
  localizer->quality_.add(0.5, 0.8);
  for (int i = 0; i < 50; ++i) {
    localizer->quality_.add(0.0, 0.0);
  }
  EXPECT_EQ(localizer->random_particles_to_inject(), 10u);
}

TEST_F(AMCLScoresTest, TheHeadingOfTheEstimateIsTheBestParticlesOne)
{
  // Headings are not averaged: across +-pi the mean of 3.1 and -3.1 would point backwards
  auto localizer = make_named("heading_localizer", 10);
  for (std::size_t i = 0; i < localizer->particles_.size(); ++i) {
    auto & p = localizer->particles_[i];
    p.pose = easynav::isometry_from_xy_yaw(1.0, 1.0, i % 2 == 0 ? 3.1 : -3.1);
    p.weight = i == 3 ? 0.19 : 0.09;
  }
  const Eigen::Isometry3d est = localizer->getEstimatedPose();
  EXPECT_NEAR(localizer_testing::yaw_of(est), -3.1, 1e-12);
  EXPECT_NEAR(est.translation().x(), 1.0, 1e-12);
  // The yaw variance of the pose is small: they are 0.083 rad apart, not 6.2
  for (auto & p : localizer->particles_) {
    p.weight = 0.1;
  }
  EXPECT_LT(localizer->get_pose().pose.covariance[35], 0.01);
  EXPECT_GE(localizer->get_pose().pose.covariance[35], 0.0);
}

TEST_F(AMCLScoresTest, AZeroClusterRadiusGivesTheHeaviestParticle)
{
  auto localizer = make(
    Parameters().set("r0.num_particles", 10).set("r0.estimate_cluster_radius", 0.0), "r0");
  for (std::size_t i = 0; i < localizer->particles_.size(); ++i) {
    auto & p = localizer->particles_[i];
    p.pose = easynav::isometry_from_xy_yaw(static_cast<double>(i), 0.0, 0.1 * i);
    p.weight = i == 6 ? 0.28 : 0.08;
  }
  const Eigen::Isometry3d est = localizer->getEstimatedPose();
  EXPECT_DOUBLE_EQ(est.translation().x(), 6.0);
  EXPECT_NEAR(localizer_testing::yaw_of(est), 0.6, 1e-12);
}

TEST_F(AMCLScoresTest, WeightsOfZeroStillGiveAFiniteEstimate)
{
  auto localizer = make_named("zero_localizer", 10);
  for (auto & p : localizer->particles_) {
    p.pose = easynav::isometry_from_xy_yaw(2.0, -1.0, 0.3);
    p.weight = 0.0;
  }
  const Eigen::Isometry3d est = localizer->getEstimatedPose();
  EXPECT_TRUE(est.matrix().allFinite());
  EXPECT_DOUBLE_EQ(est.translation().x(), 2.0);
  for (const double c : localizer->get_pose().pose.covariance) {
    EXPECT_TRUE(std::isfinite(c));
  }
}

TEST_F(AMCLScoresTest, TheCorrectionWeighsEachParticleByItsHits)
{
  auto localizer = make_named("weights_localizer", 4);
  easynav::NavState nav_state;
  map_server_.tell(walled_map());
  see_the_wall(nav_state);
  auto & ps = localizer->particles_;
  // On the pose, turned so that it misses, half a meter short, and out of the map
  ps[0].pose = easynav::isometry_from_xy_yaw(0.0, 0.0, 0.0);
  ps[1].pose = easynav::isometry_from_xy_yaw(0.0, 0.0, M_PI);
  ps[2].pose = easynav::isometry_from_xy_yaw(-0.5, 0.0, 0.0);
  ps[3].pose = easynav::isometry_from_xy_yaw(50.0, 50.0, 0.0);
  localizer->correct(nav_state);
  EXPECT_GT(ps[0].hits, 0);
  EXPECT_EQ(ps[0].hits, ps[0].possible_hits);
  for (int i = 1; i < 4; ++i) {
    EXPECT_EQ(ps[i].hits, 0) << i;
    EXPECT_EQ(ps[i].possible_hits, ps[0].possible_hits) << i;
    EXPECT_DOUBLE_EQ(ps[i].weight, 0.0) << i;
  }
  EXPECT_DOUBLE_EQ(ps[0].weight, 1.0);
  EXPECT_DOUBLE_EQ(localizer->quality_.match_score(), 1.0);
  EXPECT_DOUBLE_EQ(localizer->quality_.fast(), 0.25);

  // A particle half a turn round, across the wall, sees it too: the points are rotated
  ps[1].pose = easynav::isometry_from_xy_yaw(2.02, 0.0, -M_PI);
  for (auto & p : ps) {
    p.hits = p.possible_hits = 0;
  }
  localizer->correct(nav_state);
  EXPECT_EQ(ps[1].hits, ps[1].possible_hits);
  EXPECT_DOUBLE_EQ(ps[0].weight, 0.5);
  EXPECT_DOUBLE_EQ(ps[1].weight, 0.5);
}

TEST_F(AMCLScoresTest, TheUpdateTellsTheScoresOnDiagnostics)
{
  localizer_testing::Diagnostics diagnostics;
  auto localizer = make(localizer_testing::exact("scores"), "scores");
  easynav::NavState nav_state;
  update_rt(nav_state);
  EXPECT_FALSE(diagnostics.status()) << "only the update that corrects tells";
  update(nav_state);
  ASSERT_TRUE(last_pose_.has_value());
  ASSERT_TRUE(diagnostics.status());
  EXPECT_EQ(diagnostics.status()->level, diagnostic_msgs::msg::DiagnosticStatus::OK);
  EXPECT_EQ(diagnostics.status()->hardware_id, "scores");
  EXPECT_EQ(diagnostics.status()->message, "Not weighed against the map yet");
  EXPECT_TRUE(diagnostics.value("covariance_trace"));
  EXPECT_FALSE(diagnostics.value("match_score")) << "no correction yet";

  map_server_.tell(walled_map());
  see_the_wall(nav_state);
  update(nav_state);
  EXPECT_EQ(diagnostics.status()->message, "Localized");
  ASSERT_TRUE(diagnostics.value("match_score"));
  EXPECT_NEAR(*diagnostics.value("match_score"), 1.0, 1e-6);
  EXPECT_NEAR(*diagnostics.value("quality_ratio"), 1.0, 1e-6);
}

}  // namespace
