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
/// \brief AMCLLocalizer reseed(): while predict() runs on the real-time thread, when the
/// particles collapse, and when the weights do not tell them apart.

#include <atomic>
#include <cmath>
#include <numeric>
#include <random>
#include <vector>
#include <memory>
#include <string>
#include <thread>
#include <tuple>
#include <utility>

#include "gtest/gtest.h"

#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"

#include "easynav_sensors/testing/Sensors.hpp"
#include "easynav_common/TFInfo.hpp"
#include "easynav_common/types/NavState.hpp"
#include "easynav_costmap_common/cost_values.hpp"
#include "easynav_costmap_common/costmap_2d.hpp"
#include "easynav_costmap_localizer/AMCLLocalizer.hpp"
#include "easynav_sensors/types/PointPerception.hpp"

#include "localizer_test_utils.hpp"

namespace
{

using easynav::testing::Parameters;
using localizer_testing::TestAMCLLocalizer;
using localizer_testing::yaw_of;

constexpr std::int64_t kSecond = 1'000'000'000;

}  // namespace

class CostmapAMCLReseedTest : public localizer_testing::LocalizerTest
{
};

// Every particle starts at the same pose and moves without noise, and every reseed copies one of
// them, also without noise: whatever correct()/reseed() do meanwhile, all of them must end where
// the odometry took the robot. A particle swapped by reseed() while predict() moves it gets the
// motion of a step twice, or never.
TEST_F(CostmapAMCLReseedTest, PredictAndReseedOnTwoThreadsKeepEveryParticleOnTheOdometry)
{
  const std::string name = "test_localizer";
  auto localizer = make(
    Parameters()
    .set(name + ".num_particles", 200)
    .set(name + ".initial_pose.std_dev_xy", 1e-9)
    .set(name + ".initial_pose.std_dev_yaw", 1e-9)
    .set(name + ".noise_translation", 1e-12)
    .set(name + ".noise_rotation", 1e-12)
    .set(name + ".noise_translation_to_rotation", 1e-12)
    .set(name + ".min_noise_xy", 1e-12)
    .set(name + ".min_noise_yaw", 1e-12)
    .set(name + ".reseed_freq", 1e6), name);

  // A wall ahead that the points hit, so that correct() scores and reseed() runs.
  easynav::NavState corrections;
  easynav::Costmap2D map(400, 100, 0.05, -2.0, -2.5);
  for (unsigned int y = 0; y < 100; ++y) {
    for (unsigned int x = 300; x < 305; ++x) {
      map.setCost(x, y, easynav::LETHAL_OBSTACLE);
    }
  }
  map_server_.tell(map);
  easynav::PointPerception perception;
  perception.frame_id = easynav::get_tf_info().robot_footprint_frame;
  perception.stamp = node_->now_ns();
  perception.valid = true;
  for (int i = 0; i < 40; ++i) {
    perception.data.push_back(pcl::PointXYZ(3.0f, -1.0f + 0.05f * i, 0.3f));
  }
  sensors_.tell("scan", perception);

  auto robot = other("robot");
  auto odom_pub = robot.connect_out<nav_msgs::msg::Odometry>("odom");

  // The component is active before its two kinds of cycles run at once
  easynav::testing::in_cycles(*node_, [](crom::Cycle &) {});

  constexpr int kSteps = 4000;
  constexpr double kStep = 0.0025;  // 10 m in all
  std::atomic_bool done{false};
  std::atomic<std::uint64_t> corrected{0};
  std::thread corrector([&] {
      // The main cycles of the component, as often as its schedule lets them.
      auto schedule = crom::Schedule::every(std::chrono::microseconds(200));
      schedule.handle_signals(false);
      node_->run(
        schedule, crom::Inputs(), [&](crom::Cycle & cycle) {
          (void)localizer->internal_update(cycle, corrections);
          ++corrected;
          if (done.load()) {cycle.stop();}
        });
    });

  // The real-time cycles: each one gets a new odometry message first.
  easynav::NavState predictions;
  int k = 0;
  easynav::testing::in_rt_cycles(
    *node_, [&](crom::Cycle & cycle) {
      nav_msgs::msg::Odometry odom;
      odom.header.stamp = easynav::to_stamp(cycle.now_ns());
      odom.pose.pose.position.x = k * kStep;
      odom.pose.pose.orientation.w = 1.0;
      odom_pub.set(odom);
      (void)localizer->internal_update_rt(cycle, predictions);
      ++k;
    }, kSteps + 1);
  done.store(true);
  corrector.join();

  ASSERT_EQ(k, kSteps + 1);
  EXPECT_GT(corrected.load(), 100u) << "both ran at once";
  for (const auto & p : localizer->particles_) {
    EXPECT_NEAR(p.pose.translation().x(), kSteps * kStep, 1e-6);
    EXPECT_NEAR(p.pose.translation().y(), 0.0, 1e-6);
  }
}

// The best particles at a single point (or on a line) have a singular covariance: its Cholesky
// factor gave NaN and so did every reseeded particle.
TEST_F(CostmapAMCLReseedTest, ReseedOfCollapsedParticlesKeepsThemFinite)
{
  const std::string name = "collapsed_localizer";
  auto localizer = make(Parameters().set(name + ".num_particles", 50), name);

  for (const bool on_a_line : {false, true}) {
    for (std::size_t i = 0; i < localizer->particles_.size(); ++i) {
      auto & p = localizer->particles_[i];
      p.pose = easynav::isometry_from_xy_yaw(
        on_a_line ? 0.1 * static_cast<double>(i) : 1.0, 2.0, 0.0);
      p.hits = 3;
      p.possible_hits = 4;
      p.weight = 1.0 / static_cast<double>(localizer->particles_.size());
    }
    localizer->reseed(0);
    for (const auto & p : localizer->particles_) {
      EXPECT_TRUE(p.pose.matrix().allFinite()) << "on a line: " << on_a_line;
      EXPECT_TRUE(std::isfinite(p.weight)) << "on a line: " << on_a_line;
    }
  }
}

// In open areas few points hit the map and every particle gets about the same weight. Reseeding
// then must not spread the cloud more each time: its noise came from the spread of the best half,
// which is the whole cloud's when the weights are alike, and the cloud grew without bound.
TEST_F(CostmapAMCLReseedTest, ReseedWithAlikeWeightsDoesNotSpreadTheCloud)
{
  const std::string name = "alike_localizer";
  auto localizer = make(
    Parameters()
    .set(name + ".num_particles", 200)
    .set(name + ".min_noise_xy", 0.01)
    .set(name + ".min_noise_yaw", 0.01), name);

  std::mt19937 rng(3);
  std::normal_distribution<double> spread(0.0, 0.1);
  for (auto & p : localizer->particles_) {
    const double x = spread(rng);
    const double y = spread(rng);
    p.pose = easynav::isometry_from_xy_yaw(x, y, 0.0);
  }
  auto std_xy = [&] {
      const auto & ps = localizer->particles_;
      double mx = 0.0, my = 0.0;
      for (const auto & p : ps) {
        mx += p.pose.translation().x();
        my += p.pose.translation().y();
      }
      mx /= ps.size();
      my /= ps.size();
      double var = 0.0;
      for (const auto & p : ps) {
        var += std::pow(p.pose.translation().x() - mx, 2) +
          std::pow(p.pose.translation().y() - my, 2);
      }
      return std::sqrt(var / (2.0 * ps.size()));
    };

  const double before = std_xy();
  for (int k = 0; k < 30; ++k) {
    for (auto & p : localizer->particles_) {
      p.hits = 1;
      p.possible_hits = 40;
      p.weight = 1.0 / static_cast<double>(localizer->particles_.size());
    }
    localizer->reseed(0);
  }
  EXPECT_LT(std_xy(), 2.0 * before) << "before " << before << " after " << std_xy();
}

namespace
{

// RViz2's "2D Pose Estimate" at (1, 2, 0)
geometry_msgs::msg::PoseWithCovarianceStamped rviz_pose()
{
  geometry_msgs::msg::PoseWithCovarianceStamped msg;
  msg.header.frame_id = "map";
  msg.pose.pose.position.x = 1.0;
  msg.pose.pose.position.y = 2.0;
  msg.pose.pose.orientation.w = 1.0;
  msg.pose.covariance[0] = 0.25;
  msg.pose.covariance[7] = 0.25;
  msg.pose.covariance[35] = 0.06853891945200942;
  return msg;
}

// Collapses the cloud on (1, 2, 0), all alike, reseeds it at that time and returns the deviation
// of the new particles from there (xy, yaw)
std::pair<double, double> reseed_spread(TestAMCLLocalizer & localizer, std::int64_t now_ns)
{
  auto & ps = localizer.particles_;
  for (auto & p : ps) {
    p.pose = easynav::isometry_from_xy_yaw(1.0, 2.0, 0.0);
    p.hits = 10;
    p.possible_hits = 20;
    p.weight = 1.0 / static_cast<double>(ps.size());
  }
  localizer.reseed(now_ns);
  double xy = 0.0, yaw = 0.0;
  const std::size_t from = ps.size() / 2;  // the reseeded ones
  for (std::size_t i = from; i < ps.size(); ++i) {
    const auto o = ps[i].pose.translation();
    xy += 0.5 * (std::pow(o.x() - 1.0, 2) + std::pow(o.y() - 2.0, 2));
    const double y = yaw_of(ps[i].pose);
    yaw += y * y;
  }
  const double n = static_cast<double>(ps.size() - from);
  return {std::sqrt(xy / n), std::sqrt(yaw / n)};
}

}  // namespace

// Standing still there is no motion noise: after an initial pose the reseeds spread the new
// particles more, so that the cloud keeps looking for the pose that matches best, falling to
// min_noise by the end of reset_refine_time. Only after an initial pose.
TEST_F(CostmapAMCLReseedTest, AfterAnInitialPoseTheReseedsRefineItForAWhile)
{
  const std::string name = "refine_localizer";
  auto localizer = make(
    Parameters()
    .set(name + ".num_particles", 2000)
    .set(name + ".min_noise_xy", 0.01)
    .set(name + ".min_noise_yaw", 0.01)
    .set(name + ".reset_refine_time", 0.6)
    .set(name + ".reset_refine_noise", 0.25), name);

  // The time of each update is given: nothing here waits for a clock
  const std::int64_t t0 = 100 * kSecond;

  // Before any initial pose: min_noise
  auto [xy, yaw] = reseed_spread(*localizer, t0);
  EXPECT_NEAR(xy, 0.01, 0.002);
  EXPECT_NEAR(yaw, 0.01, 0.002);

  // Right after it: a quarter of its deviations (0.5 m, pi/12 rad)
  ASSERT_TRUE(localizer->set_initial_pose(rviz_pose(), t0));
  std::tie(xy, yaw) = reseed_spread(*localizer, t0);
  EXPECT_NEAR(xy, 0.125, 0.02);
  EXPECT_NEAR(yaw, 0.0654, 0.01);

  // Halfway: half of it
  std::tie(xy, yaw) = reseed_spread(*localizer, t0 + 3 * kSecond / 10);
  EXPECT_NEAR(xy, 0.0625, 0.01);
  EXPECT_NEAR(yaw, 0.0327, 0.005);

  // Near the end the fall stops at min_noise
  std::tie(xy, yaw) = reseed_spread(*localizer, t0 + 59 * kSecond / 100);
  EXPECT_NEAR(xy, 0.01, 0.002);

  // Over: min_noise again
  std::tie(xy, yaw) = reseed_spread(*localizer, t0 + 7 * kSecond / 10);
  EXPECT_NEAR(xy, 0.01, 0.002);
  EXPECT_NEAR(yaw, 0.01, 0.002);

  // And it stays over, whatever the time of a later reseed
  std::tie(xy, yaw) = reseed_spread(*localizer, t0);
  EXPECT_NEAR(xy, 0.01, 0.002);

  // A new initial pose refines again
  ASSERT_TRUE(localizer->set_initial_pose(rviz_pose(), t0 + kSecond));
  std::tie(xy, yaw) = reseed_spread(*localizer, t0 + kSecond);
  EXPECT_NEAR(xy, 0.125, 0.02);

  // A clock that went back never spreads them more than at the start
  std::tie(xy, yaw) = reseed_spread(*localizer, t0 - 100 * kSecond);
  EXPECT_NEAR(xy, 0.125, 0.02);
}

TEST_F(CostmapAMCLReseedTest, TheRefinementCanBeTurnedOff)
{
  for (const auto & [time, noise] : {std::pair{0.0, 0.25}, std::pair{3.0, 0.0}}) {
    const std::string name = "no_refine_localizer";
    auto localizer = make(
      Parameters()
      .set(name + ".num_particles", 2000)
      .set(name + ".min_noise_xy", 0.01)
      .set(name + ".min_noise_yaw", 0.01)
      .set(name + ".reset_refine_time", time)
      .set(name + ".reset_refine_noise", noise), name);
    ASSERT_TRUE(localizer->set_initial_pose(rviz_pose(), kSecond));
    const auto [xy, yaw] = reseed_spread(*localizer, kSecond);
    EXPECT_NEAR(xy, 0.01, 0.002) << "time " << time << " noise " << noise;
    EXPECT_NEAR(yaw, 0.01, 0.002) << "time " << time << " noise " << noise;
  }
}

TEST_F(CostmapAMCLReseedTest, NegativeRefinementIsRejected)
{
  for (const auto & [param, value] : {std::pair{"reset_refine_time", -1.0},
      std::pair{"reset_refine_noise", -0.1}})
  {
    const std::string name = "bad_refine_localizer";
    EXPECT_ANY_THROW(make(Parameters().set(name + "." + param, value), name)) << param;
  }
}

TEST_F(CostmapAMCLReseedTest, ParticlesThatWereNeverScoredAreNotReseeded)
{
  auto localizer = make(localizer_testing::exact("test", 30, 1.0, 2.0, 0.5));
  const auto before = localizer->particles_;
  localizer->reseed(0);
  for (std::size_t i = 0; i < before.size(); ++i) {
    EXPECT_TRUE(localizer->particles_[i].pose.isApprox(before[i].pose, 0.0));
    EXPECT_EQ(localizer->particles_[i].weight, before[i].weight);
  }
}

TEST_F(CostmapAMCLReseedTest, TheBetterHalfIsKeptAndTheWorseOneCopiesIt)
{
  auto localizer = make(localizer_testing::exact("test", 40));
  auto & ps = localizer->particles_;
  // Good ones at x = 3 (yaw near pi), bad ones at x = -3, shuffled in the vector
  for (std::size_t i = 0; i < ps.size(); ++i) {
    const bool good = i % 2 == 0;
    ps[i].pose = easynav::isometry_from_xy_yaw(good ? 3.0 : -3.0, 1.0, good ? 3.1 : 0.0);
    ps[i].hits = good ? 30 : 2;
    ps[i].possible_hits = 40;
    ps[i].weight = good ? 0.75 / 20.0 : 0.05 / 20.0;
  }
  localizer->reseed(0);
  double total = 0.0;
  for (const auto & p : ps) {
    EXPECT_NEAR(p.pose.translation().x(), 3.0, 1e-6);
    EXPECT_NEAR(p.pose.translation().y(), 1.0, 1e-6);
    EXPECT_NEAR(yaw_of(p.pose), 3.1, 1e-6) << "the heading is copied too, next to pi";
    EXPECT_EQ(p.pose.translation().z(), 0.0);
    EXPECT_EQ(p.hits, 0);
    EXPECT_EQ(p.possible_hits, 0);
    total += p.weight;
  }
  EXPECT_NEAR(total, 1.0, 1e-12);
}

TEST_F(CostmapAMCLReseedTest, WhenNoParticleHitAnythingTheWeightsStayFinite)
{
  // A robot in the open, or lost: no point of any particle on an obstacle. 0 / 0 made every
  // weight NaN, and with them the covariance of the pose.
  auto localizer = make(Parameters().set("test.num_particles", 30));
  for (auto & p : localizer->particles_) {
    p.hits = 0;
    p.possible_hits = 40;
    p.weight = 0.0;
  }
  localizer->reseed(0);
  for (const auto & p : localizer->particles_) {
    EXPECT_DOUBLE_EQ(p.weight, 1.0 / 30.0);
    EXPECT_TRUE(p.pose.matrix().allFinite());
  }
  const auto pose = localizer->get_pose();
  for (const double c : pose.pose.covariance) {
    EXPECT_TRUE(std::isfinite(c));
  }
  EXPECT_TRUE(localizer->getEstimatedPose().matrix().allFinite());
}

TEST_F(CostmapAMCLReseedTest, AFewParticlesAreReseededWithoutEnd)
{
  // One particle has no better half to copy from: the reseed must not look for one for ever
  for (const int n : {1, 2, 3}) {
    auto localizer = make(Parameters().set("test.num_particles", n));
    for (int round = 0; round < 5; ++round) {
      for (auto & p : localizer->particles_) {
        p.hits = 5;
        p.possible_hits = 10;
      }
      localizer->reseed(0);
    }
    double total = 0.0;
    for (const auto & p : localizer->particles_) {
      EXPECT_TRUE(p.pose.matrix().allFinite()) << n;
      total += p.weight;
    }
    EXPECT_NEAR(total, 1.0, 1e-12) << n;
    // And the rest of it works with so few
    easynav::NavState nav_state;
    map_server_.tell(easynav::Costmap2D(80, 80, 0.05, -2.0, -2.0));
    sensors_.tell("scan", wall_ahead());
    localizer->on_odometry(localizer_testing::odometry_at(0.0, 0.0, 0.0));
    update_rt(nav_state, 2);
    update(nav_state, 2);
    for (const double c : last_pose().pose.covariance) {
      EXPECT_TRUE(std::isfinite(c)) << n;
    }
  }
}

TEST_F(CostmapAMCLReseedTest, TheUpdateReseedsWhenItsTimeComesAndNotBefore)
{
  easynav::NavState nav_state;
  easynav::Costmap2D map(80, 80, 0.05, -2.0, -2.0);
  unsigned int cx, cy;
  ASSERT_TRUE(map.worldToMap(1.0, 0.0, cx, cy));
  for (unsigned int y = 0; y < 80; ++y) {
    map.setCost(cx, y, easynav::LETHAL_OBSTACLE);
  }
  map_server_.tell(map);

  // Never: the hits pile up
  make(localizer_testing::exact("test").set("test.reseed_freq", 0.0));
  sensors_.tell("scan", wall_ahead());
  update(nav_state);
  const int points = localizer_->particles_[0].possible_hits;
  ASSERT_GT(points, 0);
  update(nav_state, 4);
  for (const auto & p : localizer_->particles_) {
    EXPECT_EQ(p.possible_hits, 5 * points);
  }

  // In every update: they start again each time
  make(localizer_testing::exact("test").set("test.reseed_freq", 1e9));
  sensors_.tell("scan", wall_ahead());
  update(nav_state, 5);
  for (const auto & p : localizer_->particles_) {
    EXPECT_EQ(p.possible_hits, 0);
  }
}
