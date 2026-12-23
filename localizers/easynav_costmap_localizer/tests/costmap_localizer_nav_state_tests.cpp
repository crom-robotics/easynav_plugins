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
/// \brief AMCLLocalizer and the NavState: what it reads there ("map.base", the point
/// perceptions) and what it leaves ("robot_pose" and its three metrics), as its node.

#include <cmath>
#include <cstdint>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "gtest/gtest.h"

#include "crom/nav_msgs/msg/odometry.hpp"

#include "easynav_common/TFInfo.hpp"
#include "easynav_common/testing/LogCapture.hpp"
#include "easynav_common/types/NavState.hpp"
#include "easynav_costmap_common/cost_values.hpp"
#include "easynav_costmap_common/costmap_2d.hpp"
#include "easynav_costmap_localizer/AMCLLocalizer.hpp"
#include "easynav_sensors/types/PointPerception.hpp"

#include "localizer_test_utils.hpp"

namespace
{

using easynav::testing::LogCapture;
using easynav::testing::Parameters;
using localizer_testing::exact;
using Odometry = crom::nav_msgs::msg::Odometry;

/// 4 x 4 m around the origin; with \p wall, lethal along x = 1 m.
easynav::Costmap2D map_4x4(bool wall, unsigned char fill = easynav::FREE_SPACE)
{
  easynav::Costmap2D map(80, 80, 0.05, -2.0, -2.0, fill);
  if (wall) {
    for (unsigned int cy = 0; cy < 80; ++cy) {
      // The two cells on either side of x = 1 m: a point right on it falls in one of them
      for (const double x : {0.99, 1.01}) {
        unsigned int cx, unused;
        map.worldToMap(x, 0.0, cx, unused);
        map.setCost(cx, cy, easynav::LETHAL_OBSTACLE);
      }
    }
  }
  return map;
}

class AMCLNavStateTest : public localizer_testing::LocalizerTest
{
protected:
  /// Particles at the origin that never move nor are reseeded: their hits pile up.
  static Parameters still() {return exact("test").set("test.reseed_freq", 0.0);}

  /// One correction: the hits and possible hits it gave the first particle.
  std::pair<int, int> corrected()
  {
    for (auto & p : localizer_->particles_) {
      p.hits = p.possible_hits = 0;
    }
    correct();
    return {localizer_->particles_[0].hits, localizer_->particles_[0].possible_hits};
  }
};

// ---------------------------------------------------------------------------------------------
// What it leaves

TEST_F(AMCLNavStateTest, TheRealTimeUpdateLeavesThePoseAndItsSpread)
{
  make(exact("test", 20, 1.25, -2.5, 0.4));
  EXPECT_FALSE(reader_.has("robot_pose"));
  EXPECT_FALSE(metric("covariance_trace"));

  update_rt();
  const Odometry pose = last_pose();
  EXPECT_NEAR(pose.pose.pose.position.x, 1.25, 1e-6);
  EXPECT_NEAR(pose.pose.pose.position.y, -2.5, 1e-6);
  EXPECT_NEAR(easynav::get_yaw(pose.pose.pose.orientation), 0.4, 1e-6);
  EXPECT_EQ(pose.header.frame_id, easynav::get_tf_info().map_frame);
  EXPECT_EQ(pose.child_frame_id, easynav::get_tf_info().robot_footprint_frame);

  ASSERT_TRUE(metric("covariance_trace"));
  EXPECT_DOUBLE_EQ(
    *metric("covariance_trace"),
    pose.pose.covariance[0] + pose.pose.covariance[7] + pose.pose.covariance[35]);
  // The scores are of the update that weighs
  EXPECT_FALSE(metric("match_score"));
  EXPECT_FALSE(metric("quality_ratio"));
  update_rt(5);
  EXPECT_FALSE(metric("match_score"));
  EXPECT_FALSE(metric("quality_ratio"));
}

TEST_F(AMCLNavStateTest, TheOtherUpdateLeavesThemTooAndTheScoresOnceItWeighed)
{
  make(still());
  update();
  ASSERT_TRUE(last_pose_.has_value());
  ASSERT_TRUE(metric("covariance_trace"));
  EXPECT_FALSE(metric("match_score")) << "nothing to weigh with yet";
  EXPECT_FALSE(metric("quality_ratio"));

  map_server_.tell(map_4x4(true));
  sensors_.tell("scan", wall_ahead());
  update();
  ASSERT_TRUE(metric("match_score"));
  ASSERT_TRUE(metric("quality_ratio"));
  EXPECT_DOUBLE_EQ(*metric("match_score"), localizer_->quality_.match_score());
  EXPECT_DOUBLE_EQ(*metric("quality_ratio"), localizer_->quality_.quality_ratio());
  EXPECT_NEAR(*metric("match_score"), 1.0, 1e-9);
  EXPECT_NEAR(*metric("quality_ratio"), 1.0, 1e-9);
  const Odometry pose = last_pose();
  EXPECT_DOUBLE_EQ(
    *metric("covariance_trace"),
    pose.pose.covariance[0] + pose.pose.covariance[7] + pose.pose.covariance[35]);
}

TEST_F(AMCLNavStateTest, TheScoresFollowEveryCorrection)
{
  make(still());
  map_server_.tell(map_4x4(true));
  sensors_.tell("scan", wall_ahead());
  update();
  ASSERT_NEAR(*metric("match_score"), 1.0, 1e-9);

  // The wall is gone from the map: the same scan matches nothing from now on
  map_server_.tell(map_4x4(false));
  double before = *metric("match_score");
  for (int i = 0; i < 30; ++i) {
    update();
    EXPECT_LE(*metric("match_score"), before);
    EXPECT_DOUBLE_EQ(*metric("match_score"), localizer_->quality_.match_score());
    EXPECT_DOUBLE_EQ(*metric("quality_ratio"), localizer_->quality_.quality_ratio());
    before = *metric("match_score");
  }
  EXPECT_LT(*metric("match_score"), 0.1);
  EXPECT_LT(*metric("quality_ratio"), 1.0);
}

TEST_F(AMCLNavStateTest, ThePoseOfEachCycleIsTheOneAnotherNodeReads)
{
  auto localizer = make(exact("test"));
  localizer->on_odometry(localizer_testing::odometry_at(0.0, 0.0, 0.0));
  update_rt();
  EXPECT_NEAR(last_pose().pose.pose.position.x, 0.0, 1e-6);

  // The real-time cycle moves it, the other one tells the same pose again
  for (int step = 1; step <= 5; ++step) {
    localizer->on_odometry(localizer_testing::odometry_at(0.1 * step, 0.0, 0.0));
    update_rt();
    EXPECT_NEAR(last_pose().pose.pose.position.x, 0.1 * step, 1e-6) << step;
    update();
    EXPECT_NEAR(last_pose().pose.pose.position.x, 0.1 * step, 1e-6) << step;
  }
  EXPECT_EQ(state_.changes("robot_pose"), 11u) << "one value for each update";
  EXPECT_EQ(state_.changes("localizer.amcl.covariance_trace"), 11u);
}

TEST_F(AMCLNavStateTest, AReaderKeepsThePoseOfItsCycleWhileTheLocalizerGoesOn)
{
  auto localizer = make(exact("test"));
  localizer->on_odometry(localizer_testing::odometry_at(0.0, 0.0, 0.0));
  update_rt();
  auto planner = state_.view("planner_node");
  const Odometry & seen = planner.get<Odometry>("robot_pose");
  EXPECT_NEAR(seen.pose.pose.position.x, 0.0, 1e-6);

  localizer->on_odometry(localizer_testing::odometry_at(2.0, 0.0, 0.0));
  update_rt(3);
  update();
  EXPECT_NEAR(seen.pose.pose.position.x, 0.0, 1e-6) << "what it read stays still";
  EXPECT_NEAR(planner.get<Odometry>("robot_pose").pose.pose.position.x, 0.0, 1e-6);
  planner.begin_cycle();
  EXPECT_NEAR(planner.get<Odometry>("robot_pose").pose.pose.position.x, 2.0, 1e-6);
}

TEST_F(AMCLNavStateTest, ItsKeysAreTheFourOfTheOfficialOneAndNoMore)
{
  make(still());
  map_server_.tell(map_4x4(true));
  sensors_.tell("scan", wall_ahead());
  update_rt(2);
  update(2);

  EXPECT_EQ(state_.keys_of<Odometry>(), std::vector<std::string>({"robot_pose"}));
  EXPECT_EQ(
    state_.keys_of<double>(),
    std::vector<std::string>(
      {"localizer.amcl.covariance_trace", "localizer.amcl.match_score",
        "localizer.amcl.quality_ratio"}));
  EXPECT_EQ(state_.keys_of<easynav::Costmap2D>(), std::vector<std::string>({"map.base"}));
  EXPECT_EQ(state_.keys_of<easynav::PointPerception>(), std::vector<std::string>({"scan"}));
  EXPECT_EQ(state_.get_group_names(), std::vector<std::string>({"diagnostics"}));
  EXPECT_EQ(
    state_.get_group_keys("diagnostics"),
    std::vector<std::string>({"diagnostics.test.rt_rate", "diagnostics.test.rate"})) <<
    "whether it keeps its rates: no status of its own in the state";
}

TEST_F(AMCLNavStateTest, OnlyTheLocalizerNodeWritesThem)
{
  make(still());
  map_server_.tell(map_4x4(true));
  sensors_.tell("scan", wall_ahead());
  update_rt();
  update();

  auto planner = state_.view("planner_node");
  EXPECT_THROW(planner.set("robot_pose", Odometry()), std::runtime_error);
  for (const char * name : {"covariance_trace", "match_score", "quality_ratio"}) {
    EXPECT_THROW(planner.set(std::string("localizer.amcl.") + name, 0.0), std::runtime_error) <<
      name;
  }
  // Another view of its node may: both its cycles write them
  auto same_node = state_.view("localizer_node");
  EXPECT_NO_THROW(same_node.set("localizer.amcl.match_score", 0.5));
  // And what it reads is not its own: it wrote neither the map nor the perceptions
  EXPECT_THROW(same_node.set("map.base", easynav::Costmap2D()), std::runtime_error);
  EXPECT_THROW(same_node.set("scan", easynav::PointPerception()), std::runtime_error);
}

TEST_F(AMCLNavStateTest, ThePoseIsShownAsTextInTheState)
{
  make(exact("test", 20, 1.25, -2.5, 0.4));
  update_rt();
  const std::string text = state_.debug_string();
  EXPECT_NE(text.find("robot_pose"), std::string::npos) << text;
  EXPECT_NE(text.find("Odometry with pose: (x: 1.25, y: -2.5, yaw: 0.4"), std::string::npos) <<
    text;
  EXPECT_NE(text.find("localizer.amcl.covariance_trace"), std::string::npos) << text;
}

TEST_F(AMCLNavStateTest, ItStillTellsItsStatusOnDiagnostics)
{
  localizer_testing::Diagnostics diagnostics;
  make(still());
  map_server_.tell(map_4x4(true));
  sensors_.tell("scan", wall_ahead());
  update();
  ASSERT_TRUE(diagnostics.status());
  EXPECT_EQ(diagnostics.status()->name, "localizer");
  // The same numbers as in the state (as text: six decimals)
  for (const char * name : {"covariance_trace", "match_score", "quality_ratio"}) {
    ASSERT_TRUE(diagnostics.value(name)) << name;
    ASSERT_TRUE(metric(name)) << name;
    EXPECT_NEAR(*diagnostics.value(name), *metric(name), 1e-6) << name;
  }
}

// ---------------------------------------------------------------------------------------------
// The map it reads

TEST_F(AMCLNavStateTest, WithoutMapBaseItGivesItsPoseAndWeighsNothing)
{
  auto localizer = make(still());
  sensors_.tell("scan", wall_ahead());
  LogCapture log;
  update(20);
  EXPECT_EQ(log.count({"There is no map.base map yet"}), 1u) << "not in every cycle";
  EXPECT_FALSE(localizer->quality_.has_data());
  EXPECT_TRUE(last_pose_.has_value());
  EXPECT_FALSE(metric("match_score"));
  for (const auto & p : localizer->particles_) {
    EXPECT_EQ(p.possible_hits, 0);
  }
}

TEST_F(AMCLNavStateTest, AnotherMapOfTheStateIsNotTheOneItWeighsAgainst)
{
  // "map" is the one with the obstacles of now: the localizer wants the static one
  auto localizer = make(still());
  sensors_.tell("scan", wall_ahead());
  auto maps_manager = state_.view("maps_manager_node");
  maps_manager.set("map", map_4x4(true));
  update(3);
  EXPECT_FALSE(localizer->quality_.has_data());
}

TEST_F(AMCLNavStateTest, AMapThatArrivesLaterIsUsedFromThatUpdateOn)
{
  auto localizer = make(still());
  sensors_.tell("scan", wall_ahead());
  update(3);
  ASSERT_FALSE(localizer->quality_.has_data());

  map_server_.tell(map_4x4(true));
  update_rt(2);
  EXPECT_FALSE(localizer->quality_.has_data()) << "the real-time update does not weigh";
  update();
  EXPECT_TRUE(localizer->quality_.has_data());
  EXPECT_GT(localizer->particles_[0].hits, 0);
  EXPECT_EQ(localizer->particles_[0].hits, localizer->particles_[0].possible_hits);
}

TEST_F(AMCLNavStateTest, AMapThatReplacesTheOneThereWasIsTheOneOfTheNextCorrection)
{
  make(still());
  sensors_.tell("scan", wall_ahead());
  map_server_.tell(map_4x4(true));
  const auto with_wall = corrected();
  ASSERT_GT(with_wall.second, 0);
  EXPECT_EQ(with_wall.first, with_wall.second);

  map_server_.tell(map_4x4(false));
  const auto without = corrected();
  EXPECT_EQ(without.first, 0);
  EXPECT_EQ(without.second, with_wall.second);

  // Another size and origin: the wall is where the new map says
  easynav::Costmap2D shifted(200, 200, 0.05, -5.0, -5.0);
  for (unsigned int cy = 0; cy < 200; ++cy) {
    for (const double x : {0.99, 1.01}) {
      unsigned int cx, unused;
      shifted.worldToMap(x, 0.0, cx, unused);
      shifted.setCost(cx, cy, easynav::LETHAL_OBSTACLE);
    }
  }
  map_server_.tell(shifted);
  EXPECT_EQ(corrected(), with_wall);

  map_server_.tell(map_4x4(true));
  EXPECT_EQ(corrected(), with_wall);
  EXPECT_EQ(state_.changes("map.base"), 4u);
}

TEST_F(AMCLNavStateTest, TheSameMapIsWeighedAgainstInEveryUpdateWithoutTellingItAgain)
{
  auto localizer = make(still());
  sensors_.tell("scan", wall_ahead());
  map_server_.tell(map_4x4(true));
  update();
  const int points = localizer->particles_[0].possible_hits;
  ASSERT_GT(points, 0);
  update(9);
  EXPECT_EQ(localizer->particles_[0].possible_hits, 10 * points);
  EXPECT_EQ(localizer->particles_[0].hits, 10 * points);
  EXPECT_EQ(state_.changes("map.base"), 1u);
}

TEST_F(AMCLNavStateTest, AnEmptyMapBaseCorrectsNothingAndTheNextOneDoes)
{
  auto localizer = make(still());
  sensors_.tell("scan", wall_ahead());
  map_server_.tell(easynav::Costmap2D());
  LogCapture log;
  update(3);
  EXPECT_EQ(log.count({"The map.base map is empty"}), 1u);
  EXPECT_FALSE(localizer->quality_.has_data());

  map_server_.tell(map_4x4(true));
  update();
  EXPECT_TRUE(localizer->quality_.has_data());
}

TEST_F(AMCLNavStateTest, TheReseedOfTheUpdatePlacesRandomParticlesInTheMapOfTheState)
{
  // Nothing known but a free block, 1 to 1.5 m in x and y: there is nowhere else to land
  easynav::Costmap2D map = map_4x4(false, easynav::NO_INFORMATION);
  for (unsigned int cy = 60; cy < 70; ++cy) {
    for (unsigned int cx = 60; cx < 70; ++cx) {
      map.setCost(cx, cy, easynav::FREE_SPACE);
    }
  }
  auto localizer = make(
    exact("test", 100)
    .set("test.reseed_freq", 1e9)
    .set("test.random_particles_max_fraction", 0.5));
  map_server_.tell(map);
  sensors_.tell("scan", wall_ahead());
  // It was doing well: the scan that matches nothing now is a drop
  for (int i = 0; i < 50; ++i) {
    localizer->quality_.add(0.5, 0.8);
  }
  update();

  std::size_t in_the_block = 0;
  for (const auto & p : localizer->particles_) {
    const Eigen::Vector3d at = p.pose.translation();
    if (at.norm() < 1e-6) {continue;}
    EXPECT_GE(at.x(), 1.0);
    EXPECT_LT(at.x(), 1.5);
    EXPECT_GE(at.y(), 1.0);
    EXPECT_LT(at.y(), 1.5);
    ++in_the_block;
  }
  EXPECT_GT(in_the_block, 0u);
  EXPECT_LE(in_the_block, 50u);
  // The map of the state is as its writer left it
  reader_.begin_cycle();
  const auto & kept = reader_.get<easynav::Costmap2D>("map.base");
  EXPECT_EQ(kept.getCost(0, 0), easynav::NO_INFORMATION);
  EXPECT_EQ(kept.getCost(65, 65), easynav::FREE_SPACE);
  EXPECT_NEAR(last_pose().pose.pose.position.x, 0.0, 1e-6) << "most are where they were";
}

// ---------------------------------------------------------------------------------------------
// The perceptions it reads

TEST_F(AMCLNavStateTest, APerceptionThatIsNotValidCountsForNothing)
{
  auto localizer = make(still());
  map_server_.tell(map_4x4(true));
  auto perception = wall_ahead();
  perception.valid = false;
  sensors_.tell("scan", perception);
  {
    LogCapture log;
    update(3);
    EXPECT_EQ(log.count({"No points to correct"}), 1u);
    EXPECT_EQ(log.count({"There are no points perceptions"}), 0u) << "there is one";
  }
  EXPECT_FALSE(localizer->quality_.has_data());
  EXPECT_FALSE(metric("match_score"));

  // The sensor sees again: a new value of its key
  sensors_.tell("scan", wall_ahead());
  update();
  EXPECT_TRUE(localizer->quality_.has_data());

  // And is lost again: nothing more is added
  const int hits = localizer->particles_[0].possible_hits;
  sensors_.tell("scan", perception);
  update(3);
  EXPECT_EQ(localizer->particles_[0].possible_hits, hits);
}

TEST_F(AMCLNavStateTest, ThePointsOfSeveralSensorsAreWeighedTogether)
{
  make(still());
  map_server_.tell(map_4x4(true));
  sensors_.tell("front", wall_ahead(1.0f));
  const auto one = corrected();
  ASSERT_GT(one.second, 0);
  EXPECT_EQ(one.first, one.second);

  // Another sensor sees something 1 m behind, where the map has nothing
  sensors_.tell("rear", wall_ahead(-1.0f));
  const auto two = corrected();
  EXPECT_EQ(two.first, one.first);
  EXPECT_EQ(two.second, 2 * one.second);

  // A third one, of the same wall but further along it
  auto side = wall_ahead(1.0f);
  for (auto & point : side.data) {
    point.y += 1.2f;
  }
  sensors_.tell("side", side);
  const auto three = corrected();
  EXPECT_GT(three.first, one.first);
  EXPECT_EQ(three.second - three.first, one.second) << "only those behind miss";
}

TEST_F(AMCLNavStateTest, OfSeveralSensorsOnlyTheValidOnesCount)
{
  make(still());
  map_server_.tell(map_4x4(true));
  sensors_.tell("front", wall_ahead(1.0f));
  const auto one = corrected();

  auto lost = wall_ahead(-1.0f);
  lost.valid = false;
  sensors_.tell("rear", lost);
  EXPECT_EQ(corrected(), one);

  // The other way around: the one that matched is the one lost
  auto front = wall_ahead(1.0f);
  front.valid = false;
  sensors_.tell("front", front);
  sensors_.tell("rear", wall_ahead(-1.0f));
  const auto rear_only = corrected();
  EXPECT_EQ(rear_only.first, 0);
  EXPECT_EQ(rear_only.second, one.second);

  // Both lost: nothing to weigh with
  sensors_.tell("rear", lost);
  LogCapture log;
  const auto none = corrected();
  EXPECT_EQ(none.second, 0);
  EXPECT_EQ(log.count({"No points to correct"}), 1u);
}

TEST_F(AMCLNavStateTest, ASensorThatAppearsLaterIsReadFromThen)
{
  make(still());
  map_server_.tell(map_4x4(true));
  sensors_.tell("front", wall_ahead(1.0f));
  const auto one = corrected();
  EXPECT_EQ(corrected(), one);

  sensors_.tell("rear", wall_ahead(-1.0f));
  EXPECT_EQ(corrected().second, 2 * one.second);
}

TEST_F(AMCLNavStateTest, TheSensorsOfAGroupAreNotItsOwn)
{
  // As the official one: it weighs with the sensors in no group
  make(still());
  map_server_.tell(map_4x4(true));
  sensors_.tell("front", wall_ahead(1.0f));
  sensors_.tell("rear", wall_ahead(-1.0f));
  const auto both = corrected();
  ASSERT_GT(both.first, 0);
  EXPECT_EQ(both.second, 2 * both.first);

  sensors_.group("obstacles", {"rear"});
  const auto front_only = corrected();
  EXPECT_EQ(front_only.first, both.first);
  EXPECT_EQ(front_only.second, both.first);

  // In two groups, and one of them with a sensor that has no data yet
  sensors_.group("safety", {"rear", "bumper"});
  EXPECT_EQ(corrected(), front_only);

  // All of them in a group: none is left for it
  sensors_.group("obstacles", {"rear", "front"});
  LogCapture log;
  EXPECT_EQ(corrected().second, 0);
  EXPECT_EQ(log.count({"There are no points perceptions"}), 1u);

  // A group that lets one go gives it back
  sensors_.group("obstacles", {});
  sensors_.group("safety", {"rear"});
  EXPECT_EQ(corrected(), front_only);
}

TEST_F(AMCLNavStateTest, WhatIsInTheStateThatIsNoPointPerceptionIsNotRead)
{
  make(still());
  map_server_.tell(map_4x4(true));
  auto somebody = state_.view("sensors_node");
  somebody.set("imu", 3.5);
  somebody.set("camera", std::string("an image"));
  LogCapture log;
  EXPECT_EQ(corrected().second, 0);
  EXPECT_EQ(log.count({"There are no points perceptions"}), 1u);
}

TEST_F(AMCLNavStateTest, ThePerceptionsOfTheStateAreLeftAsTheyWere)
{
  make(still());
  map_server_.tell(map_4x4(true));
  const auto told = wall_ahead();
  sensors_.tell("scan", told);
  update(3);
  reader_.begin_cycle();
  const auto & kept = reader_.get<easynav::PointPerception>("scan");
  ASSERT_EQ(kept.data.size(), told.data.size());
  for (std::size_t i = 0; i < told.data.size(); ++i) {
    EXPECT_EQ(kept.data[i].x, told.data[i].x);
    EXPECT_EQ(kept.data[i].y, told.data[i].y);
    EXPECT_EQ(kept.data[i].z, told.data[i].z);
  }
  EXPECT_TRUE(kept.valid);
  EXPECT_EQ(state_.changes("scan"), 1u);
}

// ---------------------------------------------------------------------------------------------
// Configured again

TEST_F(AMCLNavStateTest, MadeAgainItStartsFromThePoseItLeftAndReadsTheSameState)
{
  auto first = make(still());
  map_server_.tell(map_4x4(true));
  sensors_.tell("scan", wall_ahead());
  first->place_all(0.5, -1.0, 0.0);
  update_rt();
  update();
  ASSERT_NEAR(last_pose().pose.pose.position.x, 0.5, 1e-6);
  const std::uint64_t poses = state_.changes("robot_pose");

  // Its parameters say the origin: the state says where the robot was
  LogCapture log;
  auto second = make_again(still());
  EXPECT_NEAR(second->getEstimatedPose().translation().x(), 0.0, 1e-6);
  EXPECT_EQ(state_.changes("robot_pose"), poses) << "it leaves nothing until it runs";
  update();
  EXPECT_EQ(log.count({"starting from the last known pose (0.500, -1.000)"}, "INFO"), 1u);
  EXPECT_NEAR(second->getEstimatedPose().translation().x(), 0.5, 1e-6);
  EXPECT_NEAR(second->getEstimatedPose().translation().y(), -1.0, 1e-6);
  EXPECT_NEAR(last_pose().pose.pose.position.x, 0.5, 1e-6);
  EXPECT_NEAR(last_pose().pose.pose.position.y, -1.0, 1e-6);
  // The map and the sensors that were there are read by the new one, untold
  EXPECT_TRUE(second->quality_.has_data());
  EXPECT_GT(second->particles_[0].possible_hits, 0);
  EXPECT_EQ(state_.changes("map.base"), 1u);

  // And only once: later it is where its own particles are
  second->place_all(-1.0, 1.0, 0.0);
  update_rt();
  update();
  EXPECT_NEAR(last_pose().pose.pose.position.x, -1.0, 1e-6);
}

TEST_F(AMCLNavStateTest, MadeAgainSeveralTimesEachOneGoesOnFromTheOneBefore)
{
  make(still())->place_all(1.0, 0.0, 0.0);
  update_rt();
  for (int round = 1; round <= 4; ++round) {
    // Now the real-time update is the first, now the other one
    auto localizer = make_again(still());
    if (round % 2 == 0) {update();} else {update_rt();}
    EXPECT_NEAR(localizer->getEstimatedPose().translation().x(), round, 1e-6) << round;
    localizer->place_all(round + 1.0, 0.0, 0.0);
    update_rt();
    EXPECT_NEAR(last_pose().pose.pose.position.x, round + 1.0, 1e-6) << round;
  }
}

TEST_F(AMCLNavStateTest, MadeAgainWithoutUsingTheLastPoseItStartsWhereItsParametersSay)
{
  make(still())->place_all(1.0, 0.0, 0.0);
  update_rt();
  auto localizer = make_again(
    exact("test", 20, -1.5, 0.5, 0.0).set("test.initial_pose.use_last_known", false));
  update_rt();
  EXPECT_NEAR(localizer->getEstimatedPose().translation().x(), -1.5, 1e-6);
  EXPECT_NEAR(last_pose().pose.pose.position.x, -1.5, 1e-6);
}

TEST_F(AMCLNavStateTest, OnAnotherStateItIsAFirstStart)
{
  make(still())->place_all(1.0, 0.0, 0.0);
  update_rt();
  auto localizer = make(exact("test", 20, -1.5, 0.5, 0.0));
  EXPECT_FALSE(reader_.has("robot_pose"));
  update_rt();
  EXPECT_NEAR(localizer->getEstimatedPose().translation().x(), -1.5, 1e-6);
}

}  // namespace
