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
/// \brief AmclRelocalizeMitigation alone: the initial poses it gives the localizer, and when
/// it takes the localization as recovered.

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>

#include "gtest/gtest.h"

#include "crom/geometry_msgs/msg/pose_with_covariance_stamped.hpp"

#include "easynav_common/Transforms.hpp"
#include "easynav_costmap_localizer/AmclRelocalizeMitigation.hpp"
#include "easynav_diagnostic_recovery/testing/RecoveryTesting.hpp"

using easynav::NavState;
using easynav_diagnostic_recovery::RecoveryStatus;
using recovery_testing::DiagnosticStatus;
using recovery_testing::Log;
using recovery_testing::Parameters;
using recovery_testing::TestState;
using PoseMsg = crom::geometry_msgs::msg::PoseWithCovarianceStamped;

namespace
{

const char kName[] = "recovery_manager.amcl_relocalize";
constexpr double kYawVariance = 0.06853891945200942;

std::string param(const std::string & name) {return std::string(kName) + "." + name;}

// What AMCLLocalizer leaves in the navigation state.
const char kTrace[] = "localizer.amcl.covariance_trace";
const char kMatch[] = "localizer.amcl.match_score";
const char kRatio[] = "localizer.amcl.quality_ratio";

Parameters options(int attempts, double attempt_timeout, double max_offset = 1.0)
{
  return Parameters().set(param("attempts"), attempts)
         .set(param("attempt_timeout"), attempt_timeout).set(param("max_offset"), max_offset);
}

class AmclRelocalizeMitigationTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    easynav::TFInfo tf_info;
    tf_info.robot_frame = "base_link";
    tf_info.map_frame = "map";
    easynav::set_tf_info(tf_info);
  }

  void TearDown() override
  {
    mitigation_.reset();
    easynav::set_tf_info(easynav::TFInfo());
  }

  void make(const Parameters & parameters = Parameters())
  {
    mitigation_.reset();
    node_ = std::make_unique<crom::Component>("recovery_node", "/", parameters.arguments());
    mitigation_ = std::make_unique<easynav::AmclRelocalizeMitigation>();
    mitigation_->initialize(*node_, kName);
  }

  // What the localizer leaves from now on. A metric it once left stays: it is given again.
  void localization(
    std::optional<double> trace, std::optional<double> match = std::nullopt,
    std::optional<double> ratio = std::nullopt)
  {
    metric(kTrace, trace);
    metric(kMatch, match);
    metric(kRatio, ratio);
  }

  void metric(const std::string & key, std::optional<double> value)
  {
    if (value) {
      metrics_.set(key, *value);
      left_.insert(key);
    } else {
      EXPECT_EQ(left_.count(key), 0u) << key << " cannot be taken back from the state";
    }
  }

  // The initial poses that arrived: read as the localizer reads them, after every call.
  void take()
  {
    poses_in_.drain(
      [this](const PoseMsg & pose, const crom::SampleInfo &) {poses_.push_back(pose);});
  }

  // Its hooks, in the real-time loop (it requires control) at this time.
  void start(double seconds)
  {
    test_.at(seconds).run_rt(
      *node_, [&](NavState & nav_state) {mitigation_->internal_start(nav_state);});
    take();
  }

  void stop(double seconds)
  {
    test_.at(seconds).run_rt(
      *node_, [&](NavState & nav_state) {mitigation_->internal_stop(nav_state);});
  }

  // A cycle, whatever it commands.
  RecoveryStatus cycle_unchecked(double seconds)
  {
    const RecoveryStatus status = test_.at(seconds).run_rt(
      *node_, [&](NavState & nav_state) {return mitigation_->internal_cycle(nav_state);});
    take();
    return status;
  }

  RecoveryStatus cycle(double seconds)
  {
    const std::size_t before = test_.commands.size();
    const RecoveryStatus status = cycle_unchecked(seconds);
    // Still in every cycle, whatever it ends in.
    EXPECT_EQ(test_.commands.size(), before + 1);
    if (!test_.commands.empty()) {
      const auto & command = test_.commands.back();
      EXPECT_EQ(command.header.frame_id, "base_link");
      EXPECT_EQ(easynav::to_time(command.header.stamp), recovery_testing::at(seconds));
      EXPECT_DOUBLE_EQ(command.twist.linear.x, 0.0);
      EXPECT_DOUBLE_EQ(command.twist.linear.y, 0.0);
      EXPECT_DOUBLE_EQ(command.twist.angular.z, 0.0);
    }
    return status;
  }

  // Cycles every `step` seconds, the first one at `from`, until it is not running.
  RecoveryStatus run(double from, double step)
  {
    RecoveryStatus status = RecoveryStatus::RUNNING;
    for (int i = 0; i < 100000 && status == RecoveryStatus::RUNNING; ++i) {
      end_ = from + i * step;
      status = cycle(end_);
    }
    return status;
  }

  std::vector<std::string> report_texts(std::uint8_t level) const
  {
    std::vector<std::string> texts;
    for (const auto & report : test_.reports) {
      EXPECT_EQ(report.name, kName);
      if (report.level == level) {texts.push_back(report.msg);}
    }
    return texts;
  }

  easynav::testing::Domain domain_;
  TestState test_;
  // The localizer node, which writes its metrics.
  NavState metrics_ {test_.state().view("localizer_node")};
  std::set<std::string> left_;
  // Who reads "initialpose": the localizer, in another component.
  crom::Component reader_ {"localizer_node", "/", Parameters().arguments()};
  crom::In<PoseMsg> poses_in_ {reader_.connect_in<PoseMsg>("initialpose")};
  std::vector<PoseMsg> poses_;
  double end_ {0.0};  // When the last run() ended.
  std::unique_ptr<crom::Component> node_;
  std::unique_ptr<easynav::AmclRelocalizeMitigation> mitigation_;
};

}  // namespace

// ---------------------------------------------------------------------------------------
// The cases of the official tests

TEST_F(AmclRelocalizeMitigationTest, RequiresControl)
{
  make();
  EXPECT_TRUE(mitigation_->requires_control());
}

TEST_F(AmclRelocalizeMitigationTest, CanHandleOnlyLocalizerAmclErrors)
{
  make();
  DiagnosticStatus matching;
  matching.hardware_id = "localizer.amcl";
  matching.level = DiagnosticStatus::ERROR;
  EXPECT_TRUE(mitigation_->can_handle(matching));

  DiagnosticStatus wrong_hardware = matching;
  wrong_hardware.hardware_id = "planner";
  EXPECT_FALSE(mitigation_->can_handle(wrong_hardware));
  wrong_hardware.hardware_id = "";
  EXPECT_FALSE(mitigation_->can_handle(wrong_hardware));
  wrong_hardware.hardware_id = "localizer";
  EXPECT_FALSE(mitigation_->can_handle(wrong_hardware));

  DiagnosticStatus not_an_error = matching;
  not_an_error.level = DiagnosticStatus::OK;
  EXPECT_FALSE(mitigation_->can_handle(not_an_error));
  not_an_error.level = DiagnosticStatus::WARN;
  EXPECT_FALSE(mitigation_->can_handle(not_an_error));

  DiagnosticStatus stale = matching;
  stale.level = DiagnosticStatus::STALE;
  EXPECT_TRUE(mitigation_->can_handle(stale));
}

TEST_F(AmclRelocalizeMitigationTest, DefaultsAreFiveAttemptsOfFiveSecondsWithinAMeter)
{
  make();
  test_.at(0.0);
  test_.set_pose(10.0, -10.0);
  localization(5.0, 0.1);
  start(0.0);
  EXPECT_EQ(run(0.5, 0.5), RecoveryStatus::FAILED);
  EXPECT_DOUBLE_EQ(end_, 25.0);
  ASSERT_EQ(poses_.size(), 5u);
  for (std::size_t i = 0; i < poses_.size(); ++i) {
    EXPECT_EQ(easynav::to_time(poses_[i].header.stamp), recovery_testing::at(5.0 * i)) << i;
    const auto & p = poses_[i].pose.pose.position;
    EXPECT_LE(std::hypot(p.x - 10.0, p.y + 10.0), 1.0 + 1e-9) << i;
  }
}

TEST_F(AmclRelocalizeMitigationTest, RejectsInvalidParameters)
{
  struct Case {const char * name; int attempts; double timeout; double offset;};
  for (const auto & c : {Case{"no_attempts", 0, 3.0, 1.0}, Case{"negative_attempts", -2, 3.0, 1.0},
      Case{"zero_timeout", 5, 0.0, 1.0}, Case{"negative_timeout", 5, -1.0, 1.0},
      Case{"negative_offset", 5, 3.0, -0.1}, Case{"tiny_negative_offset", 5, 3.0, -1e-9},
      Case{"all_wrong", 0, 0.0, -1.0}})
  {
    mitigation_.reset();
    node_ = std::make_unique<crom::Component>(
      "recovery_node", "/", options(c.attempts, c.timeout, c.offset).arguments());
    mitigation_ = std::make_unique<easynav::AmclRelocalizeMitigation>();
    try {
      mitigation_->initialize(*node_, kName);
      ADD_FAILURE() << c.name << ": accepted";
    } catch (const std::runtime_error & e) {
      EXPECT_EQ(
        std::string(e.what()),
        "[recovery_manager.amcl_relocalize] invalid parameters: attempts >= 1, "
        "attempt_timeout > 0, max_offset >= 0") << c.name;
    }
  }
}

TEST_F(AmclRelocalizeMitigationTest, ParametersThatAreNotNumbersAreRefused)
{
  // By the parameters of the component, before the plugin looks at them.
  const double nan = std::numeric_limits<double>::quiet_NaN();
  for (const auto & parameters : {options(5, nan, 1.0), options(5, 3.0, nan)}) {
    mitigation_.reset();
    node_ = std::make_unique<crom::Component>("recovery_node", "/", parameters.arguments());
    mitigation_ = std::make_unique<easynav::AmclRelocalizeMitigation>();
    EXPECT_THROW(mitigation_->initialize(*node_, kName), std::runtime_error);
  }
}

TEST_F(AmclRelocalizeMitigationTest, FirstAttemptIsTheLostPoseWithRvizCovariance)
{
  make(options(5, 3.0));
  test_.at(7.0);
  test_.set_pose(2.0, -1.5, 0.7);
  localization(5.0, 0.1);  // Lost.

  start(7.0);
  EXPECT_EQ(cycle(7.0), RecoveryStatus::RUNNING);

  ASSERT_EQ(poses_.size(), 1u);
  const auto & pose = poses_[0];
  EXPECT_EQ(pose.header.frame_id, "map");
  EXPECT_EQ(easynav::to_time(pose.header.stamp), recovery_testing::at(7.0));
  EXPECT_DOUBLE_EQ(pose.pose.pose.position.x, 2.0);
  EXPECT_DOUBLE_EQ(pose.pose.pose.position.y, -1.5);
  EXPECT_NEAR(easynav::get_yaw(pose.pose.pose.orientation), 0.7, 1e-9);
  for (std::size_t i = 0; i < 36; ++i) {
    const double expected = (i == 0 || i == 7) ? 0.25 : (i == 35 ? kYawVariance : 0.0);
    EXPECT_DOUBLE_EQ(pose.pose.covariance[i], expected) << "covariance[" << i << "]";
  }
  EXPECT_EQ(
    report_texts(Log::WARN), std::vector<std::string>{
    "AmclRelocalizeMitigation [recovery_manager.amcl_relocalize]: localization lost, "
    "resetting the pose to (2.000000, -1.500000), attempt 1 of 5"});
  EXPECT_EQ(test_.reports[0].stamp, easynav::to_stamp(recovery_testing::at(7.0)));
  EXPECT_TRUE(report_texts(Log::ERROR).empty());
}

TEST_F(AmclRelocalizeMitigationTest, ConvergenceIsNotCheckedRightAfterAReset)
{
  make(options(5, 0.25));
  test_.at(0.0);
  test_.set_pose(0.0, 0.0);
  localization(5.0, 0.1);
  start(0.0);

  // Right after the reset the cloud is still spread: its first scores may look converged.
  localization(0.57, 0.6);
  EXPECT_EQ(cycle(0.0), RecoveryStatus::RUNNING);
  EXPECT_EQ(cycle(0.15), RecoveryStatus::RUNNING);
  EXPECT_EQ(cycle(0.249), RecoveryStatus::RUNNING);

  // Within the attempt, once it has had time to correct: here, the whole (short) attempt.
  EXPECT_EQ(cycle(0.25), RecoveryStatus::SUCCEEDED);
  EXPECT_EQ(poses_.size(), 1u);
}

TEST_F(AmclRelocalizeMitigationTest, AlreadyConvergedAtStartResetsNothing)
{
  // Selected on a diagnostic evaluated before AMCL converged.
  make(options(5, 3.0));
  test_.at(0.0);
  test_.set_pose(1.0, 2.0);
  localization(0.05, 0.7, 1.0);

  start(0.0);
  EXPECT_EQ(cycle(0.0), RecoveryStatus::SUCCEEDED);
  EXPECT_TRUE(poses_.empty());
  EXPECT_TRUE(test_.reports.empty());

  // Next time it is lost: it resets.
  localization(0.05, 0.2, 1.0);
  start(1.0);
  EXPECT_EQ(cycle(1.0), RecoveryStatus::RUNNING);
  ASSERT_EQ(poses_.size(), 1u);
}

TEST_F(AmclRelocalizeMitigationTest, TheQualityRatioMustAlsoBeSteady)
{
  make(options(5, 0.05).set(param("quality_ratio_threshold"), 0.6));
  test_.at(0.0);
  test_.set_pose(0.0, 0.0);
  localization(0.05, 0.7, 0.3);  // The scores just dropped: kidnapped.

  // Not converged at start: it resets, and does not succeed while the ratio stays low.
  start(0.0);
  EXPECT_EQ(run(0.01, 0.01), RecoveryStatus::FAILED);
  ASSERT_EQ(poses_.size(), 5u);

  localization(5.0, 0.1, 0.3);
  start(10.0);
  localization(0.05, 0.7, 1.0);  // After the reset.
  EXPECT_EQ(run(10.01, 0.01), RecoveryStatus::SUCCEEDED);
  EXPECT_EQ(poses_.size(), 6u);
}

TEST_F(AmclRelocalizeMitigationTest, AQualityRatioThresholdOfZeroDoesNotCheckIt)
{
  // The last part of the official case above: 0 is not checked.
  make(options(5, 0.05).set(param("quality_ratio_threshold"), 0.0));
  test_.at(0.0);
  test_.set_pose(0.0, 0.0);
  localization(0.05, 0.7, 0.1);
  start(0.0);
  EXPECT_EQ(cycle(0.0), RecoveryStatus::SUCCEEDED);
  EXPECT_TRUE(poses_.empty());
}

TEST_F(AmclRelocalizeMitigationTest, ConvergenceIsCheckedUntilTheEndOfTheAttempt)
{
  // The settle time (1 s) is within a 3 s attempt.
  make(options(2, 3.0));
  test_.at(0.0);
  test_.set_pose(1.0, 1.0);
  localization(5.0, 0.1);

  start(0.0);
  EXPECT_EQ(cycle(1.5), RecoveryStatus::RUNNING);

  localization(0.2, 0.8);  // Converges 1.5 s into the attempt.
  EXPECT_EQ(cycle(1.5), RecoveryStatus::SUCCEEDED);
  EXPECT_EQ(poses_.size(), 1u) << "no other attempt";
}

TEST_F(AmclRelocalizeMitigationTest, NextAttemptsAreOffsetUpToMaxOffset)
{
  make(options(5, 0.05, 0.4));
  test_.at(0.0);
  test_.set_pose(3.0, 4.0, -2.0);
  localization(5.0, 0.1);  // Never converges.

  start(0.0);
  EXPECT_EQ(run(0.01, 0.01), RecoveryStatus::FAILED);

  ASSERT_EQ(poses_.size(), 5u);
  EXPECT_DOUBLE_EQ(poses_[0].pose.pose.position.x, 3.0);
  EXPECT_DOUBLE_EQ(poses_[0].pose.pose.position.y, 4.0);
  for (std::size_t i = 1; i < poses_.size(); ++i) {
    const auto & p = poses_[i].pose;
    const double offset = std::hypot(p.pose.position.x - 3.0, p.pose.position.y - 4.0);
    EXPECT_LE(offset, 0.4 + 1e-9) << "attempt " << i + 1;
    EXPECT_NEAR(easynav::get_yaw(p.pose.orientation), -2.0, 1e-9) << "attempt " << i + 1;
    EXPECT_EQ(poses_[i].header.frame_id, "map");
    for (std::size_t c = 0; c < 36; ++c) {
      const double expected = (c == 0 || c == 7) ? 0.25 : (c == 35 ? kYawVariance : 0.0);
      EXPECT_DOUBLE_EQ(p.covariance[c], expected) << "attempt " << i + 1 << " [" << c << "]";
    }
  }
}

TEST_F(AmclRelocalizeMitigationTest, OffsetsSpreadOverTheWholeDisc)
{
  // Many attempts: every offset within max_offset, some near it and in every quadrant
  // (199 draws: missing any of that has no chance worth the name).
  make(options(200, 0.001, 1.0));
  test_.at(0.0);
  test_.set_pose(0.0, 0.0);
  localization(5.0);

  start(0.0);
  EXPECT_EQ(run(0.001, 0.001), RecoveryStatus::FAILED);
  ASSERT_EQ(poses_.size(), 200u);

  double farthest = 0.0;
  int quadrants[4] = {0, 0, 0, 0};
  for (std::size_t i = 1; i < poses_.size(); ++i) {
    const auto & p = poses_[i].pose.pose.position;
    const double r = std::hypot(p.x, p.y);
    EXPECT_LE(r, 1.0 + 1e-9);
    farthest = std::max(farthest, r);
    ++quadrants[(p.x >= 0.0 ? 0 : 1) + (p.y >= 0.0 ? 0 : 2)];
  }
  EXPECT_GT(farthest, 0.8);
  for (int q : quadrants) {
    EXPECT_GT(q, 0);
  }
}

TEST_F(AmclRelocalizeMitigationTest, ZeroMaxOffsetRepeatsTheLostPose)
{
  make(options(3, 0.05, 0.0));
  test_.at(0.0);
  test_.set_pose(-1.0, 2.0, 1.0);
  localization(5.0);

  start(0.0);
  EXPECT_EQ(run(0.01, 0.01), RecoveryStatus::FAILED);
  ASSERT_EQ(poses_.size(), 3u);
  for (const auto & pose : poses_) {
    EXPECT_DOUBLE_EQ(pose.pose.pose.position.x, -1.0);
    EXPECT_DOUBLE_EQ(pose.pose.pose.position.y, 2.0);
    EXPECT_NEAR(easynav::get_yaw(pose.pose.pose.orientation), 1.0, 1e-9);
  }
}

TEST_F(AmclRelocalizeMitigationTest, OneAttemptOnlyTriesTheLostPose)
{
  make(options(1, 0.05));
  test_.at(0.0);
  test_.set_pose(0.5, 0.5);
  localization(5.0);

  start(0.0);
  EXPECT_EQ(run(0.01, 0.01), RecoveryStatus::FAILED);
  ASSERT_EQ(poses_.size(), 1u);
  EXPECT_DOUBLE_EQ(poses_[0].pose.pose.position.x, 0.5);
  EXPECT_EQ(
    report_texts(Log::ERROR), std::vector<std::string>{
    "AmclRelocalizeMitigation [recovery_manager.amcl_relocalize]: gave up after 1 pose "
    "resets without relocalizing"});
}

TEST_F(AmclRelocalizeMitigationTest, SucceedsOnALaterAttempt)
{
  make(options(5, 0.125));
  test_.at(0.0);
  test_.set_pose(0.0, 0.0);
  localization(5.0, 0.1);

  start(0.0);
  // The first attempt times out: the second one starts.
  EXPECT_EQ(cycle(0.125), RecoveryStatus::RUNNING);
  ASSERT_EQ(poses_.size(), 2u);

  localization(0.2, 0.8);
  EXPECT_EQ(run(0.13, 0.01), RecoveryStatus::SUCCEEDED);
  EXPECT_EQ(poses_.size(), 2u) << "no third attempt";
  EXPECT_TRUE(report_texts(Log::ERROR).empty());
}

TEST_F(AmclRelocalizeMitigationTest, ACompactCloudMustAlsoMatchTheMap)
{
  make(
    options(5, 0.05).set(param("covariance_threshold"), 0.5)
    .set(param("match_threshold"), 0.3));
  test_.at(0.0);
  test_.set_pose(0.0, 0.0);
  localization(0.1, 0.1);  // Compact, but lost.

  start(0.0);
  EXPECT_EQ(run(0.01, 0.01), RecoveryStatus::FAILED);

  localization(5.0, 0.1);
  start(10.0);
  localization(0.1, 0.5);
  EXPECT_EQ(run(10.01, 0.01), RecoveryStatus::SUCCEEDED);

  localization(5.0, 0.1);
  start(20.0);
  localization(0.8, 0.9);  // Matches, but spread.
  EXPECT_EQ(run(20.01, 0.01), RecoveryStatus::FAILED);
}

TEST_F(AmclRelocalizeMitigationTest, WithoutAMatchScoreOnlyTheCovarianceCounts)
{
  make(
    options(5, 0.05).set(param("covariance_threshold"), 0.5)
    .set(param("match_threshold"), 0.3));
  test_.at(0.0);
  test_.set_pose(0.0, 0.0);
  localization(5.0);
  start(0.0);
  localization(0.1);
  EXPECT_EQ(run(0.01, 0.01), RecoveryStatus::SUCCEEDED);
  EXPECT_EQ(poses_.size(), 1u);
}

TEST_F(AmclRelocalizeMitigationTest, WithoutACovarianceItDoesNotConverge)
{
  make(options(2, 0.05));
  test_.at(0.0);
  test_.set_pose(0.0, 0.0);
  start(0.0);  // The localizer said nothing at all.
  EXPECT_EQ(run(0.01, 0.01), RecoveryStatus::FAILED);
  EXPECT_EQ(poses_.size(), 2u);

  // Nor with good scores and no covariance.
  localization(std::nullopt, 0.9, 1.0);
  start(10.0);
  EXPECT_EQ(run(10.01, 0.01), RecoveryStatus::FAILED);
  EXPECT_EQ(poses_.size(), 4u);
}

TEST_F(AmclRelocalizeMitigationTest, WithoutARobotPoseItFailsWithoutResetting)
{
  make(options(5, 3.0));
  localization(5.0);
  start(0.0);
  EXPECT_EQ(cycle(0.0), RecoveryStatus::FAILED);
  EXPECT_TRUE(poses_.empty());
  EXPECT_EQ(
    report_texts(Log::ERROR), std::vector<std::string>{
    "AmclRelocalizeMitigation [recovery_manager.amcl_relocalize]: no robot pose to reset to"});
  EXPECT_TRUE(report_texts(Log::WARN).empty());
}

TEST_F(AmclRelocalizeMitigationTest, EachRecoveryStartsFromTheRobotPoseThen)
{
  make(options(2, 0.05, 0.0));
  test_.at(0.0);
  test_.set_pose(1.0, 0.0);
  localization(5.0);
  start(0.0);
  test_.set_pose(9.0, 9.0);  // The estimate moves during the recovery: ignored.
  EXPECT_EQ(run(0.01, 0.01), RecoveryStatus::FAILED);
  stop(end_);
  ASSERT_EQ(poses_.size(), 2u);
  EXPECT_DOUBLE_EQ(poses_[1].pose.pose.position.x, 1.0);

  // A new recovery: from where the robot is now, all its attempts again.
  test_.set_pose(-3.0, 2.0);
  start(10.0);
  EXPECT_EQ(run(10.01, 0.01), RecoveryStatus::FAILED);
  ASSERT_EQ(poses_.size(), 4u);
  EXPECT_DOUBLE_EQ(poses_[2].pose.pose.position.x, -3.0);
  EXPECT_DOUBLE_EQ(poses_[3].pose.pose.position.y, 2.0);
}

// ---------------------------------------------------------------------------------------
// Parameters

TEST_F(AmclRelocalizeMitigationTest, TheSmallestValidParametersAreAccepted)
{
  // One attempt, no offset, hardly any time: at their limits.
  make(options(1, 1e-9, 0.0));
  test_.at(0.0);
  test_.set_pose(1.0, 1.0);
  localization(5.0);
  start(0.0);
  EXPECT_EQ(cycle(0.001), RecoveryStatus::FAILED);
  EXPECT_EQ(poses_.size(), 1u);
}

TEST_F(AmclRelocalizeMitigationTest, TheParametersThatWereRemovedAreToldToHaveNoEffect)
{
  easynav::testing::LogCapture log;
  make(Parameters().set(param("rotation_speed"), 0.5).set(param("timeout"), 10.0));
  EXPECT_EQ(
    log.count(
      {"[recovery_manager.amcl_relocalize] 'rotation_speed' has no effect any more: remove it "
        "(the pose is reset instead: attempts, attempt_timeout, max_offset)"}), 1u);
  EXPECT_EQ(log.count({"'timeout' has no effect any more"}), 1u);
}

TEST_F(AmclRelocalizeMitigationTest, EachRemovedParameterIsToldOnItsOwn)
{
  {
    easynav::testing::LogCapture log;
    make(Parameters().set(param("timeout"), 10.0));
    EXPECT_EQ(log.count({"'timeout' has no effect any more"}), 1u);
    EXPECT_EQ(log.count({"'rotation_speed'"}), 0u);
  }
  {
    easynav::testing::LogCapture log;
    make(options(3, 2.0).set(param("covariance_threshold"), 0.5));
    EXPECT_EQ(log.count({"has no effect any more"}), 0u) << "nothing removed was given";
  }
}

TEST_F(AmclRelocalizeMitigationTest, TheFrameOfThePoseIsTheMapFrameOfEasyNav)
{
  easynav::TFInfo tf_info;
  tf_info.robot_frame = "robot1/base_footprint";
  tf_info.map_frame = "robot1/map";
  easynav::set_tf_info(tf_info);
  make(options(2, 1.0));
  test_.at(0.0);
  test_.set_pose(1.0, 1.0);
  localization(5.0);
  start(0.0);
  cycle_unchecked(1.0);
  take();
  ASSERT_EQ(poses_.size(), 2u);
  EXPECT_EQ(poses_[0].header.frame_id, "robot1/map");
  EXPECT_EQ(poses_[1].header.frame_id, "robot1/map");
  EXPECT_EQ(test_.commands.back().header.frame_id, "robot1/base_footprint");
}

TEST_F(AmclRelocalizeMitigationTest, AFrameNameTooLongToWriteFailsInsteadOfBreaking)
{
  easynav::TFInfo tf_info;
  tf_info.robot_frame = "base_link";
  tf_info.map_frame = std::string(4000, 'm');
  easynav::set_tf_info(tf_info);
  make(options(3, 1.0));
  test_.at(0.0);
  test_.set_pose(1.0, 1.0);
  localization(5.0);
  EXPECT_NO_THROW(start(0.0));
  RecoveryStatus status = RecoveryStatus::RUNNING;
  for (int i = 1; i <= 100 && status == RecoveryStatus::RUNNING; ++i) {
    EXPECT_NO_THROW(status = cycle_unchecked(0.25 * i));
    take();
  }
  EXPECT_EQ(status, RecoveryStatus::FAILED);
  EXPECT_TRUE(poses_.empty());
  // Stopped to the end.
  ASSERT_FALSE(test_.commands.empty());
  EXPECT_DOUBLE_EQ(test_.commands.back().twist.linear.x, 0.0);
  EXPECT_DOUBLE_EQ(test_.commands.back().twist.angular.z, 0.0);
}

// ---------------------------------------------------------------------------------------
// When it takes the localization as recovered

TEST_F(AmclRelocalizeMitigationTest, ByDefaultItConvergesExactlyAtTheThresholdsOfTheEvaluator)
{
  make();
  test_.at(0.0);
  test_.set_pose(0.0, 0.0);
  localization(5.0, 0.1, 0.1);
  start(0.0);
  localization(1.000001, 0.5, 0.5);
  EXPECT_EQ(cycle(1.0), RecoveryStatus::RUNNING) << "the covariance just over";
  localization(1.0, 0.499999, 0.5);
  EXPECT_EQ(cycle(1.5), RecoveryStatus::RUNNING) << "the match just under";
  localization(1.0, 0.5, 0.499999);
  EXPECT_EQ(cycle(2.0), RecoveryStatus::RUNNING) << "the ratio just under";
  localization(1.0, 0.5, 0.5);
  EXPECT_EQ(cycle(2.5), RecoveryStatus::SUCCEEDED) << "all exactly at their limits";
  EXPECT_EQ(poses_.size(), 1u);
}

TEST_F(AmclRelocalizeMitigationTest, TheThreeThresholdsAreParameters)
{
  make(
    options(5, 10.0).set(param("covariance_threshold"), 0.25)
    .set(param("match_threshold"), 0.75).set(param("quality_ratio_threshold"), 0.875));
  test_.at(0.0);
  test_.set_pose(0.0, 0.0);
  localization(5.0, 0.1, 0.1);
  start(0.0);
  localization(0.250001, 0.75, 0.875);
  EXPECT_EQ(cycle(1.0), RecoveryStatus::RUNNING);
  localization(0.25, 0.749999, 0.875);
  EXPECT_EQ(cycle(1.5), RecoveryStatus::RUNNING);
  localization(0.25, 0.75, 0.874999);
  EXPECT_EQ(cycle(2.0), RecoveryStatus::RUNNING);
  localization(0.25, 0.75, 0.875);
  EXPECT_EQ(cycle(2.5), RecoveryStatus::SUCCEEDED);
}

TEST_F(AmclRelocalizeMitigationTest, AMatchThresholdOfZeroDoesNotCheckTheMatch)
{
  make(options(5, 10.0).set(param("match_threshold"), 0.0));
  test_.at(0.0);
  test_.set_pose(0.0, 0.0);
  localization(5.0, 0.0, 1.0);
  start(0.0);
  localization(0.1, 0.0, 1.0);  // No match at all: not looked at.
  EXPECT_EQ(cycle(1.0), RecoveryStatus::SUCCEEDED);
}

TEST_F(AmclRelocalizeMitigationTest, WithoutAQualityRatioTheOtherTwoCount)
{
  make(options(5, 10.0));
  test_.at(0.0);
  test_.set_pose(0.0, 0.0);
  localization(5.0, 0.1);
  start(0.0);
  localization(0.1, 0.4);
  EXPECT_EQ(cycle(1.0), RecoveryStatus::RUNNING) << "the match still counts";
  localization(0.1, 0.6);
  EXPECT_EQ(cycle(1.5), RecoveryStatus::SUCCEEDED);
}

TEST_F(AmclRelocalizeMitigationTest, WithoutAMatchScoreTheRatioStillCounts)
{
  make(options(5, 10.0));
  test_.at(0.0);
  test_.set_pose(0.0, 0.0);
  localization(5.0);
  start(0.0);
  localization(0.1, std::nullopt, 0.2);
  EXPECT_EQ(cycle(1.0), RecoveryStatus::RUNNING);
  localization(0.1, std::nullopt, 0.9);
  EXPECT_EQ(cycle(1.5), RecoveryStatus::SUCCEEDED);
}

TEST_F(AmclRelocalizeMitigationTest, MetricsThatAreNotANumberAreJudgedAsTheNumbersTheyAre)
{
  // As the official one with these numbers: NaN is neither under nor over any threshold.
  make(options(5, 10.0));
  test_.at(0.0);
  test_.set_pose(0.0, 0.0);
  localization(5.0);
  start(0.0);

  const double nan = std::numeric_limits<double>::quiet_NaN();
  localization(nan);
  EXPECT_EQ(cycle(1.0), RecoveryStatus::RUNNING) << "a covariance that is no number";
  localization(0.1, nan, 1.0);
  EXPECT_EQ(cycle(1.5), RecoveryStatus::RUNNING) << "a match that is no number";
  localization(0.1, 0.9, nan);
  EXPECT_EQ(cycle(2.0), RecoveryStatus::RUNNING) << "a ratio that is no number";
  localization(0.1, 0.9, 1.0);
  EXPECT_EQ(cycle(2.5), RecoveryStatus::SUCCEEDED);
}

TEST_F(AmclRelocalizeMitigationTest, OnlyTheMetricsOfTheLocalizerCount)
{
  make(options(5, 10.0));
  test_.at(0.0);
  test_.set_pose(0.0, 0.0);
  // What the localizer and the evaluator say to people looks converged: it is not read.
  for (const char * name : {"localizer", "recovery_manager.amcl_convergence"}) {
    DiagnosticStatus said = recovery_testing::status_of(
      name, DiagnosticStatus::OK, "localizer.amcl");
    crom::diagnostic_msgs::msg::KeyValue kv;
    kv.key = "covariance_trace";
    kv.value = "0.010000";
    said.values.push_back(kv);
    test_.say(said);
  }
  start(0.0);
  ASSERT_EQ(poses_.size(), 1u) << "not converged at start";
  EXPECT_EQ(cycle(2.0), RecoveryStatus::RUNNING);
  localization(0.01);
  EXPECT_EQ(cycle(2.5), RecoveryStatus::SUCCEEDED);
}

TEST_F(AmclRelocalizeMitigationTest, ItChangesNothingOfTheStateButWhatItCommandsAndReports)
{
  make(options(2, 1.0, 0.0));
  test_.at(0.0);
  test_.set_pose(1.0, 2.0, 0.5);
  localization(5.0, 0.1, 0.1);
  const auto pose_changes = test_.state().changes("robot_pose");
  const auto trace_changes = test_.state().changes(kTrace);
  start(0.0);
  EXPECT_EQ(run(0.5, 0.5), RecoveryStatus::FAILED);
  stop(end_);
  EXPECT_EQ(test_.state().changes("robot_pose"), pose_changes);
  EXPECT_EQ(test_.state().changes(kTrace), trace_changes);
  EXPECT_TRUE(test_.said.empty()) << "a mitigation says no diagnostic";
  EXPECT_TRUE(test_.overrides.empty());
  EXPECT_EQ(test_.cancels, 0);
  EXPECT_TRUE(test_.shutdowns.empty());
}

TEST_F(AmclRelocalizeMitigationTest, ConvergedAtStartWithoutARobotPoseIsStillDone)
{
  make();
  localization(0.1, 0.9, 1.0);
  start(0.0);
  EXPECT_EQ(cycle(0.0), RecoveryStatus::SUCCEEDED);
  EXPECT_TRUE(test_.reports.empty());
  EXPECT_TRUE(poses_.empty());
}

TEST_F(AmclRelocalizeMitigationTest, ByDefaultAnAttemptIsCheckedAfterASecond)
{
  make();
  test_.at(0.0);
  test_.set_pose(0.0, 0.0);
  localization(5.0);
  start(0.0);
  localization(0.1, 0.9, 1.0);
  EXPECT_EQ(cycle(0.0), RecoveryStatus::RUNNING);
  EXPECT_EQ(cycle(0.5), RecoveryStatus::RUNNING);
  EXPECT_EQ(cycle(0.999), RecoveryStatus::RUNNING);
  EXPECT_EQ(cycle(1.0), RecoveryStatus::SUCCEEDED);
}

// ---------------------------------------------------------------------------------------
// The sequence of attempts

TEST_F(AmclRelocalizeMitigationTest, TheWholeSequenceOfAttemptsUpToGivingUp)
{
  make(options(3, 2.0, 0.5));
  test_.at(0.0);
  test_.set_pose(4.0, -2.0, 0.3);
  localization(5.0, 0.1, 0.1);
  start(0.0);
  ASSERT_EQ(poses_.size(), 1u);

  for (const double t : {0.0, 0.5, 1.0, 1.5, 1.999}) {
    EXPECT_EQ(cycle(t), RecoveryStatus::RUNNING) << t;
    EXPECT_EQ(poses_.size(), 1u) << t;
  }
  EXPECT_EQ(cycle(2.0), RecoveryStatus::RUNNING) << "exactly at the end: the second attempt";
  ASSERT_EQ(poses_.size(), 2u);
  EXPECT_EQ(easynav::to_time(poses_[1].header.stamp), recovery_testing::at(2.0));
  EXPECT_EQ(cycle(3.999), RecoveryStatus::RUNNING);
  EXPECT_EQ(poses_.size(), 2u);
  EXPECT_EQ(cycle(4.0), RecoveryStatus::RUNNING) << "the third and last";
  ASSERT_EQ(poses_.size(), 3u);
  EXPECT_EQ(cycle(5.999), RecoveryStatus::RUNNING);
  EXPECT_EQ(cycle(6.0), RecoveryStatus::FAILED);
  EXPECT_EQ(poses_.size(), 3u);

  for (std::size_t i = 0; i < poses_.size(); ++i) {
    const auto & p = poses_[i].pose.pose;
    EXPECT_LE(std::hypot(p.position.x - 4.0, p.position.y + 2.0), i == 0 ? 0.0 : 0.5 + 1e-9);
    EXPECT_NEAR(easynav::get_yaw(p.orientation), 0.3, 1e-9);
  }

  const auto told = report_texts(Log::WARN);
  ASSERT_EQ(told.size(), 3u);
  const std::string head =
    "AmclRelocalizeMitigation [recovery_manager.amcl_relocalize]: localization lost, "
    "resetting the pose to (";
  EXPECT_EQ(told[0], head + "4.000000, -2.000000), attempt 1 of 3");
  for (std::size_t i = 1; i < told.size(); ++i) {
    const auto & p = poses_[i].pose.pose.position;
    EXPECT_EQ(
      told[i], head + std::to_string(p.x) + ", " + std::to_string(p.y) + "), attempt " +
      std::to_string(i + 1) + " of 3");
  }
  EXPECT_EQ(
    report_texts(Log::ERROR), std::vector<std::string>{
    "AmclRelocalizeMitigation [recovery_manager.amcl_relocalize]: gave up after 3 pose "
    "resets without relocalizing"});
  EXPECT_EQ(test_.reports.back().stamp, easynav::to_stamp(recovery_testing::at(6.0)));
  EXPECT_EQ(test_.cancels, 0);
  EXPECT_TRUE(test_.shutdowns.empty());
  EXPECT_TRUE(test_.overrides.empty());
}

TEST_F(AmclRelocalizeMitigationTest, ConvergingInTheMiddleOfAnAttemptEndsIt)
{
  make(options(3, 2.0));
  test_.at(0.0);
  test_.set_pose(0.0, 0.0);
  localization(5.0, 0.1);
  start(0.0);
  EXPECT_EQ(cycle(2.0), RecoveryStatus::RUNNING);  // The second attempt starts.
  ASSERT_EQ(poses_.size(), 2u);

  localization(0.2, 0.9, 1.0);
  EXPECT_EQ(cycle(2.5), RecoveryStatus::RUNNING) << "its scores may be of the pose before";
  EXPECT_EQ(cycle(2.999), RecoveryStatus::RUNNING);
  EXPECT_EQ(cycle(3.0), RecoveryStatus::SUCCEEDED);
  EXPECT_EQ(poses_.size(), 2u);
  EXPECT_TRUE(report_texts(Log::ERROR).empty());
}

TEST_F(AmclRelocalizeMitigationTest, ConvergingExactlyWhenAnAttemptEndsSucceedsWithoutAnother)
{
  make(options(3, 2.0));
  test_.at(0.0);
  test_.set_pose(0.0, 0.0);
  localization(5.0);
  start(0.0);
  EXPECT_EQ(cycle(1.5), RecoveryStatus::RUNNING);
  localization(0.2);
  EXPECT_EQ(cycle(2.0), RecoveryStatus::SUCCEEDED);
  EXPECT_EQ(poses_.size(), 1u);
}

TEST_F(AmclRelocalizeMitigationTest, ConvergingOnTheLastAttemptSucceeds)
{
  make(options(2, 2.0));
  test_.at(0.0);
  test_.set_pose(0.0, 0.0);
  localization(5.0);
  start(0.0);
  EXPECT_EQ(cycle(2.0), RecoveryStatus::RUNNING);
  EXPECT_EQ(cycle(3.5), RecoveryStatus::RUNNING);
  localization(0.2);
  EXPECT_EQ(cycle(4.0), RecoveryStatus::SUCCEEDED) << "checked before giving up";
  EXPECT_EQ(poses_.size(), 2u);
}

TEST_F(AmclRelocalizeMitigationTest, ItRecoversLosesItAgainAndRecoversAgain)
{
  make(options(3, 2.0, 0.0));
  test_.at(0.0);
  test_.set_pose(1.0, 1.0);
  localization(5.0);
  start(0.0);
  localization(0.2);
  EXPECT_EQ(cycle(1.0), RecoveryStatus::SUCCEEDED);
  stop(1.0);

  test_.set_pose(2.0, 2.0);
  localization(5.0);
  start(50.0);
  EXPECT_EQ(cycle(52.0), RecoveryStatus::RUNNING);  // Second attempt.
  localization(0.2);
  EXPECT_EQ(cycle(53.0), RecoveryStatus::SUCCEEDED);
  stop(53.0);

  // The count of attempts starts again each time.
  localization(5.0);
  start(60.0);
  EXPECT_EQ(run(60.5, 0.5), RecoveryStatus::FAILED);
  EXPECT_DOUBLE_EQ(end_, 66.0);
  ASSERT_EQ(poses_.size(), 6u);
  EXPECT_DOUBLE_EQ(poses_[0].pose.pose.position.x, 1.0);
  for (std::size_t i = 1; i < poses_.size(); ++i) {
    EXPECT_DOUBLE_EQ(poses_[i].pose.pose.position.x, 2.0) << i;
  }
  const auto told = report_texts(Log::WARN);
  ASSERT_EQ(told.size(), 6u);
  EXPECT_NE(told[3].find("attempt 1 of 3"), std::string::npos) << told[3];
  EXPECT_NE(told[5].find("attempt 3 of 3"), std::string::npos) << told[5];
}

TEST_F(AmclRelocalizeMitigationTest, AFailedRecoveryWithoutAPoseDoesNotSpoilTheNextOne)
{
  make(options(2, 2.0));
  localization(5.0);
  start(0.0);
  EXPECT_EQ(cycle(0.0), RecoveryStatus::FAILED);
  stop(0.0);

  test_.at(10.0);
  test_.set_pose(3.0, 3.0);
  start(10.0);
  EXPECT_EQ(cycle(10.0), RecoveryStatus::RUNNING);
  ASSERT_EQ(poses_.size(), 1u);
  EXPECT_DOUBLE_EQ(poses_[0].pose.pose.position.x, 3.0);
}

// ---------------------------------------------------------------------------------------
// The time starting again

TEST_F(AmclRelocalizeMitigationTest, WhenTheTimeStartsAgainTheAttemptIsTimedAfresh)
{
  make(options(3, 2.0));
  test_.at(100.0);
  test_.set_pose(0.0, 0.0);
  localization(5.0);
  start(100.0);
  EXPECT_EQ(cycle(100.5), RecoveryStatus::RUNNING);

  // A simulator, a recording: the attempt has its whole time again, from now.
  EXPECT_EQ(cycle(1.0), RecoveryStatus::RUNNING);
  EXPECT_EQ(cycle(2.999), RecoveryStatus::RUNNING);
  EXPECT_EQ(poses_.size(), 1u) << "no new pose because of it";
  EXPECT_EQ(cycle(3.0), RecoveryStatus::RUNNING);
  ASSERT_EQ(poses_.size(), 2u) << "it is not stuck waiting for the old time";
  EXPECT_EQ(easynav::to_time(poses_[1].header.stamp), recovery_testing::at(3.0));
  EXPECT_EQ(cycle(5.0), RecoveryStatus::RUNNING);
  EXPECT_EQ(cycle(7.0), RecoveryStatus::FAILED);
  EXPECT_EQ(poses_.size(), 3u);
}

TEST_F(AmclRelocalizeMitigationTest, WhenTheTimeStartsAgainItSettlesAgainBeforeChecking)
{
  make(options(3, 5.0));
  test_.at(100.0);
  test_.set_pose(0.0, 0.0);
  localization(5.0);
  start(100.0);
  localization(0.1, 0.9, 1.0);
  EXPECT_EQ(cycle(10.0), RecoveryStatus::RUNNING);
  EXPECT_EQ(cycle(10.5), RecoveryStatus::RUNNING);
  EXPECT_EQ(cycle(11.0), RecoveryStatus::SUCCEEDED);
  EXPECT_EQ(poses_.size(), 1u);
}

TEST_F(AmclRelocalizeMitigationTest, AfterAReconfigurationItJudgesWhatTheLocalizerBeforeLeft)
{
  // The metrics stay in the state until the new localizer corrects for the first time.
  make(options(2, 1.0, 0.0));
  test_.at(0.0);
  test_.set_pose(1.0, 1.0);
  localization(0.05, 0.7, 1.0);

  make(options(2, 1.0, 0.0));  // EasyNav configured again: a new mitigation, the same state.
  start(10.0);
  EXPECT_EQ(cycle(10.0), RecoveryStatus::SUCCEEDED) << "what was left looks converged";
  EXPECT_TRUE(poses_.empty());
  stop(10.0);

  localization(5.0, 0.1, 0.1);  // The first correction of the new localizer: lost.
  start(11.0);
  EXPECT_EQ(cycle(11.0), RecoveryStatus::RUNNING);
  EXPECT_EQ(poses_.size(), 1u);
}
