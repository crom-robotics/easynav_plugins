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
/// \brief The recovery plugins of the AMCL in the recovery manager, loaded by their names:
/// from what the localizer leaves in the navigation state to an initial pose on "initialpose".

#include <cmath>
#include <optional>
#include <string>
#include <vector>

#include "gtest/gtest.h"

#include "crom/geometry_msgs/msg/pose_with_covariance_stamped.hpp"

#include "easynav_common/Transforms.hpp"
#include "easynav_diagnostic_recovery/testing/RecoveryTesting.hpp"

using recovery_testing::DiagnosticStatus;
using recovery_testing::Parameters;
using PoseMsg = crom::geometry_msgs::msg::PoseWithCovarianceStamped;

namespace
{

const char kEvaluatorPlugin[] = "easynav_costmap_localizer/AmclConvergenceEvaluator";
const char kMitigationPlugin[] = "easynav_costmap_localizer/AmclRelocalizeMitigation";
const char kEvaluator[] = "recovery_manager.amcl_convergence";
const char kMitigation[] = "recovery_manager.amcl_relocalize";

using Names = std::vector<std::string>;

// The evaluator, updated in every cycle of the test.
Parameters with_evaluator()
{
  return Parameters().set("recovery_manager.evaluator_types", Names{"amcl_convergence"})
         .set(std::string(kEvaluator) + ".plugin", kEvaluatorPlugin)
         .set(std::string(kEvaluator) + ".freq", 1.0e6);
}

class AmclRecoveryInTheManager : public recovery_testing::ManagerTest
{
protected:
  // What AMCLLocalizer leaves in the navigation state.
  void localizer_says(double covariance_trace)
  {
    metrics_.set("localizer.amcl.covariance_trace", covariance_trace);
  }

  // Where the localizer says the robot is ("robot_pose").
  void robot_at(double x, double y, double yaw) {world_.set_pose(x, y, yaw);}

  // The initial poses that arrived since the last call, as the localizer reads them.
  std::vector<PoseMsg> initial_poses()
  {
    std::vector<PoseMsg> poses;
    initial_pose_in_.drain(
      [&](const PoseMsg & pose, const crom::SampleInfo &) {poses.push_back(pose);});
    return poses;
  }

  // The localizer node, which writes its metrics.
  easynav::NavState metrics_ {world_.state().view("localizer_node")};
  crom::In<PoseMsg> initial_pose_in_ {easynav_.connect_in<PoseMsg>("initialpose")};
};

}  // namespace

TEST_F(AmclRecoveryInTheManager, TheEvaluatorSaysAnErrorWhenTheLocalizerSaysItsCloudIsSpread)
{
  start(with_evaluator());
  ASSERT_EQ(manager_->get_num_evaluators(), 1u);

  decide();
  auto told = said(kEvaluator);
  ASSERT_TRUE(told);
  EXPECT_EQ(told->level, DiagnosticStatus::OK);
  EXPECT_EQ(told->message, "no covariance data yet");
  EXPECT_EQ(told->hardware_id, "localizer.amcl");

  localizer_says(0.2);
  decide(2);
  told = said(kEvaluator);
  ASSERT_TRUE(told);
  EXPECT_EQ(told->level, DiagnosticStatus::OK);
  EXPECT_EQ(told->message, "converged");

  localizer_says(7.5);
  decide(2);
  told = said(kEvaluator);
  ASSERT_TRUE(told);
  EXPECT_EQ(told->level, DiagnosticStatus::ERROR);
  EXPECT_EQ(told->message, "particle filter diverged");
  EXPECT_EQ(told->hardware_id, "localizer.amcl");
  ASSERT_EQ(told->values.size(), 1u);
  EXPECT_EQ(told->values[0].key, "covariance_trace");
  EXPECT_EQ(told->values[0].value, "7.500000");
  // Nobody to handle it here: the mission is held.
  EXPECT_EQ(active().mitigation, "");
  EXPECT_TRUE(manager_->is_mission_held());

  localizer_says(0.2);
  decide(2);
  told = said(kEvaluator);
  ASSERT_TRUE(told);
  EXPECT_EQ(told->level, DiagnosticStatus::OK);
}

TEST_F(AmclRecoveryInTheManager, TheMitigationIsSelectedForItAndGivesTheLocalizerAnInitialPose)
{
  easynav::TFInfo tf_info;
  tf_info.map_frame = "map";
  tf_info.robot_frame = "base_link";
  easynav::set_tf_info(tf_info);
  start(
    with_evaluator().set("recovery_manager.mitigation_types", Names{"amcl_relocalize"})
    .set(std::string(kMitigation) + ".plugin", kMitigationPlugin));
  ASSERT_EQ(manager_->get_num_evaluators(), 1u);
  ASSERT_EQ(manager_->get_num_mitigations(), 1u);

  robot_at(2.0, -1.5, 0.7);
  localizer_says(0.2);
  decide(2);
  EXPECT_FALSE(rt());
  EXPECT_EQ(active().mitigation, "") << "localized: nothing to do";
  EXPECT_TRUE(initial_poses().empty());

  localizer_says(7.5);
  decide(3);
  const auto told = said(kEvaluator);
  ASSERT_TRUE(told);
  ASSERT_EQ(told->level, DiagnosticStatus::ERROR);
  EXPECT_EQ(active().mitigation, kMitigation);
  EXPECT_EQ(world_.control_owner(), std::string("recovery:") + kMitigation);
  EXPECT_TRUE(initial_poses().empty()) << "it works in real time: not started yet";

  // It requires control: started in the real-time loop, where it holds the robot still.
  EXPECT_TRUE(rt());
  const auto command = takeover();
  ASSERT_TRUE(command);
  EXPECT_DOUBLE_EQ(command->twist.linear.x, 0.0);
  EXPECT_DOUBLE_EQ(command->twist.angular.z, 0.0);

  const auto poses = initial_poses();
  ASSERT_EQ(poses.size(), 1u);
  EXPECT_EQ(poses[0].header.frame_id, "map");
  EXPECT_DOUBLE_EQ(poses[0].pose.pose.position.x, 2.0);
  EXPECT_DOUBLE_EQ(poses[0].pose.pose.position.y, -1.5);
  EXPECT_NEAR(easynav::get_yaw(poses[0].pose.pose.orientation), 0.7, 1e-9);
  EXPECT_DOUBLE_EQ(poses[0].pose.covariance[0], 0.25);
  EXPECT_DOUBLE_EQ(poses[0].pose.covariance[7], 0.25);
  EXPECT_DOUBLE_EQ(poses[0].pose.covariance[35], 0.06853891945200942);

  // It goes on, still, and gives no other pose within the attempt.
  EXPECT_TRUE(rt(3));
  EXPECT_TRUE(initial_poses().empty());
  decide();
  bool reported = false;
  for (const auto & text : report_texts()) {
    reported = reported || text.find("localization lost, resetting the pose to (2.000000, "
        "-1.500000), attempt 1 of 5") != std::string::npos;
  }
  EXPECT_TRUE(reported);
}
