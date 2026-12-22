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
/// \brief How close the nearest obstacle is, and how far the robot can move straight.

#include <cmath>

#include "gtest/gtest.h"

#include "easynav_diagnostic_recovery/ObstacleProximity.hpp"
#include "easynav_diagnostic_recovery/testing/RecoveryTesting.hpp"

using easynav_diagnostic_recovery::compute_nearest_obstacle;
using easynav_diagnostic_recovery::free_distance_along_x;
using recovery_testing::Parameters;

namespace
{

class ObstacleProximityTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    easynav::TFInfo frames;
    frames.robot_frame = "base_link";
    easynav::set_tf_info(frames);
  }
  void TearDown() override {easynav::set_tf_info(easynav::TFInfo());}

  easynav::testing::Domain domain_;
  crom::Component node_ {"recovery_node", "/", Parameters().arguments()};
  // Points in the frame of the robot: no transform is looked up.
  recovery_testing::TestSituation test_ {node_};
};

}  // namespace

TEST_F(ObstacleProximityTest, WithoutPerceptionsNothingIsPerceived)
{
  const auto result = compute_nearest_obstacle(test_.situation);
  EXPECT_FALSE(result.perceived);
  EXPECT_FALSE(std::isfinite(result.distance));
  EXPECT_DOUBLE_EQ(free_distance_along_x(test_.situation, 1, 0.3), 0.0)
    << "nothing says the way is clear";
}
