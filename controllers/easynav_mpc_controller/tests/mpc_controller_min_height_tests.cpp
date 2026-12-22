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
/// \brief The obstacles the MPC takes into account, by their height: what it publishes on
/// <node>/mpc/obstacles.

#include <cmath>
#include <cstring>
#include <memory>
#include <set>
#include <string>
#include <vector>

#include "gtest/gtest.h"

#include "crom/sensor_msgs/msg/point_cloud2.hpp"

#include "easynav_sensors/testing/Sensors.hpp"
#include "easynav_common/testing/Domain.hpp"
#include "easynav_sensors/types/PointPerception.hpp"

#include "mpc_fixture.hpp"

using easynav::testing::Parameters;
using mpc_test::TestMpc;

class MpcMinHeightTest : public ::testing::Test
{
protected:
  void SetUp() override {easynav::set_tf_info(easynav::TFInfo());}

  // Runs one MPC cycle with three obstacle points, at heights 0.05, 0.08 and 0.20 m and
  // x = -0.5, -1.0, -1.5 (inside the MPC's detection box), and returns the x of the points
  // published on <node>/mpc/obstacles (the obstacles the MPC takes into account).
  std::set<double> detected(double min_height_param, double * min_height = nullptr)
  {
    Parameters parameters;
    if (min_height_param >= 0.0) {
      parameters.set("mpc.min_height", min_height_param);
    }
    crom::Component node("controller_node", "/", parameters.arguments());
    TestMpc mpc;
    mpc.initialize(node, "mpc");
    easynav::NavState state;
    mpc.use(state);
    if (min_height) {
      *min_height = mpc.min_height();
    }

    crom::Component viewer("viewer", "/", Parameters().arguments());
    mpc_test::Plan plan(state);
    mpc_test::Pose pose(state);
    easynav::testing::Sensors sensors_(state);
    auto cloud_in = viewer.connect_in<crom::sensor_msgs::msg::PointCloud2>(
      "/controller_node/mpc/obstacles");
    EXPECT_EQ(mpc.obstacles_out().readers(), 1u);

    const auto tf_info = easynav::get_tf_info();
    plan.set(mpc_test::straight_path(2.0));
    pose.set(mpc_test::robot_at(0.0, 0.0, 0.0));

    easynav::PointPerception perception;
    perception.frame_id = tf_info.map_frame;
    perception.stamp = node.now();
    perception.valid = true;
    perception.data.push_back(pcl::PointXYZ(-0.5f, 0.0f, 0.05f));
    perception.data.push_back(pcl::PointXYZ(-1.0f, 0.0f, 0.08f));
    perception.data.push_back(pcl::PointXYZ(-1.5f, 0.0f, 0.20f));
    sensors_.tell("scan", perception);

    // The robot at the map's origin: points are filtered by height in its frame
    mpc.get_rt_tf().set_static(
      tf_info.map_frame, tf_info.robot_frame, crom::Transform::from_translation(0.0, 0.0, 0.0));
    mpc.update();

    std::set<double> xs;
    const auto * cloud = cloud_in.get();
    EXPECT_NE(cloud, nullptr) << "no obstacles message";
    if (cloud == nullptr) {
      return xs;
    }
    EXPECT_EQ(cloud->header.frame_id, tf_info.map_frame);
    EXPECT_EQ(easynav::to_time(cloud->header.stamp), mpc.stamp()) << "the time of its cycle";
    EXPECT_EQ(cloud->data.size(), static_cast<std::size_t>(cloud->width) * cloud->point_step);
    EXPECT_EQ(mpc.obstacles(), static_cast<std::size_t>(cloud->width) * cloud->height) <<
      "what it publishes is what it avoids";
    for (std::size_t i = 0; i < static_cast<std::size_t>(cloud->width) * cloud->height; ++i) {
      float x = 0.0f;
      std::memcpy(&x, cloud->data.data() + i * cloud->point_step, sizeof(float));
      xs.insert(std::round(x * 10.0) / 10.0);
    }
    return xs;
  }

  easynav::testing::Domain domain_;
};

TEST_F(MpcMinHeightTest, DefaultIgnoresPointsBelowTenCentimeters)
{
  double min_height = 0.0;
  EXPECT_EQ(detected(-1.0, &min_height), (std::set<double>{-1.5}));
  EXPECT_DOUBLE_EQ(min_height, 0.1);
}

TEST_F(MpcMinHeightTest, LowerMinHeightKeepsALowLaser)
{
  double min_height = 0.0;
  EXPECT_EQ(detected(0.07, &min_height), (std::set<double>{-1.0, -1.5}));
  EXPECT_DOUBLE_EQ(min_height, 0.07);
}

TEST_F(MpcMinHeightTest, HigherMinHeightIgnoresMore)
{
  EXPECT_EQ(detected(0.3), (std::set<double>{}));
}

TEST_F(MpcMinHeightTest, ZeroKeepsEverythingAboveTheFloor)
{
  EXPECT_EQ(detected(0.0), (std::set<double>{-0.5, -1.0, -1.5}));
}
