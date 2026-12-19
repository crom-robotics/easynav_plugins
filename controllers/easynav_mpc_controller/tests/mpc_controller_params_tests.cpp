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
/// \brief The parameters of the MPC controller: every value it takes, and those it refuses.

#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "gtest/gtest.h"

#include "easynav_common/testing/Domain.hpp"
#include "easynav_common/testing/LogCapture.hpp"

#include "mpc_fixture.hpp"

using easynav::testing::LogCapture;
using easynav::testing::Parameters;
using mpc_test::TestMpc;

class MpcParamsTest : public ::testing::Test
{
protected:
  void SetUp() override {easynav::set_tf_info(easynav::TFInfo());}

  // A component with those parameters; the one there was goes first.
  crom::Component & make_node(const Parameters & parameters, const std::string & ns = "/")
  {
    return make_node(parameters.arguments(), ns);
  }

  crom::Component & make_node(
    const std::vector<std::string> & arguments, const std::string & ns = "/")
  {
    node_.reset();
    node_ = std::make_unique<crom::Component>("controller_node", ns, arguments);
    return *node_;
  }

  easynav::testing::Domain domain_;
  std::unique_ptr<crom::Component> node_;
};

TEST_F(MpcParamsTest, EveryMotionModelAndDiffByDefault)
{
  using easynav::mpc::MotionModel;
  for (const auto & [name, model] : std::vector<std::pair<std::string, MotionModel>>{
    {"", MotionModel::Diff}, {"diff", MotionModel::Diff}, {"omni", MotionModel::Omni},
    {"ackermann", MotionModel::Ackermann}, {"aerial", MotionModel::Aerial}})
  {
    Parameters p;
    if (!name.empty()) {p.set("mpc.motion_model", name);}
    auto & node = make_node(p);
    TestMpc mpc;
    ASSERT_NO_THROW(mpc.initialize(node, "mpc")) << name;
    EXPECT_EQ(mpc.model(), model) << name;
  }
}

TEST_F(MpcParamsTest, DefaultsAreTheDocumentedOnes)
{
  auto & node = make_node(Parameters());
  TestMpc mpc;
  mpc.initialize(node, "mpc");
  EXPECT_EQ(mpc.horizon(), 20);
  EXPECT_DOUBLE_EQ(mpc.xy_tolerance(), 0.2);
  EXPECT_DOUBLE_EQ(mpc.yaw_tolerance(), 0.2);
  EXPECT_DOUBLE_EQ(mpc.min_height(), 0.1);
  EXPECT_DOUBLE_EQ(mpc.get_rt_frequency(), 10.0);
  EXPECT_EQ(
    mpc.obstacles_out().capacity(),
    static_cast<std::size_t>(easynav::MPCController::kObstaclesCapacity));
}

TEST_F(MpcParamsTest, GivenValuesAreTaken)
{
  auto & node = make_node(
    Parameters().set("mpc.horizon_steps", 500).set("mpc.xy_goal_tolerance", 0.05)
    .set("mpc.yaw_goal_tolerance", 0.01).set("mpc.min_height", 0.0)
    .set("mpc.near_weight", 1.0).set("mpc.time_constant", 0.0).set("mpc.latency", 0.0)
    .set("mpc.approach_speed", 0.0).set("mpc.obstacles_per_step", 0)
    .set("mpc.max_iterations", 1).set("mpc.obstacles_capacity", 1024));
  TestMpc mpc;
  ASSERT_NO_THROW(mpc.initialize(node, "mpc")) << "the edges of every range are in it";
  EXPECT_EQ(mpc.horizon(), 500);
  EXPECT_DOUBLE_EQ(mpc.xy_tolerance(), 0.05);
  EXPECT_DOUBLE_EQ(mpc.yaw_tolerance(), 0.01);
  EXPECT_DOUBLE_EQ(mpc.min_height(), 0.0);
  EXPECT_EQ(mpc.obstacles_out().capacity(), 1024u);
  EXPECT_GE(mpc.predicted().capacity(), 501u * 150u) << "room for the poses of the horizon";
}

TEST_F(MpcParamsTest, InvalidParametersFailToInitialize)
{
  const std::vector<Parameters> invalid {
    Parameters().set("mpc.motion_model", "bicycle"),
    Parameters().set("mpc.motion_model", ""),
    Parameters().set("mpc.horizon_steps", 0),
    Parameters().set("mpc.horizon_steps", -3),
    Parameters().set("mpc.horizon_steps", 501),
    Parameters().set("mpc.horizon_steps", 4294967316L),  // 20, if it wrapped around
    Parameters().set("mpc.dt", 0.0),
    Parameters().set("mpc.dt", -0.1),
    Parameters().set("mpc.time_constant", -0.2),
    Parameters().set("mpc.latency", -0.05),
    Parameters().set("mpc.max_iterations", 0),
    Parameters().set("mpc.max_iterations", 4294967696L),  // 400, if it wrapped around
    Parameters().set("mpc.obstacles_per_step", -1),
    Parameters().set("mpc.obstacles_per_step", 4294967298L),  // 2, if it wrapped around
    Parameters().set("mpc.tolerance", 0.0),
    Parameters().set("mpc.curvature_window", 0.0),
    Parameters().set("mpc.max_lateral_acc", 0.0),
    Parameters().set("mpc.approach_speed", -0.1),
    Parameters().set("mpc.near_weight", 0.0),
    Parameters().set("mpc.near_weight", 1.5),
    Parameters().set("mpc.obstacles_capacity", 0),
    Parameters().set("mpc.obstacles_capacity", -1),
    Parameters().set("mpc.obstacles_capacity", 1023),
    Parameters().set("mpc.obstacles_capacity", 1L << 40),
    Parameters().set("mpc.rt_freq", 0.0),
    Parameters().set("mpc.max_linear_velocity", -1.0),  // deprecated, and still checked
  };
  for (const auto & parameters : invalid) {
    auto & node = make_node(parameters);
    TestMpc mpc;
    EXPECT_THROW(mpc.initialize(node, "mpc"), std::runtime_error) <<
      parameters.arguments().back();
  }
}

TEST_F(MpcParamsTest, ValuesThatAreNotNumbersFailToInitialize)
{
  const double inf = std::numeric_limits<double>::infinity();
  int kept_out = 0;
  for (const std::string name : {"dt", "time_constant", "weight_xy", "weight_z", "weight_yaw",
      "terminal_factor", "near_weight", "weight_linear_vel", "weight_angular_vel",
      "weight_linear_rate", "weight_angular_rate", "obstacle_range", "safety_margin",
      "tolerance", "latency", "rotate_to_heading_angle", "goal_align_gain", "min_height",
      "max_lateral_acc", "approach_speed", "curvature_window", "path_smoothing",
      "xy_goal_tolerance", "yaw_goal_tolerance"})
  {
    // As a parameter that already has that value when the plugin reads it...
    for (const double value : {std::numeric_limits<double>::quiet_NaN(), inf, -inf}) {
      auto & node = make_node(Parameters());
      try {
        (void)node.param("mpc." + name, value);
      } catch (const crom::Error &) {
        ++kept_out;  // no parameter has such a value: there is nothing to read
        continue;
      }
      TestMpc mpc;
      try {
        mpc.initialize(node, "mpc");
        ADD_FAILURE() << name << " = " << value << " was taken";
      } catch (const crom::Error & e) {
        ADD_FAILURE() << name << " = " << value << " was not checked: " << e.what();
      } catch (const std::runtime_error & e) {
        EXPECT_NE(std::string(e.what()).find("[mpc] invalid parameters"), std::string::npos) <<
          e.what();
      }
    }
    // ...and as it would be written in a file of parameters
    for (const std::string value : {".nan", ".inf", "-.inf"}) {
      auto & node = make_node({"test", "--ros-args", "-p", "mpc." + name + ":=" + value});
      TestMpc mpc;
      EXPECT_THROW(mpc.initialize(node, "mpc"), std::runtime_error) << name << " " << value;
    }
  }
  std::printf("values kept out by the parameters themselves: %d of 72\n", kept_out);
}

TEST_F(MpcParamsTest, AValueOfAnotherTypeFailsToInitialize)
{
  for (const std::string argument : {"mpc.dt:=fast", "mpc.horizon_steps:=2.5",
      "mpc.use_odometry_velocity:=7", "mpc.motion_model:=3"})
  {
    auto & node = make_node({"test", "--ros-args", "-p", argument});
    TestMpc mpc;
    EXPECT_THROW(mpc.initialize(node, "mpc"), std::runtime_error) << argument;
  }
}

TEST_F(MpcParamsTest, RemovedParametersAreHarmless)
{
  auto & node = make_node(
    Parameters().set("mpc.safety_radius", 0.5).set("mpc.use_collision_checker", true)
    .set("mpc.verbose", true));
  LogCapture log;
  TestMpc mpc;
  EXPECT_NO_THROW(mpc.initialize(node, "mpc"));
  EXPECT_EQ(mpc.horizon(), 20);
  for (const char * removed : {"safety_radius", "use_collision_checker", "verbose"}) {
    EXPECT_EQ(log.count({std::string("'") + removed + "'", "no effect"}), 1u) << removed;
  }
}

TEST_F(MpcParamsTest, NothingIsSaidOfWhatIsNotGiven)
{
  auto & node = make_node(Parameters());
  LogCapture log;
  TestMpc mpc;
  mpc.initialize(node, "mpc");
  EXPECT_EQ(log.count({}, "WARN"), 0u);
  EXPECT_EQ(log.count({}, "ERROR"), 0u);
}

TEST_F(MpcParamsTest, DeprecatedGoalTolerancesApplyUnlessTheNewOnesAreGiven)
{
  {
    auto & node = make_node(
      Parameters().set("mpc.fallback_goal_pos_tol", 0.3).set("mpc.fallback_goal_yaw_tol", 0.4));
    LogCapture log;
    TestMpc mpc;
    mpc.initialize(node, "mpc");
    EXPECT_DOUBLE_EQ(mpc.xy_tolerance(), 0.3);
    EXPECT_DOUBLE_EQ(mpc.yaw_tolerance(), 0.4);
    EXPECT_EQ(log.count({"fallback_goal_pos_tol", "deprecated", "xy_goal_tolerance"}), 1u);
    EXPECT_EQ(log.count({"fallback_goal_yaw_tol", "deprecated", "yaw_goal_tolerance"}), 1u);
  }
  {
    auto & node = make_node(
      Parameters().set("mpc.fallback_goal_pos_tol", 0.3).set("mpc.xy_goal_tolerance", 0.15));
    TestMpc mpc;
    mpc.initialize(node, "mpc");
    EXPECT_DOUBLE_EQ(mpc.xy_tolerance(), 0.15) << "the new one wins";
    EXPECT_DOUBLE_EQ(mpc.yaw_tolerance(), 0.2);
  }
}

TEST_F(MpcParamsTest, TopicsAreUnderTheNodeSoRobotsDoNotShareThem)
{
  auto & node = make_node(Parameters(), "/robot1");
  TestMpc mpc;
  mpc.initialize(node, "mpc");
  EXPECT_EQ(mpc.predicted().topic(), "/robot1/controller_node/mpc/predicted");
  EXPECT_EQ(mpc.reference().topic(), "/robot1/controller_node/mpc/reference");
  EXPECT_EQ(mpc.obstacles_out().topic(), "/robot1/controller_node/mpc/obstacles");

  // Who looks at another robot's, or at the old global topic, does not look at these
  crom::Component other("viewer", "/", Parameters().arguments());
  auto elsewhere =
    other.connect_in<crom::nav_msgs::msg::Path>("/robot2/controller_node/mpc/predicted");
  auto global = other.connect_in<crom::nav_msgs::msg::Path>("/mpc/path");
  EXPECT_EQ(mpc.predicted().readers(), 0u);
  auto here = other.connect_in<crom::nav_msgs::msg::Path>("/robot1/controller_node/mpc/predicted");
  EXPECT_EQ(mpc.predicted().readers(), 1u);
  EXPECT_EQ(elsewhere.writers(), 0u);
  EXPECT_EQ(global.writers(), 0u);
}
