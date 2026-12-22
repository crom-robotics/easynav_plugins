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
/// \brief The MPC controller and the navigation state: what it reads there (each input there
/// or not, old, of another frame or of another type), and the command it leaves for the others.

#include <cmath>
#include <limits>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include "gtest/gtest.h"

#include "crom/geometry_msgs/msg/twist_stamped.hpp"
#include "crom/nav_msgs/msg/odometry.hpp"
#include "crom/nav_msgs/msg/path.hpp"

#include "easynav_common/Time.hpp"
#include "easynav_common/testing/Domain.hpp"
#include "easynav_common/testing/LogCapture.hpp"
#include "easynav_common/types/NavState.hpp"
#include "easynav_controller/ControllerNode.hpp"
#include "easynav_sensors/testing/Sensors.hpp"
#include "easynav_sensors/types/PointPerception.hpp"

#include "mpc_fixture.hpp"

using easynav::NavState;
using easynav::testing::LogCapture;
using easynav::testing::Parameters;
using crom::geometry_msgs::msg::TwistStamped;
using crom::nav_msgs::msg::Odometry;
using crom::nav_msgs::msg::Path;
using mpc_test::command;
using mpc_test::Navigation;
using mpc_test::robot_at;
using mpc_test::straight_path;
using mpc_test::TestMpc;

namespace
{

bool is_zero(const crom::geometry_msgs::msg::Twist & t)
{
  return t.linear.x == 0.0 && t.linear.y == 0.0 && t.linear.z == 0.0 && t.angular.x == 0.0 &&
         t.angular.y == 0.0 && t.angular.z == 0.0;
}

// Points beside the path, at the height of the robot, each in a voxel of its own.
easynav::PointPerception wall(const std::string & frame, crom::Time stamp, int points)
{
  easynav::PointPerception perception;
  perception.frame_id = frame;
  perception.stamp = stamp;
  perception.valid = true;
  for (int i = 0; i < points; ++i) {
    perception.data.push_back(pcl::PointXYZ(-2.8f + 0.25f * i, 1.2f, 0.3f));
  }
  return perception;
}

}  // namespace

class MpcNavStateTest : public ::testing::Test
{
protected:
  void SetUp() override {easynav::set_tf_info(easynav::TFInfo());}
  void TearDown() override {easynav::set_tf_info(easynav::TFInfo());}

  // A controller in a node with those parameters, on the navigation state of the test.
  TestMpc & make(const Parameters & parameters = Parameters())
  {
    mpc_.reset();
    node_.reset();
    node_ = std::make_unique<crom::Component>("controller_node", "/", parameters.arguments());
    mpc_ = std::make_unique<TestMpc>();
    mpc_->set_robot_limits_provider(&owner_);
    mpc_->initialize(*node_, "mpc");
    mpc_->use(state_);
    return *mpc_;
  }

  // The robot at the origin of the map, for whoever asks the frames.
  void robot_at_origin()
  {
    const auto tf_info = easynav::get_tf_info();
    mpc_->get_rt_tf().set_static(
      tf_info.map_frame, tf_info.robot_frame, crom::Transform::from_translation(0.0, 0.0, 0.0));
  }

  // The parameters of a controller node that loads the MPC as "mpc", as EasyNav does.
  static Parameters with_mpc()
  {
    return Parameters().set("controller_types", std::vector<std::string>{"mpc"})
           .set("mpc.plugin", "easynav_mpc_controller/MPCController");
  }

  easynav::testing::Domain domain_;
  mpc_test::LimitsOwner owner_;
  std::unique_ptr<crom::Component> node_;
  std::unique_ptr<TestMpc> mpc_;
  // The navigation state of the test, and the nodes that leave in it what the MPC reads.
  NavState state_;
  mpc_test::Plan plan_ {state_};
  Navigation navigation_ {state_};
  mpc_test::Pose pose_ {state_};
  easynav::testing::Sensors sensors_ {state_};
};

// --- The command it leaves ---

TEST_F(MpcNavStateTest, ItLeavesItsCommandInTheNavStateForTheOtherNodes)
{
  auto & mpc = make();
  NavState other = state_.view("recovery_manager_node");
  EXPECT_FALSE(other.has("cmd_vel")) << "nothing before it runs";

  plan_.set(straight_path(5.0));
  pose_.set(robot_at(0.0, 0.0, 0.0));
  for (int i = 0; i < 5; ++i) {
    mpc.update();
  }
  other.begin_cycle();
  ASSERT_TRUE(other.has("cmd_vel"));
  const TwistStamped & seen = other.get<TwistStamped>("cmd_vel");
  EXPECT_GT(seen.twist.linear.x, 0.0);
  EXPECT_EQ(easynav::to_time(seen.header.stamp), mpc.stamp()) << "that of its last cycle";
  EXPECT_EQ(seen.header.frame_id, easynav::get_tf_info().robot_frame);

  // What a node read holds still during its cycle, whatever the controller does meanwhile
  const crom::Time read_at = easynav::to_time(seen.header.stamp);
  const double read_speed = seen.twist.linear.x;
  plan_.set(Path());
  mpc.update();
  EXPECT_EQ(easynav::to_time(seen.header.stamp), read_at);
  EXPECT_DOUBLE_EQ(seen.twist.linear.x, read_speed);
  EXPECT_EQ(&other.get<TwistStamped>("cmd_vel"), &seen) << "the same value, not a copy";

  // And in its next cycle it has the new one
  other.begin_cycle();
  const TwistStamped & next = other.get<TwistStamped>("cmd_vel");
  EXPECT_TRUE(is_zero(next.twist)) << "the stop of the empty path";
  EXPECT_EQ(easynav::to_time(next.header.stamp), mpc.stamp());
  EXPECT_GT(easynav::to_time(next.header.stamp), read_at);
}

TEST_F(MpcNavStateTest, OneCommandPerCycleThatComputesAndNoneOtherwise)
{
  auto & mpc = make();
  EXPECT_EQ(state_.changes("cmd_vel"), 0u);
  mpc.update();
  mpc.update();
  EXPECT_EQ(state_.changes("cmd_vel"), 0u) << "nothing to follow: nothing left";
  EXPECT_FALSE(state_.has("cmd_vel"));

  plan_.set(straight_path(5.0));
  pose_.set(robot_at(0.0, 0.0, 0.0));
  for (std::uint64_t i = 1; i <= 10; ++i) {
    mpc.update();
    EXPECT_TRUE(mpc.gave());
    EXPECT_EQ(state_.changes("cmd_vel"), i) << "one, and only one";
  }
}

TEST_F(MpcNavStateTest, OnlyTheControllerNodeWritesTheCommand)
{
  auto & mpc = make();
  plan_.set(straight_path(5.0));
  pose_.set(robot_at(0.0, 0.0, 0.0));
  mpc.update();
  ASSERT_TRUE(mpc.gave());
  const auto written = state_.changes("cmd_vel");

  TwistStamped fast;
  fast.twist.linear.x = 9.0;
  for (const char * node : {"planner_node", "localizer_node", "system_node", "sensors_node"}) {
    NavState intruder = state_.view(node);
    EXPECT_THROW(intruder.set("cmd_vel", fast), std::runtime_error) << node;
  }
  EXPECT_EQ(state_.changes("cmd_vel"), written);
  EXPECT_LT(command(mpc).linear.x, 9.0);

  // The controller node itself may: the plugin writes as its node
  NavState node_view = state_.view("controller_node");
  EXPECT_NO_THROW(node_view.set("cmd_vel", TwistStamped()));
  mpc.update();
  EXPECT_TRUE(mpc.gave()) << "and the plugin goes on";
}

TEST_F(MpcNavStateTest, ItWritesNothingElseAndChangesNothingOfWhatItReads)
{
  auto & mpc = make();
  robot_at_origin();
  plan_.set(straight_path(5.0));
  pose_.set(robot_at(0.0, 0.0, 0.0));
  navigation_.tell(Navigation::State::ACTIVE, 0.1, 0.1);
  navigation_.paused(false);
  sensors_.tell("points", wall(easynav::get_tf_info().map_frame, node_->now(), 8));
  NavState reader = state_.view("a_reader");
  const Path path_before = reader.get<Path>("path");

  mpc.update();
  const auto keys = state_.keys_version();
  const std::vector<std::string> read {
    "path", "robot_pose", "navigation_state", "navigation_paused", "goal_tolerance.position",
    "goal_tolerance.height", "goal_tolerance.yaw", "points"};
  std::vector<std::uint64_t> before;
  for (const auto & key : read) {
    before.push_back(state_.changes(key));
    EXPECT_EQ(before.back(), 1u) << key;
  }
  for (int i = 0; i < 10; ++i) {
    mpc.update();
  }
  EXPECT_EQ(mpc.obstacles(), 8u);
  for (std::size_t i = 0; i < read.size(); ++i) {
    EXPECT_EQ(state_.changes(read[i]), before[i]) << read[i];
  }
  EXPECT_EQ(state_.keys_version(), keys) << "no key of its own besides the command";
  EXPECT_EQ(state_.keys_of<TwistStamped>(), std::vector<std::string>{"cmd_vel"});
  EXPECT_EQ(state_.keys_of<Path>(), std::vector<std::string>{"path"});
  EXPECT_EQ(state_.keys_of<Odometry>(), std::vector<std::string>{"robot_pose"});
  reader.begin_cycle();
  const Path & path_after = reader.get<Path>("path");
  ASSERT_EQ(path_after.poses.size(), path_before.poses.size());
  for (std::size_t i = 0; i < path_after.poses.size(); ++i) {
    EXPECT_EQ(path_after.poses[i].pose.position.x, path_before.poses[i].pose.position.x);
    EXPECT_EQ(path_after.poses[i].pose.position.y, path_before.poses[i].pose.position.y);
  }
}

// --- Inputs that are not there, or are something else ---

TEST_F(MpcNavStateTest, EachInputMissingInTurn)
{
  // Without a path or without a robot pose nothing is commanded; the rest is optional
  struct Case
  {
    bool path, pose, navigation, perceptions;
    bool commands;
  };
  const std::vector<Case> cases {
    {false, false, false, false, false},
    {true, false, true, true, false},
    {false, true, true, true, false},
    {true, true, false, false, true},
    {true, true, true, false, true},
    {true, true, false, true, true},
    {true, true, true, true, true}};
  for (const auto & c : cases) {
    const std::string name = std::string("path ") + (c.path ? "yes" : "no") + ", pose " +
      (c.pose ? "yes" : "no") + ", navigation " + (c.navigation ? "yes" : "no") +
      ", perceptions " + (c.perceptions ? "yes" : "no");
    NavState state;
    auto & mpc = make();
    mpc.use(state);
    robot_at_origin();
    if (c.path) {mpc_test::Plan(state).set(straight_path(5.0));}
    if (c.pose) {mpc_test::Pose(state).set(robot_at(0.0, 0.0, 0.0));}
    if (c.navigation) {Navigation(state).tell(Navigation::State::ACTIVE, 0.1, 0.1);}
    if (c.perceptions) {
      easynav::testing::Sensors(state).tell(
        "points", wall(easynav::get_tf_info().map_frame, node_->now(), 4));
    }
    for (int i = 0; i < 5; ++i) {
      mpc.update();
      EXPECT_EQ(mpc.gave(), c.commands) << name << ", cycle " << i;
    }
    EXPECT_EQ(state.has("cmd_vel"), c.commands) << name;
    if (c.commands) {
      EXPECT_GT(command(mpc).linear.x, 0.0) << name;
      EXPECT_EQ(mpc.obstacles(), c.perceptions ? 4u : 0u) << name;
    }
  }
}

TEST_F(MpcNavStateTest, WithoutAMissionItStopsEvenWithNothingElse)
{
  auto & mpc = make();
  navigation_.state(Navigation::State::IDLE);
  mpc.update();
  ASSERT_TRUE(mpc.gave()) << "a stop is a command";
  EXPECT_TRUE(is_zero(command(mpc)));
  EXPECT_EQ(easynav::to_time(mpc.last_command().header.stamp), mpc.stamp());

  // A mission, and still nothing to follow: nothing more is said
  navigation_.state(Navigation::State::ACTIVE);
  mpc.update();
  EXPECT_FALSE(mpc.gave());
}

TEST_F(MpcNavStateTest, AnInputOfAnotherTypeStopsTheRobot)
{
  // What each node would leave if it were wrong: the controller must not follow anything
  LogCapture log;
  for (const std::string wrong : {"path", "robot_pose", "navigation_state",
      "goal_tolerance.position", "goal_tolerance.yaw"})
  {
    NavState state;
    auto & mpc = make();
    mpc.use(state);
    NavState writer = state.view("somebody");
    if (wrong == "path") {
      writer.set("path", 3.0);
    } else {
      writer.set("path", straight_path(2.0));
    }
    if (wrong == "robot_pose") {
      writer.set("robot_pose", std::string("here"));
    } else {
      writer.set("robot_pose", robot_at(0.0, 0.0, 0.0));
    }
    if (wrong == "navigation_state") {
      writer.set("navigation_state", 1);
    } else {
      writer.set("navigation_state", Navigation::State::ACTIVE);
    }
    if (wrong == "goal_tolerance.position") {
      writer.set("goal_tolerance.position", 1);
    } else if (wrong == "goal_tolerance.yaw") {
      writer.set("goal_tolerance.yaw", 0.1f);
    }
    mpc.update();
    ASSERT_TRUE(state.has("cmd_vel")) << wrong;
    EXPECT_TRUE(is_zero(command(mpc))) << wrong;
    EXPECT_EQ(easynav::to_time(mpc.last_command().header.stamp), mpc.stamp()) << wrong;
    EXPECT_EQ(mpc.last_command().header.frame_id, easynav::get_tf_info().robot_frame) << wrong;
  }
  EXPECT_GE(log.count({"update_rt", "mpc", "path"}, "ERROR"), 1u) << "said, at least once";
}

TEST_F(MpcNavStateTest, TheFramesOfThePathAndOfThePoseAreNotLookedAt)
{
  // As in the official one: both are taken as they are, in the frame the nodes agree on
  auto & mpc = make();
  auto path = straight_path(5.0);
  path.header.frame_id = "another_frame";
  for (auto & pose : path.poses) {
    pose.header.frame_id = "yet_another";
  }
  plan_.set(path);
  auto pose = robot_at(0.0, 0.0, 0.0);
  pose.header.frame_id = "odom";
  pose.child_frame_id = "somewhere";
  pose_.set(pose);
  for (int i = 0; i < 5; ++i) {
    mpc.update();
  }
  EXPECT_GT(command(mpc).linear.x, 0.0);
  EXPECT_EQ(mpc.last_command().header.frame_id, easynav::get_tf_info().robot_frame);
}

// --- The mission: its state, its pause and its tolerances ---

TEST_F(MpcNavStateTest, PausedItStillComputes)
{
  // The pause is of the node (its command selection holds the robot), as in the official one
  auto & mpc = make();
  plan_.set(straight_path(5.0));
  pose_.set(robot_at(0.0, 0.0, 0.0));
  navigation_.tell(Navigation::State::ACTIVE);
  for (const bool paused : {true, false, true}) {
    navigation_.paused(paused);
    for (int i = 0; i < 5; ++i) {
      mpc.update();
      EXPECT_TRUE(mpc.gave());
    }
    EXPECT_GT(command(mpc).linear.x, 0.0) << "paused " << paused;
  }
}

TEST_F(MpcNavStateTest, TheStateOfTheMissionIsReadInEveryCycle)
{
  auto & mpc = make();
  plan_.set(straight_path(5.0));
  pose_.set(robot_at(0.0, 0.0, 0.0));
  for (int round = 0; round < 4; ++round) {
    navigation_.state(Navigation::State::ACTIVE);
    for (int i = 0; i < 4; ++i) {
      mpc.update();
    }
    EXPECT_GT(command(mpc).linear.x, 0.0) << "round " << round;
    navigation_.state(Navigation::State::IDLE);
    mpc.update();
    EXPECT_TRUE(is_zero(command(mpc))) << "at once, round " << round;
  }
}

TEST_F(MpcNavStateTest, WithoutTolerancesOfTheMissionItsOwnApply)
{
  auto & mpc = make();
  plan_.set(straight_path(2.0));
  navigation_.state(Navigation::State::ACTIVE);  // a mission that tells no tolerance
  pose_.set(robot_at(1.81, 0.0, 0.0));  // 0.19 m short: within its 0.2 m
  mpc.update();
  EXPECT_TRUE(is_zero(command(mpc)));
  EXPECT_EQ(mpc.last_result().variables, 0);

  pose_.set(robot_at(1.75, 0.0, 0.0));  // 0.25 m short: not there
  for (int i = 0; i < 5; ++i) {
    mpc.update();
  }
  EXPECT_GT(command(mpc).linear.x, 0.0);
}

TEST_F(MpcNavStateTest, EachToleranceOfTheMissionIsReadOnItsOwn)
{
  auto & mpc = make();
  plan_.set(straight_path(2.0));
  NavState & goals = navigation_.view();

  // Only the position: 0.1 m short is not there for a goal of 5 cm
  goals.set("goal_tolerance.position", 0.05);
  pose_.set(robot_at(1.9, 0.0, 0.0));
  for (int i = 0; i < 5; ++i) {
    mpc.update();
  }
  EXPECT_GT(command(mpc).linear.x, 0.0);
  EXPECT_FALSE(state_.has("goal_tolerance.yaw"));

  // There, 0.1 rad off: within its own 0.2 rad
  pose_.set(robot_at(2.0, 0.0, 0.1));
  mpc.update();
  EXPECT_TRUE(is_zero(command(mpc)));

  // And then the yaw too: 0.1 rad off is not aligned for a goal of 0.05 rad
  goals.set("goal_tolerance.yaw", 0.05);
  mpc.update();
  EXPECT_DOUBLE_EQ(command(mpc).linear.x, 0.0);
  EXPECT_NEAR(command(mpc).angular.z, -0.1, 1e-9) << "it turns to the heading of the goal";
}

TEST_F(MpcNavStateTest, TheYawToleranceOfTheMissionOnlyTightensItsOwn)
{
  auto & mpc = make();
  plan_.set(straight_path(2.0));

  // Looser than its own 0.2 rad: 1 rad off still turns
  navigation_.tell(Navigation::State::ACTIVE, 100.0, 3.0);
  pose_.set(robot_at(2.0, 0.0, 1.0));
  mpc.update();
  EXPECT_DOUBLE_EQ(command(mpc).angular.z, -1.0);

  // The edges of the stricter one
  navigation_.tell(Navigation::State::ACTIVE, 100.0, 0.1);
  pose_.set(robot_at(2.0, 0.0, 0.09));
  mpc.update();
  EXPECT_TRUE(is_zero(command(mpc))) << "just within";
  pose_.set(robot_at(2.0, 0.0, 0.11));
  mpc.update();
  EXPECT_NEAR(command(mpc).angular.z, -0.11, 1e-9) << "just out";

  // Zero: any error is turned away, and none is none
  navigation_.tell(Navigation::State::ACTIVE, 100.0, 0.0);
  pose_.set(robot_at(2.0, 0.0, 1e-3));
  mpc.update();
  EXPECT_NEAR(command(mpc).angular.z, -1e-3, 1e-9);
  pose_.set(robot_at(2.0, 0.0, 0.0));
  mpc.update();
  EXPECT_TRUE(is_zero(command(mpc)));

  // One that is no number is as if there were none
  navigation_.tell(
    Navigation::State::ACTIVE, 100.0, std::numeric_limits<double>::quiet_NaN());
  pose_.set(robot_at(2.0, 0.0, 0.15));
  mpc.update();
  EXPECT_TRUE(is_zero(command(mpc)));
}

TEST_F(MpcNavStateTest, ATighterToleranceToldWhileStoppedAtTheGoalMovesItAgain)
{
  auto & mpc = make();
  plan_.set(straight_path(2.0));
  navigation_.tell(Navigation::State::ACTIVE);
  pose_.set(robot_at(1.85, 0.0, 0.0));
  mpc.update();
  EXPECT_TRUE(is_zero(command(mpc))) << "there, for its own tolerance";

  navigation_.tell(Navigation::State::ACTIVE, 0.05);
  for (int i = 0; i < 5; ++i) {
    mpc.update();
  }
  EXPECT_GT(command(mpc).linear.x, 0.0);

  navigation_.tell(Navigation::State::ACTIVE, 0.2);
  mpc.update();
  EXPECT_TRUE(is_zero(command(mpc))) << "and there again";
}

// --- Perceptions ---

TEST_F(MpcNavStateTest, ASensorThatAppearsLaterIsSeenFromThenOn)
{
  auto & mpc = make();
  robot_at_origin();
  plan_.set(straight_path(5.0));
  pose_.set(robot_at(0.0, 0.0, 0.0));
  const auto map_frame = easynav::get_tf_info().map_frame;
  mpc.update();
  mpc.update();
  EXPECT_EQ(mpc.obstacles(), 0u);

  sensors_.tell("laser", wall(map_frame, node_->now(), 6));
  mpc.update();
  EXPECT_EQ(mpc.obstacles(), 6u);

  // Another one, farther: both
  auto far = wall(map_frame, node_->now(), 5);
  for (auto & point : far.data) {
    point.y += 1.0f;
  }
  sensors_.tell("camera", far);
  mpc.update();
  EXPECT_EQ(mpc.obstacles(), 11u);

  // What each one sees now is what counts: not what it saw
  sensors_.tell("laser", wall(map_frame, node_->now(), 2));
  mpc.update();
  EXPECT_EQ(mpc.obstacles(), 7u);
}

TEST_F(MpcNavStateTest, SensorsOfAGroupAreNotItsOwn)
{
  // It avoids what the sensors in no group see, as the official one
  auto & mpc = make();
  robot_at_origin();
  plan_.set(straight_path(5.0));
  pose_.set(robot_at(0.0, 0.0, 0.0));
  const auto map_frame = easynav::get_tf_info().map_frame;
  sensors_.tell("laser", wall(map_frame, node_->now(), 6));
  sensors_.tell("camera", wall(map_frame, node_->now(), 3));
  mpc.update();
  EXPECT_EQ(mpc.obstacles(), 9u) << "what both see";

  sensors_.group("mapping", {"laser"});
  mpc.update();
  EXPECT_EQ(mpc.obstacles(), 3u) << "the laser is of a group now";
}

TEST_F(MpcNavStateTest, APerceptionIsUsedWhileItIsValidWhateverItsStamp)
{
  // How old the perceptions may be is of the nodes: the sensors node clears `valid`, and
  // the controller node does not run its plugin ("perceptions_max_age")
  auto & mpc = make();
  robot_at_origin();
  plan_.set(straight_path(5.0));
  pose_.set(robot_at(0.0, 0.0, 0.0));
  const auto map_frame = easynav::get_tf_info().map_frame;

  auto old = wall(map_frame, node_->now() - crom::Duration::from_seconds(30.0), 6);
  sensors_.tell("laser", old);
  mpc.update();
  EXPECT_EQ(mpc.obstacles(), 6u);

  old.valid = false;
  sensors_.tell("laser", old);
  mpc.update();
  EXPECT_EQ(mpc.obstacles(), 0u) << "forgotten by its sensors node";

  sensors_.tell("laser", wall(map_frame, node_->now(), 4));
  mpc.update();
  EXPECT_EQ(mpc.obstacles(), 4u);
}

TEST_F(MpcNavStateTest, InitializedAgainItReadsTheStateItIsGivenThen)
{
  auto & mpc = make();
  robot_at_origin();
  plan_.set(straight_path(5.0));
  pose_.set(robot_at(0.0, 0.0, 0.0));
  sensors_.tell("laser", wall(easynav::get_tf_info().map_frame, node_->now(), 6));
  mpc.update();
  EXPECT_EQ(mpc.obstacles(), 6u);

  // Another state with as many keys, and a sensor of another name
  NavState other;
  mpc_test::Plan(other).set(straight_path(5.0));
  mpc_test::Pose(other).set(robot_at(0.0, 0.0, 0.0));
  easynav::testing::Sensors(other).tell(
    "camera", wall(easynav::get_tf_info().map_frame, node_->now(), 3));
  mpc.initialize(*node_, "mpc");
  mpc.use(other);
  robot_at_origin();
  mpc.update();
  EXPECT_EQ(mpc.obstacles(), 3u);
  EXPECT_GT(command(mpc).linear.x, -1e-9);
  EXPECT_TRUE(other.has("cmd_vel"));
}

// --- Loaded by the controller node ---

TEST_F(MpcNavStateTest, LoadedByTheNodeItsCommandIsTheOneTheNodeProposes)
{
  easynav::ControllerNode node(with_mpc().arguments());
  node.use_nav_state(state_);
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Configure));
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Activate));
  plan_.set(straight_path(6.0));
  NavState other = state_.view("recovery_manager_node");

  int commands = 0;
  easynav::testing::in_rt_cycles(
    node, [&](crom::Cycle & cycle) {
      pose_.set(robot_at(0.0, 0.0, 0.0, cycle.now()));
      const auto proposed = node.cycle_rt(cycle);
      ASSERT_TRUE(proposed.has_value()) << "a new command in every cycle";
      other.begin_cycle();
      const auto & left = other.get<TwistStamped>("cmd_vel");
      EXPECT_EQ(easynav::to_time(left.header.stamp), cycle.now());
      EXPECT_DOUBLE_EQ(left.twist.linear.x, proposed->twist.linear.x);
      EXPECT_DOUBLE_EQ(left.twist.angular.z, proposed->twist.angular.z);
      ++commands;
    }, 20);
  EXPECT_EQ(commands, 20);
  EXPECT_EQ(state_.changes("cmd_vel"), 20u);
  EXPECT_GT(other.get<TwistStamped>("cmd_vel").twist.linear.x, 0.0);
}

TEST_F(MpcNavStateTest, LoadedByTheNodeItDoesNotComputeWithAnOldRobotPose)
{
  easynav::ControllerNode node(with_mpc().set("pose_max_age", 0.5).arguments());
  node.use_nav_state(state_);
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Configure));
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Activate));
  plan_.set(straight_path(6.0));

  // Ages of the pose in each cycle (s), and whether the plugin computes with it
  const std::vector<double> ages {0.0, 0.0, 0.4, 0.6, 5.0, 0.0, 0.7, 0.1};
  std::size_t i = 0;
  easynav::testing::in_rt_cycles(
    node, [&](crom::Cycle & cycle) {
      const double age = ages[i++];
      pose_.set(robot_at(0.0, 0.0, 0.0, cycle.now() - crom::Duration::from_seconds(age)));
      const auto commands = state_.changes("cmd_vel");
      const auto proposed = node.cycle_rt(cycle);
      if (age < 0.5) {
        EXPECT_TRUE(proposed.has_value()) << "age " << age;
        EXPECT_EQ(node.held_by(), nullptr) << "age " << age;
        EXPECT_EQ(state_.changes("cmd_vel"), commands + 1) << "age " << age;
      } else {
        EXPECT_FALSE(proposed.has_value()) << "age " << age;
        EXPECT_NE(node.held_by(), nullptr) << "age " << age;
        EXPECT_EQ(state_.changes("cmd_vel"), commands) << "nothing left with age " << age;
      }
    }, ages.size());
  EXPECT_EQ(i, ages.size());
}

TEST_F(MpcNavStateTest, LoadedByTheNodeItDoesNotComputeWithOldPerceptionsIfAsked)
{
  easynav::ControllerNode node(with_mpc().set("perceptions_max_age", 0.3).arguments());
  node.use_nav_state(state_);
  // What EasyNav gives the node: the stamp of the latest point perceptions
  node.set_perceptions_stamp(
    [](const NavState & nav_state) -> std::optional<crom::Time> {
      const auto perceptions = easynav::get_point_perceptions(nav_state);
      if (perceptions.empty()) {return std::nullopt;}
      return easynav::get_latest_point_perceptions_stamp(perceptions);
    });
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Configure));
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Activate));
  plan_.set(straight_path(6.0));
  const auto map_frame = easynav::get_tf_info().map_frame;

  // Ages of the perceptions in each cycle (s); negative: none yet
  const std::vector<double> ages {-1.0, 0.0, 0.2, 0.4, 3.0, 0.0};
  std::size_t i = 0;
  easynav::testing::in_rt_cycles(
    node, [&](crom::Cycle & cycle) {
      const double age = ages[i++];
      pose_.set(robot_at(0.0, 0.0, 0.0, cycle.now()));
      if (age >= 0.0) {
        sensors_.tell(
          "laser", wall(map_frame, cycle.now() - crom::Duration::from_seconds(age), 4));
      }
      const auto proposed = node.cycle_rt(cycle);
      EXPECT_EQ(proposed.has_value(), age >= 0.0 && age < 0.3) << "age " << age;
    }, ages.size());
  EXPECT_EQ(i, ages.size());
}
