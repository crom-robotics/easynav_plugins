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

/// \file
/// \brief Tests of RosGraphEvaluator with CROM components: the official ones, and its own.

#include <filesystem>
#include <fstream>
#include <string>
#include <utility>

#include "crom/rosgraph_msgs/msg/clock.hpp"

#include "./RosGraphTest.hpp"

using namespace graph_testing;  // NOLINT

class RosGraphEvaluatorTestCase : public RosGraphTest
{
protected:
  /// EasyNav writes cmd_vel and a driver of another node reads it.
  void wire_velocity()
  {
    writes<Twist>(component("system_node"), "cmd_vel");
    reads<Twist>(component("base_driver"), "cmd_vel");
  }
};

// ---- The official tests

TEST_F(RosGraphEvaluatorTestCase, OkWhenWiredAndReportsUnstamped)
{
  auto & system = component("system_node");
  writes<Twist>(system, "cmd_vel");
  reads<Odometry>(system, "odom");
  reads<Twist>(component("base_driver"), "cmd_vel");
  writes<Odometry>(component("odom_source"), "odom");
  start();

  const auto status = wait_for_level(DiagnosticStatus::OK);
  EXPECT_EQ(status.level, DiagnosticStatus::OK) << status.message;
  EXPECT_EQ(status.hardware_id, "ros_graph");
  EXPECT_EQ(value_of(status, "velocity_type"), "unstamped");
  EXPECT_EQ(value_of(status, "velocity_topic"), ns_ + "/cmd_vel");
  // OK only says where the velocity goes.
  EXPECT_EQ(status.message, "velocity: " + ns_ + "/cmd_vel [unstamped]");
  EXPECT_EQ(status.values.size(), 2u);
}

TEST_F(RosGraphEvaluatorTestCase, ReportsStampedVelocityOutput)
{
  writes<TwistStamped>(component("system_node"), "cmd_vel_stamped");
  reads<TwistStamped>(component("base_driver"), "cmd_vel_stamped");
  start();

  const auto status = wait_for_level(DiagnosticStatus::OK);
  EXPECT_EQ(status.level, DiagnosticStatus::OK) << status.message;
  EXPECT_EQ(value_of(status, "velocity_type"), "stamped");
}

TEST_F(RosGraphEvaluatorTestCase, ErrorWhenVelocityOutputHasNoSubscriber)
{
  writes<Twist>(component("system_node"), "cmd_vel");
  start();

  const auto status = wait_for_level(DiagnosticStatus::ERROR);
  EXPECT_EQ(status.level, DiagnosticStatus::ERROR);
  EXPECT_TRUE(contains(status.message, "no subscriber for velocity output")) << status.message;
}

TEST_F(RosGraphEvaluatorTestCase, EasyNavOwnSubscriberIsNotAConsumer)
{
  // A plugin inside EasyNav listening to its own cmd_vel does not move the robot.
  writes<Twist>(component("system_node"), "cmd_vel");
  reads<Twist>(component("controller_node"), "cmd_vel");
  start();

  const auto status = settled();
  EXPECT_EQ(status.level, DiagnosticStatus::ERROR) << status.message;
}

TEST_F(RosGraphEvaluatorTestCase, ErrorWhenSubscriptionHasNoPublisher)
{
  wire_velocity();
  reads<Odometry>(component("controller_node"), "missing_odom");
  start();

  const auto status = wait_for_level(DiagnosticStatus::ERROR);
  EXPECT_EQ(status.level, DiagnosticStatus::ERROR);
  EXPECT_EQ(value_of(status, "unfed_subscriptions"), "1");
  EXPECT_EQ(
    value_of(status, "unfed"),
    ns_ + "/missing_odom [nav_msgs/msg/Odometry] <- " + ns_ + "/controller_node");

  // The message must say which topic, who needs it, and how to declare it optional.
  EXPECT_TRUE(
    contains(
      status.message,
      ns_ + "/missing_odom [nav_msgs/Odometry], needed by " + ns_ + "/controller_node")) <<
    status.message;
  EXPECT_TRUE(
    contains(
      status.message, "if optional, add to graph.ignored_topics of " + ns_ +
      "/recovery_node: \"missing_odom\"")) << status.message;
  EXPECT_EQ(value_of(status, "suggested_ignored_topic"), "missing_odom");
}

TEST_F(RosGraphEvaluatorTestCase, FollowingTheSuggestionDeclaresTheTopicOptional)
{
  wire_velocity();
  reads<Odometry>(component("controller_node"), "optional_input");
  start(no_margins().set("graph.ignored_topics", Names{"initialpose", "optional_input"}));

  const auto status = wait_for_level(DiagnosticStatus::OK);
  EXPECT_EQ(status.level, DiagnosticStatus::OK) << status.message;
}

TEST_F(RosGraphEvaluatorTestCase, IgnoredTopicsDoNotCount)
{
  auto & system = component("system_node");
  writes<Twist>(system, "cmd_vel");
  reads<Twist>(component("base_driver"), "cmd_vel");
  reads<PoseWithCovarianceStamped>(system, "initialpose");
  reads<PoseStamped>(system, "goal_pose");
  start();

  const auto status = wait_for_level(DiagnosticStatus::OK);
  EXPECT_EQ(status.level, DiagnosticStatus::OK) << status.message;
}

TEST_F(RosGraphEvaluatorTestCase, ErrorsEvenWithoutAnActiveGoal)
{
  // A miswired EasyNav cannot navigate correctly whether or not it has a goal right now.
  writes<Twist>(component("system_node"), "cmd_vel");
  start();
  test_->set_goals(0);

  const auto status = wait_for_level(DiagnosticStatus::ERROR);
  EXPECT_EQ(status.level, DiagnosticStatus::ERROR) << status.message;
}

TEST_F(RosGraphEvaluatorTestCase, WarnsDuringStartupGrace)
{
  writes<Twist>(component("system_node"), "cmd_vel");
  start(no_margins(0.0, 60.0));

  const auto status = settled();
  EXPECT_EQ(status.level, DiagnosticStatus::WARN);
  EXPECT_TRUE(contains(status.message, "startup grace")) << status.message;
  EXPECT_TRUE(contains(status.message, "no subscriber for velocity output")) << status.message;
}

TEST_F(RosGraphEvaluatorTestCase, WarnsWhileDebouncing)
{
  writes<Twist>(component("system_node"), "cmd_vel");
  start(no_margins(60.0));

  const auto status = settled();
  EXPECT_EQ(status.level, DiagnosticStatus::WARN) << status.message;
  EXPECT_TRUE(contains(status.message, "no subscriber for velocity output")) << status.message;
}

TEST_F(RosGraphEvaluatorTestCase, WarnsUntilActivated)
{
  wire_velocity();
  start(no_margins(), false);

  auto status = settled();
  EXPECT_EQ(status.level, DiagnosticStatus::WARN);
  EXPECT_EQ(status.message, "ROS graph topology not discovered yet (node not activated)");

  evaluator_->on_activate();
  status = wait_for_level(DiagnosticStatus::OK);
  EXPECT_EQ(status.level, DiagnosticStatus::OK) << status.message;
}

TEST_F(RosGraphEvaluatorTestCase, TopologyIsFixedUntilReactivation)
{
  auto & system = component("system_node");
  writes<Twist>(system, "cmd_vel");
  reads<Twist>(component("base_driver"), "cmd_vel");
  start();

  auto status = wait_for_level(DiagnosticStatus::OK);
  ASSERT_EQ(status.level, DiagnosticStatus::OK) << status.message;

  // A subscription created after activation is not part of the discovered topology...
  reads<Odometry>(system, "late_odom");
  status = settled();
  EXPECT_EQ(status.level, DiagnosticStatus::OK) << status.message;

  // ...until the node is activated again.
  evaluator_->on_deactivate();
  evaluator_->on_activate();
  status = wait_for_level(DiagnosticStatus::ERROR);
  EXPECT_EQ(status.level, DiagnosticStatus::ERROR);
  EXPECT_TRUE(contains(status.message, ns_ + "/late_odom")) << status.message;
}

TEST_F(RosGraphEvaluatorTestCase, ReportsMissingClockEvenThoughSimTimeIsStopped)
{
  // CROM components do not read /clock (the clock is that of the domain): here two do.
  wire_velocity();
  reads<crom::rosgraph_msgs::msg::Clock>(component("controller_node"), "/clock");
  reads<crom::rosgraph_msgs::msg::Clock>(component("planner_node"), "/clock");
  start();
  // The time of the domain does not advance: the evaluator runs by the clock of the wall.
  test_->at(0.0);

  const auto status = wait_for_level(DiagnosticStatus::ERROR);
  ASSERT_EQ(status.level, DiagnosticStatus::ERROR) << status.message;
  // One clear cause, not one "no publisher" entry per node.
  EXPECT_TRUE(contains(status.message, "/clock is not published")) << status.message;
  EXPECT_FALSE(contains(status.message, "no publisher for")) << status.message;
  EXPECT_EQ(value_of(status, "unfed_subscriptions"), "2");
}

TEST_F(RosGraphEvaluatorTestCase, IgnoredTopicsMatchInTheRootNamespace)
{
  // Without a namespace, "goal_pose" must still match "/goal_pose".
  ns_ = "/";
  auto & system = component("system_node");
  writes<Twist>(system, "root_cmd_vel");
  reads<Twist>(component("root_base_driver"), "root_cmd_vel");
  reads<Odometry>(system, "root_optional_input");
  start(no_margins().set("graph.ignored_topics", Names{"root_optional_input"}));

  const auto status = wait_for_level(DiagnosticStatus::OK);
  EXPECT_EQ(status.level, DiagnosticStatus::OK) << status.message;
}

TEST_F(RosGraphEvaluatorTestCase, MonitoringToolsDoNotCountAsVelocityConsumers)
{
  // Only EasyNav's TUI and a `ros2 topic echo` listen to cmd_vel: nothing drives the robot.
  writes<Twist>(component("system_node"), "cmd_vel");
  reads<Twist>(component("easynav_tui_status_commanding"), "cmd_vel");
  reads<Twist>(component("_ros2cli_12345"), "cmd_vel");
  start();

  const auto status = settled();
  EXPECT_EQ(status.level, DiagnosticStatus::ERROR) << status.message;
  EXPECT_TRUE(contains(status.message, "no subscriber for velocity output")) << status.message;
}

// ---- Nodes that die and come back

TEST_F(RosGraphEvaluatorTestCase, ADriverThatDiesIsAnErrorUntilItComesBack)
{
  writes<Twist>(component("system_node"), "cmd_vel");
  auto driver = other("base_driver", "in", "cmd_vel", "Twist");
  start();
  ASSERT_EQ(wait_for_level(DiagnosticStatus::OK).level, DiagnosticStatus::OK) << update().message;

  driver->end(SIGKILL);
  auto status = wait_for_level(DiagnosticStatus::ERROR);
  EXPECT_EQ(status.level, DiagnosticStatus::ERROR) << status.message;
  EXPECT_TRUE(contains(status.message, "no subscriber for velocity output")) << status.message;

  driver = other("base_driver", "in", "cmd_vel", "Twist");
  status = wait_for_level(DiagnosticStatus::OK);
  EXPECT_EQ(status.level, DiagnosticStatus::OK) << status.message;
}

TEST_F(RosGraphEvaluatorTestCase, ASensorThatDiesIsAnErrorUntilItComesBack)
{
  wire_velocity();
  reads<Odometry>(component("localizer_node"), "odom");
  auto sensor = other("odom_source", "out", "odom", "Odometry");
  start();
  ASSERT_EQ(wait_for_level(DiagnosticStatus::OK).level, DiagnosticStatus::OK) << update().message;

  sensor->end(SIGKILL);
  auto status = wait_for_level(DiagnosticStatus::ERROR);
  EXPECT_EQ(status.level, DiagnosticStatus::ERROR) << status.message;
  EXPECT_TRUE(contains(status.message, ns_ + "/odom")) << status.message;

  sensor = other("odom_source", "out", "odom", "Odometry");
  status = wait_for_level(DiagnosticStatus::OK);
  EXPECT_EQ(status.level, DiagnosticStatus::OK) << status.message;
}

TEST_F(RosGraphEvaluatorTestCase, AProblemThatDoesNotLastIsNotAnError)
{
  writes<Twist>(component("system_node"), "cmd_vel");
  auto driver = other("base_driver", "in", "cmd_vel", "Twist");
  start(no_margins(30.0));
  ASSERT_EQ(wait_for_level(DiagnosticStatus::OK).level, DiagnosticStatus::OK) << update().message;

  driver->end(SIGKILL);
  EXPECT_EQ(wait_for_level(DiagnosticStatus::WARN).level, DiagnosticStatus::WARN);
  driver = other("base_driver", "in", "cmd_vel", "Twist");
  EXPECT_EQ(wait_for_level(DiagnosticStatus::OK).level, DiagnosticStatus::OK);
  for (const auto & said : test_->said) {
    EXPECT_NE(said.level, DiagnosticStatus::ERROR) << said.message;
  }
}

TEST_F(RosGraphEvaluatorTestCase, TheDebounceStartsAgainWithEachProblem)
{
  writes<Twist>(component("system_node"), "cmd_vel");
  start(no_margins(2.0));

  // A problem is WARN for two seconds and then ERROR, never before.
  auto status = wait_for(
    [](const DiagnosticStatus & s) {return contains(s.message, "no subscriber");});
  const auto since = std::chrono::steady_clock::now();
  ASSERT_EQ(status.level, DiagnosticStatus::WARN) << status.message;
  status = wait_for_level(DiagnosticStatus::ERROR);
  EXPECT_EQ(status.level, DiagnosticStatus::ERROR);
  EXPECT_GE(std::chrono::steady_clock::now() - since, 1900ms);
}

// ---- Types, namespaces, names

TEST_F(RosGraphEvaluatorTestCase, APublisherOfAnotherNamespaceDoesNotFeedEasyNav)
{
  wire_velocity();
  reads<Odometry>(component("localizer_node"), "odom");
  crom::Component robot2("odom_source", "/another_robot", Parameters().arguments());
  writes<Odometry>(robot2, "odom");
  start();

  const auto status = wait_for_level(DiagnosticStatus::ERROR);
  EXPECT_EQ(status.level, DiagnosticStatus::ERROR) << status.message;
  EXPECT_TRUE(contains(status.message, ns_ + "/odom [nav_msgs/Odometry]")) << status.message;
}

TEST_F(RosGraphEvaluatorTestCase, AnEasyNavOfAnotherNamespaceIsAnotherNode)
{
  // It is not this EasyNav: what it needs is not our problem, and it may read our velocity.
  writes<Twist>(component("system_node"), "cmd_vel");
  crom::Component leader("system_node", "/another_robot", Parameters().arguments());
  reads<Twist>(leader, ns_ + "/cmd_vel");
  reads<Odometry>(leader, "odom");
  start();

  const auto status = wait_for_level(DiagnosticStatus::OK);
  EXPECT_EQ(status.level, DiagnosticStatus::OK) << status.message;
}

TEST_F(RosGraphEvaluatorTestCase, ATopicOutsideTheNamespaceIsSuggestedWithItsFullName)
{
  wire_velocity();
  reads<Odometry>(component("localizer_node"), "/shared/odom");
  start();

  const auto status = wait_for_level(DiagnosticStatus::ERROR);
  EXPECT_EQ(value_of(status, "suggested_ignored_topic"), "/shared/odom") << status.message;
}

TEST_F(RosGraphEvaluatorTestCase, SeveralInputsWithoutWriterAreAllSaidOnce)
{
  wire_velocity();
  auto & localizer = component("localizer_node");
  reads<Odometry>(localizer, "odom");
  reads<Odometry>(localizer, "odom");  // Two plugins of the same node.
  reads<Odometry>(component("planner_node"), "odom");
  reads<Odometry>(localizer, "wheels");
  start();

  const auto status = wait_for_level(DiagnosticStatus::ERROR);
  EXPECT_EQ(value_of(status, "unfed_subscriptions"), "3") << status.message;
  EXPECT_TRUE(contains(status.message, "/odom [nav_msgs/Odometry], needed by " + ns_ +
    "/planner_node")) << status.message;
  EXPECT_TRUE(contains(status.message, ns_ + "/wheels")) << status.message;
}

TEST_F(RosGraphEvaluatorTestCase, OneOfTwoVelocityOutputsIsEnough)
{
  auto & system = component("system_node");
  writes<Twist>(system, "cmd_vel");
  writes<TwistStamped>(system, "cmd_vel_stamped");
  reads<TwistStamped>(component("base_driver"), "cmd_vel_stamped");
  start();

  const auto status = wait_for_level(DiagnosticStatus::OK);
  EXPECT_EQ(status.level, DiagnosticStatus::OK) << status.message;
  EXPECT_EQ(value_of(status, "velocity_topic"), ns_ + "/cmd_vel_stamped");
}

TEST_F(RosGraphEvaluatorTestCase, WithoutEasyNavNodesItSaysWhichAreMissing)
{
  start();
  const auto status = wait_for_level(DiagnosticStatus::ERROR);
  EXPECT_EQ(status.level, DiagnosticStatus::ERROR);
  EXPECT_TRUE(
    contains(
      status.message, "no velocity output: system_node has no cmd_vel publisher")) <<
    status.message;
  const auto missing = value_of(status, "missing_nodes");
  EXPECT_TRUE(contains(missing, ns_ + "/system_node, " + ns_ + "/controller_node")) << missing;
  EXPECT_FALSE(contains(missing, "recovery_node")) << missing;
}

// ---- Parameters

TEST_F(RosGraphEvaluatorTestCase, EmptyListsIgnoreNothing)
{
  auto & system = component("system_node");
  writes<Twist>(system, "cmd_vel");
  reads<PoseStamped>(system, "goal_pose");
  reads<Twist>(component("easynav_tui_status_commanding"), "cmd_vel");
  start(
    no_margins().set("graph.ignored_topics", Names{}).set("graph.ignored_consumers", Names{}));

  const auto status = wait_for_level(DiagnosticStatus::ERROR);
  EXPECT_EQ(status.level, DiagnosticStatus::ERROR);
  EXPECT_TRUE(contains(status.message, ns_ + "/goal_pose")) << status.message;
  // The TUI counts as a reader now.
  EXPECT_EQ(value_of(status, "velocity_topic"), ns_ + "/cmd_vel");
}

TEST_F(RosGraphEvaluatorTestCase, EmptyNamesAndPartsOfNamesMatchNothing)
{
  auto & system = component("system_node");
  writes<Twist>(system, "cmd_vel");
  reads<Odometry>(system, "my_odom");
  reads<Twist>(component("base_driver"), "cmd_vel");
  start(
    no_margins().set("graph.ignored_topics", Names{"", "odom", "/my"})
    .set("graph.ignored_consumers", Names{"", "base", "driver*"}));

  const auto status = wait_for_level(DiagnosticStatus::ERROR);
  EXPECT_TRUE(contains(status.message, ns_ + "/my_odom")) << status.message;
  EXPECT_EQ(value_of(status, "velocity_topic"), ns_ + "/cmd_vel");
}

TEST_F(RosGraphEvaluatorTestCase, AnIgnoredConsumerMayBeNamedWholeOrAll)
{
  wire_velocity();
  for (const auto & ignored : {Names{"base_driver"}, Names{"*"}}) {
    start(no_margins().set("graph.ignored_consumers", ignored));
    const auto status = wait_for_level(DiagnosticStatus::ERROR);
    EXPECT_EQ(status.level, DiagnosticStatus::ERROR) << ignored[0] << ": " << status.message;
  }
}

TEST_F(RosGraphEvaluatorTestCase, AParameterOfAnotherTypeIsRefused)
{
  EXPECT_THROW(start(Parameters().set("graph.ignored_topics", 3)), std::exception);
  EXPECT_THROW(start(Parameters().set("graph.ignored_consumers", "a_name")), std::exception);
  EXPECT_THROW(start(Parameters().set("graph.startup_grace", "soon")), std::exception);
  EXPECT_THROW(start(Parameters().set("graph.error_debounce", "soon")), std::exception);
}

TEST_F(RosGraphEvaluatorTestCase, ItRunsAtItsRateByTheClockOfTheWall)
{
  wire_velocity();
  start(Parameters().set("graph.freq", 10.0));
  test_->at(0.0);
  const auto until = std::chrono::steady_clock::now() + 1050ms;
  std::size_t said = 0;
  while (std::chrono::steady_clock::now() < until) {
    const auto before = test_->said.size();
    update();
    said += test_->said.size() - before;
    std::this_thread::sleep_for(2ms);
  }
  EXPECT_GE(said, 5u);
  EXPECT_LE(said, 11u);
}

// ---- Looks that fail or are late

TEST_F(RosGraphEvaluatorTestCase, ALookIsNotTakenInTheUpdateThatAsksForIt)
{
  wire_velocity();
  start();
  const auto status = update();
  EXPECT_EQ(status.level, DiagnosticStatus::WARN);
  EXPECT_EQ(status.message, "ROS graph not seen yet");
}

TEST_F(RosGraphEvaluatorTestCase, WhatWasSeenLongAgoIsNotTakenForWhatThereIs)
{
  // The loop stops for a while (a debugger, a machine that sleeps) and the driver dies.
  writes<Twist>(component("system_node"), "cmd_vel");
  auto driver = other("base_driver", "in", "cmd_vel", "Twist");
  start();
  ASSERT_EQ(wait_for_level(DiagnosticStatus::OK).level, DiagnosticStatus::OK) << update().message;
  driver->end(SIGKILL);
  std::this_thread::sleep_for(easynav::RosGraphEvaluator::kLookTimeout + 100ms);

  auto status = update();
  EXPECT_EQ(status.level, DiagnosticStatus::WARN);
  EXPECT_EQ(status.message, "ROS graph not seen: no answer in 5 s");
  status = wait_for([](const DiagnosticStatus & s) {return s.level != DiagnosticStatus::WARN;});
  EXPECT_EQ(status.level, DiagnosticStatus::ERROR) << status.message;
}

TEST_F(RosGraphEvaluatorTestCase, ALookThatFailsIsSaidAndAskedAgain)
{
  wire_velocity();
  start();
  ASSERT_EQ(wait_for_level(DiagnosticStatus::OK).level, DiagnosticStatus::OK) << update().message;

  // What CROM reads to answer cannot be read for a while.
  const std::string dir = domain_.dir() + "/endpoints";
  ASSERT_TRUE(std::filesystem::is_directory(dir));
  std::filesystem::rename(dir, dir + "-away");
  std::ofstream(dir) << "not a directory";
  auto status = wait_for_level(DiagnosticStatus::WARN);
  EXPECT_TRUE(contains(status.message, "ROS graph not seen: ")) << status.message;

  std::filesystem::remove(dir);
  std::filesystem::rename(dir + "-away", dir);
  status = wait_for_level(DiagnosticStatus::OK);
  EXPECT_EQ(status.level, DiagnosticStatus::OK) << status.message;
}

TEST_F(RosGraphEvaluatorTestCase, ItIsActivatedAndDeactivatedAtAnyMoment)
{
  wire_velocity();
  start();
  for (int i = 0; i < 20; ++i) {
    update();
    evaluator_->on_deactivate();
    EXPECT_TRUE(contains(update().message, "node not activated"));
    evaluator_->on_activate();
    // The look asked before is not of this activation.
    EXPECT_EQ(update().message, "ROS graph not seen yet");
  }
  EXPECT_EQ(wait_for_level(DiagnosticStatus::OK).level, DiagnosticStatus::OK);
}

TEST_F(RosGraphEvaluatorTestCase, ALocalNodeWithAnotherTypeIsAsIfItWereNotThere)
{
  auto & system = component("system_node");
  writes<Twist>(system, "cmd_vel");
  reads<Odometry>(system, "odom");
  start();
  ASSERT_EQ(wait_for_level(DiagnosticStatus::ERROR).level, DiagnosticStatus::ERROR);
  // CROM does not let in a reader of another type; a writer, it does.
  const auto driver = other("base_driver", "in", "cmd_vel", "TwistStamped");
  const auto sensor = other("odom_source", "out", "odom", "Twist");
  const auto deadline = std::chrono::steady_clock::now() + 10s;
  while (driver->running() ||
    !contains(recovery_->system_view("topic info", ns_ + "/odom"), "msg/Twist"))
  {
    ASSERT_LT(std::chrono::steady_clock::now(), deadline);
    std::this_thread::sleep_for(20ms);
  }
  const auto status = settled();
  EXPECT_EQ(status.level, DiagnosticStatus::ERROR) << status.message;
  EXPECT_TRUE(contains(status.message, "no subscriber for velocity output")) << status.message;
  EXPECT_TRUE(contains(status.message, ns_ + "/odom [nav_msgs/Odometry]")) << status.message;
}

// ---- In the manager

TEST_F(RosGraphEvaluatorTestCase, TheManagerLoadsItByItsName)
{
  ns_ = "/";
  crom::Component node(
    "recovery_node", "/", Parameters().set("recovery_manager.evaluator_types", Names{"graph"})
    .set("recovery_manager.graph.plugin", "easynav_diagnostic_recovery/RosGraphEvaluator")
    .set("recovery_manager.graph.startup_grace", 0.0)
    .set("recovery_manager.graph.error_debounce", 0.0).arguments());
  easynav_diagnostic_recovery::DiagnosticRecoveryManager manager;
  manager.set_system_actions(std::make_shared<recovery_testing::RecordingSystemActions>());
  manager.initialize(node, "recovery_manager");
  manager.on_activate();
  recovery_testing::TestState world;
  std::optional<DiagnosticStatus> said;
  const auto deadline = std::chrono::steady_clock::now() + 8s;
  while ((!said || said->level != DiagnosticStatus::ERROR) &&
    std::chrono::steady_clock::now() < deadline)
  {
    easynav::testing::in_cycles(
      node, [&](crom::Cycle & cycle) {
        manager.internal_update(cycle, world.recovery().begin());
      });
    said = world.diagnostic("recovery_manager.graph");
    std::this_thread::sleep_for(10ms);
  }
  ASSERT_TRUE(said.has_value());
  EXPECT_EQ(said->level, DiagnosticStatus::ERROR) << said->message;
  EXPECT_EQ(said->hardware_id, "ros_graph");
}
