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
/// \brief Tests of what is made of the answers of CROM: which are given as text, so that
/// machines and nodes that are not here can be in them.

#include <set>
#include <string>
#include <vector>

#include "gtest/gtest.h"

#include "easynav_diagnostic_recovery/evaluators/RosGraph.hpp"

using easynav::GraphEndpoint;
using easynav::RosGraph;
using easynav::make_ros_graph;
using easynav::ros_graph_from_text;
using easynav::to_text;
using Types = std::set<std::string>;

namespace
{

constexpr char kOdom[] = "nav_msgs/msg/Odometry";
constexpr char kTwist[] = "geometry_msgs/msg/Twist";
constexpr char kStamped[] = "geometry_msgs/msg/TwistStamped";
constexpr char kSystemHere[] =
  R"({"nodes":[{"name":"/system_node","origin":"crom","machine":"local"},
      {"name":"/far","origin":"crom","machine":"robot2"},
      {"name":"/rviz","origin":"ros2","machine":null}]})";

crom::remote::Component component(
  const std::string & machine, const std::string & node,
  const std::vector<crom::remote::Port> & ports)
{
  return {node, 1, ports, machine};
}

crom::remote::Port port(
  const std::string & kind, const std::string & topic, const std::string & type)
{
  return {kind == "out", topic, topic, type, kind};
}

std::string topic(const std::string & name, const std::string & types, int writers, int readers)
{
  return R"({"topic":")" + name + R"(","type":")" + types + R"(","outside_writers":)" +
         std::to_string(writers) + R"(,"outside_readers":)" + std::to_string(readers) + "}";
}

std::string top(const std::string & topics) {return R"({"topics":[)" + topics + "]}";}

std::string graph(
  const std::string & connections, const std::string & daemon = "true",
  const std::string & unreached = "null")
{
  return R"({"daemon":)" + daemon + R"(,"unreached":)" + unreached + R"(,"connections":[)" +
         connections + "]}";
}

std::string connection(
  const std::string & from, const std::string & topic, const std::string & to,
  const std::string & via)
{
  return R"({"from":")" + from + R"(","topic":")" + topic + R"(","to":")" + to +
         R"(","via":")" + via + R"("})";
}

// The endpoints that are not here, writers or readers.
std::vector<GraphEndpoint> outside(const RosGraph & graph, bool publisher)
{
  std::vector<GraphEndpoint> found;
  for (const auto & endpoint : graph.endpoints) {
    if (!endpoint.here && endpoint.publisher == publisher) {found.push_back(endpoint);}
  }
  return found;
}

}  // namespace

TEST(RosGraphTest, WhatIsHereIsToldWithItsTypes)
{
  const auto made = make_ros_graph(
    {component("robot", "/system_node", {port("in", "/odom", kOdom), port("out", "/cmd", kTwist),
        port("server", "/plan", "x/srv/Y"), port("action_client", "/go", "x/action/Z")})},
    kSystemHere, graph("", "false"), top(""));
  EXPECT_EQ(made.nodes, (std::set<std::string>{"/system_node"}));
  ASSERT_EQ(made.endpoints.size(), 2u);
  EXPECT_EQ(made.endpoints[0].topic, "/odom");
  EXPECT_FALSE(made.endpoints[0].publisher);
  EXPECT_TRUE(made.endpoints[0].here);
  EXPECT_EQ(made.endpoints[0].types, (Types{kOdom}));
  EXPECT_TRUE(made.endpoints[1].publisher);
  EXPECT_EQ(made.unseen, "cromd is not running: ROS 2 nodes and other machines are not seen");
}

TEST(RosGraphTest, NothingAtAllIsAnEmptyGraph)
{
  const auto made = make_ros_graph({}, R"({"nodes":[]})", graph(""), top(""));
  EXPECT_TRUE(made.nodes.empty());
  EXPECT_TRUE(made.endpoints.empty());
  EXPECT_TRUE(made.unseen.empty());
}

TEST(RosGraphTest, TheTypeOfTheOnlyNodeOutsideIsWorkedOut)
{
  // It writes the topic with a type nobody here has: it does not feed who reads it here.
  const auto made = make_ros_graph(
    {component("robot", "/system_node", {port("in", "/odom", kOdom)})}, kSystemHere, graph(""),
    top(topic("/odom", std::string(kTwist) + ", " + kOdom, 1, 0)));
  const auto writers = outside(made, true);
  ASSERT_EQ(writers.size(), 1u);
  EXPECT_EQ(writers[0].types, (Types{kTwist}));
  EXPECT_EQ(writers[0].node, "");
}

TEST(RosGraphTest, WithSeveralNodesOutsideAnyTypeIsPossible)
{
  const auto made = make_ros_graph(
    {component("robot", "/system_node", {port("in", "/odom", kOdom)})}, kSystemHere, graph(""),
    top(topic("/odom", std::string(kTwist) + ", " + kOdom, 1, 1)));
  ASSERT_EQ(outside(made, true).size(), 1u);
  EXPECT_EQ(outside(made, true)[0].types, (Types{kTwist, kOdom}));
}

TEST(RosGraphTest, ReadersOutsideAreNamedOnceAndTheirTypeIsKnownIfTheyAreOfCrom)
{
  const auto made = make_ros_graph(
    {component("robot", "/system_node", {port("out", "/cmd", kTwist)}),
      component("robot2", "/far", {port("in", "/cmd", kStamped)})},
    kSystemHere,
    graph(
      connection("/system_node", "/cmd", "/far [crom@robot2]", "cromd") + "," +
      connection("/system_node", "/cmd", "/far [crom@robot2]", "cromd") + "," +
      connection("/system_node", "/cmd", "/base [ros2]", "cromd") + "," +
      connection("/system_node", "/cmd", "(nobody)", "-") + "," +
      connection("/system_node", "/cmd", "/logger", "shm")),
    top(topic("/cmd", std::string(kTwist) + ", " + kStamped, 0, 2)));
  const auto readers = outside(made, false);
  ASSERT_EQ(readers.size(), 2u);
  EXPECT_EQ(readers[0].node, "/far");
  EXPECT_EQ(readers[0].types, (Types{kStamped}));
  EXPECT_EQ(readers[1].node, "/base");
  EXPECT_EQ(readers[1].types.count(kTwist), 1u);
}

TEST(RosGraphTest, ANodeOfAnotherMachineIsNotHereEvenWithTheSameName)
{
  const auto made = make_ros_graph(
    {component("robot", "/system_node", {port("out", "/cmd", kTwist)}),
      component("robot2", "/system_node", {port("in", "/cmd", kTwist)})},
    kSystemHere, graph(connection("/system_node", "/cmd", "/system_node [crom@robot2]", "cromd")),
    top(topic("/cmd", kTwist, 0, 1)));
  ASSERT_EQ(made.endpoints.size(), 2u);
  EXPECT_TRUE(made.endpoints[0].here);
  EXPECT_FALSE(made.endpoints[1].here);
}

TEST(RosGraphTest, WhatIsKeptOnThisMachineIsSaid)
{
  const auto made = make_ros_graph(
    {component("robot", "/system_node", {port("in", "/odom", kOdom), port("out", "/cmd", kTwist)})},
    kSystemHere,
    graph(
      connection("/odom_source [ros2]", "/odom", "/system_node", "kept") + "," +
      connection("/system_node", "/cmd", "/base [ros2]", "kept")),
    top(topic("/odom", kOdom, 1, 0) + "," + topic("/cmd", kTwist, 0, 1)));
  EXPECT_EQ(
    made.kept, (std::set<std::pair<std::string, std::string>>{
    {"/system_node", "/odom"}, {"/system_node", "/cmd"}}));
  EXPECT_TRUE(outside(made, false).empty());
}

TEST(RosGraphTest, ADaemonOutOfReachOfItsRouterIsSaidInOneLine)
{
  const auto made = make_ros_graph(
    {}, R"({"nodes":[]})", graph("", "true", R"("no router\nat all")"), top(""));
  EXPECT_EQ(made.unseen, "no router at all");
}

TEST(RosGraphTest, AnAnswerThatIsNotAsExpectedIsAnError)
{
  const std::string nodes = R"({"nodes":[]})";
  EXPECT_ANY_THROW(make_ros_graph({}, "", graph(""), top("")));
  EXPECT_ANY_THROW(make_ros_graph({}, "{}", graph(""), top("")));
  EXPECT_ANY_THROW(make_ros_graph({}, nodes, "[]", top("")));
  EXPECT_ANY_THROW(make_ros_graph({}, nodes, graph(""), R"({"topics":[{}]})"));
}

TEST(RosGraphTest, ItGoesAndComesBackAsText)
{
  RosGraph said;
  said.nodes = {"/a", "/b"};
  said.kept = {{"/a", "/t"}};
  said.unseen = "two\nlines\tand a tab";
  said.endpoints = {
    {"/a", "/t", {kOdom}, true, true}, {"", "/u", {kOdom, kTwist}, true, false},
    {"/c", "/v", {}, false, false}};
  const auto read = ros_graph_from_text(to_text(said));
  ASSERT_TRUE(read.has_value());
  EXPECT_EQ(read->nodes, said.nodes);
  EXPECT_EQ(read->kept, said.kept);
  EXPECT_EQ(read->unseen, "two lines and a tab");
  ASSERT_EQ(read->endpoints.size(), said.endpoints.size());
  for (std::size_t i = 0; i < said.endpoints.size(); ++i) {
    EXPECT_EQ(read->endpoints[i].node, said.endpoints[i].node);
    EXPECT_EQ(read->endpoints[i].topic, said.endpoints[i].topic);
    EXPECT_EQ(read->endpoints[i].types, said.endpoints[i].types);
    EXPECT_EQ(read->endpoints[i].publisher, said.endpoints[i].publisher);
    EXPECT_EQ(read->endpoints[i].here, said.endpoints[i].here);
  }
}

TEST(RosGraphTest, ATextThatIsNotAWholeGraphIsRefused)
{
  RosGraph said;
  said.nodes = {"/a"};
  said.endpoints = {{"/a", "/t", {kOdom}, true, true}};
  const std::string whole = to_text(said);
  // Cut anywhere, it is not taken for a smaller graph.
  for (std::size_t size = 0; size + 1 < whole.size(); ++size) {
    EXPECT_FALSE(ros_graph_from_text(whole.substr(0, size)).has_value()) << size;
  }
  for (const char * line : {"what", "node", "node\ta\tb", "kept\ta", "unseen", "in\there\t/a"}) {
    EXPECT_FALSE(ros_graph_from_text("ros_graph\t1\n" + std::string(line) + "\nend\n")) << line;
  }
  EXPECT_FALSE(ros_graph_from_text("ros_graph\t2\nend\n"));
}
