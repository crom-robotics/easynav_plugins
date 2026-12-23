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
/// \brief Tests of what is read of the answer of CROM: given as text, so that machines and
/// nodes that are not here can be in it.

#include <set>
#include <string>
#include <utility>
#include <vector>

#include "gtest/gtest.h"

#include "easynav_diagnostic_recovery/evaluators/RosGraph.hpp"

using easynav::RosGraph;
using easynav::read_ros_graph;
using Types = std::set<std::string>;

namespace
{

constexpr char kOdom[] = "nav_msgs/msg/Odometry";
constexpr char kTwist[] = "geometry_msgs/msg/Twist";
constexpr char kBoth[] = "geometry_msgs/msg/Twist, nav_msgs/msg/Odometry";

std::string list(const std::vector<std::string> & items)
{
  std::string all;
  for (const auto & item : items) {
    all += (all.empty() ? "" : ",") + item;
  }
  return "[" + all + "]";
}

std::string text(const std::string & t) {return "\"" + t + "\"";}

std::string told_link(const std::vector<std::string> & detail, const std::string & kind = "topic")
{
  std::vector<std::string> lines;
  for (const auto & line : detail) {
    lines.push_back(text(line));
  }
  return R"({"kind":)" + text(kind) + R"(,"detail":)" + list(lines) + "}";
}

std::string box(const std::string & id, const std::string & second)
{
  return R"({"kind":"component","id":)" + text(id) + R"(,"lines":[)" + text(id) + "," +
         text(second) + "]}";
}

std::string answer(
  const std::vector<std::string> & links, const std::vector<std::string> & boxes = {},
  const std::vector<std::string> & connections = {}, const std::string & daemon = "true",
  const std::string & unreached = "null")
{
  return R"({"daemon":)" + daemon + R"(,"unreached":)" + unreached + R"(,"boxes":)" +
         list(boxes) + R"(,"links":)" + list(links) + R"(,"connections":)" + list(connections) +
         "}";
}

std::string heading(
  const std::string & types, const std::string & from, const std::string & to,
  const std::string & via)
{
  return "/t [" + types + "]: " + from + " -> " + to + " via " + via;
}

// Whether the first connection may have Odometry at its other end, seen from /me.
bool odometry_at_the_other_end(const RosGraph & graph, const Types & known_types = {kOdom})
{
  const auto & topic = graph.topics.at("/t");
  return topic.may_have(topic.connections.at(0), kOdom, {"/me"}, known_types);
}

}  // namespace

TEST(RosGraphTest, NothingAtAllIsAnEmptyGraph)
{
  const auto graph = read_ros_graph(answer({}));
  EXPECT_TRUE(graph.topics.empty());
  EXPECT_TRUE(graph.kept.empty());
  EXPECT_TRUE(graph.unseen.empty());
}

TEST(RosGraphTest, EveryTopicOfALinkIsAConnection)
{
  const auto graph = read_ros_graph(
    answer(
      {told_link(
          {"/a [x/msg/X]: /w -> /r via shm", "  10 Hz of data", "",
            "/b [y/msg/Y]: /w -> /r via -", "  has not read it yet"}),
        told_link({"/go: action, /c asks /s"}, "action"),
        told_link({"/not a heading", "/x [y]: z"})}));
  ASSERT_EQ(graph.topics.size(), 2u);
  const auto & a = graph.topics.at("/a").connections;
  const auto & b = graph.topics.at("/b").connections;
  ASSERT_EQ(a.size(), 1u);
  EXPECT_EQ(a[0].from.name, "/w");
  EXPECT_EQ(a[0].to.name, "/r");
  EXPECT_TRUE(a[0].in_memory);
  ASSERT_EQ(b.size(), 1u);
  EXPECT_FALSE(b[0].in_memory);
  EXPECT_EQ(graph.topics.at("/b").types, (Types{"y/msg/Y"}));
}

TEST(RosGraphTest, ItTellsWhoIsHereWhoIsOutsideAndNobody)
{
  const auto graph = read_ros_graph(
    answer(
      {told_link({heading(kOdom, "(nobody) writes", "/r", "-")}),
        told_link({heading(kOdom, "/n [ros2]", "/r", "cromd")}),
        told_link({heading(kOdom, "/w", "/far [crom@robot2]", "cromd")}),
        told_link({heading(kOdom, "(pid 12)", "/r", "shm")})}));
  const auto & connections = graph.topics.at("/t").connections;
  ASSERT_EQ(connections.size(), 4u);
  EXPECT_TRUE(connections[0].from.name.empty());
  EXPECT_EQ(connections[1].from.name, "/n");
  EXPECT_FALSE(connections[1].from.here);
  EXPECT_TRUE(connections[1].to.here);
  EXPECT_EQ(connections[2].to.name, "/far");
  EXPECT_FALSE(connections[2].to.here);
  // A writer whose name is not known is somebody.
  EXPECT_FALSE(connections[3].from.name.empty());
}

TEST(RosGraphTest, ADeadComponentIsNotConnected)
{
  const auto graph = read_ros_graph(
    answer(
      {told_link({heading(kOdom, "/w", "/me", "-")}),
        told_link({heading(kOdom, "/me", "/w2", "-")})},
      {box("/w", "dead"), box("/me", "running 10 Hz")}));
  const auto & connections = graph.topics.at("/t").connections;
  ASSERT_EQ(connections.size(), 1u);
  EXPECT_EQ(connections[0].to.name, "/w2");
}

TEST(RosGraphTest, WithOneTypeEverybodyHasIt)
{
  const auto graph = read_ros_graph(answer({told_link({heading(kOdom, "/n [ros2]", "/me", "-")})}));
  EXPECT_TRUE(odometry_at_the_other_end(graph));
  EXPECT_FALSE(graph.topics.at("/t").may_have(
      graph.topics.at("/t").connections[0], kTwist, {"/me"}, {kTwist}));
}

TEST(RosGraphTest, TheOnlyOneOutsideHasTheOtherType)
{
  const auto graph = read_ros_graph(
    answer(
      {told_link(
          {heading(kBoth, "/n [ros2]", "/me", "-"),
            "  - written outside this machine by /n [ros2]", "  - read by /me"})}));
  EXPECT_FALSE(odometry_at_the_other_end(graph));
  // Unless who asks has both.
  EXPECT_TRUE(odometry_at_the_other_end(graph, {kOdom, kTwist}));
}

TEST(RosGraphTest, WithSeveralOutsideAnyOfThemMayHaveIt)
{
  for (const auto & others : std::vector<std::pair<std::string, std::string>>{
    {"/n [ros2], /m [ros2]", "/me"}, {"/n [ros2]", "/me, /rviz [ros2]"},
    {"/n [ros2]", "/me, /far [crom@robot2]"}})
  {
    const auto graph = read_ros_graph(
      answer(
        {told_link(
            {heading(kBoth, "/n [ros2]", "/me", "cromd"),
              "  - written outside this machine by " + others.first,
              "  - read by " + others.second})}));
    EXPECT_TRUE(odometry_at_the_other_end(graph)) << others.first << "; " << others.second;
  }
}

TEST(RosGraphTest, WhatAnotherMachineSaysOfATopicIsNotCounted)
{
  const auto graph = read_ros_graph(
    answer(
      {told_link(
          {heading(kBoth, "/n [crom@robot2]", "/me", "-"),
            "  - written outside this machine by /n [crom@robot2]", "  - read by /me",
            "  on crom@robot2:", "  - read by /me [crom@robot], /x [ros2]"})}));
  EXPECT_FALSE(odometry_at_the_other_end(graph));
}

TEST(RosGraphTest, OneHereMayHaveTheOtherTypeToo)
{
  // One reader in memory has the type of its writer: the one outside has the other.
  const std::string facts = "  - read by /log, /n [ros2]";
  const auto shared = read_ros_graph(
    answer(
      {told_link({heading(kBoth, "/me", "/n [ros2]", "cromd"), facts}),
        told_link({heading(kBoth, "/me", "/log", "shm"), facts})}));
  EXPECT_FALSE(odometry_at_the_other_end(shared));
  const auto & topic = shared.topics.at("/t");
  EXPECT_TRUE(topic.may_have(topic.connections[1], kOdom, {"/me"}, {kOdom}));
  // One that has read nothing may be the one with the other type.
  const auto unread = read_ros_graph(
    answer(
      {told_link({heading(kBoth, "/me", "/n [ros2]", "cromd"), facts}),
        told_link({heading(kBoth, "/me", "/log", "-"), facts})}));
  EXPECT_TRUE(odometry_at_the_other_end(unread));
}

TEST(RosGraphTest, ATypeMayBeOfAWriterThatIsGone)
{
  const auto graph = read_ros_graph(
    answer(
      {told_link(
          {heading(kBoth, "/n [ros2]", "/me", "cromd"),
            "  ! writer /old (pid 7) is gone; it never published",
            "  - written outside this machine by /n [ros2]"})}));
  EXPECT_TRUE(odometry_at_the_other_end(graph));
}

TEST(RosGraphTest, WhatIsKeptOnThisMachineIsSaid)
{
  const auto connection = [](const std::string & from, const std::string & to) {
      return R"({"from":)" + text(from) + R"(,"topic":"/t","to":)" + text(to) +
             R"(,"via":"kept"})";
    };
  const auto graph = read_ros_graph(
    answer(
      {told_link({"/t: /n [ros2] -> /me, kept on this machine", "  - read by /me"})}, {},
      {connection("/n [ros2]", "/me"), connection("/out", "/n [ros2]")}));
  EXPECT_TRUE(graph.topics.empty());
  EXPECT_EQ(
    graph.kept, (std::set<std::pair<std::string, std::string>>{{"/me", "/t"}, {"/out", "/t"}}));
}

TEST(RosGraphTest, WhyTheRestIsNotSeenIsSaid)
{
  EXPECT_EQ(
    read_ros_graph(answer({}, {}, {}, "false")).unseen,
    "cromd is not running: ROS 2 nodes and other machines are not seen");
  EXPECT_EQ(read_ros_graph(answer({}, {}, {}, "true", text("no router"))).unseen, "no router");
}

TEST(RosGraphTest, AnAnswerThatIsNotAsExpectedIsAnError)
{
  for (const char * bad : {"", "{}", "[]", "hello", R"({"boxes":[],"links":[{}]})",
      R"({"boxes":[],"links":[{"kind":"topic","detail":[3]}]})",
      R"({"boxes":[],"links":[],"connections":[]})"})
  {
    EXPECT_ANY_THROW(read_ros_graph(bad)) << bad;
  }
}
