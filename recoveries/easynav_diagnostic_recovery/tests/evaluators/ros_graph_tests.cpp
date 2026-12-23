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
#include <vector>

#include "gtest/gtest.h"

#include "easynav_diagnostic_recovery/evaluators/RosGraph.hpp"

using easynav::GraphEnd;
using easynav::read_ros_graph;

namespace
{

constexpr char kOdom[] = "nav_msgs/msg/Odometry";
constexpr char kTwist[] = "geometry_msgs/msg/Twist";

std::string text(const std::string & t) {return "\"" + t + "\"";}

std::string told_end(
  const std::string & topic, const std::string & node, bool writes, const std::string & type,
  const std::string & origin = "here", bool alive = true, bool kept = false)
{
  const auto word = [](bool b) {return std::string(b ? "true" : "false");};
  return R"({"topic":)" + text(topic) + R"(,"node":)" + text(node) + R"(,"writes":)" +
         word(writes) + R"(,"type":)" + text(type) + R"(,"origin":)" + text(origin) +
         R"(,"machine":null,"alive":)" + word(alive) + R"(,"kept":)" + word(kept) + "}";
}

std::string answer(
  const std::vector<std::string> & ends, const std::string & daemon = "true",
  const std::string & unreached = "null", const std::string & boxes = "")
{
  std::string all;
  for (const auto & end : ends) {
    all += (all.empty() ? "" : ",") + end;
  }
  return R"({"daemon":)" + daemon + R"(,"unreached":)" + unreached + R"(,"ends":[)" + all +
         R"(],"boxes":[)" +
         boxes + "]}";
}

constexpr bool kWrites = true;
constexpr bool kReads = false;
constexpr bool kHere = true;
constexpr bool kOutside = false;
constexpr bool kKept = true;

}  // namespace

TEST(RosGraphTest, NothingAtAllIsAnEmptyGraph)
{
  const auto graph = read_ros_graph(answer({}));
  EXPECT_TRUE(graph.topics.empty());
  EXPECT_TRUE(graph.components.empty());
  EXPECT_TRUE(graph.unseen.empty());
}

TEST(RosGraphTest, EveryEndIsReadWithItsOwnType)
{
  const auto graph = read_ros_graph(
    answer(
      {told_end("/t", "/w", kWrites, kTwist), told_end("/t", "/r", kReads, kOdom, "ros2"),
        told_end("/u", "/w", kReads, kOdom, "here", true, kKept),
        told_end("/u", "/far", kWrites, kOdom, "crom")}));
  ASSERT_EQ(graph.topics.size(), 2u);
  const auto & t = graph.topics.at("/t");
  ASSERT_EQ(t.size(), 2u);
  EXPECT_EQ(t[0].node, "/w");
  EXPECT_EQ(t[0].type, kTwist);
  EXPECT_TRUE(t[0].writes && t[0].here && !t[0].kept);
  EXPECT_EQ(t[1].node, "/r");
  EXPECT_EQ(t[1].type, kOdom);
  EXPECT_FALSE(t[1].writes || t[1].here || t[1].kept);
  const auto & u = graph.topics.at("/u");
  ASSERT_EQ(u.size(), 2u);
  EXPECT_TRUE(u[0].kept);
  EXPECT_FALSE(u[1].here);
}

TEST(RosGraphTest, ComponentsAreThoseOfThisMachineEvenIfTheyReadAndWriteNothing)
{
  const auto graph = read_ros_graph(
    answer(
      {}, "true", "null",
      R"({"kind":"component","id":"/a"},{"kind":"ros2","id":"/n [ros2]"},)"
      R"({"kind":"crom","id":"/far [crom@b]"},{"kind":"nobody","id":"nobody"})"));
  EXPECT_EQ(graph.components, (std::set<std::string>{"/a"}));
}

TEST(RosGraphTest, WhatAProcessThatIsGoneLeftDoesNotCount)
{
  const auto graph = read_ros_graph(
    answer({told_end("/t", "/w", kWrites, kOdom, "here", false), told_end("/t", "/r", kReads,
      kOdom)}));
  ASSERT_EQ(graph.topics.at("/t").size(), 1u);
  EXPECT_EQ(graph.topics.at("/t")[0].node, "/r");
}

TEST(RosGraphTest, AWriterAndAReaderOfTheSameTypeMeet)
{
  const GraphEnd writer{"/w", kOdom, kWrites, kHere};
  const GraphEnd reader{"/r", kOdom, kReads, kHere};
  EXPECT_TRUE(writer.meets(reader));
  EXPECT_TRUE(reader.meets(writer));
  EXPECT_FALSE(writer.meets(writer));
  EXPECT_FALSE(reader.meets(reader));
  EXPECT_FALSE(writer.meets({"/r", kTwist, kReads, kHere}));
}

TEST(RosGraphTest, WhatIsKeptOnThisMachineOnlyMeetsWhatIsHere)
{
  const GraphEnd kept{"/w", kOdom, kWrites, kHere, kKept};
  const GraphEnd here{"/r", kOdom, kReads, kHere};
  const GraphEnd kept_too{"/r", kOdom, kReads, kHere, kKept};
  const GraphEnd outside{"/r", kOdom, kReads, kOutside};
  EXPECT_TRUE(kept.meets(here) && here.meets(kept));
  EXPECT_TRUE(kept.meets(kept_too) && kept_too.meets(kept));
  EXPECT_FALSE(kept.meets(outside) || outside.meets(kept));
  EXPECT_TRUE((GraphEnd{"/w", kOdom, kWrites, kHere}.meets(outside)));
}

TEST(RosGraphTest, WhyTheRestIsNotSeenIsSaid)
{
  EXPECT_EQ(
    read_ros_graph(answer({}, "false")).unseen,
    "cromd is not running: ROS 2 nodes and other machines are not seen");
  EXPECT_EQ(read_ros_graph(answer({}, "true", text("no router"))).unseen, "no router");
}

TEST(RosGraphTest, AnAnswerThatIsNotAsExpectedIsAnError)
{
  for (const char * bad : {"", "{}", "[]", "hello", R"({"ends":[]})",
      R"({"ends":[{}],"boxes":[],"daemon":true,"unreached":null})",
      R"({"ends":3,"boxes":[],"daemon":true,"unreached":null})",
      R"({"ends":[],"boxes":[{}],"daemon":true,"unreached":null})",
      R"({"ends":[],"boxes":[],"daemon":true,"unreached":3})",
      R"({"ends":[],"boxes":[],"daemon":1,"unreached":null})"})
  {
    EXPECT_ANY_THROW(read_ros_graph(bad)) << bad;
  }
}
