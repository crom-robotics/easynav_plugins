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
/// \brief Implementation of what reads the graph.

#include "easynav_diagnostic_recovery/evaluators/RosGraph.hpp"

#include <string>

#include "nlohmann/json.hpp"

namespace easynav
{

RosGraph read_ros_graph(const std::string & json)
{
  const auto said = nlohmann::json::parse(json);
  RosGraph graph;
  for (const auto & end : said.at("ends")) {
    if (!end.at("alive").get<bool>()) {continue;}
    const auto node = end.at("node").get<std::string>();
    const bool here = end.at("origin").get<std::string>() == "here";
    graph.topics[end.at("topic").get<std::string>()].push_back(
      {node, end.at("type").get<std::string>(), end.at("writes").get<bool>(), here,
        end.at("kept").get<bool>()});
  }
  // With those that read and write nothing.
  for (const auto & box : said.at("boxes")) {
    if (box.at("kind").get<std::string>() == "component") {
      graph.components.insert(box.at("id").get<std::string>());
    }
  }
  if (!said.at("daemon").get<bool>()) {
    graph.unseen = "cromd is not running: ROS 2 nodes and other machines are not seen";
  } else if (!said.at("unreached").is_null()) {
    graph.unseen = said.at("unreached").get<std::string>();
  }
  return graph;
}

}  // namespace easynav
