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

#include <algorithm>
#include <optional>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "nlohmann/json.hpp"

namespace easynav
{

namespace
{

using Json = nlohmann::json;

constexpr char kWrittenOutside[] = "  - written outside this machine by ";
constexpr char kReadBy[] = "  - read by ";

bool starts_with(const std::string & text, const std::string & start)
{
  return text.compare(0, start.size(), start) == 0;
}

std::vector<std::string> list_of(const std::string & text)
{
  std::vector<std::string> items;
  std::size_t from = 0;
  for (auto at = text.find(", "); at != std::string::npos; at = text.find(", ", from)) {
    items.push_back(text.substr(from, at - from));
    from = at + 2;
  }
  items.push_back(text.substr(from));
  return items;
}

// "/node", "/node [ros2]", "/node [crom@host]" or "(nobody) writes".
GraphNode node_of(const std::string & label)
{
  if (starts_with(label, "(nobody)")) {return {};}
  const auto at = label.find(" [");
  return {label.substr(0, at), at == std::string::npos};
}

std::size_t outside_in(const std::string & labels)
{
  const auto all = list_of(labels);
  return std::count_if(
    all.begin(), all.end(), [](const std::string & label) {
      return !node_of(label).name.empty() && !node_of(label).here;
    });
}

struct Heading
{
  std::string topic;
  GraphConnection connection;
  std::set<std::string> types;
};

// "/topic [a/msg/A, b/msg/B]: /writer -> /reader via shm"; nothing if it is another line.
std::optional<Heading> heading_of(const std::string & line)
{
  const auto types = line.find(" [");
  const auto from = line.find("]: ");
  const auto to = line.find(" -> ");
  const auto via = line.rfind(" via ");
  if (line.empty() || line.front() != '/' || via == std::string::npos || types > from ||
    from > to || to > via)
  {
    return std::nullopt;
  }
  Heading heading;
  heading.topic = line.substr(0, types);
  heading.connection.from = node_of(line.substr(from + 3, to - from - 3));
  heading.connection.to = node_of(line.substr(to + 4, via - to - 4));
  heading.connection.in_memory = line.substr(via + 5) == "shm";
  const auto listed = list_of(line.substr(types + 2, from - types - 2));
  heading.types.insert(listed.begin(), listed.end());
  return heading;
}

}  // namespace

bool GraphTopic::may_have(
  const GraphConnection & connection, const std::string & type,
  const std::set<std::string> & known, const std::set<std::string> & known_types) const
{
  if (types.count(type) == 0) {return false;}
  const bool all_known = std::includes(
    known_types.begin(), known_types.end(), types.begin(), types.end());
  if (connection.in_memory || types.size() == 1 || all_known || leftovers) {return true;}
  // Somebody has another type: it is this one, if there is nobody else.
  std::set<std::string> unknown_here;
  std::set<std::string> in_memory;
  for (const auto & other : connections) {
    for (const GraphNode & node : {other.from, other.to}) {
      if (node.here && known.count(node.name) == 0) {
        (other.in_memory ? in_memory : unknown_here).insert(node.name);
      }
    }
  }
  for (const auto & node : in_memory) {
    unknown_here.erase(node);
  }
  return outside + unknown_here.size() > 1;
}

RosGraph read_ros_graph(const std::string & json)
{
  RosGraph graph;
  const Json said = Json::parse(json);

  std::set<std::string> dead;
  for (const auto & box : said.at("boxes")) {
    const auto & lines = box.at("lines");
    if (box.at("kind") == "component" && lines.size() > 1 && lines.at(1) == "dead") {
      dead.insert(box.at("id").get<std::string>());
    }
  }

  // Links between the same two nodes are one, with a heading in its detail for each topic,
  // followed by what is said of the topic.
  for (const auto & link : said.at("links")) {
    if (link.at("kind") != "topic") {continue;}
    GraphTopic * topic = nullptr;
    for (const auto & entry : link.at("detail")) {
      const auto & line = entry.get_ref<const std::string &>();
      if (!starts_with(line, "  ")) {
        topic = nullptr;
        const auto heading = heading_of(line);
        if (!heading) {continue;}
        const auto & connection = heading->connection;
        topic = &graph.topics[heading->topic];
        topic->types = heading->types;
        topic->outside = 0;  // Said again for every connection of the topic.
        if (dead.count(connection.from.name) == 0 && dead.count(connection.to.name) == 0) {
          topic->connections.push_back(connection);
        }
      } else if (topic == nullptr || topic->types.size() < 2) {
        continue;  // The rest only matters when the types do not agree.
      } else if (starts_with(line, "  on ")) {
        topic = nullptr;  // What another machine says of it.
      } else if (starts_with(line, kWrittenOutside)) {
        topic->outside += outside_in(line.substr(sizeof(kWrittenOutside) - 1));
      } else if (starts_with(line, kReadBy)) {
        topic->outside += outside_in(line.substr(sizeof(kReadBy) - 1));
      } else if (starts_with(line, "  ! writer ") && line.find(" is gone") != std::string::npos) {
        topic->leftovers = true;
      }
    }
  }

  for (const auto & connection : said.at("connections")) {
    if (connection.at("via") == "kept") {
      const auto from = node_of(connection.at("from").get<std::string>());
      const auto to = node_of(connection.at("to").get<std::string>());
      graph.kept.emplace(from.here ? from.name : to.name, connection.at("topic"));
    }
  }

  if (!said.at("daemon").get<bool>()) {
    graph.unseen = "cromd is not running: ROS 2 nodes and other machines are not seen";
  } else if (said.at("unreached").is_string()) {
    graph.unseen = said.at("unreached").get<std::string>();
  }
  return graph;
}

}  // namespace easynav
