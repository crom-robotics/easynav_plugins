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
/// \brief Implementation of what looks at the graph.

#include "easynav_diagnostic_recovery/evaluators/RosGraph.hpp"

#include <algorithm>
#include <iterator>
#include <map>
#include <optional>
#include <set>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include "nlohmann/json.hpp"

namespace easynav
{

namespace
{

using Json = nlohmann::json;
using Types = std::set<std::string>;

constexpr char kHeader[] = "ros_graph\t1";

std::vector<std::string> split(const std::string & text, const std::string & separator)
{
  std::vector<std::string> parts;
  std::size_t from = 0;
  for (auto at = text.find(separator); at != std::string::npos; at = text.find(separator, from)) {
    parts.push_back(text.substr(from, at - from));
    from = at + separator.size();
  }
  parts.push_back(text.substr(from));
  return parts;
}

// "/node [ros2]", "/node [crom@host]": the name, and where it is; nothing if it is here.
std::optional<std::pair<std::string, std::string>> outside_node(const std::string & label)
{
  const auto at = label.rfind(" [");
  if (at == std::string::npos || label.back() != ']') {return std::nullopt;}
  return std::make_pair(label.substr(0, at), label.substr(at + 2, label.size() - at - 3));
}

// A line of text: what reads it back splits it by tabs and lines.
std::string one_line(std::string text)
{
  std::replace_if(
    text.begin(), text.end(), [](char c) {return c == '\n' || c == '\t' || c == '\r';}, ' ');
  return text;
}

}  // namespace

RosGraph make_ros_graph(
  const std::vector<crom::remote::Component> & components, const std::string & nodes,
  const std::string & graph, const std::string & top)
{
  RosGraph out;
  const Json graph_said = Json::parse(graph);
  const Json nodes_said = Json::parse(nodes);
  const Json top_said = Json::parse(top);

  for (const auto & node : nodes_said.at("nodes")) {
    if (node.at("machine").is_string() && node.at("machine") == "local") {
      out.nodes.insert(node.at("name").get<std::string>());
    }
  }

  // Every component says its topics with their types; those of this machine come first.
  const std::string this_machine = components.empty() ? std::string() : components.front().machine;
  std::map<std::string, Types> crom_types;                            // By topic.
  std::map<std::string, std::size_t> crom_outside;                    // Endpoints, by topic.
  std::map<std::pair<std::string, std::string>, Types> crom_readers;  // By (label, topic).
  for (const auto & component : components) {
    const bool here = component.machine == this_machine && out.nodes.count(component.node) != 0;
    for (const auto & port : component.ports) {
      if (port.kind != "in" && port.kind != "out") {continue;}
      crom_types[port.current].insert(port.ros_type);
      if (here) {
        out.endpoints.push_back(
          {component.node, port.current, {port.ros_type}, port.kind == "out", true});
        continue;
      }
      ++crom_outside[port.current];
      if (port.kind == "in") {
        crom_readers[{component.node + " [crom@" + component.machine + "]", port.current}].insert(
          port.ros_type);
      }
    }
  }

  // Of what is outside, CROM says how many write and read each topic and the types of the
  // whole topic, not the type of each one: it is worked out when only one can have it.
  std::map<std::string, Types> outside_types;
  for (const auto & topic : top_said.at("topics")) {
    const auto name = topic.at("topic").get<std::string>();
    const auto writers = topic.at("outside_writers").get<std::size_t>();
    const auto readers = topic.at("outside_readers").get<std::size_t>();
    if (writers + readers == 0) {continue;}
    const auto listed = split(topic.at("type").get<std::string>(), ", ");
    Types types(listed.begin(), listed.end());
    Types unclaimed;
    const Types & claimed = crom_types[name];
    std::set_difference(
      types.begin(), types.end(), claimed.begin(), claimed.end(),
      std::inserter(unclaimed, unclaimed.end()));
    const std::size_t others = writers + readers - std::min(writers + readers, crom_outside[name]);
    if (others == 1 && !unclaimed.empty()) {
      types = unclaimed;
    }
    outside_types[name] = types;
    if (writers > 0) {
      out.endpoints.push_back({"", name, types, true, false});
    }
  }

  // Who reads outside what is written here, and what is kept on this machine.
  std::set<std::pair<std::string, std::string>> readers_seen;
  for (const auto & connection : graph_said.at("connections")) {
    const auto topic = connection.at("topic").get<std::string>();
    const auto from = connection.at("from").get<std::string>();
    const auto to = connection.at("to").get<std::string>();
    if (connection.at("via") == "kept") {
      out.kept.emplace(outside_node(from) ? to : from, topic);
      continue;
    }
    const auto reader = outside_node(to);
    if (!reader || !readers_seen.emplace(to, topic).second) {continue;}
    const auto told = crom_readers.find({to, topic});
    out.endpoints.push_back(
      {reader->first, topic, told != crom_readers.end() ? told->second : outside_types[topic],
        false, false});
  }

  if (!graph_said.at("daemon").get<bool>()) {
    out.unseen = "cromd is not running: ROS 2 nodes and other machines are not seen";
  } else if (graph_said.at("unreached").is_string()) {
    out.unseen = one_line(graph_said.at("unreached").get<std::string>());
  }
  return out;
}

std::string to_text(const RosGraph & graph)
{
  std::ostringstream out;
  out << kHeader << '\n';
  for (const auto & node : graph.nodes) {
    out << "node\t" << node << '\n';
  }
  for (const auto & [node, topic] : graph.kept) {
    out << "kept\t" << node << '\t' << topic << '\n';
  }
  for (const auto & endpoint : graph.endpoints) {
    out << (endpoint.publisher ? "out" : "in") << '\t' << (endpoint.here ? "here" : "outside") <<
      '\t' << endpoint.node << '\t' << endpoint.topic;
    for (const auto & type : endpoint.types) {
      out << '\t' << type;
    }
    out << '\n';
  }
  if (!graph.unseen.empty()) {
    out << "unseen\t" << one_line(graph.unseen) << '\n';
  }
  // Last: a text cut short is not a graph.
  out << "end\n";
  return out.str();
}

std::optional<RosGraph> ros_graph_from_text(const std::string & text)
{
  std::istringstream lines(text);
  std::string line;
  if (!std::getline(lines, line) || line != kHeader) {return std::nullopt;}
  RosGraph graph;
  while (std::getline(lines, line)) {
    if (line == "end") {return graph;}
    const auto fields = split(line, "\t");
    const std::string & what = fields[0];
    if (what == "node" && fields.size() == 2) {
      graph.nodes.insert(fields[1]);
    } else if (what == "kept" && fields.size() == 3) {
      graph.kept.emplace(fields[1], fields[2]);
    } else if (what == "unseen" && fields.size() == 2) {
      graph.unseen = fields[1];
    } else if ((what == "in" || what == "out") && fields.size() >= 4) {
      graph.endpoints.push_back(
        {fields[2], fields[3], Types(fields.begin() + 4, fields.end()), what == "out",
          fields[1] == "here"});
    } else {
      return std::nullopt;
    }
  }
  return std::nullopt;
}

RosGraph RosGraphLooker::look()
{
  return make_ros_graph(
    crom::remote::ports(), component_.system_view("node list"), component_.system_view("graph"),
    top_.look());
}

}  // namespace easynav
