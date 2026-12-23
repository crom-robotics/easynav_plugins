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
/// \brief Who writes and reads each topic, CROM components and ROS 2 nodes, and how to look.

#ifndef EASYNAV_DIAGNOSTIC_RECOVERY__EVALUATORS__ROSGRAPH_HPP_
#define EASYNAV_DIAGNOSTIC_RECOVERY__EVALUATORS__ROSGRAPH_HPP_

#include <optional>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "crom/crom.hpp"

namespace easynav
{

/// @brief The service a watcher of the graph answers, relative to the namespace of EasyNav.
inline constexpr char kRosGraphService[] = "ros_graph/look";

/// @brief How it is served and asked: between two programs of this machine, nobody else.
inline crom::Options ros_graph_options()
{
  crom::Options options;
  options.local = true;
  return options;
}

/// @brief Someone who writes or reads a topic.
struct GraphEndpoint
{
  std::string node;             ///< Its full name; empty for a writer outside.
  std::string topic;
  /// Its type; several if CROM does not tell which one of those of the topic it is.
  std::set<std::string> types;
  bool publisher {false};
  bool here {false};            ///< A component of this machine.
};

/// @brief The graph at one instant, as CROM tells it.
struct RosGraph
{
  std::set<std::string> nodes;  ///< The components of this machine.
  std::vector<GraphEndpoint> endpoints;
  /// (node, topic) that never leave this machine: what is outside neither feeds nor reads them.
  std::set<std::pair<std::string, std::string>> kept;
  /// Why ROS 2 and the other machines are not seen; empty if they are.
  std::string unseen;
};

/// @brief What the answers of CROM say, put together.
/// @param components `crom::remote::ports()`.
/// @param nodes, graph, top The JSON of `crom node list`, `crom graph` and `crom top`.
/// @throws std::exception If one is not what CROM says.
RosGraph make_ros_graph(
  const std::vector<crom::remote::Component> & components, const std::string & nodes,
  const std::string & graph, const std::string & top);

/// @brief A graph as text, and back; nothing if the text is not a graph.
std::string to_text(const RosGraph & graph);
std::optional<RosGraph> ros_graph_from_text(const std::string & text);

/// @brief Looks at the graph of the domain of a component. A look asks the other machines and
/// may wait for them: outside a step only.
class RosGraphLooker
{
public:
  explicit RosGraphLooker(const crom::Component & component)
  : component_(component), top_(component.system_watch()) {}

  RosGraph look();

private:
  const crom::Component & component_;
  crom::SystemWatch top_;
};

}  // namespace easynav

#endif  // EASYNAV_DIAGNOSTIC_RECOVERY__EVALUATORS__ROSGRAPH_HPP_
