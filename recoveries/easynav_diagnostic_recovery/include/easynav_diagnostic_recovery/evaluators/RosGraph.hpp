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
/// \brief Who is connected to whom, CROM components and ROS 2 nodes, as CROM tells it.

#ifndef EASYNAV_DIAGNOSTIC_RECOVERY__EVALUATORS__ROSGRAPH_HPP_
#define EASYNAV_DIAGNOSTIC_RECOVERY__EVALUATORS__ROSGRAPH_HPP_

#include <cstddef>
#include <map>
#include <set>
#include <string>
#include <utility>
#include <vector>

namespace easynav
{

/// @brief One end of a connection.
struct GraphNode
{
  std::string name;             ///< Its full name; empty for nobody.
  bool here {false};            ///< A component of this machine.
};

/// @brief Who writes a topic and who reads it: at least one end is of this machine.
struct GraphConnection
{
  GraphNode from;
  GraphNode to;
  /// Data goes through shared memory: both ends have the same type.
  bool in_memory {false};
};

/// @brief A topic. Its types are those of all its ends: not known which each one has.
struct GraphTopic
{
  std::vector<GraphConnection> connections;
  std::set<std::string> types;
  std::size_t outside {0};      ///< How many ends it has outside this machine.
  bool leftovers {false};       ///< One type may be of a writer that is gone.

  /// @brief Whether the ends of a connection may both have this type: with several types they
  /// cannot only if one end is the single one whose type is not known.
  /// @param known The nodes whose types are known, and `known_types` those they have.
  bool may_have(
    const GraphConnection & connection, const std::string & type,
    const std::set<std::string> & known, const std::set<std::string> & known_types) const;
};

/// @brief The graph at one instant.
struct RosGraph
{
  std::map<std::string, GraphTopic> topics;
  /// (node, topic) that never leave this machine: what is outside does not feed them.
  std::set<std::pair<std::string, std::string>> kept;
  /// Why ROS 2 and the other machines are not seen; empty if they are.
  std::string unseen;
};

/// @brief Reads what `crom graph --json` says.
/// @throws std::exception If it is not that.
RosGraph read_ros_graph(const std::string & json);

}  // namespace easynav

#endif  // EASYNAV_DIAGNOSTIC_RECOVERY__EVALUATORS__ROSGRAPH_HPP_
