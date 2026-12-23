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

#include <map>
#include <set>
#include <string>
#include <vector>

namespace easynav
{

/// @brief Who writes or reads a topic, and with which type.
struct GraphEnd
{
  std::string node;             ///< Its full name.
  std::string type;             ///< "pkg/msg/Name".
  bool writes {false};
  bool here {false};            ///< A component of this machine.
  bool kept {false};            ///< Not joined with what is outside this machine.

  /// @brief Whether data goes between this end and another of the same topic.
  bool meets(const GraphEnd & other) const
  {
    return writes != other.writes && type == other.type &&
           (here || !other.kept) && (other.here || !kept);
  }
};

/// @brief The graph at one instant.
struct RosGraph
{
  /// The ends of each topic whose process is alive.
  std::map<std::string, std::vector<GraphEnd>> topics;
  /// The components of this machine.
  std::set<std::string> components;
  /// Why ROS 2 and the other machines are not seen; empty if they are.
  std::string unseen;
};

/// @brief Reads what `crom graph --json` says.
/// @throws std::exception If it is not that.
RosGraph read_ros_graph(const std::string & json);

}  // namespace easynav

#endif  // EASYNAV_DIAGNOSTIC_RECOVERY__EVALUATORS__ROSGRAPH_HPP_
