// Copyright 2025 Intelligent Robotics Lab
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
/// \brief Declaration of the CostmapMapsManager method.

#ifndef EASYNAV_COSTMAP_MAPS_MANAGER__COSTMAPMAPSMANAGER_HPP_
#define EASYNAV_COSTMAP_MAPS_MANAGER__COSTMAPMAPSMANAGER_HPP_

#include <chrono>
#include <cstdint>
#include <deque>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "crom/crom.hpp"

#include "crom/nav_msgs/msg/occupancy_grid.hpp"
#include "crom/std_srvs/srv/trigger.hpp"
#include "easynav_core/MapsManagerBase.hpp"
#include "easynav_costmap_common/costmap_2d.hpp"
#include "easynav_costmap_maps_manager/filters/CostmapFilter.hpp"
#include "pluginlib/class_loader.hpp"

namespace easynav
{

/**
 * @class CostmapMapsManager
 * @brief A plugin-based map manager using the Costmap2D data structure.
 *
 * It keeps a base map (from a file, or from "<node>/<plugin>/incoming_map") and in every
 * update makes the dynamic map from it with its filters, on maps of its own. What it leaves
 * in the navigation state, for the localizer, the planner and whoever needs a map:
 *  - "map.base" (Costmap2D): the static map, set when it changes;
 *  - "map" (Costmap2D): the finished dynamic map, set by value once in every update;
 *  - "map_time" (crom::Time): the instant of what "map" shows.
 * For people and tools: "<node>/<plugin>/map" (the base map, latched) and
 * "<node>/<plugin>/dynamic_map" (only while somebody looks), both occupancy grids, and the
 * service "<node>/<plugin>/savemap", which saves the base map.
 */
class CostmapMapsManager : public easynav::MapsManagerBase
{
public:
  /// Largest map that is published on a topic or received (bytes), by default:
  /// "<plugin>.map_capacity". The maps in the navigation state have no such limit.
  static constexpr std::int64_t kDefaultMapCapacity = 16 * 1024 * 1024;
  /// Limits of "<plugin>.map_capacity" (bytes).
  static constexpr std::int64_t kMinMapCapacity = 1024;
  /// Bytes of a map on its topic besides its cells and the name of its frame.
  static constexpr std::size_t kMapHeaderBytes = 128;
  static constexpr std::int64_t kMaxMapCapacity = 1024 * 1024 * 1024;

  /**
   * @brief Default constructor.
   */
  CostmapMapsManager();

  /**
   * @brief Destructor.
   */
  ~CostmapMapsManager();

  /**
   * @brief Initializes the maps manager.
   *
   * Reads its parameters, makes its filters, opens its topics and its service, and loads the
   * map file, if one is configured.
   *
   * @throws std::runtime_error if initialization fails.
   */
  void on_initialize() override;

  /**
   * @brief Updates the maps: takes the map and the requests that arrived, makes the dynamic
   * map and leaves the maps in the navigation state.
   *
   * @param nav_state The navigation state: its filters read it (perceptions, "robot_pose").
   */
  void update(NavState & nav_state) override;

  /**
   * @brief Replaces the current static map.
   *
   * @param new_map The new map.
   */
  void set_base_map(const Costmap2D & new_map);

  /**
   * @brief Whether an occupancy grid can be made a map: it has cells, as many as its size
   * says, of a resolution that is a length, at an origin that is a place.
   * @param why What is wrong with it, if it is not.
   */
  static bool valid_grid(const crom::nav_msgs::msg::OccupancyGrid & grid, std::string & why);

protected:
  /**
   * @brief Full path to the map file.
   */
  std::string map_path_;

  /// A filter, with what goes with it: how often its failures are told, and the name it
  /// is traced with ("<plugin>.<filter>").
  struct Filter
  {
    Filter(std::shared_ptr<CostmapFilter> filter, const std::string & name)
    : filter(std::move(filter)), failed(std::chrono::seconds(1)), span(name) {}

    std::shared_ptr<CostmapFilter> filter;
    crom::Throttle failed;
    crom::SpanName span;
  };
  // In the order they run; a deque: none of them moves.
  std::deque<Filter> costmap_filters_;

private:
  /// @brief Throws if the map is larger than map_capacity: it is not for a topic.
  void check_fits(const crom::nav_msgs::msg::OccupancyGrid & grid) const;

  /// @brief Publishes the base map: whoever arrives later still gets it.
  void publish_base_map();

  /// @brief Publishes the dynamic map as an occupancy grid, if somebody reads it.
  void publish_dynamic_map();

  /// @brief Keeps the base map and "map.base" the same: a new one of this manager is left
  /// there; one somebody else left there (a manager before this one, a writer the key was
  /// opened to) is taken unless this manager has a newer one.
  void sync_base_map(NavState & nav_state);

  /// @brief Makes the map that arrived on "incoming_map", if any, the base map.
  void take_incoming_map(crom::Time now);

  /// @brief Answers the requests to save the map that arrived.
  void serve_savemap();

  /// @brief Saves the base map to map_path_.
  crom::std_srvs::srv::Trigger::Response save_map();

  /**
   * @brief Internal base map.
   */
  Costmap2D map_base_;

  /**
   * @brief The costmap: the base map, and what the filters add to it in each update.
   */
  Costmap2D dynamic_map_;

  /// The base map is a new one of this manager, not yet left in the navigation state.
  bool base_changed_ {false};

  /// How many times "map.base" had been set when this manager last looked: more, and
  /// somebody else set it. None until its first update.
  std::optional<std::uint64_t> base_sets_;

  /// Largest map that is published on a topic or received (bytes).
  std::size_t map_capacity_ {static_cast<std::size_t>(kDefaultMapCapacity)};

  /// @brief The base map: "<node>/<plugin>/map", latched.
  std::optional<crom::Out<crom::nav_msgs::msg::OccupancyGrid>> base_occ_pub_;

  /// @brief The dynamic map for people: "<node>/<plugin>/dynamic_map".
  std::optional<crom::Out<crom::nav_msgs::msg::OccupancyGrid>> dynamic_occ_pub_;

  /**
   * @brief Input of external static maps: read in update().
   */
  std::optional<crom::In<crom::nav_msgs::msg::OccupancyGrid>> incoming_map_sub_;

  /**
   * @brief Service for saving current map to disk: attended in update().
   */
  std::optional<crom::Server<crom::std_srvs::srv::Trigger>> savemap_srv_;

  /**
   * @brief Cached occupancy grid message for the base map.
   */
  crom::nav_msgs::msg::OccupancyGrid base_grid_msg_;

  /**
   * @brief Cached occupancy grid message for the dynamic map.
   */
  crom::nav_msgs::msg::OccupancyGrid dynamic_grid_msg_;

  std::unique_ptr<pluginlib::ClassLoader<CostmapFilter>> costmap_filters_loader_;


  /// One warning per second of each thing that may fail in every cycle.
  crom::Throttle base_not_published_ {std::chrono::seconds(1)};
  crom::Throttle dynamic_not_published_ {std::chrono::seconds(1)};
  crom::Throttle incoming_refused_ {std::chrono::seconds(1)};
};

}  // namespace easynav

#endif  // EASYNAV_COSTMAP_MAPS_MANAGER__COSTMAPMAPSMANAGER_HPP_
