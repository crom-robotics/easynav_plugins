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

#include "easynav_interfaces/msg/costmap.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "std_srvs/srv/trigger.hpp"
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
 * It keeps a base map (from a file, or from "<node>/<plugin>/incoming_map"), published on
 * "/map" (latched), and in every cycle makes the costmap from it with its filters: on
 * "/global_costmap/costmap_raw" with its exact costs (what the planner reads), and on
 * "/global_costmap/costmap" as an occupancy grid, only while somebody looks.
 * "<node>/<plugin>/savemap" saves the base map.
 */
class CostmapMapsManager : public easynav::MapsManagerBase
{
public:
  /// Largest map that is published or received (bytes), by default: "<plugin>.map_capacity".
  static constexpr std::int64_t kDefaultMapCapacity = 16 * 1024 * 1024;
  /// Limits of "<plugin>.map_capacity" (bytes).
  static constexpr std::int64_t kMinMapCapacity = 1024;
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
   * @brief Updates the maps: takes the map and the requests that arrived, and makes the
   * dynamic map.
   *
   * @param cycle The cycle it runs in: its time is the time of the whole update.
   */
  void update(crom::Cycle & cycle) override;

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
  static bool valid_grid(const nav_msgs::msg::OccupancyGrid & grid, std::string & why);

protected:
  /**
   * @brief Full path to the map file.
   */
  std::string map_path_;

  /// The filters, in their order, and a warning per second for each one that fails.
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
  /// @brief Publishes the base map: whoever arrives later still gets it.
  void publish_base_map();

  /// @brief Publishes the dynamic map as an occupancy grid, if somebody reads it.
  void publish_dynamic_map();

  /// @brief Publishes the costmap with its exact costs; one that cannot be goes out empty.
  void publish_costmap(std::int64_t stamp);

  /// @brief Makes the map that arrived on "incoming_map", if any, the base map.
  void take_incoming_map(std::int64_t now);

  /// @brief Answers the requests to save the map that arrived.
  void serve_savemap();

  /// @brief Saves the base map to map_path_.
  std_srvs::srv::Trigger::Response save_map();

  /**
   * @brief Internal base map.
   */
  Costmap2D map_base_;

  /**
   * @brief The costmap: the base map, and what the filters add to it in each update.
   */
  Costmap2D dynamic_map_;

  /// Largest map that is published or received (bytes).
  std::size_t map_capacity_ {static_cast<std::size_t>(kDefaultMapCapacity)};

  /// @brief The base map: "/map", latched.
  std::optional<crom::Out<nav_msgs::msg::OccupancyGrid>> base_occ_pub_;

  /// @brief The costmap for people: "/global_costmap/costmap".
  std::optional<crom::Out<nav_msgs::msg::OccupancyGrid>> dynamic_occ_pub_;

  /// @brief The costmap with its exact costs: "/global_costmap/costmap_raw".
  std::optional<crom::Out<easynav_interfaces::msg::Costmap>> costmap_pub_;

  /**
   * @brief Input of external static maps: read in update().
   */
  std::optional<crom::In<nav_msgs::msg::OccupancyGrid>> incoming_map_sub_;

  /**
   * @brief Service for saving current map to disk: attended in update().
   */
  std::optional<crom::Server<std_srvs::srv::Trigger>> savemap_srv_;

  /**
   * @brief Cached occupancy grid message for the base map.
   */
  nav_msgs::msg::OccupancyGrid base_grid_msg_;

  /**
   * @brief Cached occupancy grid message for the dynamic map.
   */
  nav_msgs::msg::OccupancyGrid dynamic_grid_msg_;

  /// @brief Reused message of the costmap with its exact costs.
  easynav_interfaces::msg::Costmap costmap_msg_;

  std::unique_ptr<pluginlib::ClassLoader<CostmapFilter>> costmap_filters_loader_;


  /// One warning per second of each thing that may fail in every cycle.
  crom::Throttle base_not_published_ {std::chrono::seconds(1)};
  crom::Throttle dynamic_not_published_ {std::chrono::seconds(1)};
  crom::Throttle costmap_not_published_ {std::chrono::seconds(1)};
  crom::Throttle incoming_refused_ {std::chrono::seconds(1)};
};

}  // namespace easynav

#endif  // EASYNAV_COSTMAP_MAPS_MANAGER__COSTMAPMAPSMANAGER_HPP_
