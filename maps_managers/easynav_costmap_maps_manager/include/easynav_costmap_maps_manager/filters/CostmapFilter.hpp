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


#ifndef EASYNAV_COSTMAP_MAPS_MANAGER__FILTERS__COSTMAPFILTER_HPP_
#define EASYNAV_COSTMAP_MAPS_MANAGER__FILTERS__COSTMAPFILTER_HPP_

#include <cstdint>
#include <limits>
#include <optional>
#include <string>

#include "crom/crom.hpp"

#include "easynav_common/types/NavState.hpp"
#include "easynav_costmap_common/costmap_2d.hpp"

namespace easynav
{

/// Where the obstacles of an update are, in the map frame: none if min > max.
struct ObstacleBounds
{
  double min_x, min_y, max_x, max_y;

  /// No obstacles.
  static ObstacleBounds none()
  {
    return {std::numeric_limits<double>::max(), std::numeric_limits<double>::max(),
      std::numeric_limits<double>::lowest(), std::numeric_limits<double>::lowest()};
  }

  bool empty() const {return !(min_x <= max_x && min_y <= max_y);}
};

/// What the filters of a maps manager work on, one after another, in each of its updates.
struct CostmapLayers
{
  const Costmap2D & base;  ///< The static map (the one on "/map").
  Costmap2D & map;  ///< The map in the making: the base, and then what each filter adds.
  std::int64_t stamp {0};  ///< The instant of what it shows; 0 until a filter says.
  /// Where this update's obstacles are: unknown (none said), none, or a box.
  std::optional<ObstacleBounds> obstacle_bounds;
};

/**
 * @class CostmapFilter
 * @brief A step in the making of the dynamic costmap: it works on the CostmapLayers of
 * each update of its maps manager.
 *
 * A filter works with the component of the maps manager that makes it: there it declares its
 * parameters ("<maps manager>.<filter>.<name>") and says things for people. Its update is
 * given the cycle it runs in and the transforms as that cycle sees them.
 */
class CostmapFilter
{
public:
  CostmapFilter();
  virtual ~CostmapFilter() = default;

  /**
   * @brief Initializes the filter: called by the maps manager that makes it.
   * @param component The component of the maps manager. It outlives the filter.
   * @param plugin_name Full name of the filter: "<maps manager>.<filter>".
   * @throws std::runtime_error on a configuration that makes no sense.
   */
  void
  initialize(crom::Component & component, const std::string & plugin_name);

  virtual void on_initialize() = 0;

  /**
   * @brief The work of the filter.
   * @param cycle The cycle it runs in: its time is the time of the whole update.
   * @param tf The transforms as that cycle sees them.
   * @param nav_state Where the perceptions still are.
   * @param layers The maps of this update.
   */
  virtual void update(
    crom::Cycle & cycle, crom::Tf & tf, NavState & nav_state, CostmapLayers & layers) = 0;

  const std::string & get_plugin_name() const;

protected:
  /// @brief The component of the maps manager that made this filter.
  crom::Component & get_component() const;

  /// @brief The value of a parameter of this filter: "<plugin_name>.<name>".
  template<typename T>
  T parameter(const std::string & name, const T & default_value)
  {
    return get_component().param(plugin_name_ + "." + name, default_value).get();
  }

  std::int64_t parameter(const std::string & name, int default_value)
  {
    return parameter<std::int64_t>(name, default_value);
  }

  std::string parameter(const std::string & name, const char * default_value)
  {
    return parameter<std::string>(name, default_value);
  }

  std::string plugin_name_;

private:
  crom::Component * component_ {nullptr};
};
}  // namespace easynav

#endif  // EASYNAV_COSTMAP_MAPS_MANAGER__FILTERS__COSTMAPFILTER_HPP_
