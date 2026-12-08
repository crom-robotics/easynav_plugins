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
#include <string>

#include "crom/crom.hpp"

#include "easynav_common/types/NavState.hpp"

namespace easynav
{

struct ObstacleBounds
{
  double min_x, min_y, max_x, max_y;
};

/**
 * @class CostmapFilter
 * @brief A step in the making of the dynamic costmap ("map" in the NavState).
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
   */
  virtual void update(crom::Cycle & cycle, crom::Tf & tf, NavState & nav_state) = 0;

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
