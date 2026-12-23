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

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <exception>
#include <limits>
#include <memory>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "easynav_costmap_maps_manager/CostmapMapsManager.hpp"

#include "easynav_costmap_common/costmap_2d.hpp"
#include "easynav_costmap_maps_manager/map_io.hpp"

#include "easynav_common/PackageShare.hpp"
#include "easynav_common/TFInfo.hpp"
#include "easynav_common/Time.hpp"

namespace easynav
{
CostmapMapsManager::CostmapMapsManager()
{
  NavState::register_printer<Costmap2D>(
    [](const Costmap2D & map) {
      std::ostringstream oss;
      oss << "Costmap2D of (" << map.getSizeInCellsX() << " x " << map.getSizeInCellsY()
          << ") with resolution " << map.getResolution();
      return oss.str();
    });

  costmap_filters_loader_ = std::make_unique<pluginlib::ClassLoader<CostmapFilter>>(
    "easynav_costmap_maps_manager", "easynav::CostmapFilter");
}

CostmapMapsManager::~CostmapMapsManager()
{
  // The filters before the loader that made them: their code is in its libraries.
  costmap_filters_.clear();
}

bool
CostmapMapsManager::valid_grid(const crom::nav_msgs::msg::OccupancyGrid & grid, std::string & why)
{
  const auto & info = grid.info;
  const std::uint64_t cells = static_cast<std::uint64_t>(info.width) * info.height;
  if (cells == 0) {
    why = "it has no cells (" + std::to_string(info.width) + " x " +
      std::to_string(info.height) + ")";
  } else if (cells > static_cast<std::uint64_t>(std::numeric_limits<int>::max())) {
    // Cells are counted with int all over the costmap code
    why = "it has too many cells (" + std::to_string(info.width) + " x " +
      std::to_string(info.height) + ")";
  } else if (grid.data.size() != cells) {
    why = "it says " + std::to_string(info.width) + " x " + std::to_string(info.height) +
      " cells and carries " + std::to_string(grid.data.size());
  } else if (!std::isfinite(info.resolution) || info.resolution <= 0.0f) {
    why = "its resolution is " + std::to_string(info.resolution);
  } else if (!std::isfinite(info.origin.position.x) || !std::isfinite(info.origin.position.y)) {
    why = "its origin is not a place";
  } else {
    why.clear();
    return true;
  }
  return false;
}

void
CostmapMapsManager::on_initialize()
{
  auto & component = get_component();
  const auto & plugin_name = get_plugin_name();

  const std::string package_name = parameter("package", "");
  const std::string map_path_file = parameter("map_path_file", "");
  const auto costmap_filters = parameter("filters", std::vector<std::string>{});

  const std::int64_t map_capacity = parameter<std::int64_t>("map_capacity", kDefaultMapCapacity);
  if (map_capacity < kMinMapCapacity || map_capacity > kMaxMapCapacity) {
    throw std::runtime_error(
            "[" + plugin_name + "] Invalid " + plugin_name + ".map_capacity=" +
            std::to_string(map_capacity) + " (bytes, from " + std::to_string(kMinMapCapacity) +
            " to " + std::to_string(kMaxMapCapacity) + ")");
  }
  map_capacity_ = static_cast<std::size_t>(map_capacity);

  // Made again from scratch if the plugin is initialized again
  costmap_filters_.clear();
  std::set<std::string> filter_names;
  for (const auto & costmap_filter : costmap_filters) {
    if (costmap_filter.empty() || !filter_names.insert(costmap_filter).second) {
      throw std::runtime_error(
              "[" + plugin_name + "] Invalid " + plugin_name + ".filters: '" + costmap_filter +
              "' is " + (costmap_filter.empty() ? "empty" : "repeated"));
    }

    const std::string plugin = parameter(costmap_filter + ".plugin", "");

    try {
      component.info("Loading CostmapFilter %s [%s]", costmap_filter.c_str(), plugin.c_str());

      std::shared_ptr<CostmapFilter> instance;
      instance = costmap_filters_loader_->createSharedInstance(plugin);

      try {
        instance->initialize(component, plugin_name + "." + costmap_filter);
      } catch (const std::exception & ex) {
        component.error("Unable to initialize [%s]. Error: %s", plugin.c_str(), ex.what());
        throw std::runtime_error(
                "Unable to initialize " +
                plugin + " . Error: " + ex.what());
      }

      costmap_filters_.emplace_back(instance, plugin_name + "." + costmap_filter);

      component.info("Loaded CostmapFilter %s [%s]", costmap_filter.c_str(), plugin.c_str());
    } catch (pluginlib::PluginlibException & ex) {
      component.error("Unable to load plugin easynav::CostmapFilter. Error: %s", ex.what());
      throw std::runtime_error(
              "Unable to load plugin easynav::CostmapFilter " +
              costmap_filter + " . Error: " + ex.what());
    }
  }

  // Latched: whoever arrives later still gets the base map. The maps are for looking at
  // them and written outside real time: their topics grow to the map, up to map_capacity.
  crom::Options base_options;
  base_options.depth = 1;
  base_options.transient_local = true;
  base_occ_pub_.emplace(
    component.connect_out<crom::nav_msgs::msg::OccupancyGrid>(topic("map"), base_options));

  dynamic_occ_pub_.emplace(
    component.connect_out<crom::nav_msgs::msg::OccupancyGrid>(
      topic("dynamic_map")));

  const auto tf_info = get_tf_info();

  map_base_ = Costmap2D();
  dynamic_map_ = Costmap2D();
  base_grid_msg_ = crom::nav_msgs::msg::OccupancyGrid();
  // What the navigation state has of a configuration before this one is not this one's.
  base_changed_ = false;
  base_sets_.reset();

  map_path_ = "/tmp/default.map.yaml";
  if (!package_name.empty() && !map_path_file.empty()) {
    try {
      const std::string pkgpath = easynav::get_package_share_path(package_name);
      map_path_ = pkgpath + std::string("/") + map_path_file;
    } catch (const std::exception & ex) {
      throw std::runtime_error("Package " + package_name + " not found. Error: " + ex.what());
    }

    crom::nav_msgs::msg::OccupancyGrid loaded;
    const auto ret = loadMapFromYaml(map_path_, loaded);
    if (ret != LOAD_MAP_SUCCESS) {
      throw std::runtime_error(
              "YAML file [" + map_path_ + "] not found or invalid (status " +
              std::to_string(static_cast<int>(ret)) + ")");
    }
    std::string why;
    if (!valid_grid(loaded, why)) {
      throw std::runtime_error("The map of [" + map_path_ + "] is not valid: " + why);
    }

    base_grid_msg_ = loaded;
    base_grid_msg_.header.frame_id = tf_info.map_frame;
    // Loaded, by the clock of the domain (map_io has no component: the system's).
    base_grid_msg_.header.stamp = to_stamp(component.now());
    base_grid_msg_.info.map_load_time = base_grid_msg_.header.stamp;

    map_base_ = Costmap2D(base_grid_msg_);
    base_changed_ = true;
    publish_base_map();
  }

  crom::Options incoming_options = base_options;
  incoming_map_sub_.emplace(
    component.connect_in<crom::nav_msgs::msg::OccupancyGrid>(topic("incoming_map"),
      incoming_options));

  savemap_srv_.emplace(component.serve<crom::std_srvs::srv::Trigger>(topic("savemap")));
}

void
CostmapMapsManager::check_fits(const crom::nav_msgs::msg::OccupancyGrid & grid) const
{
  // One byte per cell, and room for the header and the map information
  const std::size_t bytes = grid.data.size() + grid.header.frame_id.size() + kMapHeaderBytes;
  if (bytes > map_capacity_) {
    throw crom::Error(
            crom::Status::Argument,
            "a map of " + std::to_string(bytes) + " bytes is larger than map_capacity");
  }
}

void
CostmapMapsManager::publish_base_map()
{
  if (!base_occ_pub_) {return;}
  try {
    check_fits(base_grid_msg_);
    base_occ_pub_->set(base_grid_msg_);
  } catch (const crom::Error & e) {
    // The map is still used: only who looks at it misses it
    if (base_not_published_()) {
      get_component().warn(
        "[%s] base map of %u x %u cells not published (map_capacity is %zu bytes): %s",
        get_plugin_name().c_str(), base_grid_msg_.info.width, base_grid_msg_.info.height,
        map_capacity_, e.what());
    }
  }
}

void
CostmapMapsManager::publish_dynamic_map()
{
  if (!dynamic_occ_pub_) {return;}
  try {
    check_fits(dynamic_grid_msg_);
    dynamic_occ_pub_->set(dynamic_grid_msg_);
  } catch (const crom::Error & e) {
    if (dynamic_not_published_()) {
      get_component().warn(
        "[%s] dynamic map of %u x %u cells not published (map_capacity is %zu bytes): %s",
        get_plugin_name().c_str(), dynamic_grid_msg_.info.width, dynamic_grid_msg_.info.height,
        map_capacity_, e.what());
    }
  }
}

void
CostmapMapsManager::take_incoming_map(crom::Time now)
{
  if (!incoming_map_sub_) {return;}

  std::string why;
  try {
    if (!incoming_map_sub_->updated()) {return;}
    const auto * incoming = incoming_map_sub_->get();
    if (incoming == nullptr) {return;}

    if (valid_grid(*incoming, why)) {
      base_grid_msg_ = *incoming;
      base_grid_msg_.header.frame_id = get_tf_info().map_frame;
      base_grid_msg_.header.stamp = to_stamp(now);

      map_base_ = Costmap2D(base_grid_msg_);
      base_changed_ = true;
      publish_base_map();
      return;
    }
  } catch (const std::exception & e) {
    // A map that cannot be read: the one there was is kept
    why = e.what();
  }

  if (incoming_refused_()) {
    get_component().warn(
      "[%s] incoming map refused: %s", get_plugin_name().c_str(), why.c_str());
  }
}

crom::std_srvs::srv::Trigger::Response
CostmapMapsManager::save_map()
{
  crom::std_srvs::srv::Trigger::Response response;

  std::string why;
  if (!valid_grid(base_grid_msg_, why)) {
    response.success = false;
    response.message = "There is no map to save to " + map_path_ + ": " + why;
    return response;
  }

  SaveParameters params;
  params.map_file_name = map_path_;
  params.image_format = "pgm";
  params.mode = MapMode::Trinary;
  params.free_thresh = 0.25;
  params.occupied_thresh = 0.65;

  if (!saveMapToFile(base_grid_msg_, params)) {
    response.success = false;
    response.message = "Failed to save map to: " + map_path_;
  } else {
    response.success = true;
    response.message = "Map successfully saved to: " + map_path_;
  }
  return response;
}

void
CostmapMapsManager::serve_savemap()
{
  if (!savemap_srv_) {return;}
  try {
    savemap_srv_->serve(
      [this](const crom::std_srvs::srv::Trigger::Request &) {
        try {
          return save_map();
        } catch (const std::exception & e) {
          // Whoever asked is told, whatever happened
          crom::std_srvs::srv::Trigger::Response response;
          response.success = false;
          response.message = "Failed to save map to: " + map_path_ + ": " + e.what();
          return response;
        }
      });
  } catch (const std::exception & e) {
    get_component().warn(
      "[%s] a request to save the map was not answered: %s", get_plugin_name().c_str(),
      e.what());
  }
}

void
CostmapMapsManager::set_base_map(const Costmap2D & new_map)
{
  map_base_ = new_map;
  base_changed_ = true;

  map_base_.toOccupancyGridMsg(base_grid_msg_);
  base_grid_msg_.header.frame_id = get_tf_info().map_frame;
  publish_base_map();
}


void
CostmapMapsManager::sync_base_map(NavState & nav_state)
{
  static const std::string kBaseMapKey {"map.base"};

  const std::uint64_t sets = nav_state.changes(kBaseMapKey);
  // What is there is this manager's last one: only its own changes count.
  const bool mine = base_sets_ && *base_sets_ == sets;
  bool publish = base_changed_;

  if (sets > 0 && !mine) {
    // Of a manager before this one, or of another writer the system opened the key to:
    // the newest stamp wins, as always.
    const Costmap2D & external_base = nav_state.get<Costmap2D>(kBaseMapKey);
    const crom::Time internal_stamp = map_base_.getLastModifiedStamp();
    const crom::Time external_stamp = external_base.getLastModifiedStamp();

    if (external_stamp > internal_stamp ||
      (external_stamp == internal_stamp && !base_changed_))
    {
      // Nothing newer of its own: the one there is the base map.
      map_base_ = external_base;
      map_base_.toOccupancyGridMsg(base_grid_msg_);
      base_grid_msg_.header.frame_id = get_tf_info().map_frame;
      if (map_base_.getSizeInCellsX() > 0 && map_base_.getSizeInCellsY() > 0) {
        publish_base_map();
      }
      publish = false;
    } else {
      publish = true;
    }
    base_sets_ = sets;
  }

  if (publish || sets == 0) {
    nav_state.set(kBaseMapKey, map_base_);
    base_sets_ = nav_state.changes(kBaseMapKey);
  }
  base_changed_ = false;
}

void
CostmapMapsManager::update(NavState & nav_state)
{
  // Keys made once: an update makes no texts.
  static const std::string kMapKey {"map"};
  static const std::string kMapTimeKey {"map_time"};

  // The same instant for everything this update does
  const crom::Time now = cycle().now();

  take_incoming_map(now);
  serve_savemap();
  sync_base_map(nav_state);

  // The map of this update, on maps of its own: the base map, and what the filters add to
  // it. Nothing in the navigation state is changed in place.
  dynamic_map_ = map_base_;
  CostmapLayers layers{map_base_, dynamic_map_, crom::Time(), std::nullopt};

  for (auto & [filter, failed, span] : costmap_filters_) {
    try {
      auto traced = cycle().span(span);
      filter->internal_update(nav_state, get_tf(), layers);
    } catch (const std::exception & e) {
      // The filters that follow still run, and the map is still told
      if (failed()) {
        get_component().error(
          "[%s] filter [%s] failed: %s", get_plugin_name().c_str(),
          filter->get_plugin_name().c_str(), e.what());
      }
    }
  }

  // The instant of what it shows: the perceptions it was made with, or this update's.
  const crom::Time map_stamp = layers.stamp != crom::Time() ? layers.stamp : now;

  // The finished map, by value: one copy into cells the navigation state reuses, and what
  // its readers hold is never touched again.
  nav_state.set(kMapKey, dynamic_map_);
  nav_state.set(kMapTimeKey, map_stamp);

  // Converting the map is only worth it when somebody looks at it
  if (dynamic_occ_pub_ && dynamic_occ_pub_->readers() > 0) {
    dynamic_map_.toOccupancyGridMsg(dynamic_grid_msg_);
    dynamic_grid_msg_.header.frame_id = get_tf_info().map_frame;
    dynamic_grid_msg_.header.stamp = to_stamp(map_stamp);
    publish_dynamic_map();
  }
}
}  // namespace easynav

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(easynav::CostmapMapsManager, easynav::MapsManagerBase)
