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


#include <stdexcept>
#include <string>

#include "easynav_costmap_maps_manager/filters/CostmapFilter.hpp"

namespace easynav
{

CostmapFilter::CostmapFilter()
{
}

void
CostmapFilter::initialize(crom::Component & component, const std::string & plugin_name)
{
  component_ = &component;
  plugin_name_ = plugin_name;

  on_initialize();
}

void
CostmapFilter::internal_update(NavState & nav_state, crom::Tf & tf, CostmapLayers & layers)
{
  // Only while the update lasts: the transforms are those of this cycle.
  struct During
  {
    During(crom::Tf * & slot, crom::Tf & tf)
    : slot(slot) {slot = &tf;}
    ~During() {slot = nullptr;}
    crom::Tf * & slot;
  } during(tf_, tf);
  update(nav_state, layers);
}

crom::Tf &
CostmapFilter::get_tf() const
{
  if (tf_ == nullptr) {
    throw std::logic_error("get_tf() is only for the update of a filter");
  }
  return *tf_;
}

crom::Component &
CostmapFilter::get_component() const
{
  if (component_ == nullptr) {
    throw std::runtime_error("the filter was not initialized: it has no component yet");
  }
  return *component_;
}

const std::string &
CostmapFilter::get_plugin_name() const
{
  return plugin_name_;
}

}  // namespace easynav
