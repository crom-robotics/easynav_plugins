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
/// \brief The program that looks at the graph for RosGraphEvaluator. A look may wait for other
/// machines, so CROM refuses it inside a step, where evaluators run: it is asked here, by a
/// service, and answers when it has looked. It does nothing while nobody asks.

#include <chrono>
#include <exception>
#include <iostream>

#include "crom/crom.hpp"
#include "crom/std_srvs/srv/trigger.hpp"

#include "easynav_diagnostic_recovery/evaluators/RosGraph.hpp"

int main(int argc, char ** argv)
{
  using Look = crom::std_srvs::srv::Trigger;
  crom::init(argc, argv);
  try {
    crom::Component component("ros_graph_watcher");
    auto service = component.serve<Look>(easynav::kRosGraphService, easynav::ros_graph_options());
    easynav::RosGraphLooker looker(component);
    const auto answer = [&](const Look::Request &) {
        Look::Response response;
        try {
          response.message = easynav::to_text(looker.look());
          response.success = true;
        } catch (const std::exception & e) {
          response.message = e.what();
        }
        return response;
      };
    while (crom::ok()) {
      if (service.wait(std::chrono::seconds(1))) {
        service.serve(answer);
      }
    }
  } catch (const std::exception & e) {
    std::cerr << "ros_graph_watcher: " << e.what() << std::endl;
    return 1;
  }
  return 0;
}
