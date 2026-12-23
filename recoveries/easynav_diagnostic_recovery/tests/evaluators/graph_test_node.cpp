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

/// \file
/// \brief A component of another process, for the tests of the graph:
/// `graph_test_node <name> <namespace> in|out <topic> Twist|TwistStamped|Odometry`.

#include <chrono>
#include <string>
#include <thread>

#include "crom/crom.hpp"
#include "crom/geometry_msgs/msg/twist.hpp"
#include "crom/geometry_msgs/msg/twist_stamped.hpp"
#include "crom/nav_msgs/msg/odometry.hpp"

template<typename T>
void live(crom::Component & component, const std::string & way, const std::string & topic)
{
  std::optional<crom::In<T>> in;
  std::optional<crom::Out<T>> out;
  if (way == "in") {
    in.emplace(component.connect_in<T>(topic));
  } else {
    out.emplace(component.connect_out<T>(topic));
  }
  while (crom::ok()) {
    if (in) {(void)in->get();}
    if (out) {out->set(T());}
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }
}

int main(int argc, char ** argv)
{
  if (argc != 6) {return 2;}
  crom::init(1, argv);
  crom::Component component(argv[1], argv[2]);
  const std::string way = argv[3], topic = argv[4], type = argv[5];
  if (type == "Twist") {
    live<crom::geometry_msgs::msg::Twist>(component, way, topic);
  } else if (type == "TwistStamped") {
    live<crom::geometry_msgs::msg::TwistStamped>(component, way, topic);
  } else {
    live<crom::nav_msgs::msg::Odometry>(component, way, topic);
  }
  return 0;
}
