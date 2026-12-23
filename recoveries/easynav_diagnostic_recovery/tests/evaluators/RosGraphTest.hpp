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
/// \brief What the tests of RosGraphEvaluator share: the evaluator in "recovery_node", the
/// program that looks for it, and components that play the rest of the graph.

#ifndef RECOVERIES__EASYNAV_DIAGNOSTIC_RECOVERY__TESTS__EVALUATORS__ROSGRAPHTEST_HPP_
#define RECOVERIES__EASYNAV_DIAGNOSTIC_RECOVERY__TESTS__EVALUATORS__ROSGRAPHTEST_HPP_

#include <chrono>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "gtest/gtest.h"

#include "crom/geometry_msgs/msg/pose_stamped.hpp"
#include "crom/geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "crom/geometry_msgs/msg/twist.hpp"
#include "crom/geometry_msgs/msg/twist_stamped.hpp"
#include "crom/nav_msgs/msg/odometry.hpp"

#include "easynav_diagnostic_recovery/evaluators/RosGraphEvaluator.hpp"
#include "easynav_diagnostic_recovery/testing/RecoveryTesting.hpp"

#include "./GraphTestProcess.hpp"

namespace graph_testing
{

using namespace std::chrono_literals;  // NOLINT
using recovery_testing::DiagnosticStatus;
using recovery_testing::Parameters;
using crom::geometry_msgs::msg::PoseStamped;
using crom::geometry_msgs::msg::PoseWithCovarianceStamped;
using crom::geometry_msgs::msg::Twist;
using crom::geometry_msgs::msg::TwistStamped;
using crom::nav_msgs::msg::Odometry;
using Names = std::vector<std::string>;

inline std::string value_of(const DiagnosticStatus & status, const std::string & key)
{
  for (const auto & kv : status.values) {
    if (kv.key == key) {return kv.value;}
  }
  return "";
}

inline bool contains(const std::string & text, const std::string & part)
{
  return text.find(part) != std::string::npos;
}

class RosGraphTest : public ::testing::Test
{
protected:
  RosGraphTest()
  : ns_("/rg_test_" + std::to_string(counter_++)) {}

  /// Parameters of "graph" with no margins, and updates as often as the test wants.
  static Parameters no_margins(double debounce = 0.0, double startup_grace = 0.0)
  {
    return Parameters().set("graph.freq", 1000.0).set("graph.error_debounce", debounce)
           .set("graph.startup_grace", startup_grace);
  }

  /// The evaluator "graph" of a "recovery_node" in ns_, active.
  void start(const Parameters & parameters = no_margins(), bool activate = true)
  {
    evaluator_.reset();
    test_.reset();
    recovery_.reset();
    recovery_ = std::make_unique<crom::Component>("recovery_node", ns_, parameters.arguments());
    test_ = std::make_unique<recovery_testing::TestState>();
    evaluator_ = std::make_unique<easynav::RosGraphEvaluator>();
    evaluator_->initialize(*recovery_, "graph");
    if (activate) {evaluator_->on_activate();}
  }

  void watch()
  {
    watcher_ = std::make_unique<Process>(
      Names{ROS_GRAPH_WATCHER, "--ros-args", "-r", "__ns:=" + ns_});
  }

  crom::Component & component(const std::string & name)
  {
    components_.push_back(std::make_unique<crom::Component>(name, ns_, Parameters().arguments()));
    return *components_.back();
  }

  template<typename T>
  void reads(crom::Component & node, const std::string & topic)
  {
    ports_.push_back(std::make_shared<crom::In<T>>(node.connect_in<T>(topic)));
  }

  template<typename T>
  void writes(crom::Component & node, const std::string & topic)
  {
    ports_.push_back(std::make_shared<crom::Out<T>>(node.connect_out<T>(topic)));
  }

  /// A component of another process.
  std::unique_ptr<Process> other(
    const std::string & name, const std::string & way, const std::string & topic,
    const std::string & type)
  {
    return std::make_unique<Process>(Names{GRAPH_TEST_NODE, name, ns_, way, topic, type});
  }

  /// One update in a cycle, and what it said.
  DiagnosticStatus update()
  {
    test_->run(
      *recovery_, [&](easynav::NavState & nav_state) {evaluator_->internal_update(nav_state);});
    const auto said = test_->diagnostic("graph");
    return said ? *said : DiagnosticStatus();
  }

  /// Updates until what is said is as wanted, or for `patience`: the last one said.
  template<typename Wanted>
  DiagnosticStatus wait_for(Wanted && wanted, std::chrono::milliseconds patience = 8000ms)
  {
    const auto deadline = std::chrono::steady_clock::now() + patience;
    DiagnosticStatus status = update();
    while (!wanted(status) && std::chrono::steady_clock::now() < deadline) {
      std::this_thread::sleep_for(10ms);
      status = update();
    }
    return status;
  }

  DiagnosticStatus wait_for_level(std::uint8_t level, std::chrono::milliseconds patience = 8000ms)
  {
    return wait_for([&](const DiagnosticStatus & s) {return s.level == level;}, patience);
  }

  /// What is said when two more looks have been taken: for what must not happen.
  DiagnosticStatus settled()
  {
    return wait_for(
      [](const DiagnosticStatus &) {return false;},
      2 * easynav::RosGraphEvaluator::kLookPeriod + 500ms);
  }

  easynav::testing::Domain domain_;
  std::string ns_;
  std::vector<std::unique_ptr<crom::Component>> components_;
  std::vector<std::shared_ptr<void>> ports_;
  std::unique_ptr<crom::Component> recovery_;
  std::unique_ptr<recovery_testing::TestState> test_;
  std::unique_ptr<easynav::RosGraphEvaluator> evaluator_;
  std::unique_ptr<Process> watcher_;

private:
  static inline int counter_ {0};
};

}  // namespace graph_testing

#endif  // RECOVERIES__EASYNAV_DIAGNOSTIC_RECOVERY__TESTS__EVALUATORS__ROSGRAPHTEST_HPP_
