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
/// \brief Implementation of the RosGraphEvaluator class.

#include "easynav_diagnostic_recovery/evaluators/RosGraphEvaluator.hpp"

#include <algorithm>
#include <chrono>
#include <optional>
#include <set>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

#include "crom/diagnostic_msgs/msg/key_value.hpp"

namespace easynav
{

using easynav_diagnostic_recovery::DiagnosticStatus;

namespace
{

constexpr char kTwistType[] = "geometry_msgs/msg/Twist";
constexpr char kTwistStampedType[] = "geometry_msgs/msg/TwistStamped";
constexpr char kClockType[] = "rosgraph_msgs/msg/Clock";

// The names EasyNav gives its nodes, all in the namespace of the system.
constexpr const char * kEasyNavNodes[] = {
  "system_node", "controller_node", "localizer_node", "maps_manager_node", "planner_node",
  "sensors_node", "recovery_node"};

double seconds(std::chrono::steady_clock::duration time)
{
  return std::chrono::duration<double>(time).count();
}

// "nav_msgs/msg/Odometry" -> "nav_msgs/Odometry"
std::string short_type(const std::string & type)
{
  const auto pos = type.find("/msg/");
  return pos == std::string::npos ? type : type.substr(0, pos) + type.substr(pos + 4);
}

const char * stamping(const std::string & type)
{
  return type == kTwistStampedType ? "stamped" : "unstamped";
}

std::string join(const std::vector<std::string> & items, const std::string & separator)
{
  std::string all;
  for (const auto & item : items) {
    if (!all.empty()) {all += separator;}
    all += item;
  }
  return all;
}

void add_value(DiagnosticStatus & status, const std::string & key, const std::string & value)
{
  crom::diagnostic_msgs::msg::KeyValue kv;
  kv.key = key;
  kv.value = value;
  status.values.push_back(kv);
}

}  // namespace

void RosGraphEvaluator::on_initialize()
{
  ignored_topics_ = parameter("ignored_topics", ignored_topics_);
  ignored_consumers_ = parameter("ignored_consumers", ignored_consumers_);
  startup_grace_ = parameter("startup_grace", startup_grace_);
  error_debounce_ = parameter("error_debounce", error_debounce_);

  namespace_ = get_component().node_namespace();
  if (namespace_.empty() || namespace_.back() != '/') {namespace_ += '/';}
  easynav_nodes_.clear();
  for (const char * node : kEasyNavNodes) {
    easynav_nodes_.insert(namespace_ + node);
  }
  watcher_.emplace(get_component().client<Look>(kRosGraphService, ros_graph_options()));
}

void RosGraphEvaluator::on_activate()
{
  on_deactivate();
  active_ = true;
  activated_at_ = std::chrono::steady_clock::now();
}

void RosGraphEvaluator::on_deactivate()
{
  active_ = false;
  // A look asked before is not of the next activation: its answer is not taken.
  waiting_ = false;
  asked_at_.reset();
  failure_.clear();
  graph_.reset();
  topology_.reset();
  problem_since_.reset();
  next_update_.reset();
}

bool RosGraphEvaluator::is_time_to_update()
{
  const auto now = std::chrono::steady_clock::now();
  if (next_update_ && now < *next_update_) {
    return false;
  }
  const auto period = std::chrono::duration_cast<std::chrono::steady_clock::duration>(
    std::chrono::duration<double>(1.0 / get_frequency()));
  // From the scheduled time: a late check does not lower the rate.
  next_update_ = next_update_ && *next_update_ + period > now ? *next_update_ + period :
    now + period;
  return true;
}

void RosGraphEvaluator::look(WallTime now)
{
  if (waiting_) {
    if (const auto answer = watcher_->answer()) {
      waiting_ = false;
      graph_ = answer->success ? ros_graph_from_text(answer->message) : std::nullopt;
      failure_ = graph_ ? "" : answer->success ? "its answer is not a graph" : answer->message;
    } else if (now - *asked_at_ >= kAnswerTimeout) {
      waiting_ = false;
      graph_.reset();
      failure_ = "ros_graph_watcher does not answer";
    }
  }
  if (!watcher_->server_ready()) {
    waiting_ = false;
    asked_at_.reset();
    graph_.reset();
    failure_ = "nobody serves " + namespace_ + kRosGraphService +
      " (is ros_graph_watcher running?)";
  } else if (!waiting_ && (!asked_at_ || now - *asked_at_ >= kLookPeriod)) {
    watcher_->call(Look::Request());
    asked_at_ = now;
    waiting_ = true;
  }
}

RosGraphEvaluator::Topology RosGraphEvaluator::discover(const RosGraph & graph) const
{
  Topology topology;
  for (const char * name : kEasyNavNodes) {
    if (graph.nodes.count(namespace_ + name) == 0) {
      topology.missing_nodes.push_back(namespace_ + name);
    }
  }
  std::set<std::tuple<std::string, std::string, std::string, bool>> seen;
  for (const auto & endpoint : graph.endpoints) {
    if (!endpoint.here || easynav_nodes_.count(endpoint.node) == 0) {continue;}
    for (const auto & type : endpoint.types) {
      // A node may read a topic twice (two of its plugins).
      if (!seen.emplace(endpoint.node, endpoint.topic, type, endpoint.publisher).second) {continue;}
      if (!endpoint.publisher) {
        if (!is_ignored(endpoint.topic)) {
          topology.subscriptions.push_back({endpoint.node, endpoint.topic, type});
        }
      } else if (type == kTwistType || type == kTwistStampedType) {
        topology.velocity_outputs.push_back({endpoint.topic, type});
      }
    }
  }
  get_component().info(
    "RosGraphEvaluator [%s]: discovered %zu subscriptions and %zu velocity outputs in %zu "
    "EasyNav nodes%s", get_plugin_name().c_str(), topology.subscriptions.size(),
    topology.velocity_outputs.size(), easynav_nodes_.size() - topology.missing_nodes.size(),
    topology.missing_nodes.empty() ? "" :
    (" (missing: " + join(topology.missing_nodes, ", ") + ")").c_str());
  return topology;
}

bool RosGraphEvaluator::is_ignored(const std::string & topic) const
{
  return std::any_of(
    ignored_topics_.begin(), ignored_topics_.end(), [&topic](const std::string & entry) {
      if (entry.empty()) {return false;}
      const std::string suffix = entry.front() == '/' ? entry : "/" + entry;
      return topic.size() >= suffix.size() &&
             topic.compare(topic.size() - suffix.size(), suffix.size(), suffix) == 0;
    });
}

bool RosGraphEvaluator::is_ignored_consumer(const std::string & node) const
{
  const std::string name = node.substr(node.rfind('/') + 1);
  return std::any_of(
    ignored_consumers_.begin(), ignored_consumers_.end(), [&name](const std::string & entry) {
      if (!entry.empty() && entry.back() == '*') {
        return name.compare(0, entry.size() - 1, entry, 0, entry.size() - 1) == 0;
      }
      return name == entry;
    });
}

RosGraphEvaluator::Report RosGraphEvaluator::check(
  const Topology & topology, const RosGraph & graph) const
{
  Report report;
  for (const auto & sub : topology.subscriptions) {
    const bool kept = graph.kept.count({sub.node, sub.topic}) != 0;
    const bool fed = std::any_of(
      graph.endpoints.begin(), graph.endpoints.end(), [&](const GraphEndpoint & writer) {
        return writer.publisher && writer.topic == sub.topic && writer.types.count(sub.type) != 0 &&
               (writer.here || !kept);
      });
    if (!fed) {
      report.unfed_subscriptions.push_back(sub);
    }
  }
  // A plugin of EasyNav that listens to its own cmd_vel does not move the robot.
  for (const auto & output : topology.velocity_outputs) {
    const bool consumed = std::any_of(
      graph.endpoints.begin(), graph.endpoints.end(), [&](const GraphEndpoint & reader) {
        return !reader.publisher && reader.topic == output.topic &&
               reader.types.count(output.type) != 0 &&
               !(reader.here && easynav_nodes_.count(reader.node) != 0) &&
               !is_ignored_consumer(reader.node);
      });
    if (consumed) {
      report.consumed = output;
      break;
    }
  }
  return report;
}

// Relative to the namespace, so that it also works for an EasyNav in another one.
std::string RosGraphEvaluator::ignored_topics_entry(const std::string & topic) const
{
  return topic.compare(0, namespace_.size(), namespace_) == 0 ?
         topic.substr(namespace_.size()) : topic;
}

std::string RosGraphEvaluator::describe_unfed(const std::vector<Subscription> & unfed) const
{
  std::string text = "no publisher for:";
  std::vector<std::string> entries;
  for (const auto & sub : unfed) {
    text += "\n  " + sub.topic + " [" + short_type(sub.type) + "], needed by " + sub.node;
    entries.push_back("\"" + ignored_topics_entry(sub.topic) + "\"");
  }
  return text + "\n  if optional, add to " + get_plugin_name() + ".ignored_topics of " +
         namespace_ + get_component().name() + ": " + join(entries, ", ");
}

std::vector<std::string> RosGraphEvaluator::problems_of(
  const Topology & topology, const Report & report) const
{
  std::vector<std::string> problems;
  if (topology.velocity_outputs.empty()) {
    problems.push_back("no velocity output: system_node has no cmd_vel publisher");
  } else if (!report.consumed) {
    std::vector<std::string> outputs;
    for (const auto & output : topology.velocity_outputs) {
      outputs.push_back(output.topic + " [" + short_type(output.type) + "]");
    }
    problems.push_back(
      "no subscriber for velocity output " + join(outputs, ", ") +
      " (driver/simulator down, wrong topic, or use_cmd_vel_stamped mismatch?)");
  }
  // One clear cause for everybody that reads /clock, not an entry for each.
  std::vector<Subscription> unfed;
  bool no_clock = false;
  for (const auto & sub : report.unfed_subscriptions) {
    if (sub.type == kClockType) {
      no_clock = true;
    } else {
      unfed.push_back(sub);
    }
  }
  if (no_clock) {
    problems.push_back("use_sim_time is set but /clock is not published (simulator down?)");
  }
  if (!unfed.empty()) {
    problems.push_back(describe_unfed(unfed));
  }
  return problems;
}

void RosGraphEvaluator::update(NavState & nav_state)
{
  DiagnosticStatus status;
  status.name = get_plugin_name();
  status.hardware_id = "ros_graph";

  const auto now = std::chrono::steady_clock::now();
  if (active_) {
    look(now);
  }
  if (!graph_) {
    // Nothing is known: neither well nor badly wired.
    problem_since_.reset();
    status.level = DiagnosticStatus::WARN;
    status.message = !active_ ? "ROS graph topology not discovered yet (node not activated)" :
      failure_.empty() ? "ROS graph topology not discovered yet" :
      "ROS graph not seen: " + failure_;
    publish_diagnostic(nav_state, status);
    return;
  }
  if (!topology_) {
    topology_ = discover(*graph_);
  }

  const Report report = check(*topology_, *graph_);
  std::vector<std::string> problems = problems_of(*topology_, report);

  if (report.consumed) {
    add_value(status, "velocity_topic", report.consumed->topic);
    add_value(status, "velocity_type", stamping(report.consumed->type));
  }

  if (problems.empty()) {
    problem_since_.reset();
    status.level = DiagnosticStatus::OK;
    status.message = "velocity: " + report.consumed->topic + " [" +
      stamping(report.consumed->type) + "]";
    publish_diagnostic(nav_state, status);
    return;
  }

  // Details only when something is wrong.
  if (!graph_->unseen.empty()) {
    problems.push_back("(" + graph_->unseen + ")");
  }
  add_value(status, "unfed_subscriptions", std::to_string(report.unfed_subscriptions.size()));
  for (const auto & sub : report.unfed_subscriptions) {
    add_value(status, "unfed", sub.topic + " [" + sub.type + "] <- " + sub.node);
    add_value(status, "suggested_ignored_topic", ignored_topics_entry(sub.topic));
  }
  if (!topology_->missing_nodes.empty()) {
    add_value(status, "missing_nodes", join(topology_->missing_nodes, ", "));
  }

  if (!problem_since_) {
    problem_since_ = now;
  }
  const bool in_grace = seconds(now - activated_at_) < startup_grace_;
  const bool confirming = seconds(now - *problem_since_) < error_debounce_;
  status.level = in_grace || confirming ? DiagnosticStatus::WARN : DiagnosticStatus::ERROR;
  status.message = (in_grace ? "(startup grace) " : "") + join(problems, "\n");
  publish_diagnostic(nav_state, status);
}

}  // namespace easynav

#include <pluginlib/class_list_macros.hpp>  // NOLINT

PLUGINLIB_EXPORT_CLASS(
  easynav::RosGraphEvaluator, easynav_diagnostic_recovery::RecoveryEvaluatorBase)
