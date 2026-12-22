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

#include "easynav_diagnostic_recovery/DiagnosticRecoveryManager.hpp"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "easynav_common/InternalTopics.hpp"
#include "easynav_common/Time.hpp"
#include "easynav_core/VelocityCommand.hpp"

namespace easynav_diagnostic_recovery
{

namespace
{

// Room for what crosses the loops: taken once, when the manager is made.
constexpr std::size_t kTableRoom = 64 * 1024;
constexpr std::size_t kStatusRoom = 4 * 1024;
constexpr std::size_t kNoticeRoom = 2 * 1024;
constexpr std::size_t kNotices = 16;
constexpr std::size_t kSaid = 32;

// A plugin unloaded with its library still referenced by a loader crashes at exit: the
// loaders are kept for the life of the process.
void keep_libraries_loaded(std::shared_ptr<void> loader)
{
  static auto * const holder = new std::vector<std::shared_ptr<void>>();
  static std::mutex holder_mutex;
  std::lock_guard<std::mutex> lock(holder_mutex);
  holder->push_back(std::move(loader));
}

// What is between the loops has a name of its own in the process.
std::string instance_name(const std::string & plugin, const char * what)
{
  static std::atomic<std::uint64_t> next {1};
  return plugin + "." + what + "." + std::to_string(next++);
}

template<typename PluginT>
std::shared_ptr<PluginT> load_plugin(
  pluginlib::ClassLoader<PluginT> & loader, crom::Component & component,
  const std::string & kind, const std::string & name, const std::string & plugin)
{
  component.info("Loading %s %s [%s]", kind.c_str(), name.c_str(), plugin.c_str());
  std::shared_ptr<PluginT> instance;
  try {
    instance = loader.createSharedInstance(plugin);
  } catch (pluginlib::PluginlibException & ex) {
    throw std::runtime_error("Unable to load plugin easynav::" + kind + ": " + ex.what());
  }
  try {
    instance->initialize(component, name);
  } catch (const std::exception & e) {
    throw std::runtime_error("Unable to initialize [" + plugin + "]: " + e.what());
  }
  component.info("Loaded %s %s [%s]", kind.c_str(), name.c_str(), plugin.c_str());
  return instance;
}

}  // namespace

std::string to_text(const crom::easynav_interfaces::msg::RecoveryStatus & status)
{
  std::ostringstream ret;
  ret << "Control: " << status.control_owner;
  if (status.active_mitigation.empty()) {
    ret << ", no mitigation at work";
  } else {
    ret << ", mitigation [" << status.active_mitigation << "] at work for [" <<
      status.active_diagnostic << "] (#" << status.episode << ")";
  }
  ret << ", mission " << (status.mission_held ? "held" : "not held");
  if (!status.reconfigured_parameters.empty()) {
    ret << ", changed:";
    for (const auto & parameter : status.reconfigured_parameters) {
      ret << " " << parameter;
    }
  }
  return ret.str();
}

// ---------------------------------------------------------------------------------------
// What each loop reads

DiagnosticRecoveryManager::Inputs::Inputs(
  crom::Component & component, const std::vector<std::string> & perception_topics)
: robot_pose(component.connect_in<crom::nav_msgs::msg::Odometry>(
      "odometry/filtered", easynav::internal_input())),
  goals(component.connect_in<crom::nav_msgs::msg::Goals>("goals", easynav::internal_input())),
  path(component.connect_in<crom::nav_msgs::msg::Path>("plan", easynav::internal_input())),
  navigation(component.connect_in<crom::easynav_interfaces::msg::NavigationState>(
      "navigation_state", easynav::internal_input())),
  controller_command(component.connect_in<crom::geometry_msgs::msg::TwistStamped>(
      easynav::kControllerVelocityTopic, easynav::internal_input()))
{
  for (const auto & topic : perception_topics) {
    perception_readers.emplace_back(component, topic);
  }
}

void
DiagnosticRecoveryManager::Inputs::read(Situation & situation)
{
  situation.robot_pose = robot_pose.get();
  situation.goals = goals.get();
  situation.path = path.get();
  situation.navigation = navigation.get();
  situation.controller_command = controller_command.get();
  perceptions.clear();
  for (auto & reader : perception_readers) {
    const auto & read = reader.read();
    perceptions.insert(perceptions.end(), read.begin(), read.end());
  }
  situation.perceptions = &perceptions;
}

// ---------------------------------------------------------------------------------------
// What a plugin can do from each loop

class DiagnosticRecoveryManager::Deciding : public Actions
{
public:
  explicit Deciding(DiagnosticRecoveryManager & manager)
  : manager_(manager) {}

  void say(const DiagnosticStatus & status) override
  {
    manager_.said_->report(status);
    manager_.table_changed_ = manager_.table_.set(status) || manager_.table_changed_;
  }

  void command_velocity(const crom::geometry_msgs::msg::TwistStamped &) override
  {
    throw std::logic_error(
            "only a mitigation that requires control commands the robot (requires_control())");
  }

  void override_velocity(const crom::geometry_msgs::msg::TwistStamped &) override
  {
    throw std::logic_error("only a safety reflex overrides the velocity command");
  }

  void report(
    crom::Time now, std::uint8_t level, const std::string & name,
    const std::string & text) override
  {
    manager_.log(level, text);
    Log entry;
    entry.stamp = easynav::to_stamp(now);
    entry.level = level;
    entry.name = name;
    entry.msg = text;
    manager_.mitigation_out_->set(entry);
  }

  void cancel_mission() override {manager_.cancel_requested_ = true;}

  void shutdown(const std::string & reason) override
  {
    if (!manager_.shutdown_reason_) {
      manager_.shutdown_reason_ = reason;
    }
  }

private:
  DiagnosticRecoveryManager & manager_;
};

class DiagnosticRecoveryManager::RealTime : public Actions
{
public:
  explicit RealTime(DiagnosticRecoveryManager & manager)
  : manager_(manager) {}

  void say(const DiagnosticStatus & status) override
  {
    send(*manager_.said_sender_, status, "a diagnostic");
  }

  void command_velocity(const crom::geometry_msgs::msg::TwistStamped & cmd) override
  {
    manager_.command_velocity(cmd);
    manager_.takeover_command_ = cmd;
  }

  void override_velocity(const crom::geometry_msgs::msg::TwistStamped & cmd) override
  {
    manager_.override_velocity(cmd);
  }

  void report(
    crom::Time now, std::uint8_t level, const std::string & name,
    const std::string & text) override
  {
    // Written by the other loop: the log and "mitigation" are no work for this one.
    Log entry;
    entry.stamp = easynav::to_stamp(now);
    entry.level = level;
    entry.name = name;
    entry.msg = text;
    send(*manager_.report_sender_, entry, "a report");
  }

  void cancel_mission() override
  {
    Notice notice;
    notice.kind = Notice::CANCEL_MISSION;
    send(*manager_.notice_sender_, notice, "a request to cancel the mission");
  }

  void shutdown(const std::string & reason) override
  {
    Notice notice;
    notice.kind = Notice::SHUTDOWN;
    notice.text = reason;
    send(*manager_.notice_sender_, notice, "a request to shut down");
  }

private:
  template<typename T>
  void send(crom::MailboxSender<T> & sender, const T & message, const char * what)
  {
    bool sent = false;
    try {
      sent = sender.send(message);
    } catch (const crom::Error &) {
      // Too large for its place: lost, and said below.
    }
    if (!sent && manager_.rt_rarely_()) {
      manager_.get_component().error(
        "The real-time loop of the recovery system could not hand over %s: lost", what);
    }
  }

  DiagnosticRecoveryManager & manager_;
};

// ---------------------------------------------------------------------------------------

DiagnosticRecoveryManager::DiagnosticRecoveryManager() = default;

DiagnosticRecoveryManager::~DiagnosticRecoveryManager()
{
  // Plugins go before their loaders, and the loaders are never unloaded.
  active_mitigation_.reset();
  running_mitigation_.reset();
  mitigations_.clear();
  evaluators_.clear();
  safety_reflexes_.clear();
  keep_libraries_loaded(std::shared_ptr<void>(std::move(safety_reflex_loader_)));
  keep_libraries_loaded(std::shared_ptr<void>(std::move(evaluator_loader_)));
  keep_libraries_loaded(std::shared_ptr<void>(std::move(mitigation_loader_)));
}

void
DiagnosticRecoveryManager::on_initialize()
{
  auto & component = get_component();
  safety_reflex_loader_ = std::make_unique<pluginlib::ClassLoader<SafetyReflexBase>>(
    "easynav_diagnostic_recovery", "easynav_diagnostic_recovery::SafetyReflexBase");
  evaluator_loader_ = std::make_unique<pluginlib::ClassLoader<RecoveryEvaluatorBase>>(
    "easynav_diagnostic_recovery", "easynav_diagnostic_recovery::RecoveryEvaluatorBase");
  mitigation_loader_ = std::make_unique<pluginlib::ClassLoader<RecoveryMitigationBase>>(
    "easynav_diagnostic_recovery", "easynav_diagnostic_recovery::RecoveryMitigationBase");

  const double command_max_age = parameter("command_max_age", 0.5);
  if (!std::isfinite(command_max_age) || command_max_age <= 0.0) {
    throw std::runtime_error(
            "Invalid parameter: " + get_plugin_name() + ".command_max_age = " +
            std::to_string(command_max_age) + " (> 0)");
  }
  command_max_age_ = crom::Duration::from_seconds(command_max_age);
  const auto perception_topics = parameter(
    "perception_topics", std::vector<std::string>{easynav::kPointPerceptionsTopic});

  // Between the loops.
  const auto & name = get_plugin_name();
  order_.emplace(instance_name(name, "order"), Status{}, kStatusRoom);
  table_for_rt_.emplace(instance_name(name, "diagnostics"), DiagnosticArray{}, kTableRoom);
  notices_.emplace(instance_name(name, "notices"), kNotices, Notice{}, kNoticeRoom);
  reports_.emplace(instance_name(name, "reports"), kSaid, Log{}, kNoticeRoom);
  said_in_rt_.emplace(instance_name(name, "said"), kSaid, DiagnosticStatus{}, kNoticeRoom);

  // The loop that decides.
  deciding_ = std::make_unique<Deciding>(*this);
  inputs_.emplace(component, perception_topics);
  diagnostics_in_.emplace(component.connect_in<DiagnosticArray>(easynav::kDiagnosticsTopic));
  said_.emplace(component);
  order_writer_.emplace(order_->writer());
  table_writer_.emplace(table_for_rt_->writer());
  notice_receiver_.emplace(notices_->receiver());
  report_receiver_.emplace(reports_->receiver());
  said_receiver_.emplace(said_in_rt_->receiver());
  status_out_.emplace(component.connect_out<Status>(kRecoveryStatusTopic));
  status_view_.emplace(component, kRecoveryStatusTopic);
  crom::Options kept;
  kept.history = 32;  // Every report reaches who reads, not only the last one.
  mitigation_out_.emplace(component.connect_out<Log>(kMitigationTopic, kept));
  status_ = Status{};
  status_.control_owner = kControllerOwner;

  // The real-time loop.
  real_time_ = std::make_unique<RealTime>(*this);
  rt_inputs_.emplace(component, perception_topics);
  order_reader_.emplace(order_->reader());
  table_reader_.emplace(table_for_rt_->reader());
  notice_sender_.emplace(notices_->sender());
  report_sender_.emplace(reports_->sender());
  said_sender_.emplace(said_in_rt_->sender());

  load_reflexes();
  load_evaluators();
  load_mitigations();
}

void
DiagnosticRecoveryManager::load_reflexes()
{
  const auto prefix = get_plugin_name() + ".";
  for (const auto & type : parameter("safety_reflex_types", std::vector<std::string>{})) {
    const std::string plugin =
      get_component().param(prefix + type + ".plugin", std::string()).get();
    safety_reflexes_.push_back(
      load_plugin(*safety_reflex_loader_, get_component(), "SafetyReflexBase", prefix + type,
      plugin));
  }
}

void
DiagnosticRecoveryManager::load_evaluators()
{
  const auto prefix = get_plugin_name() + ".";
  for (const auto & type : parameter("evaluator_types", std::vector<std::string>{})) {
    const std::string plugin =
      get_component().param(prefix + type + ".plugin", std::string()).get();
    evaluators_.push_back(
      load_plugin(*evaluator_loader_, get_component(), "RecoveryEvaluatorBase", prefix + type,
      plugin));
  }
}

void
DiagnosticRecoveryManager::load_mitigations()
{
  const auto prefix = get_plugin_name() + ".";
  std::vector<std::pair<std::int64_t, std::shared_ptr<RecoveryMitigationBase>>> loaded;
  for (const auto & type : parameter("mitigation_types", std::vector<std::string>{})) {
    const std::string plugin =
      get_component().param(prefix + type + ".plugin", std::string()).get();
    const std::int64_t priority =
      get_component().param(prefix + type + ".priority", std::int64_t {100}).get();
    loaded.emplace_back(
      priority,
      load_plugin(*mitigation_loader_, get_component(), "RecoveryMitigationBase", prefix + type,
      plugin));
    get_component().info(
      "Mitigation %s has priority %d", type.c_str(), static_cast<int>(priority));
  }
  // Lower first; those with the same priority, in the order of "mitigation_types".
  std::stable_sort(
    loaded.begin(), loaded.end(), [](const auto & a, const auto & b) {return a.first < b.first;});
  for (auto & [priority, mitigation] : loaded) {
    mitigations_.push_back(mitigation);
  }
}

void
DiagnosticRecoveryManager::on_activate()
{
  for (auto & evaluator : evaluators_) {
    evaluator->restart_schedule();  // The time it was not active is not slowness.
    evaluator->on_activate();
  }
}

void
DiagnosticRecoveryManager::on_deactivate()
{
  for (auto & evaluator : evaluators_) {
    evaluator->on_deactivate();
  }
}

// ---------------------------------------------------------------------------------------
// The loop that decides

void
DiagnosticRecoveryManager::log(std::uint8_t level, const std::string & text)
{
  auto & component = get_component();
  switch (level) {
    case Log::DEBUG: component.debug(text); break;
    case Log::WARN: component.warn(text); break;
    case Log::ERROR: component.error(text); break;
    case Log::FATAL: component.fatal(text); break;
    case Log::INFO:
    default: component.info(text); break;
  }
}

void
DiagnosticRecoveryManager::hear_the_real_time_loop()
{
  // What reflexes said: theirs are diagnostics of this manager as the evaluators' are.
  said_receiver_->drain(
    [this](const DiagnosticStatus & status) {
      said_->report(status);
      table_changed_ = table_.set(status) || table_changed_;
    });
  // What mitigations told people while they commanded the robot.
  report_receiver_->drain(
    [this](const Log & entry) {
      log(entry.level, entry.msg);
      mitigation_out_->set(entry);
    });
}

void
DiagnosticRecoveryManager::end_active_mitigation(bool failed, Situation & situation)
{
  if (!active_mitigation_) {return;}
  if (failed) {
    excluded_mitigations_[status_.active_diagnostic].insert(
      active_mitigation_->get_plugin_name());
  }
  if (!active_mitigation_->requires_control()) {
    active_mitigation_->internal_stop(situation);
  }
  active_mitigation_.reset();
  status_.active_mitigation.clear();
  status_.active_diagnostic.clear();
  status_.control_owner = kControllerOwner;
}

void
DiagnosticRecoveryManager::try_select_mitigation(Situation & situation)
{
  for (const auto & status : table_.all()) {
    if (status.level == DiagnosticStatus::OK) {
      // Resolved: whatever failed on it gets another chance if it comes back.
      excluded_mitigations_.erase(status.name);
      if (names_with_mitigation_history_.erase(status.name) > 0) {
        publish_mitigation_resolved(situation.now, status.name);
      }
      continue;
    }

    const auto & excluded = excluded_mitigations_[status.name];
    for (auto & mitigation : mitigations_) {
      if (!mitigation->can_handle(status)) {
        continue;
      }
      if (excluded.count(mitigation->get_plugin_name()) > 0) {
        continue;  // It failed on this diagnostic, which was not OK since.
      }

      get_component().info(
        "Selecting mitigation [%s] for diagnostic [%s]: %s", mitigation->get_plugin_name().c_str(),
        status.name.c_str(), status.message.c_str());
      active_mitigation_ = mitigation;
      status_.active_mitigation = mitigation->get_plugin_name();
      status_.active_diagnostic = status.name;
      status_.episode += 1;
      names_with_mitigation_history_.insert(status.name);
      if (mitigation->requires_control()) {
        // The real-time loop starts it when it is told: it is who commands the robot.
        status_.control_owner = std::string("recovery:") + mitigation->get_plugin_name();
      } else {
        mitigation->internal_start(situation);
      }
      return;
    }
  }
}

void
DiagnosticRecoveryManager::handle_system_requests()
{
  if (cancel_requested_) {
    std::string reason;
    for (const auto & status : table_.all()) {
      if (status.level >= DiagnosticStatus::ERROR) {
        if (!reason.empty()) {reason += "; ";}
        reason += status.name + " (" + status.message + ")";
      }
    }
    if (reason.empty()) {reason = "mission cancelled by recovery escalation";}
    abort_mission(reason);
    cancel_requested_ = false;
  }

  if (!shutdown_requested_ && shutdown_reason_) {
    shutdown_requested_ = true;
    request_shutdown(shutdown_reason_->empty() ? "unrecoverable diagnostic" : *shutdown_reason_);
  }
}

void
DiagnosticRecoveryManager::update_mission_hold()
{
  // Held while a mitigation works and while any diagnostic is an error: the robot pose may
  // not be trustworthy enough to take a goal as reached.
  const bool hold = static_cast<bool>(active_mitigation_) || table_.any_error();
  if (hold != status_.mission_held || first_hold_update_) {
    hold_mission_progress(hold);
    status_.mission_held = hold;
    first_hold_update_ = false;
  }
}

void
DiagnosticRecoveryManager::publish_mitigation_resolved(crom::Time now, const std::string & name)
{
  // Level DEBUG, which no report has: who shows the reports clears them with it.
  Log entry;
  entry.stamp = easynav::to_stamp(now);
  entry.level = Log::DEBUG;
  entry.name = get_component().name();
  entry.msg = name + " resolved: mitigation finished";
  mitigation_out_->set(entry);
}

void
DiagnosticRecoveryManager::tell(crom::Time now)
{
  said_->publish(now);

  if (table_changed_) {
    table_changed_ = false;
    auto & array = table_writer_->write();
    array.status = table_.all();
    try {
      table_writer_->publish();
    } catch (const crom::Error & e) {
      if (rarely_()) {
        get_component().error(
          "The diagnostics do not fit where the real-time loop reads them (%s): it goes on "
          "with the ones it had", e.what());
      }
    }
  }

  if (!told_ || !(told_->control_owner == status_.control_owner &&
    told_->active_mitigation == status_.active_mitigation &&
    told_->active_diagnostic == status_.active_diagnostic &&
    told_->episode == status_.episode && told_->mission_held == status_.mission_held &&
    told_->reconfigured_parameters == status_.reconfigured_parameters))
  {
    status_.header.stamp = easynav::to_stamp(now);
    order_writer_->write() = status_;
    order_writer_->publish();
    status_out_->set(status_);
    told_ = status_;
  }
  status_view_->show(
    [this](bool) {return std::optional<std::string>(to_text(status_));});
}

void
DiagnosticRecoveryManager::update(crom::Cycle & cycle)
{
  Situation situation;
  situation.now = cycle.now();
  situation.cycle = &cycle;
  situation.command_max_age = command_max_age_;
  situation.diagnostics = &table_;
  situation.tf = &get_tf();
  situation.actions = deciding_.get();
  inputs_->read(situation);

  // What the rest of EasyNav said since the last cycle, each writer its own.
  diagnostics_in_->drain(
    [this](const DiagnosticArray & array, const crom::SampleInfo &) {
      table_changed_ = table_.merge(array) || table_changed_;
    });
  hear_the_real_time_loop();

  // How the mitigation that commanded the robot ended, and what it asked for.
  bool was_active = static_cast<bool>(active_mitigation_);
  notice_receiver_->drain(
    [&](const Notice & notice) {
      switch (notice.kind) {
        case Notice::MITIGATION_ENDED:
          if (active_mitigation_ && notice.episode == status_.episode) {
            end_active_mitigation(notice.result == Notice::FAILED, situation);
          }
          break;
        case Notice::CANCEL_MISSION:
          cancel_requested_ = true;
          break;
        case Notice::SHUTDOWN:
          if (!shutdown_reason_) {shutdown_reason_ = notice.text;}
          break;
        default:
          break;
      }
    });
  situation.control_owner = status_.control_owner;

  for (auto & evaluator : evaluators_) {
    evaluator->internal_update(cycle, situation);
  }

  if (active_mitigation_) {
    // One that commands the robot is run by the real-time loop, which tells how it ended.
    if (!active_mitigation_->requires_control()) {
      const RecoveryStatus result = active_mitigation_->internal_cycle(situation);
      if (result != RecoveryStatus::RUNNING) {
        end_active_mitigation(result == RecoveryStatus::FAILED, situation);
      }
    }
  } else if (!was_active) {
    // Never in a cycle in which a mitigation was at work.
    try_select_mitigation(situation);
  }

  handle_system_requests();
  update_mission_hold();
  // What the system changed at the request of a recovery system, until it is restored.
  status_.reconfigured_parameters = get_reconfigured_parameters();
  tell(situation.now);
}

// ---------------------------------------------------------------------------------------
// The real-time loop

void
DiagnosticRecoveryManager::send_pending_end()
{
  if (!pending_end_) {return;}
  bool sent = false;
  try {
    sent = notice_sender_->send(*pending_end_);
  } catch (const crom::Error &) {
  }
  if (sent) {
    pending_end_.reset();
  } else if (rt_rarely_()) {
    // Tried again in the next cycle: the other loop waits for it.
    get_component().error(
      "The real-time loop of the recovery system could not tell how a mitigation ended yet");
  }
}

bool
DiagnosticRecoveryManager::update_rt(crom::Cycle & cycle)
{
  takeover_command_.reset();

  Situation situation;
  situation.now = cycle.now();
  situation.cycle = &cycle;
  situation.command_max_age = command_max_age_;
  situation.tf = &get_rt_tf();
  situation.actions = real_time_.get();
  rt_inputs_->read(situation);

  // The diagnostics, as the loop that decides last gave them.
  if (const auto * table = table_reader_->get()) {
    if (table_reader_->seq() != rt_table_seq_) {
      rt_table_seq_ = table_reader_->seq();
      rt_table_.clear();
      rt_table_.merge(*table);
    }
  }
  situation.diagnostics = &rt_table_;

  // A mitigation that commands the robot was selected: started here, where it runs.
  const Status * order = order_reader_->get();
  if (order != nullptr && order->episode != seen_episode_) {
    seen_episode_ = order->episode;
    for (auto & mitigation : mitigations_) {
      if (mitigation->requires_control() &&
        mitigation->get_plugin_name() == order->active_mitigation)
      {
        running_mitigation_ = mitigation;
        running_episode_ = order->episode;
        situation.control_owner = std::string("recovery:") + mitigation->get_plugin_name();
        mitigation->internal_start(situation);
        break;
      }
    }
  }

  bool commanded = false;
  if (running_mitigation_) {
    situation.control_owner =
      std::string("recovery:") + running_mitigation_->get_plugin_name();
    const RecoveryStatus result = running_mitigation_->internal_cycle(situation);
    if (result != RecoveryStatus::RUNNING) {
      running_mitigation_->internal_stop(situation);
      running_mitigation_.reset();
      Notice notice;
      notice.kind = Notice::MITIGATION_ENDED;
      notice.episode = running_episode_;
      notice.result = result == RecoveryStatus::FAILED ? Notice::FAILED : Notice::SUCCEEDED;
      pending_end_ = notice;
      situation.control_owner = kControllerOwner;
    }
    commanded = true;
  }
  send_pending_end();

  // Reflexes run in every cycle, whoever commands the robot: they see what a mitigation
  // just commanded, or else what the controller does.
  if (takeover_command_) {
    situation.takeover_command = &*takeover_command_;
  }
  for (auto & reflex : safety_reflexes_) {
    if (reflex->internal_check_and_mitigate(situation)) {
      commanded = true;
    }
  }
  return commanded;
}

}  // namespace easynav_diagnostic_recovery

#include <pluginlib/class_list_macros.hpp>  // NOLINT

PLUGINLIB_EXPORT_CLASS(
  easynav_diagnostic_recovery::DiagnosticRecoveryManager,
  easynav::RecoveryManagerBase)
