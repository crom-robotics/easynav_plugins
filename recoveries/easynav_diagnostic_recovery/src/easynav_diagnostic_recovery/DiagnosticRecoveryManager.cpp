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
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "easynav_common/Time.hpp"

namespace easynav_diagnostic_recovery
{

namespace
{

// "control_owner" while the mitigation <name> commands: "recovery:<name>".
const char kRecoveryOwner[] = "recovery:";

// A plugin unloaded with its library still referenced by a loader crashes at exit: the
// loaders are kept for the life of the process.
void keep_libraries_loaded(std::shared_ptr<void> loader)
{
  static auto * const holder = new std::vector<std::shared_ptr<void>>();
  static std::mutex holder_mutex;
  std::lock_guard<std::mutex> lock(holder_mutex);
  holder->push_back(std::move(loader));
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

// What a diagnostic is called for people: its name, or its key if it has none.
const std::string & name_of(const DiagnosticEntry & entry)
{
  return entry.status->name.empty() ? *entry.key : entry.status->name;
}

std::string to_text(const DiagnosticStatus & status)
{
  std::ostringstream ret;
  switch (status.level) {
    case DiagnosticStatus::OK: ret << "OK"; break;
    case DiagnosticStatus::WARN: ret << "WARN"; break;
    case DiagnosticStatus::ERROR: ret << "ERROR"; break;
    case DiagnosticStatus::STALE: ret << "STALE"; break;
    default: ret << "UNKNOWN(" << static_cast<int>(status.level) << ")"; break;
  }
  ret << " [" << status.name << "]";
  if (!status.hardware_id.empty()) {
    ret << " (" << status.hardware_id << ")";
  }
  ret << ": " << status.message;
  if (!status.values.empty()) {
    ret << " {";
    for (std::size_t i = 0; i < status.values.size(); ++i) {
      ret << (i > 0 ? ", " : "") << status.values[i].key << "=" << status.values[i].value;
    }
    ret << "}";
  }
  return ret.str();
}

// How the keys of the recovery system are shown by NavState::debug_string().
void register_printers()
{
  easynav::NavState::register_printer<DiagnosticStatus>(
    [](const DiagnosticStatus & status) {return to_text(status);});
  easynav::NavState::register_printer<ActiveMitigation>(
    [](const ActiveMitigation & active) {return to_text(active);});
  easynav::NavState::register_printer<MitigationEnd>(
    [](const MitigationEnd & end) {
      return "#" + std::to_string(end.episode) + (end.failed ? " failed" : " succeeded");
    });
  easynav::NavState::register_printer<MitigationReport>(
    [](const MitigationReport & report) {
      return "#" + std::to_string(report.seq) + " [" + report.log.name + "] " + report.log.msg;
    });
}

}  // namespace

std::string to_text(const ActiveMitigation & active)
{
  if (active.mitigation.empty()) {
    return "no mitigation at work";
  }
  std::ostringstream ret;
  ret << "mitigation [" << active.mitigation << "] at work for [" << active.diagnostic <<
    "] (#" << active.episode << ")";
  if (active.requires_control) {
    ret << ", commanding the robot";
  }
  return ret.str();
}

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

  register_printers();

  said_.emplace(component);
  crom::Options kept;
  kept.history = 32;  // Whoever reads gets the last ones, not only the latest.
  mitigation_out_.emplace(component.connect_out<Log>(kMitigationTopic, kept));
  active_ = ActiveMitigation{};
  active_.instance = instance_id_;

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
    own_diagnostics_.push_back(keys::kDiagnostics + "." + prefix + type);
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
    own_diagnostics_.push_back(keys::kDiagnostics + "." + prefix + type);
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
DiagnosticRecoveryManager::reset_shared_state_on_first_cycle(easynav::NavState & nav_state)
{
  if (!first_cycle_) {
    return;
  }
  first_cycle_ = false;

  // Another manager worked on this state before (EasyNav was configured again): what it
  // left is of plugins that are gone.
  const bool replaces_another = nav_state.has(keys::kManagerInstance) &&
    nav_state.get<std::uint64_t>(keys::kManagerInstance) != instance_id_;
  nav_state.set(keys::kManagerInstance, instance_id_);
  if (replaces_another || !nav_state.has(keys::kControlOwner)) {
    nav_state.set(keys::kControlOwner, kControllerOwner);
  }
  nav_state.set(keys::kActiveMitigation, active_);
  if (!replaces_another) {
    return;
  }

  // The diagnostics of the plugins of the manager before are not errors any more. Those of
  // the rest of EasyNav stay, and so does the group: its members are added once. Evaluators
  // write theirs again in this cycle, and safety reflexes when they see theirs changed.
  const std::string own = keys::kDiagnostics + "." + get_plugin_name() + ".";
  for (const std::string & key : nav_state.get_group_keys(keys::kDiagnostics)) {
    if (key.rfind(own, 0) != 0 || !nav_state.has(key)) {continue;}
    DiagnosticStatus status = nav_state.get<DiagnosticStatus>(key);
    if (status.level == DiagnosticStatus::OK) {continue;}
    status.level = DiagnosticStatus::OK;
    status.message = "cleared: the recovery system started again";
    status.values.clear();
    nav_state.set(key, status);
  }
  // What a mitigation of the manager before told was already told.
  if (nav_state.has(keys::kPendingReport)) {
    last_published_report_seq_ = nav_state.get<MitigationReport>(keys::kPendingReport).seq;
  }
}

void
DiagnosticRecoveryManager::hear_the_real_time_loop(easynav::NavState & nav_state)
{
  // How the mitigation that commands the robot ended. The latest value, told apart by its
  // episode: heard once, and never taken for the end of another.
  if (!active_mitigation_ || !active_mitigation_->requires_control() ||
    !nav_state.has(keys::kMitigationEnded))
  {
    return;
  }
  const auto & ended = nav_state.get<MitigationEnd>(keys::kMitigationEnded);
  if (ended.instance == instance_id_ && ended.episode == active_.episode) {
    end_active_mitigation(ended.failed, nav_state);
  }
}

void
DiagnosticRecoveryManager::end_active_mitigation(bool failed, easynav::NavState & nav_state)
{
  if (!active_mitigation_) {return;}
  if (failed) {
    excluded_mitigations_[active_diagnostic_key_].insert(active_mitigation_->get_plugin_name());
  }
  // One that commands the robot was stopped where it ran: in the real-time loop.
  if (!active_mitigation_->requires_control()) {
    active_mitigation_->internal_stop(nav_state);
    publish_mitigation_log(nav_state);
  }
  active_mitigation_.reset();
  active_diagnostic_key_.clear();
  active_.mitigation.clear();
  active_.diagnostic.clear();
  active_.requires_control = false;
  nav_state.set(keys::kActiveMitigation, active_);
}

void
DiagnosticRecoveryManager::try_select_mitigation(easynav::NavState & nav_state)
{
  for (const DiagnosticEntry & entry : diagnostics_.read(nav_state).entries()) {
    const std::string & key = *entry.key;
    const DiagnosticStatus & status = *entry.status;
    if (status.level == DiagnosticStatus::OK) {
      // Resolved: whatever failed on it gets another chance if it comes back.
      excluded_mitigations_.erase(key);
      if (keys_with_mitigation_history_.erase(key) > 0) {
        publish_mitigation_resolved(name_of(entry));
      }
      continue;
    }

    const auto & excluded = excluded_mitigations_[key];
    for (auto & mitigation : mitigations_) {
      if (!mitigation->can_handle(status)) {
        continue;
      }
      if (excluded.count(mitigation->get_plugin_name()) > 0) {
        continue;  // It failed on this diagnostic, which was not OK since.
      }

      get_component().info(
        "Selecting mitigation [%s] for diagnostic [%s]: %s", mitigation->get_plugin_name().c_str(),
        name_of(entry).c_str(), status.message.c_str());
      active_mitigation_ = mitigation;
      active_diagnostic_key_ = key;
      active_.mitigation = mitigation->get_plugin_name();
      active_.diagnostic = name_of(entry);
      active_.requires_control = mitigation->requires_control();
      active_.episode += 1;
      keys_with_mitigation_history_.insert(key);
      if (active_.requires_control) {
        // Who commands first, then the order: the real-time loop, which starts it and gives
        // the control back when it ends, never does so before this is written.
        nav_state.set(keys::kControlOwner, kRecoveryOwner + active_.mitigation);
      } else {
        mitigation->internal_start(nav_state);
        publish_mitigation_log(nav_state);
      }
      nav_state.set(keys::kActiveMitigation, active_);
      return;
    }
  }
}

void
DiagnosticRecoveryManager::handle_system_requests(easynav::NavState & nav_state)
{
  // A mitigation asked for the mission to be aborted.
  if (nav_state.has(keys::kMissionCancelRequested) &&
    nav_state.get<bool>(keys::kMissionCancelRequested))
  {
    std::string reason;
    for (const DiagnosticEntry & entry : diagnostics_.read(nav_state).entries()) {
      if (entry.status->level >= DiagnosticStatus::ERROR) {
        if (!reason.empty()) {reason += "; ";}
        reason += name_of(entry) + " (" + entry.status->message + ")";
      }
    }
    if (reason.empty()) {reason = "mission cancelled by recovery escalation";}
    abort_mission(reason);
    nav_state.set(keys::kMissionCancelRequested, false);
  }

  // A mitigation asked for EasyNav to terminate: asked of the system once.
  if (!shutdown_requested_ && nav_state.has(keys::kSystemShutdownRequested) &&
    nav_state.get<bool>(keys::kSystemShutdownRequested))
  {
    shutdown_requested_ = true;
    const std::string reason = nav_state.has(keys::kSystemShutdownReason) ?
      nav_state.get<std::string>(keys::kSystemShutdownReason) : std::string();
    request_shutdown(reason.empty() ? "unrecoverable diagnostic" : reason);
  }
}

void
DiagnosticRecoveryManager::update_mission_hold(easynav::NavState & nav_state)
{
  // Held while a mitigation works and while any diagnostic is an error: the robot pose may
  // not be trustworthy enough to take a goal as reached.
  const bool hold =
    static_cast<bool>(active_mitigation_) || diagnostics_.read(nav_state).any_error();
  if (hold != mission_held_ || first_hold_update_) {
    hold_mission_progress(hold);
    mission_held_ = hold;
    first_hold_update_ = false;
  }
}

void
DiagnosticRecoveryManager::publish_diagnostics(easynav::NavState & nav_state)
{
  // Those of its own plugins: each part of EasyNav says its own on "diagnostics".
  for (const std::string & key : own_diagnostics_) {
    if (nav_state.has(key)) {
      said_->report(nav_state.get<DiagnosticStatus>(key));
    }
  }
  said_->publish(cycle_now());
}

void
DiagnosticRecoveryManager::publish_mitigation_log(easynav::NavState & nav_state)
{
  if (!nav_state.has(keys::kPendingReport)) {
    return;
  }
  // One slot, not a queue: its number tells a new report from the one already published.
  const auto & report = nav_state.get<MitigationReport>(keys::kPendingReport);
  if (report.seq == last_published_report_seq_) {
    return;
  }
  last_published_report_seq_ = report.seq;
  mitigation_out_->set(report.log);
}

void
DiagnosticRecoveryManager::publish_mitigation_resolved(const std::string & name)
{
  // Level DEBUG, which no report has: who shows the reports clears them with it.
  Log entry;
  entry.stamp = easynav::to_stamp(cycle_now());
  entry.level = Log::DEBUG;
  entry.name = get_component().name();
  entry.msg = name + " resolved: mitigation finished";
  mitigation_out_->set(entry);
}

void
DiagnosticRecoveryManager::update(easynav::NavState & nav_state)
{
  reset_shared_state_on_first_cycle(nav_state);

  const bool was_active = static_cast<bool>(active_mitigation_);
  hear_the_real_time_loop(nav_state);

  for (auto & evaluator : evaluators_) {
    evaluator->internal_update(nav_state);
  }

  if (active_mitigation_) {
    // One that commands the robot is run by the real-time loop, which tells how it ended.
    if (!active_mitigation_->requires_control()) {
      const RecoveryStatus result = active_mitigation_->internal_cycle(nav_state);
      publish_mitigation_log(nav_state);
      if (result != RecoveryStatus::RUNNING) {
        end_active_mitigation(result == RecoveryStatus::FAILED, nav_state);
      }
    }
  } else if (!was_active) {
    // Never in a cycle in which a mitigation was at work: its diagnostic may not have been
    // evaluated again yet.
    try_select_mitigation(nav_state);
  }

  handle_system_requests(nav_state);
  update_mission_hold(nav_state);
  publish_diagnostics(nav_state);
  publish_mitigation_log(nav_state);
}

// ---------------------------------------------------------------------------------------
// The real-time loop

bool
DiagnosticRecoveryManager::update_rt(easynav::NavState & nav_state)
{
  // A mitigation that commands the robot was selected: started here, where it runs. An
  // order is acted on once (its episode), and only that of this manager.
  if (nav_state.has(keys::kActiveMitigation)) {
    const auto & order = nav_state.get<ActiveMitigation>(keys::kActiveMitigation);
    if (order.instance == instance_id_ && order.episode != seen_episode_) {
      seen_episode_ = order.episode;
      if (order.requires_control) {
        for (auto & mitigation : mitigations_) {
          if (mitigation->requires_control() &&
            mitigation->get_plugin_name() == order.mitigation)
          {
            running_mitigation_ = mitigation;
            running_episode_ = order.episode;
            mitigation->internal_start(nav_state);
            break;
          }
        }
      }
    }
  }

  bool commanded = false;
  if (running_mitigation_) {
    const RecoveryStatus result = running_mitigation_->internal_cycle(nav_state);
    if (result != RecoveryStatus::RUNNING) {
      running_mitigation_->internal_stop(nav_state);
      running_mitigation_.reset();
      // The control back first, then how it ended: the loop that decides writes
      // "control_owner" again only after it heard this.
      nav_state.set(keys::kControlOwner, kControllerOwner);
      nav_state.set(
        keys::kMitigationEnded,
        MitigationEnd{instance_id_, running_episode_, result == RecoveryStatus::FAILED});
    }
    commanded = true;
  }

  // Reflexes run in every cycle, whoever commands the robot: they see what a mitigation
  // just proposed, or else what the controller did.
  for (auto & reflex : safety_reflexes_) {
    if (reflex->internal_check_and_mitigate(nav_state)) {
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
