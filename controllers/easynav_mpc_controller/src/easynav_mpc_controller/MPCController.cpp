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

/// \file
/// \brief Implementation of the MPCController class.

#include "easynav_mpc_controller/MPCController.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

#include "crom/nav_msgs/msg/odometry.hpp"

#include "easynav_common/TFInfo.hpp"
#include "easynav_common/Time.hpp"
#include "easynav_common/Transforms.hpp"
#include "easynav_sensors/types/PointPerception.hpp"
#include "easynav_system/GoalManager.hpp"

namespace easynav
{

namespace
{

// This plugin's deprecated names of the robot limits.
const LegacyRobotLimitNames kLegacyLimits {
  "max_linear_velocity", "", "max_angular_velocity", "", "", "", ""};

// Keys of the navigation state: made once, the real-time cycle makes no string.
const std::string kPathKey {"path"};  // NOLINT(runtime/string)
const std::string kRobotPoseKey {"robot_pose"};  // NOLINT(runtime/string)
const std::string kNavigationStateKey {"navigation_state"};  // NOLINT(runtime/string)
const std::string kPositionToleranceKey {"goal_tolerance.position"};  // NOLINT(runtime/string)
const std::string kYawToleranceKey {"goal_tolerance.yaw"};  // NOLINT(runtime/string)
const std::string kCmdVelKey {"cmd_vel"};  // NOLINT(runtime/string)

// Bytes of a pose of a published path, with room for a long frame name.
constexpr std::size_t kPoseBytes = 192;
constexpr std::int64_t kMaxObstaclesCapacity = 1024 * 1024 * 1024;

const char * status_name(mpc::QPStatus status)
{
  switch (status) {
    case mpc::QPStatus::Solved: return "solved";
    case mpc::QPStatus::Inaccurate: return "inaccurate";
    case mpc::QPStatus::Infeasible: return "infeasible";
    default: return "failed";
  }
}

bool same_limits(const RobotLimits & a, const RobotLimits & b)
{
  return a.max_linear_vel == b.max_linear_vel && a.min_linear_vel == b.min_linear_vel &&
         a.max_angular_vel == b.max_angular_vel && a.max_linear_acc == b.max_linear_acc &&
         a.max_linear_decel == b.max_linear_decel && a.max_angular_acc == b.max_angular_acc &&
         a.max_angular_decel == b.max_angular_decel && a.max_lateral_vel == b.max_lateral_vel &&
         a.max_lateral_acc == b.max_lateral_acc && a.max_lateral_decel == b.max_lateral_decel &&
         a.max_vertical_vel == b.max_vertical_vel && a.max_vertical_acc == b.max_vertical_acc &&
         a.max_vertical_decel == b.max_vertical_decel &&
         a.min_turning_radius == b.min_turning_radius;
}

}  // namespace

void
MPCController::on_initialize()
{
  const auto & plugin_name = get_plugin_name();
  auto & component = get_component();
  auto param = [this](const std::string & name, auto & value) {
      value = parameter(name, value);
    };
  auto int_param = [&](const std::string & name, int & value) {
      const std::int64_t read = parameter(name, value);
      if (read < std::numeric_limits<int>::min() || read > std::numeric_limits<int>::max()) {
        throw std::runtime_error(
                "[" + plugin_name + "] " + name + " = " + std::to_string(read) +
                " is out of range");
      }
      value = static_cast<int>(read);
    };
  auto given = [&](const std::string & name) {
      return component.param_given(plugin_name + "." + name);
    };

  std::string motion_model = "diff";
  param("motion_model", motion_model);
  if (!mpc::parse_motion_model(motion_model, model_)) {
    throw std::runtime_error(
            "[" + plugin_name + "] motion_model '" + motion_model +
            "' is not diff, omni, ackermann or aerial");
  }
  layout_ = mpc::ModelLayout(model_);

  // From the defaults again: a plugin may be initialized more than once
  speed_limits_ = mpc::SpeedLimits();
  latency_ = 0.0;
  rotate_to_heading_angle_ = 0.785;
  xy_goal_tolerance_ = yaw_goal_tolerance_ = 0.2;
  goal_align_gain_ = 1.0;
  min_height_ = 0.1;
  use_odometry_velocity_ = false;

  mpc::MPCParams p;
  p.model = model_;
  int_param("horizon_steps", p.horizon_steps);
  param("dt", p.dt);
  param("time_constant", p.time_constant);
  param("weight_xy", p.weight_xy);
  param("weight_z", p.weight_z);
  param("weight_yaw", p.weight_yaw);
  param("terminal_factor", p.terminal_factor);
  param("near_weight", p.near_weight);
  param("weight_linear_vel", p.weight_linear_vel);
  param("weight_angular_vel", p.weight_angular_vel);
  param("weight_linear_rate", p.weight_linear_rate);
  param("weight_angular_rate", p.weight_angular_rate);
  param("obstacle_range", p.obstacle_range);
  int_param("obstacles_per_step", p.obstacles_per_step);
  param("safety_margin", p.safety_margin);
  int_param("max_iterations", p.qp.max_iterations);
  param("tolerance", p.qp.eps_abs);
  p.qp.eps_rel = p.qp.eps_abs;
  param("latency", latency_);
  param("rotate_to_heading_angle", rotate_to_heading_angle_);
  param("goal_align_gain", goal_align_gain_);
  param("min_height", min_height_);
  param("use_odometry_velocity", use_odometry_velocity_);
  param("max_lateral_acc", speed_limits_.max_lateral_acc);
  param("approach_speed", speed_limits_.approach_speed);
  double curvature_window = 1.0;
  param("curvature_window", curvature_window);
  path_smoothing_param_ = -1.0;  // auto: from the turning radius
  param("path_smoothing", path_smoothing_param_);
  std::int64_t obstacles_capacity = kObstaclesCapacity;
  param("obstacles_capacity", obstacles_capacity);

  // Deprecated goal tolerances: still read if the new ones are not given
  if (given("fallback_goal_pos_tol") && !given("xy_goal_tolerance")) {
    param("fallback_goal_pos_tol", xy_goal_tolerance_);
  }
  if (given("fallback_goal_yaw_tol") && !given("yaw_goal_tolerance")) {
    param("fallback_goal_yaw_tol", yaw_goal_tolerance_);
  }
  param("xy_goal_tolerance", xy_goal_tolerance_);
  param("yaw_goal_tolerance", yaw_goal_tolerance_);
  for (const char * old : {"fallback_goal_pos_tol", "fallback_goal_yaw_tol"}) {
    if (given(old)) {
      component.warn(
        "[%s] '%s' is deprecated: use %s", plugin_name.c_str(), old,
        std::string(old).find("pos") != std::string::npos ? "xy_goal_tolerance" :
        "yaw_goal_tolerance");
    }
  }
  for (const char * removed : {"safety_radius", "use_collision_checker", "verbose"}) {
    if (given(removed)) {
      component.warn(
        "[%s] '%s' has no effect any more: remove it (obstacles are "
        "constraints, with robot_geometry and safety_margin)", plugin_name.c_str(), removed);
    }
  }

  if (p.horizon_steps < 1 || p.horizon_steps > 500 || !(p.dt > 0.0) || p.time_constant < 0.0 ||
    p.obstacles_per_step < 0 || p.qp.max_iterations < 1 || !(p.qp.eps_abs > 0.0) ||
    !(p.near_weight > 0.0) || p.near_weight > 1.0 ||
    latency_ < 0.0 || !(curvature_window > 0.0) || !(speed_limits_.max_lateral_acc > 0.0) ||
    speed_limits_.approach_speed < 0.0)
  {
    throw std::runtime_error(
            "[" + plugin_name + "] invalid parameters: horizon_steps 1-500, dt > 0, "
            "time_constant >= 0, max_iterations >= 1, tolerance > 0, latency >= 0, "
            "near_weight in (0, 1], "
            "curvature_window > 0, max_lateral_acc > 0, approach_speed >= 0");
  }
  // Neither NaN nor infinity is a value of any of them
  for (const auto & [name, value] : std::vector<std::pair<const char *, double>>{
      {"dt", p.dt}, {"time_constant", p.time_constant}, {"weight_xy", p.weight_xy},
      {"weight_z", p.weight_z}, {"weight_yaw", p.weight_yaw},
      {"terminal_factor", p.terminal_factor}, {"weight_linear_vel", p.weight_linear_vel},
      {"weight_angular_vel", p.weight_angular_vel}, {"weight_linear_rate", p.weight_linear_rate},
      {"weight_angular_rate", p.weight_angular_rate}, {"obstacle_range", p.obstacle_range},
      {"safety_margin", p.safety_margin}, {"tolerance", p.qp.eps_abs}, {"latency", latency_},
      {"rotate_to_heading_angle", rotate_to_heading_angle_},
      {"goal_align_gain", goal_align_gain_}, {"min_height", min_height_},
      {"max_lateral_acc", speed_limits_.max_lateral_acc},
      {"approach_speed", speed_limits_.approach_speed}, {"curvature_window", curvature_window},
      {"path_smoothing", path_smoothing_param_}, {"xy_goal_tolerance", xy_goal_tolerance_},
      {"yaw_goal_tolerance", yaw_goal_tolerance_}})
  {
    if (!std::isfinite(value)) {
      throw std::runtime_error(
              "[" + plugin_name + "] invalid parameters: " + name + " is not finite");
    }
  }
  if (obstacles_capacity < 1024 || obstacles_capacity > kMaxObstaclesCapacity) {
    throw std::runtime_error(
            "[" + plugin_name + "] invalid parameters: obstacles_capacity = " +
            std::to_string(obstacles_capacity) + " (bytes, 1024 to 1 GiB)");
  }

  const auto geometry = get_robot_geometry();
  shape_.radius = geometry.radius;
  shape_.footprint.clear();
  for (const auto & v : geometry.footprint) {
    shape_.footprint.emplace_back(v.x, v.y);
  }
  robot_height_ = geometry.height;

  if (!mpc::QPSolver::is_memory_kept()) {
    component.info(
      "[%s] built without the static library of OSQP: every solve allocates memory in the "
      "real-time cycle", plugin_name.c_str());
  }
  optimizer_.configure(p);
  reference_ = mpc::Reference(model_);
  reference_.curvature_window = curvature_window;

  // Velocity and acceleration limits: the robot's (controller_node "robot_limits.*").
  legacy_limits_given_ = given("max_linear_velocity") || given("max_angular_velocity");
  const auto limits = get_robot_limits(kLegacyLimits);
  const auto invalid = invalid_robot_limits(limits);
  if (!invalid.empty()) {
    throw std::runtime_error("[" + plugin_name + "] invalid robot limits: " + invalid);
  }
  apply_limits(limits);
  apply_path_smoothing();
  limits_checked_ = false;

  velocity_ = mpc::StateVector::Zero(layout_.nv);
  last_cmd_ = mpc::StateVector::Zero(layout_.nv);
  zero_cmd_ = mpc::StateVector::Zero(layout_.nv);
  turn_cmd_ = mpc::StateVector::Zero(layout_.nv);
  pose_ = mpc::StateVector::Zero(layout_.np);
  last_update_.reset();
  aligning_ = rotating_ = false;
  last_result_ = mpc::MPCResult();
  obstacles_ = mpc::Obstacles();
  path_msg_ = crom::nav_msgs::msg::Path();  // Another model may use other fields of it
  points_ = PointPerceptionsReader();  // The navigation state may be another one
  tf_info_ = get_tf_info();
  // Its transforms are made here: later it would be in its first real-time cycle.
  (void)get_rt_tf();

  // The poses of the horizon and those of its reference: one more than its steps. Bounded
  // and reserved whole: they are written from the real-time cycle (D-85).
  const auto path_capacity = crom::Options::with_capacity(
    1024 + (static_cast<std::size_t>(p.horizon_steps) + 2) * kPoseBytes).as_fixed();
  // The outputs there were go first: a topic has one of each
  predicted_pub_.reset();
  reference_pub_.reset();
  obstacles_pub_.reset();
  predicted_pub_.emplace(
    component.connect_out<crom::nav_msgs::msg::Path>(topic("predicted"), path_capacity));
  reference_pub_.emplace(
    component.connect_out<crom::nav_msgs::msg::Path>(topic("reference"), path_capacity));
  // For looking at them: a couple of readers, so that few buffers are reserved
  crom::Options obstacles_options =
    crom::Options::with_capacity(static_cast<std::size_t>(obstacles_capacity)).as_fixed();
  obstacles_options.max_readers = 2;
  obstacles_options.wait_free_readers = 2;
  obstacles_pub_.emplace(
    component.connect_out<crom::sensor_msgs::msg::PointCloud2>(
      topic("obstacles"), obstacles_options));
}

void
MPCController::apply_limits(const RobotLimits & limits)
{
  limits_ = limits;
  auto & axes = axes_;  // Kept: the limits may change in a real-time cycle
  axes.assign(layout_.nv, mpc::AxisLimits());
  axes[0] = {limits.min_linear_vel, limits.max_linear_vel, limits.max_linear_acc,
    limits.max_linear_decel};
  if (layout_.vy >= 0) {
    axes[layout_.vy] = {-limits.max_lateral_vel, limits.max_lateral_vel, limits.max_lateral_acc,
      limits.max_lateral_decel};
  }
  if (layout_.vz >= 0) {
    axes[layout_.vz] = {-limits.max_vertical_vel, limits.max_vertical_vel,
      limits.max_vertical_acc, limits.max_vertical_decel};
  }
  axes[layout_.wz] = {-limits.max_angular_vel, limits.max_angular_vel, limits.max_angular_acc,
    limits.max_angular_decel};
  optimizer_.set_axes(axes, layout_.holonomic() ? 0.0 : limits.min_turning_radius);

  speed_limits_.max_vel = limits.max_linear_vel;
  speed_limits_.max_vertical_vel = limits.max_vertical_vel;
  speed_limits_.acc = limits.max_linear_acc;
  speed_limits_.decel = limits.max_linear_decel;
  speed_limits_.max_angular_vel = limits.max_angular_vel;
}

void
MPCController::apply_path_smoothing()
{
  reference_.path_smoothing = path_smoothing_param_ >= 0.0 ? path_smoothing_param_ :
    (layout_.holonomic() ? 0.0 : 1.45 * limits_.min_turning_radius);
}

void
MPCController::check_limits_once()
{
  // The node may give its limits only after on_initialize(): they are all taken now
  const auto limits = legacy_limits_given_ ? get_robot_limits(kLegacyLimits) : get_robot_limits();
  const auto invalid = invalid_robot_limits(limits);
  if (!invalid.empty()) {
    // Not checked: the robot stays stopped until they are valid
    throw std::runtime_error("[" + get_plugin_name() + "] invalid robot limits: " + invalid);
  }
  limits_checked_ = true;
  if (!same_limits(limits, limits_)) {
    apply_limits(limits);
    apply_path_smoothing();
  }
  owner_limits_ = get_robot_limits();
  if (model_ == mpc::MotionModel::Ackermann && limits_.min_turning_radius <= 0.0) {
    get_component().warn(
      "[%s] motion_model 'ackermann' without "
      "robot_limits.min_turning_radius: nothing keeps the curvature within the steering",
      get_plugin_name().c_str());
  }
  if (model_ == mpc::MotionModel::Aerial && limits_.max_vertical_vel <= 0.0) {
    get_component().warn(
      "[%s] motion_model 'aerial' with robot_limits.max_vertical_vel 0: "
      "it will not change height", get_plugin_name().c_str());
  }
}

const std::vector<Eigen::Vector3d> &
MPCController::obstacle_points(
  const NavState & nav_state, const mpc::StateVector & pose, crom::Time now)
{
  auto & out = obstacle_points_;
  out.clear();
  const auto & perceptions = points_.read(nav_state);
  if (perceptions.empty()) {
    return out;
  }
  const auto & params = optimizer_.params();
  // As far as the reference looks: the horizon at full speed and the stop after it
  const double vmax = speed_limits_.max_vel;
  const double braking = vmax * vmax / (2.0 * std::max(speed_limits_.decel, 1e-3));
  const double range = std::max(
    params.obstacle_range, vmax * params.horizon_steps * params.dt + braking + shape_.radius);
  // Ground robots: what is between the floor and their top; aerial ones: everything around
  const double z_lo = layout_.aerial() ? -range : min_height_;
  const double z_hi = layout_.aerial() ? range : robot_height_;
  auto & tf = get_rt_tf();
  box_min_.assign({-range, -range, z_lo});
  box_max_.assign({range, range, z_hi});
  view_.look_at(perceptions)
  .downsample(0.1)
  .fuse(tf, tf_info_.robot_frame)
  .filter(box_min_, box_max_, false)
  .fuse(tf, tf_info_.map_frame)
  .downsample(0.2)
  .as_points(cloud_);
  const auto & points = cloud_;
  constexpr double kSelfMargin = 0.1;  // sensor noise around the robot's own body (m)
  const Eigen::Vector3d position(pose(0), pose(1), layout_.aerial() ? pose(2) : 0.0);
  const double c = std::cos(pose(layout_.yaw)), s = std::sin(pose(layout_.yaw));
  // Only built if somebody looks
  const bool publish = obstacles_pub_->readers() > 0;
  auto & kept = kept_;
  kept.clear();
  out.reserve(points.points.capacity());
  for (const auto & pt : points) {
    if (!std::isfinite(pt.x) || !std::isfinite(pt.y) || !std::isfinite(pt.z)) {
      continue;
    }
    const Eigen::Vector3d d = Eigen::Vector3d(pt.x, pt.y, pt.z) - position;
    const bool own_body = layout_.aerial() ?
      d.norm() <= shape_.radius + kSelfMargin :
      shape_.contains(Eigen::Vector2d(c * d.x() + s * d.y(), -s * d.x() + c * d.y()), kSelfMargin);
    if (own_body) {
      continue;
    }
    out.emplace_back(pt.x, pt.y, pt.z);
    if (publish) {
      kept.push_back(pt);
    }
  }
  if (publish) {
    try {
      auto & cloud = obstacles_msg_;
      points_to_rosmsg(kept, cloud);
      cloud.header.frame_id = tf_info_.map_frame;
      cloud.header.stamp = to_stamp(now);
      obstacles_pub_->set(cloud);
    } catch (const crom::Error & e) {
      // They are still avoided: only who looks at them misses them
      static crom::Throttle rarely(std::chrono::seconds(1));
      if (rarely()) {
        get_component().warn(
          "[%s] %zu obstacle points not published (obstacles_capacity): %s",
          get_plugin_name().c_str(), kept.size(), e.what());
      }
    }
  }
  return out;
}

void
MPCController::publish_command(NavState & nav_state, const mpc::StateVector & v, crom::Time now)
{
  cmd_vel_.header.frame_id = tf_info_.robot_frame;
  cmd_vel_.header.stamp = to_stamp(now);
  cmd_vel_.twist = crom::geometry_msgs::msg::Twist();
  cmd_vel_.twist.linear.x = v(0);
  if (layout_.vy >= 0) {cmd_vel_.twist.linear.y = v(layout_.vy);}
  if (layout_.vz >= 0) {cmd_vel_.twist.linear.z = v(layout_.vz);}
  cmd_vel_.twist.angular.z = v(layout_.wz);
  nav_state.set(kCmdVelKey, cmd_vel_);
  last_cmd_ = v;
}

void
MPCController::stop(NavState & nav_state, crom::Time now)
{
  optimizer_.reset();
  aligning_ = rotating_ = false;
  publish_command(nav_state, zero_cmd_, now);
}

mpc::StateVector
MPCController::braking(double dt) const
{
  const auto & axes = optimizer_.params().axes;
  mpc::StateVector v = velocity_;
  for (int j = 0; j < layout_.nv; ++j) {
    const double step = axes[j].decel * dt;
    v(j) = v(j) > 0.0 ? std::max(0.0, v(j) - step) : std::min(0.0, v(j) + step);
  }
  return v;
}

void
MPCController::publish_paths(
  const std::vector<mpc::StateVector> & predicted,
  const std::vector<mpc::StateVector> & reference, const std::string & frame, crom::Time now)
{
  auto to_path = [&](const std::vector<mpc::StateVector> & poses) -> const auto & {
      auto & path = path_msg_;  // Every field it uses is written again
      path.header.frame_id = frame;
      path.header.stamp = to_stamp(now);
      path.poses.resize(poses.size());
      for (std::size_t i = 0; i < poses.size(); ++i) {
        const auto & p = poses[i];
        auto & ps = path.poses[i];
        ps.header = path.header;
        ps.pose.position.x = p(0);
        ps.pose.position.y = p(1);
        if (layout_.aerial()) {ps.pose.position.z = p(2);}
        ps.pose.orientation.z = std::sin(0.5 * p(layout_.yaw));
        ps.pose.orientation.w = std::cos(0.5 * p(layout_.yaw));
      }
      return path;
    };
  auto publish = [&](crom::Out<crom::nav_msgs::msg::Path> & out, const char * name,
    const std::vector<mpc::StateVector> & poses) {
      if (out.readers() == 0) {
        return;
      }
      try {
        out.set(to_path(poses));
      } catch (const crom::Error & e) {
        // The robot is still commanded: only who looks at the path misses it
        static crom::Throttle rarely(std::chrono::seconds(1));
        if (rarely()) {
          get_component().warn(
            "[%s] %s path of %zu poses not published: %s", get_plugin_name().c_str(), name,
            poses.size(), e.what());
        }
      }
    };
  publish(*predicted_pub_, "predicted", predicted);
  publish(*reference_pub_, "reference", reference);
}

void
MPCController::update_rt(NavState & nav_state)
{
  // The same instant for everything this update does
  const crom::Time now = cycle().now();
  const auto & params = optimizer_.params();
  double elapsed = params.dt;
  if (last_update_) {
    elapsed = std::clamp((now - *last_update_).seconds(), 0.0, 0.5);
  }
  last_update_ = now;
  tf_info_ = get_tf_info();
  if (!limits_checked_) {
    check_limits_once();
  }

  // No mission, no motion. Before anybody says, the path alone decides.
  if (nav_state.has(kNavigationStateKey) &&
    nav_state.get<GoalManager::State>(kNavigationStateKey) == GoalManager::State::IDLE)
  {
    stop(nav_state, now);
    return;
  }
  if (!nav_state.has(kPathKey) || !nav_state.has(kRobotPoseKey)) {
    return;
  }
  // Those of the navigation state, as they are: good until the next cycle, never copied
  const auto & path = nav_state.get<crom::nav_msgs::msg::Path>(kPathKey);
  if (path.poses.empty()) {
    reference_.reset();
    stop(nav_state, now);
    return;
  }

  // Limits may change at runtime (e.g. a safely limited speed): what their owner says now
  // against what it said last, so the deprecated ones of a plugin without owner stay.
  const auto limits = get_robot_limits();
  if (limits.max_linear_vel != owner_limits_.max_linear_vel ||
    limits.min_linear_vel != owner_limits_.min_linear_vel ||
    limits.max_lateral_vel != owner_limits_.max_lateral_vel ||
    limits.max_vertical_vel != owner_limits_.max_vertical_vel ||
    limits.max_angular_vel != owner_limits_.max_angular_vel)
  {
    apply_limits(limits);
  }
  owner_limits_ = limits;

  // The robot's state: pose, and velocity (the commands, lagging as the model says, or the
  // odometry's)
  const auto & odom = nav_state.get<crom::nav_msgs::msg::Odometry>(kRobotPoseKey);
  const auto & pp = odom.pose.pose;
  mpc::StateVector & pose = pose_;
  pose.setZero();
  pose(0) = pp.position.x;
  pose(1) = pp.position.y;
  if (layout_.aerial()) {pose(2) = pp.position.z;}
  pose(layout_.yaw) = get_yaw(pp.orientation);
  if (!pose.allFinite()) {
    stop(nav_state, now);
    return;
  }
  if (use_odometry_velocity_) {
    const auto & t = odom.twist.twist;
    velocity_(0) = t.linear.x;
    if (layout_.vy >= 0) {velocity_(layout_.vy) = t.linear.y;}
    if (layout_.vz >= 0) {velocity_(layout_.vz) = t.linear.z;}
    velocity_(layout_.wz) = t.angular.z;
  } else {
    const double a = params.time_constant > 0.0 ? std::exp(-elapsed / params.time_constant) : 0.0;
    velocity_ = a * velocity_ + (1.0 - a) * last_cmd_;
  }
  if (!velocity_.allFinite()) {
    velocity_.setZero();
  }
  if (latency_ > 0.0) {
    pose = mpc::step(layout_, pose, velocity_, latency_);  // where the command will act
  }

  // At the goal: turn to its heading (if the robot can turn in place), then stop
  const auto & goal = path.poses.back().pose;
  double xy_tol = xy_goal_tolerance_, yaw_tol = yaw_goal_tolerance_;
  // The stricter of its own and those of the goal (one that is not a number is ignored).
  if (nav_state.has(kPositionToleranceKey)) {
    xy_tol = std::min(xy_tol, nav_state.get<double>(kPositionToleranceKey));
  }
  if (nav_state.has(kYawToleranceKey)) {
    yaw_tol = std::min(yaw_tol, nav_state.get<double>(kYawToleranceKey));
  }
  Eigen::Vector3d to_goal(goal.position.x - pose(0), goal.position.y - pose(1), 0.0);
  if (layout_.aerial()) {to_goal.z() = goal.position.z - pose(2);}
  const double goal_dist = to_goal.norm();
  const auto & q = goal.orientation;
  const bool goal_has_yaw = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w > 0.5;
  if (goal_dist <= xy_tol || (aligning_ && goal_dist <= 2.0 * xy_tol)) {
    const double yaw_error = goal_has_yaw ? mpc::angle_diff(get_yaw(q), pose(layout_.yaw)) : 0;
    optimizer_.reset();
    rotating_ = false;
    if (layout_.turns_in_place() && std::abs(yaw_error) > yaw_tol) {
      aligning_ = true;
      mpc::StateVector & v = turn_cmd_;
      v.setZero();
      v(layout_.wz) = std::clamp(
        goal_align_gain_ * yaw_error, -limits_.max_angular_vel, limits_.max_angular_vel);
      publish_command(nav_state, v, now);
    } else {
      aligning_ = false;
      publish_command(nav_state, zero_cmd_, now);
    }
    return;
  }
  aligning_ = false;
  last_result_.clear();

  reference_.set_path(path);
  if (reference_.empty()) {
    stop(nav_state, now);
    return;
  }

  obstacles_.set(obstacle_points(nav_state, pose, now), layout_.aerial());
  const double speed = layout_.aerial() ?
    std::hypot(velocity_(0), velocity_(layout_.vz)) : std::abs(velocity_(0));
  const Eigen::Vector3d position(pose(0), pose(1), layout_.aerial() ? pose(2) : 0.0);
  const auto & ref = reference_.build(
    position, pose(layout_.yaw), speed, params.horizon_steps, params.dt, speed_limits_,
    &obstacles_, shape_, params.safety_margin);

  // A differential robot facing away from the path turns in place first
  if (model_ == mpc::MotionModel::Diff && !ref.poses.empty()) {
    const double heading_error = mpc::angle_diff(ref.poses[0](layout_.yaw), pose(layout_.yaw));
    if ((std::abs(heading_error) > rotate_to_heading_angle_ ||
      (rotating_ && std::abs(heading_error) > 0.5 * rotate_to_heading_angle_)) &&
      std::abs(velocity_(0)) < 0.25 * std::max(limits_.max_linear_vel, 0.1))
    {
      rotating_ = true;
      optimizer_.reset();
      mpc::StateVector & v = turn_cmd_;
      v.setZero();
      v(layout_.wz) = std::clamp(
        goal_align_gain_ * heading_error, -limits_.max_angular_vel, limits_.max_angular_vel);
      publish_command(nav_state, v, now);
      return;
    }
  }
  rotating_ = false;

  mpc::MPCInput input;
  input.pose = pose;
  input.velocity = velocity_;
  input.last_cmd = last_cmd_;
  input.reference = &ref;
  input.obstacles = &obstacles_;
  input.shape = &shape_;
  last_result_ = optimizer_.compute(input);

  if (last_result_.status == mpc::QPStatus::Solved ||
    last_result_.status == mpc::QPStatus::Inaccurate)
  {
    publish_command(nav_state, last_result_.cmd, now);
  } else {
    static crom::Throttle rarely(std::chrono::seconds(1));
    if (rarely()) {
      get_component().warn(
        "[%s] QP %s: braking", get_plugin_name().c_str(), status_name(last_result_.status));
    }
    publish_command(nav_state, braking(elapsed), now);
  }
  if (last_result_.solve_ms > 1000.0 * params.dt) {
    static crom::Throttle rarely(std::chrono::seconds(5));
    if (rarely()) {
      get_component().warn(
        "[%s] the QP took %.1f ms (%d variables, %d constraints)", get_plugin_name().c_str(),
        last_result_.solve_ms, last_result_.variables, last_result_.constraints);
    }
  }

  if (predicted_pub_->readers() > 0 || reference_pub_->readers() > 0) {
    publish_paths(last_result_.predicted, ref.poses, tf_info_.map_frame, now);
  }
}

}  // namespace easynav

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(easynav::MPCController, easynav::ControllerMethodBase)
