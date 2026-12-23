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
/// \brief Implementation of the AMCLLocalizer class using Costmap2D.

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <exception>
#include <numeric>
#include <random>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "easynav_common/TFInfo.hpp"
#include "easynav_common/Time.hpp"
#include "easynav_common/Transforms.hpp"
#include "easynav_sensors/types/PointPerception.hpp"
#include "easynav_costmap_common/costmap_2d.hpp"
#include "easynav_costmap_common/cost_values.hpp"

#include "easynav_costmap_localizer/AMCLLocalizer.hpp"

namespace easynav
{

namespace
{

Eigen::Vector3d computeMean(
  const std::vector<Particle> & particles,
  std::size_t start, std::size_t count)
{
  Eigen::Vector3d weighted_sum = Eigen::Vector3d::Zero();
  double total_weight = 0.0;

  if (start >= particles.size() || count == 0) {return weighted_sum;}

  std::size_t end = std::min(start + count, particles.size());

  for (std::size_t i = start; i < end; ++i) {
    const Particle & p = particles[i];
    weighted_sum += p.pose.translation() * p.weight;
    total_weight += p.weight;
  }

  if (total_weight > 0.0) {
    return weighted_sum / total_weight;
  } else {
    return Eigen::Vector3d::Zero();
  }
}

Eigen::Matrix3d
computeCovariance(
  const std::vector<Particle> & particles,
  std::size_t start, std::size_t count,
  const Eigen::Vector3d & mean)
{
  double total_weight = 0.0;
  double cov[3][3] = {{0.0}};

  if (start >= particles.size() || count == 0) {return Eigen::Matrix3d::Zero();}

  std::size_t end = std::min(start + count, particles.size());

  for (std::size_t i = start; i < end; ++i) {
    const Particle & p = particles[i];
    const Eigen::Vector3d delta = p.pose.translation() - mean;

    double w = p.weight;
    total_weight += w;

    cov[0][0] += w * delta.x() * delta.x();
    cov[0][1] += w * delta.x() * delta.y();
    cov[0][2] += w * delta.x() * delta.z();
    cov[1][1] += w * delta.y() * delta.y();
    cov[1][2] += w * delta.y() * delta.z();
    cov[2][2] += w * delta.z() * delta.z();
  }

  if (total_weight > 0.0) {
    cov[0][0] /= total_weight;
    cov[0][1] /= total_weight;
    cov[0][2] /= total_weight;
    cov[1][1] /= total_weight;
    cov[1][2] /= total_weight;
    cov[2][2] /= total_weight;
  }
  // The matrix is symmetric
  cov[1][0] = cov[0][1];
  cov[2][0] = cov[0][2];
  cov[2][1] = cov[1][2];

  Eigen::Matrix3d out;
  out << cov[0][0], cov[0][1], cov[0][2],
    cov[1][0], cov[1][1], cov[1][2],
    cov[2][0], cov[2][1], cov[2][2];
  return out;
}

double
extractYaw(const Eigen::Isometry3d & transform)
{
  return get_rpy(transform.linear()).z();
}

double
computeYawVariance(
  const std::vector<Particle> & particles,
  std::size_t start, std::size_t count)
{
  double sum_cos = 0.0;
  double sum_sin = 0.0;
  double total_weight = 0.0;

  if (start >= particles.size() || count == 0) {
    return 0.0;
  }

  std::size_t end = std::min(start + count, particles.size());

  for (std::size_t i = start; i < end; ++i) {
    const Particle & p = particles[i];
    double yaw = extractYaw(p.pose);
    double w = p.weight;

    sum_cos += w * std::cos(yaw);
    sum_sin += w * std::sin(yaw);
    total_weight += w;
  }

  if (total_weight == 0.0) {
    return 0.0;
  }

  double mean_cos = sum_cos / total_weight;
  double mean_sin = sum_sin / total_weight;

  double R = std::sqrt(mean_cos * mean_cos + mean_sin * mean_sin);
  double variance = -2.0 * std::log(R);

  // Rounding can leave R a hair over 1: a variance is never negative
  return variance < 0.0 ? 0.0 : variance;
}

// Position + yaw dispersion (variances x, y, yaw), read by AmclConvergenceEvaluator.
double covariance_trace(const crom::nav_msgs::msg::Odometry & odom)
{
  return odom.pose.covariance[0] + odom.pose.covariance[7] + odom.pose.covariance[35];
}

// A pose in the plane with a heading, at a height.
Eigen::Isometry3d planar_pose(double x, double y, double z, double yaw)
{
  Eigen::Isometry3d pose = isometry_from_xy_yaw(x, y, yaw);
  pose.translation().z() = z;
  return pose;
}

bool is_finite(const crom::geometry_msgs::msg::Pose & pose)
{
  const auto & p = pose.position;
  const auto & q = pose.orientation;
  return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z) &&
         std::isfinite(q.x) && std::isfinite(q.y) && std::isfinite(q.z) && std::isfinite(q.w);
}

// A rotation: finite and far enough from zero to be normalized.
bool is_rotation(const crom::geometry_msgs::msg::Quaternion & q)
{
  const double norm2 = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
  return std::isfinite(norm2) && norm2 > 1e-12;
}

bool is_finite(const crom::geometry_msgs::msg::Twist & twist)
{
  return std::isfinite(twist.linear.x) && std::isfinite(twist.linear.y) &&
         std::isfinite(twist.linear.z) && std::isfinite(twist.angular.x) &&
         std::isfinite(twist.angular.y) && std::isfinite(twist.angular.z);
}

// Finite and more than zero: what a standard deviation must be.
bool is_positive(double value) {return std::isfinite(value) && value > 0.0;}

// Finite and not negative.
bool is_not_negative(double value) {return std::isfinite(value) && value >= 0.0;}

// The keys of the NavState: made once, the real-time update makes no string.
struct Keys
{
  std::string robot_pose {"robot_pose"};
  std::string base_map {"map.base"};
  std::string covariance_trace {"localizer.amcl.covariance_trace"};
  std::string match_score {"localizer.amcl.match_score"};
  std::string quality_ratio {"localizer.amcl.quality_ratio"};
};
const Keys kKeys;

}  // namespace

OdometryDelta
odometry_delta(const Eigen::Isometry3d & from, const Eigen::Isometry3d & to)
{
  const Eigen::Matrix3d back = from.linear().transpose();
  OdometryDelta delta;
  delta.translation = back * (to.translation() - from.translation());
  delta.yaw = get_rpy(back * to.linear()).z();
  return delta;
}

Eigen::Isometry3d
compose_map_to_odom(const Eigen::Isometry3d & map2robot, const Eigen::Isometry3d & odom2robot)
{
  return map2robot * odom2robot.inverse();
}

crom::geometry_msgs::msg::Twist
twist_between(const Eigen::Isometry3d & from, const Eigen::Isometry3d & to, double dt)
{
  const OdometryDelta delta = odometry_delta(from, to);
  crom::geometry_msgs::msg::Twist twist;
  twist.linear.x = delta.translation.x() / dt;
  twist.linear.y = delta.translation.y() / dt;
  twist.angular.z = delta.yaw / dt;
  return twist;
}

AMCLLocalizer::AMCLLocalizer()
: rng_(std::random_device{}())
{
  NavState::register_printer<crom::nav_msgs::msg::Odometry>(
    [](const crom::nav_msgs::msg::Odometry & odom) {
      std::ostringstream ret;
      ret << "{" << to_time(odom.header.stamp).seconds() << " } Odometry with pose: (x: " <<
        odom.pose.pose.position.x << ", y: " << odom.pose.pose.position.y << ", yaw: " <<
        extractYaw(to_eigen(odom.pose.pose)) << ")";
      return ret.str();
    });
}

AMCLLocalizer::~AMCLLocalizer()
{
}

void
AMCLLocalizer::on_initialize()
{
  const std::int64_t num_particles = parameter("num_particles", 100);
  const double x_init = parameter("initial_pose.x", 0.0);
  const double y_init = parameter("initial_pose.y", 0.0);
  const double yaw_init = parameter("initial_pose.yaw", 0.0);
  const double std_dev_xy = parameter("initial_pose.std_dev_xy", 0.5);
  const double std_dev_yaw = parameter("initial_pose.std_dev_yaw", 0.5);
  use_last_known_pose_ = parameter("initial_pose.use_last_known", true);
  const double reseed_freq = parameter("reseed_freq", 1.0);
  noise_translation_ = parameter("noise_translation", 0.01);
  noise_rotation_ = parameter("noise_rotation", 0.01);
  noise_translation_to_rotation_ = parameter("noise_translation_to_rotation", 0.01);
  min_noise_xy_ = parameter("min_noise_xy", 0.05);
  min_noise_yaw_ = parameter("min_noise_yaw", 0.05);
  min_height_ = parameter("min_height", 0.1);
  reset_refine_time_ = parameter("reset_refine_time", 3.0);
  reset_refine_noise_ = parameter("reset_refine_noise", 0.25);
  const double alpha_slow = parameter("recovery_alpha_slow", 0.001);
  const double alpha_fast = parameter("recovery_alpha_fast", 0.1);
  random_particles_max_fraction_ = parameter("random_particles_max_fraction", 0.0);
  estimate_cluster_radius_ = parameter("estimate_cluster_radius", 1.0);
  compute_odom_from_tf_ = parameter("compute_odom_from_tf", false);

  if (num_particles < 1 || num_particles > kMaxParticles) {
    throw std::runtime_error(
            "AMCLLocalizer: num_particles must be in [1, " + std::to_string(kMaxParticles) +
            "]: " + std::to_string(num_particles));
  }
  if (!std::isfinite(x_init) || !std::isfinite(y_init) || !std::isfinite(yaw_init)) {
    throw std::runtime_error("AMCLLocalizer: initial_pose must be finite");
  }
  // A deviation that is not positive is undefined behavior in std::normal_distribution
  if (
    !is_positive(std_dev_xy) ||
    !is_positive(std_dev_yaw) ||
    !is_positive(noise_translation_) ||
    !is_positive(noise_rotation_) ||
    !is_positive(noise_translation_to_rotation_) ||
    !is_positive(min_noise_xy_) ||
    !is_positive(min_noise_yaw_))
  {
    throw std::runtime_error("AMCLLocalizer: standard deviations must be positive");
  }
  if (!is_not_negative(reset_refine_time_) || !is_not_negative(reset_refine_noise_)) {
    throw std::runtime_error("AMCLLocalizer: reset_refine_time and reset_refine_noise >= 0");
  }
  if (!is_not_negative(reseed_freq)) {
    throw std::runtime_error("AMCLLocalizer: reseed_freq must be >= 0 (0: never)");
  }
  if (!is_not_negative(estimate_cluster_radius_)) {
    throw std::runtime_error("AMCLLocalizer: estimate_cluster_radius must be >= 0");
  }
  if (!std::isfinite(random_particles_max_fraction_)) {
    throw std::runtime_error("AMCLLocalizer: random_particles_max_fraction must be finite");
  }
  if (std::isnan(min_height_)) {
    throw std::runtime_error("AMCLLocalizer: min_height is not a number");
  }
  random_particles_max_fraction_ = std::clamp(random_particles_max_fraction_, 0.0, 0.5);
  quality_ = LocalizationQuality(alpha_slow, alpha_fast);
  // Zero: no reseed ever (as 1 / 0 always meant)
  reseed_time_ = reseed_freq > 0.0 ? 1.0 / reseed_freq : std::numeric_limits<double>::infinity();

  get_component().info(
    "Initialized AMCL pose with %d particles", static_cast<int>(num_particles));
  get_component().info(
    "at position (%lf, %lf, %lf) std_dev [%lf, %lf]",
    x_init, y_init, yaw_init, std_dev_xy, std_dev_yaw);

  std::normal_distribution<double> noise_x(x_init, std::max(std_dev_xy, 1e-12));
  std::normal_distribution<double> noise_y(y_init, std::max(std_dev_xy, 1e-12));
  std::normal_distribution<double> noise_yaw(yaw_init, std::max(std_dev_yaw, 1e-12));

  particles_.assign(static_cast<std::size_t>(num_particles), Particle());
  sorted_particles_.reserve(particles_.size());
  order_.reserve(particles_.size());
  for (auto & p : particles_) {
    const double yaw = noise_yaw(rng_);
    const double x = noise_x(rng_);
    const double y = noise_y(rng_);
    p.pose = planar_pose(x, y, 0.0, yaw);

    p.hits = 0;
    p.possible_hits = 0;
    p.weight = 1.0 / static_cast<double>(num_particles);
  }

  // A plugin that is initialized again starts as a new one
  initialized_odom_ = false;
  odom_ = last_odom_ = Eigen::Isometry3d::Identity();
  odom_twist_ = crom::geometry_msgs::msg::Twist();
  odom_tf_stamp_ = crom::Time();
  refining_ = false;
  last_known_pose_.reset();

  tf_rt_.emplace(get_component().tf_broadcaster());
  tf_.emplace(get_component().tf_broadcaster());

  if (!compute_odom_from_tf_) {
    odom_in_.emplace(get_component().connect_in<crom::nav_msgs::msg::Odometry>("odom"));
  } else {
    odom_in_.reset();
    // Its transforms are made here: later it would be in its first real-time cycle.
    (void)get_rt_tf();
  }

  // Room for every particle: a pose is 56 bytes on the wire
  const std::size_t particles_capacity = 1024 + 64 * particles_.size();
  particles_pub_.emplace(
    get_component().connect_out<crom::geometry_msgs::msg::PoseArray>(
      topic("particles"), crom::Options::with_capacity(particles_capacity).as_fixed()));
  estimate_pub_.emplace(
    get_component().connect_out<crom::geometry_msgs::msg::PoseWithCovarianceStamped>(topic(
      "pose")));

  // A localizer initialized again looks up the sensors again
  points_ = PointPerceptionsReader();
  diagnostics_.emplace(get_component());

  init_pose_in_.emplace(
    get_component().connect_in<crom::geometry_msgs::msg::PoseWithCovarianceStamped>("initialpose"));
  // An initial pose given before this localizer existed is not for it: the topic keeps its
  // last value, and a localizer made again must not go back to where the robot once was
  try {
    init_pose_in_->drain(
      [](const crom::geometry_msgs::msg::PoseWithCovarianceStamped &, const crom::SampleInfo &) {});
  } catch (const std::exception &) {
    // Whatever it was, it could not even be read
  }

  last_reseed_ = get_component().now();
  last_input_time_ = last_reseed_;
}

void
AMCLLocalizer::update_rt(NavState & nav_state)
{
  std::lock_guard<std::mutex> lock(particles_mutex_);
  // The odometry from TF was stamped by the time before.
  if (cycle().time_reset()) {odom_tf_stamp_ = crom::Time();}
  apply_last_known_pose(cycle().now(), *tf_rt_);
  read_odometry();
  predict();

  leave_pose(nav_state, get_pose());
}

void
AMCLLocalizer::leave_pose(NavState & nav_state, const crom::nav_msgs::msg::Odometry & odom)
{
  nav_state.set(kKeys.robot_pose, odom);
  // Read by AmclConvergenceEvaluator and AmclRelocalizeMitigation, as the scores.
  nav_state.set(kKeys.covariance_trace, covariance_trace(odom));
}

void
AMCLLocalizer::publish_diagnostics(crom::Time now, const crom::nav_msgs::msg::Odometry & odom)
{
  if (!diagnostics_) {return;}
  // How sure it is: the spread of its estimate and, once it weighed, how well the scan fits.
  crom::diagnostic_msgs::msg::DiagnosticStatus status;
  status.name = "localizer";
  status.hardware_id = get_plugin_name();
  status.level = crom::diagnostic_msgs::msg::DiagnosticStatus::OK;
  status.message = quality_.has_data() ? "Localized" : "Not weighed against the map yet";
  auto value = [&status](const std::string & key, double number) {
      crom::diagnostic_msgs::msg::KeyValue kv;
      kv.key = key;
      kv.value = std::to_string(number);
      status.values.push_back(kv);
    };
  value("covariance_trace", covariance_trace(odom));
  if (quality_.has_data()) {
    value("match_score", quality_.match_score());
    value("quality_ratio", quality_.quality_ratio());
  }
  diagnostics_->report(status);
  diagnostics_->publish(now);
}

void
AMCLLocalizer::update(NavState & nav_state)
{
  // The same instant for everything this update does
  const crom::Time now = cycle().now();

  std::lock_guard<std::mutex> lock(particles_mutex_);
  // The time started again (a simulator, a recording): what was timed is timed afresh.
  if (cycle().time_reset()) {
    last_reseed_ = now;
    last_input_time_ = now;
  }
  apply_last_known_pose(now, *tf_);
  read_initial_poses(now);
  correct(nav_state);

  if ((now - last_reseed_).seconds() > reseed_time_) {
    // The value of this cycle: it stays where it is until the next one of the view.
    const Costmap2D * map =
      nav_state.has(kKeys.base_map) ? &nav_state.get<Costmap2D>(kKeys.base_map) : nullptr;
    reseed(now, map, map ? random_particles_to_inject() : 0);
    last_reseed_ = now;
  }

  const auto odom = get_pose();
  leave_pose(nav_state, odom);
  if (quality_.has_data()) {
    nav_state.set(kKeys.match_score, quality_.match_score());
    nav_state.set(kKeys.quality_ratio, quality_.quality_ratio());
  }
  publish_diagnostics(now, odom);

  publishParticles();
}

void
AMCLLocalizer::read_odometry()
{
  if (compute_odom_from_tf_ || !odom_in_) {return;}

  // Only the latest counts: an odometry message replaces the one before it
  try {
    if (!odom_in_->updated()) {return;}
    if (const auto * msg = odom_in_->get()) {
      on_odometry(*msg);
    }
  } catch (const crom::Error & e) {
    if (rarely_bad_odom_()) {
      get_component().warn("AMCLLocalizer: odometry message not read: %s", e.what());
    }
  }
}

void
AMCLLocalizer::on_odometry(const crom::nav_msgs::msg::Odometry & msg)
{
  if (compute_odom_from_tf_) {return;}

  if (!is_finite(msg.pose.pose) || !is_rotation(msg.pose.pose.orientation) ||
    !is_finite(msg.twist.twist))
  {
    if (rarely_bad_odom_()) {
      get_component().warn(
        "AMCLLocalizer: odometry message with values that are not finite, or an orientation "
        "that is no rotation. Ignoring message.");
    }
    return;
  }

  odom_ = to_eigen(msg.pose.pose);
  odom_twist_ = msg.twist.twist;
  last_input_time_ = to_time(msg.header.stamp);

  if (!initialized_odom_) {
    last_odom_ = odom_;
    initialized_odom_ = true;
  }
}

void
AMCLLocalizer::on_last_known_pose(const crom::geometry_msgs::msg::PoseWithCovarianceStamped & pose)
{
  if (!use_last_known_pose_) {
    return;
  }
  get_component().info(
    "AMCLLocalizer: starting from the last known pose (%.3f, %.3f)",
    pose.pose.pose.position.x, pose.pose.pose.position.y);
  // The update that called, right after this, starts from it: with its time and its outputs
  std::lock_guard<std::mutex> lock(particles_mutex_);
  last_known_pose_ = pose;
}

void
AMCLLocalizer::apply_last_known_pose(crom::Time now, crom::TfBroadcaster & tf)
{
  if (!last_known_pose_) {return;}
  const auto pose = *last_known_pose_;
  last_known_pose_.reset();
  on_initial_pose(pose, now, tf);
}

void
AMCLLocalizer::read_initial_poses(crom::Time now)
{
  // An initial pose is an order: every one that arrived is attended, in the order they came,
  // as when each one had its callback. The last one is where the particles end.
  try {
    init_pose_in_->drain(
      [this, now](
        const crom::geometry_msgs::msg::PoseWithCovarianceStamped & msg, const crom::SampleInfo &) {
        on_initial_pose(msg, now, *tf_);
      });
  } catch (const std::exception & e) {
    get_component().warn("AMCLLocalizer: an initial pose could not be attended: %s", e.what());
  }
}

bool
AMCLLocalizer::on_initial_pose(
  const crom::geometry_msgs::msg::PoseWithCovarianceStamped & msg, crom::Time now,
  crom::TfBroadcaster & tf)
{
  if (particles_.empty()) {
    return false;
  }

  const auto & tf_info = get_tf_info();
  // Check expected frame
  const std::string expected_frame = tf_info.map_frame;
  if (!msg.header.frame_id.empty() && msg.header.frame_id != expected_frame) {
    get_component().warn(
      "AMCLLocalizer::init_pose_callback: received initial pose in frame '%s' but expected '%s'. "
      "Ignoring message.",
      msg.header.frame_id.c_str(), expected_frame.c_str());
    return false;
  }

  // Extract pose mean (x, y, yaw) expressed in map frame
  const auto & pose = msg.pose.pose;

  // Extract 6x6 covariance (ROS order: x, y, z, roll, pitch, yaw)
  const auto & cov = msg.pose.covariance;

  if (!is_finite(pose) || !is_rotation(pose.orientation) || !std::isfinite(cov[0]) ||
    !std::isfinite(cov[1]) || !std::isfinite(cov[7]) || !std::isfinite(cov[35]))
  {
    get_component().warn(
      "AMCLLocalizer::init_pose_callback: received initial pose with values that are not "
      "finite, or an orientation that is no rotation. Ignoring message.");
    return false;
  }

  const double mean_x = pose.position.x;
  const double mean_y = pose.position.y;
  const double mean_yaw = extractYaw(to_eigen(pose));

  // Positional covariance terms
  double var_x = cov[0];    // C(0,0)
  double cov_xy = cov[1];   // C(0,1)
  double var_y = cov[7];    // C(1,1)

  // Yaw variance
  double var_yaw = cov[35];  // C(5,5)

  // Ensure non-negative variances
  var_x = std::max(var_x, 0.0);
  var_y = std::max(var_y, 0.0);
  var_yaw = std::max(var_yaw, 0.0);

  // 2D Cholesky decomposition of covariance(x,y):
  // [ var_x   cov_xy ]
  // [ cov_xy  var_y  ]
  double l00 = std::sqrt(var_x);
  double l10 = 0.0;
  double l11 = 0.0;

  if (l00 > 0.0) {
    l10 = cov_xy / l00;
    double tmp = var_y - l10 * l10;
    if (tmp < 0.0) {
      tmp = 0.0;
    }
    l11 = std::sqrt(tmp);
  } else {
    // Degenerate case: fallback to diagonal stddevs
    l00 = std::sqrt(var_x);
    l10 = 0.0;
    l11 = std::sqrt(var_y);
  }

  // Enforce minimum translational noise if covariance is too small
  const double std_xy =
    std::sqrt(0.5 * std::max(0.0, var_x + var_y));

  if (std_xy < min_noise_xy_) {
    const double safe_std_xy = (std_xy > 1e-6) ? std_xy : 1.0;
    const double scale = min_noise_xy_ / safe_std_xy;
    l00 *= scale;
    l10 *= scale;
    l11 *= scale;
  }

  // Yaw noise with minimum enforced
  double yaw_stddev = std::sqrt(var_yaw);
  yaw_stddev = std::max(yaw_stddev, min_noise_yaw_);

  // A covariance too large for a double leaves no deviation to draw with
  if (!std::isfinite(l00) || !std::isfinite(l10) || !std::isfinite(l11) ||
    !std::isfinite(yaw_stddev))
  {
    get_component().warn(
      "AMCLLocalizer::init_pose_callback: received initial pose with a covariance out of "
      "range. Ignoring message.");
    return false;
  }

  std::normal_distribution<double> standard_normal(0.0, 1.0);
  std::normal_distribution<double> yaw_noise(0.0, std::max(yaw_stddev, 1e-12));

  const std::size_t N = particles_.size();

  for (std::size_t i = 0; i < N; ++i) {
    // Sample a correlated 2D perturbation according to covariance(x,y)
    const double z0 = standard_normal(rng_);
    const double z1 = standard_normal(rng_);

    const double dx = l00 * z0;
    const double dy = l10 * z0 + l11 * z1;

    const double new_x = mean_x + dx;
    const double new_y = mean_y + dy;

    // Sample yaw
    const double new_yaw = mean_yaw + yaw_noise(rng_);

    particles_[i].pose = planar_pose(new_x, new_y, 0.0, new_yaw);

    particles_[i].hits = 0;
    particles_[i].possible_hits = 0;
    particles_[i].weight = 1.0 / static_cast<double>(N);
  }

  // Normalize particle weights as safety measure
  double total_weight = 0.0;
  for (const auto & p : particles_) {
    total_weight += p.weight;
  }
  if (total_weight > 0.0) {
    for (auto & p : particles_) {
      p.weight /= total_weight;
    }
  }

  // Prevent immediate reseed after initialization
  last_reseed_ = now;
  // Then the reseeds refine it (see reset_refine_time)
  refining_ = reset_refine_time_ > 0.0 && reset_refine_noise_ > 0.0;
  refine_start_ = last_reseed_;
  refine_xy_ = reset_refine_noise_ * std::sqrt(0.5 * (l00 * l00 + l10 * l10 + l11 * l11));
  refine_yaw_ = reset_refine_noise_ * yaw_stddev;
  // A new pose: the scores before it are no reference any more.
  quality_.reset();

  // Compute map->basefootprint estimate
  const Eigen::Isometry3d map2bf = getEstimatedPose();

  // Publish TF if odom transform is already known
  if (initialized_odom_) {
    publishTF(tf, compose_map_to_odom(map2bf, odom_));
  }

  publishEstimatedPose(map2bf);
  publishParticles();

  get_component().info(
    "AMCLLocalizer::init_pose_callback: reinitialized %zu particles around (%.3f, %.3f, %.3f)",
    N, mean_x, mean_y, mean_yaw);
  return true;
}


void
AMCLLocalizer::update_odom_from_tf()
{
  const auto & tf_info = get_tf_info();

  const auto found = get_rt_tf().latest(tf_info.odom_frame, tf_info.robot_footprint_frame);
  if (!found) {
    if (rarely_no_tf_()) {
      get_component().warn("AMCLLocalizer::update: TF failed: %s", get_rt_tf().why().c_str());
    }
    return;
  }

  const Eigen::Isometry3d tf_odom = to_eigen(found->transform);
  if (!tf_odom.matrix().allFinite()) {
    if (rarely_no_tf_()) {
      get_component().warn(
        "AMCLLocalizer::update: TF %s -> %s is not finite", tf_info.odom_frame.c_str(),
        tf_info.robot_footprint_frame.c_str());
    }
    return;
  }

  // TF has no velocity: from the motion since the previous sample (the same one: kept).
  const crom::Time stamp = found->stamp;
  if (initialized_odom_ && stamp > odom_tf_stamp_) {
    odom_twist_ = twist_between(odom_, tf_odom, (stamp - odom_tf_stamp_).seconds());
  }
  odom_tf_stamp_ = stamp;

  last_odom_ = odom_;
  odom_ = tf_odom;
  last_input_time_ = stamp;

  initialized_odom_ = true;
}

void
AMCLLocalizer::predict()
{
  if (!initialized_odom_) {
    if (compute_odom_from_tf_) {
      update_odom_from_tf();
    }

    return;
  }

  if (compute_odom_from_tf_) {
    update_odom_from_tf();
  }

  const OdometryDelta delta = odometry_delta(last_odom_, odom_);

  double dx = delta.translation.x(), dy = delta.translation.y(), dz = delta.translation.z();
  double trans_len = std::sqrt(dx * dx + dy * dy + dz * dz);

  const double yaw = delta.yaw;
  double rot_len = std::abs(yaw);


  std::normal_distribution<double> noise_dx(
    0.0, std::max(std::abs(dx) * noise_translation_, 1e-12));
  std::normal_distribution<double> noise_dy(
    0.0, std::max(std::abs(dy) * noise_translation_, 1e-12));
  std::normal_distribution<double> noise_dz(
    0.0, std::max(std::abs(dz) * noise_translation_, 1e-12));
  std::normal_distribution<double> noise_yaw(
    0.0,
    std::max(rot_len * noise_rotation_ + trans_len * noise_translation_to_rotation_, 1e-12));

  for (auto & p : particles_) {
    const double noisy_dx = dx + noise_dx(rng_);
    const double noisy_dy = dy + noise_dy(rng_);
    const double noisy_dz = dz + noise_dz(rng_);

    double noisy_yaw = yaw + noise_yaw(rng_);

    p.pose = p.pose * planar_pose(noisy_dx, noisy_dy, noisy_dz, noisy_yaw);
  }

  last_odom_ = odom_;

  const Eigen::Isometry3d map2bf = getEstimatedPose();

  publishTF(*tf_rt_, compose_map_to_odom(map2bf, odom_));
  publishEstimatedPose(map2bf);
}

void
AMCLLocalizer::correct(NavState & nav_state)
{
  // Those that are not valid count for nothing: the view below leaves them out.
  const auto & perceptions = points_.read(nav_state);
  if (perceptions.empty()) {
    if (rarely_no_perceptions_()) {
      get_component().warn("There are no points perceptions");
    }
    return;
  }

  if (!nav_state.has(kKeys.base_map)) {
    if (rarely_no_map_()) {
      get_component().warn("There is no map.base map yet");
    }
    return;
  }

  const auto & map_static = nav_state.get<Costmap2D>(kKeys.base_map);
  if (map_static.getSizeInCellsX() == 0 || map_static.getSizeInCellsY() == 0 ||
    !is_positive(map_static.getResolution()))
  {
    if (rarely_no_map_()) {
      get_component().warn("The map.base map is empty");
    }
    return;
  }

  const auto & tf_info = get_tf_info();

  auto view = PointPerceptionsOpsView(perceptions);
  view.downsample(map_static.getResolution())
  .fuse(get_tf(), tf_info.robot_footprint_frame, last_input_time_)
  .filter({NAN, NAN, min_height_}, {NAN, NAN, NAN})
  .collapse({NAN, NAN, 0.1})
  .downsample(map_static.getResolution());
  const auto & filtered = view.as_points();

  if (filtered.empty()) {
    if (rarely_no_points_()) {
      get_component().warn("No points to correct");
    }
    return;
  }

  double score_sum = 0.0, best_score = 0.0;
  std::size_t scored = 0;
  for (auto & particle : particles_) {
    int hits = 0;
    int possible_hits = 0;

    for (const auto & pt : filtered) {
      const Eigen::Vector3d pt_world = particle.pose * Eigen::Vector3d(pt.x, pt.y, pt.z);

      // A point out of the map is a miss: otherwise a particle near the border, with few
      // points on the map, could match them all.
      ++possible_hits;
      unsigned int cx, cy;
      if (!map_static.worldToMap(pt_world.x(), pt_world.y(), cx, cy)) {
        continue;
      }

      uint8_t cost = map_static.getCost(cx, cy);
      if (cost == easynav::LETHAL_OBSTACLE) {
        ++hits;
      }
    }

    particle.hits += hits;
    particle.possible_hits += possible_hits;
    if (possible_hits > 0) {
      const double score = static_cast<double>(hits) / static_cast<double>(possible_hits);
      score_sum += score;
      best_score = std::max(best_score, score);
      ++scored;
    }
  }
  // Absolute scores, before the weights are normalized: they tell a lost filter apart.
  if (scored > 0) {
    quality_.add(score_sum / static_cast<double>(scored), best_score);
  }

  for (auto & particle : particles_) {
    if (particle.possible_hits > 0) {
      particle.weight = static_cast<double>(particle.hits) /
        static_cast<double>(particle.possible_hits);
    } else {
      particle.weight = 0;
    }
  }

  double total_weight = 0.0;
  for (const auto & p : particles_) {
    total_weight += p.weight;
  }

  if (total_weight > 0.0) {
    for (auto & p : particles_) {
      p.weight /= total_weight;
    }
  }
}

std::size_t
AMCLLocalizer::random_particles_to_inject() const
{
  const double n = static_cast<double>(particles_.size());
  const double share = std::min(quality_.injection_probability(), random_particles_max_fraction_);
  return static_cast<std::size_t>(std::floor(share * n + 0.5));
}

void
AMCLLocalizer::reseed(crom::Time now, const Costmap2D * map, std::size_t n_random)
{
  if (particles_.empty()) {return;}
  if (particles_[0].possible_hits == 0) {return;}

  const std::size_t N = particles_.size();
  const std::size_t N_top = N / 2;

  std::sort(
    particles_.begin(), particles_.end(),
    [](const Particle & a, const Particle & b) {
      return a.weight > b.weight;
    });

  // Fixed noise around the parent: noise from the spread of the best ones made the cloud grow
  // without bound at every reseed when the weights do not tell the particles apart. Only after
  // an initial pose, more for a while, falling to it: the particles can still move to the pose
  // that matches best without the robot moving.
  double sd_xy = min_noise_xy_, sd_yaw = min_noise_yaw_;
  if (refining_) {
    const double left = 1.0 - (now - refine_start_).seconds() / reset_refine_time_;
    if (left > 0.0) {
      // Never more than at the start, whatever the clock says
      sd_xy = std::max(sd_xy, std::min(left, 1.0) * refine_xy_);
      sd_yaw = std::max(sd_yaw, std::min(left, 1.0) * refine_yaw_);
    } else {
      refining_ = false;
    }
  }
  std::normal_distribution<double> xy_noise(0.0, sd_xy);
  std::normal_distribution<double> yaw_noise(0.0, sd_yaw);
  std::normal_distribution<double> index_dist(0.0, std::max(0.05 * static_cast<double>(N), 1e-12));

  // With one particle there is no better half to copy from
  for (std::size_t i = N_top; N_top > 0 && i < N; ++i) {
    int selected_idx;
    do {
      selected_idx = static_cast<int>(std::round(index_dist(rng_)));
    } while (selected_idx < 0 || static_cast<std::size_t>(selected_idx) >= N_top);

    const auto & ref_particle = particles_[selected_idx];

    const Eigen::Vector3d origin = ref_particle.pose.translation();

    const double new_x = origin.x() + xy_noise(rng_);
    const double new_y = origin.y() + xy_noise(rng_);

    double noisy_yaw = extractYaw(ref_particle.pose) + yaw_noise(rng_);

    particles_[i].pose = planar_pose(new_x, new_y, 0.0, noisy_yaw);
    particles_[i].weight = ref_particle.weight;
  }

  // The worst ones (the last after sorting) go to random free poses of the map: if the filter is
  // lost, one of them may land near the true pose and win the next reseeds.
  if (map && n_random > 0 && map->getSizeInCellsX() > 0 && map->getSizeInCellsY() > 0) {
    n_random = std::min(n_random, N - N_top);
    std::uniform_int_distribution<unsigned int> cell_x(0, map->getSizeInCellsX() - 1);
    std::uniform_int_distribution<unsigned int> cell_y(0, map->getSizeInCellsY() - 1);
    std::uniform_real_distribution<double> any_yaw(-M_PI, M_PI);
    std::size_t placed = 0;
    for (std::size_t tries = 0; placed < n_random && tries < 100 * n_random; ++tries) {
      const unsigned int cx = cell_x(rng_), cy = cell_y(rng_);
      const uint8_t cost = map->getCost(cx, cy);
      if (cost >= easynav::INSCRIBED_INFLATED_OBSTACLE) {continue;}  // obstacle or unknown
      double wx, wy;
      map->mapToWorld(cx, cy, wx, wy);
      auto & p = particles_[N - 1 - placed];
      p.pose = planar_pose(wx, wy, 0.0, any_yaw(rng_));
      p.weight = 0.0;  // no say in the estimate until the scans confirm it
      ++placed;
    }
  }

  for (auto & particle : particles_) {
    particle.hits = 0;
    particle.possible_hits = 0;
  }

  double total_weight = 0.0;
  for (const auto & p : particles_) {
    total_weight += p.weight;
  }
  for (auto & p : particles_) {
    // No particle hit anything: none is better than another (0 / 0 made them all NaN)
    p.weight = total_weight > 0.0 ? p.weight / total_weight : 1.0 / static_cast<double>(N);
  }
}

void
AMCLLocalizer::publishTF(crom::TfBroadcaster & tf, const Eigen::Isometry3d & map2odom)
{
  const auto & tf_info = get_tf_info();
  try {
    if (!map2odom.matrix().allFinite()) {
      throw std::runtime_error("it is not finite");
    }
    tf.send(tf_info.map_frame, tf_info.odom_frame, last_input_time_, to_transform(map2odom));
  } catch (const std::exception & e) {
    // The estimate is still kept: only the transform of this cycle is missed
    if (rarely_not_published_()) {
      get_component().warn(
        "AMCLLocalizer: %s -> %s not told: %s", tf_info.map_frame.c_str(),
        tf_info.odom_frame.c_str(), e.what());
    }
  }
}

void
AMCLLocalizer::publishParticles()
{
  const auto & tf_info = get_tf_info();

  crom::geometry_msgs::msg::PoseArray array_msg;
  array_msg.header.stamp = to_stamp(last_input_time_);
  array_msg.header.frame_id = tf_info.map_frame;
  array_msg.poses.reserve(particles_.size());
  for (const auto & p : particles_) {
    array_msg.poses.push_back(to_pose_msg(p.pose));
  }

  try {
    particles_pub_->set(array_msg);
  } catch (const crom::Error & e) {
    // The filter goes on: only who looks at the particles misses them
    if (rarely_not_published_()) {
      get_component().warn(
        "AMCLLocalizer: %zu particles not published: %s", particles_.size(), e.what());
    }
  }
}

Eigen::Isometry3d
AMCLLocalizer::getEstimatedPose() const
{
  if (particles_.empty()) {
    return Eigen::Isometry3d::Identity();
  }

  // The densest place: the particle with the most weight within estimate_cluster_radius
  const double r2 = estimate_cluster_radius_ * estimate_cluster_radius_;
  auto near = [r2](const Particle & a, const Particle & b) {
      return (a.pose.translation() - b.pose.translation()).squaredNorm() <= r2;
    };
  // Candidates to center: the heaviest particles (linear cost in the number of particles)
  std::vector<std::size_t> & order = order_;
  order.resize(particles_.size());
  std::iota(order.begin(), order.end(), 0);
  const std::size_t n_centers = std::min<std::size_t>(order.size(), 20);
  std::partial_sort(
    order.begin(), order.begin() + static_cast<std::ptrdiff_t>(n_centers), order.end(),
    [this](std::size_t a, std::size_t b) {return particles_[a].weight > particles_[b].weight;});
  std::size_t center = order[0];
  double best_mass = -1.0;
  for (std::size_t k = 0; k < n_centers; ++k) {
    const std::size_t i = order[k];
    double mass = 0.0;
    for (const auto & other : particles_) {
      if (near(particles_[i], other)) {mass += other.weight;}
    }
    // Ties (e.g. all weights equal) go to the heavier particle
    if (mass > best_mass ||
      (mass == best_mass && particles_[i].weight > particles_[center].weight))
    {
      best_mass = mass;
      center = i;
    }
  }

  // Its weighted mean position, and the heading of its best particle
  Eigen::Vector3d sum = Eigen::Vector3d::Zero();
  double total = 0.0;
  std::size_t best = center;
  for (std::size_t i = 0; i < particles_.size(); ++i) {
    if (!near(particles_[center], particles_[i])) {continue;}
    sum += particles_[i].pose.translation() * particles_[i].weight;
    total += particles_[i].weight;
    if (particles_[i].weight > particles_[best].weight) {best = i;}
  }
  const Eigen::Vector3d mean =
    total > 0.0 ? Eigen::Vector3d(sum / total) : particles_[center].pose.translation();

  return planar_pose(mean.x(), mean.y(), mean.z(), extractYaw(particles_[best].pose));
}

void
AMCLLocalizer::publishEstimatedPose(const Eigen::Isometry3d & est_pose)
{
  if (particles_.empty()) {return;}

  const std::size_t N = particles_.size();
  const std::size_t N_top = N / 2;

  const Eigen::Vector3d mean = est_pose.translation();
  const Eigen::Matrix3d cov = computeCovariance(particles_, 0, N_top, mean);
  double yaw_variance = computeYawVariance(particles_, 0, N_top);

  const auto & tf_info = get_tf_info();
  crom::geometry_msgs::msg::PoseWithCovarianceStamped msg;
  msg.header.stamp = to_stamp(last_input_time_);
  msg.header.frame_id = tf_info.map_frame;

  msg.pose.pose = to_pose_msg(est_pose);
  msg.pose.pose.position.z = 0.0;

  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 3; ++c) {
      msg.pose.covariance[6 * r + c] = cov(r, c);
    }
  }
  msg.pose.covariance[6 * 5 + 5] = yaw_variance;

  try {
    estimate_pub_->set(msg);
  } catch (const crom::Error & e) {
    if (rarely_not_published_()) {
      get_component().warn("AMCLLocalizer: estimated pose not published: %s", e.what());
    }
  }
}

crom::nav_msgs::msg::Odometry
AMCLLocalizer::get_pose()
{
  crom::nav_msgs::msg::Odometry odom_msg;

  odom_msg.header.stamp = to_stamp(last_input_time_);
  const auto & tf_info = get_tf_info();
  odom_msg.header.frame_id = tf_info.map_frame;
  odom_msg.child_frame_id = tf_info.robot_footprint_frame;

  odom_msg.pose.pose = to_pose_msg(getEstimatedPose());

  if (!particles_.empty()) {
    const std::size_t N = particles_.size();
    const std::size_t N_top = N / 2;

    std::vector<Particle> & sorted_particles = sorted_particles_;
    sorted_particles = particles_;
    std::sort(
      sorted_particles.begin(), sorted_particles.end(),
      [](const Particle & a, const Particle & b) {
        return a.weight > b.weight;
      });

    const Eigen::Vector3d mean = computeMean(sorted_particles, 0, N_top);
    const Eigen::Matrix3d cov = computeCovariance(sorted_particles, 0, N_top, mean);
    double yaw_var = computeYawVariance(sorted_particles, 0, N_top);

    for (int r = 0; r < 3; ++r) {
      for (int c = 0; c < 3; ++c) {
        odom_msg.pose.covariance[6 * r + c] = cov(r, c);
      }
    }

    odom_msg.pose.covariance[6 * 5 + 5] = yaw_var;
  }

  odom_msg.twist.twist = odom_twist_;

  return odom_msg;
}

}  // namespace easynav

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(easynav::AMCLLocalizer, easynav::LocalizerMethodBase)
