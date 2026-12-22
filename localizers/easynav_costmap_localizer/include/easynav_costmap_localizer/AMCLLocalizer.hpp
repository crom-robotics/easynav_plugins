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
/// \brief Declaration of the AMCLLocalizer method.

#ifndef EASYNAV_COSTMAP_LOCALIZER__AMCLLOCALIZER_HPP_
#define EASYNAV_COSTMAP_LOCALIZER__AMCLLOCALIZER_HPP_

#include <chrono>
#include <cstdint>
#include <limits>
#include <mutex>
#include <optional>
#include <random>
#include <vector>

#include "Eigen/Geometry"

#include "crom/crom.hpp"

#include "crom/geometry_msgs/msg/pose_array.hpp"
#include "crom/geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "crom/geometry_msgs/msg/twist.hpp"
#include "crom/diagnostic_msgs/msg/diagnostic_array.hpp"
#include "crom/nav_msgs/msg/odometry.hpp"

#include "easynav_common/Diagnostics.hpp"
#include "easynav_common/types/NavState.hpp"
#include "easynav_core/LocalizerMethodBase.hpp"
#include "easynav_sensors/types/PointPerception.hpp"
#include "easynav_costmap_common/costmap_2d.hpp"
#include "easynav_costmap_localizer/LocalizationQuality.hpp"

namespace easynav
{

/// \brief Structure representing a single particle in the AMCL algorithm.
struct Particle
{
  Eigen::Isometry3d pose {Eigen::Isometry3d::Identity()};  ///< Estimated pose of the particle.
  int hits {0};             ///< Number of sensor matches (hits) for this particle.
  int possible_hits {0};    ///< Maximum number of possible hits.
  double weight {0.0};      ///< Normalized importance weight of the particle.
};

/// \brief Motion between two odometry poses as the filter uses it: the whole translation, and
/// of the rotation only its yaw (roll and pitch are dropped).
struct OdometryDelta
{
  Eigen::Vector3d translation {Eigen::Vector3d::Zero()};  ///< In the frame of the first pose.
  double yaw {0.0};                                        ///< In (-pi, pi].
};

/// \brief The motion that takes \p from to \p to: from^-1 * to.
OdometryDelta odometry_delta(const Eigen::Isometry3d & from, const Eigen::Isometry3d & to);

/// \brief map -> odom from map -> robot and odom -> robot: map2robot * odom2robot^-1.
Eigen::Isometry3d compose_map_to_odom(
  const Eigen::Isometry3d & map2robot, const Eigen::Isometry3d & odom2robot);

/// \brief Velocity (frame of \p from) that moves \p from to \p to in \p dt seconds.
crom::geometry_msgs::msg::Twist twist_between(
  const Eigen::Isometry3d & from, const Eigen::Isometry3d & to, double dt);

/// \brief A localization method implementing a simplified AMCL (Adaptive Monte Carlo Localization)
/// approach.
/**
 * The real-time update reads the odometry (topic "odom", or the transform odom -> robot
 * footprint), moves the particles and tells map -> odom. The other update attends the initial
 * poses (topic "initialpose"), weighs the particles against the static map of the NavState
 * ("map.base") with its point perceptions, reseeds them and publishes them
 * ("<node>/<plugin>/particles"). The estimate is published on "<node>/<plugin>/pose".
 *
 * Both updates leave in the NavState "robot_pose" (nav_msgs/Odometry) and
 * "localizer.amcl.covariance_trace"; the other update also "localizer.amcl.match_score" and
 * "localizer.amcl.quality_ratio" once it weighed the particles.
 */
class AMCLLocalizer : public LocalizerMethodBase
{
public:
  /// Most particles it accepts ("num_particles").
  static constexpr std::int64_t kMaxParticles = 100000;

  AMCLLocalizer();
  ~AMCLLocalizer() override;

  /**
   * @brief Initializes the localization method.
   *
   * Reads its parameters, opens its inputs and outputs, and draws the particles.
   *
   * @throws std::runtime_error on a parameter out of range.
   */
  void on_initialize() override;

  /**
   * @brief Real-time update: odometry, prediction and map -> odom.
   *
   * @param nav_state The navigation state: "robot_pose" and the spread of the estimate.
   */
  void update_rt(NavState & nav_state) override;

  /**
   * @brief The update that is not real-time: initial poses, correction, reseed, particles.
   *
   * @param nav_state The navigation state: it reads "map.base" and the point perceptions,
   *   and leaves "robot_pose" and its metrics.
   */
  void update(NavState & nav_state) override;

  /**
   * @brief Gets the current estimated pose as a transform.
   *
   * @return The transform from map to base footprint frame.
   */
  Eigen::Isometry3d getEstimatedPose() const;

  /**
   * @brief Gets the current estimated pose as an Odometry message.
   *
   * @return A crom::nav_msgs::msg::Odometry message containing the estimated pose.
   */
  crom::nav_msgs::msg::Odometry get_pose();

protected:
  /**
   * @brief Tells the transform between map and odom.
   *
   * @param tf The broadcaster of the thread that tells it.
   * @param map2odom The transform to be told.
   */
  void publishTF(crom::TfBroadcaster & tf, const Eigen::Isometry3d & map2odom);

  /**
   * @brief Publishes the current set of particles.
   */
  void publishParticles();

  /**
   * @brief Publishes the estimated pose with covariance.
   *
   * @param est_pose The estimated transform to be published.
   */
  void publishEstimatedPose(const Eigen::Isometry3d & est_pose);

  /**
   * @brief Applies the motion model to update particle poses, and tells map -> odom.
   *
   */
  void predict();

  /**
   * @brief Applies the sensor model to update particle weights: the valid point perceptions
   * of \p nav_state against its "map.base".
   */
  void correct(NavState & nav_state);

  /**
   * @brief Replaces the worse half of the particles with copies of the better half.
   * @param now The time of the update (for the refinement after an initial pose).
   * @param map With it, the `n_random` worst particles get random free poses of the map instead
   *   (kidnapping recovery).
   * @param n_random How many of the worst particles to place at random.
   */
  void reseed(crom::Time now, const Costmap2D * map = nullptr, std::size_t n_random = 0);

  /// @brief How many particles to place at random at the next reseed (from the quality drop).
  std::size_t random_particles_to_inject() const;

  /// @brief Takes the latest odometry message that arrived, if any. Real-time update only.
  void read_odometry();

  /// @brief Takes an odometry message. One that makes no sense is refused, with a warning.
  void on_odometry(const crom::nav_msgs::msg::Odometry & msg);

  /// @brief Attends every initial pose that arrived, in order. The other update only.
  void read_initial_poses(crom::Time now);

  /**
   * @brief Draws the particles again around a pose. One that makes no sense, or in another
   * frame, is refused, with a warning.
   *
   * @param msg The initial pose with covariance, in the map frame.
   * @param now The time of the update it is attended in.
   * @param tf The broadcaster of the thread that attends it.
   * @return Whether it was taken.
   */
  bool on_initial_pose(
    const crom::geometry_msgs::msg::PoseWithCovarianceStamped & msg, crom::Time now,
    crom::TfBroadcaster & tf);

  /// @brief Keeps the last known pose after a reconfiguration ("initial_pose.use_last_known"):
  /// the update that follows starts from it.
  void on_last_known_pose(
    const crom::geometry_msgs::msg::PoseWithCovarianceStamped & pose) override;

  /// @brief Starts from the last known pose, if one is waiting.
  void apply_last_known_pose(crom::Time now, crom::TfBroadcaster & tf);

  /**
   * @brief Update odom from TFs instead of a odom topic
   *
   */
  void update_odom_from_tf();

  /// @brief How well the particles explain the sensors (see LocalizationQuality).
  LocalizationQuality quality_;

  /// @brief At most this share of the particles is placed at random in a reseed (0: never).
  double random_particles_max_fraction_ {0.0};

  /// @brief The estimate is the weighted mean of the particles within this distance (m) of the
  /// densest one: far particles (e.g. random ones) never drag it to a point in between.
  double estimate_cluster_radius_ {1.0};

  /// Tell map -> odom: one for each thread that does (real-time update, and the other).
  std::optional<crom::TfBroadcaster> tf_rt_;
  std::optional<crom::TfBroadcaster> tf_;

  /// The particle cloud, for visualization. Used under particles_mutex_.
  std::optional<crom::Out<crom::geometry_msgs::msg::PoseArray>> particles_pub_;

  /// The estimated robot pose with covariance. Used under particles_mutex_.
  std::optional<crom::Out<crom::geometry_msgs::msg::PoseWithCovarianceStamped>> estimate_pub_;

  /// Odometry messages: read in the real-time update.
  std::optional<crom::In<crom::nav_msgs::msg::Odometry>> odom_in_;

  /// Initial poses: read in the update that is not real-time.
  std::optional<crom::In<crom::geometry_msgs::msg::PoseWithCovarianceStamped>> init_pose_in_;

  /// How sure it is, for whoever looks: "diagnostics", from the update that is not real-time.
  std::optional<Diagnostics> diagnostics_;
  void publish_diagnostics(crom::Time now, const crom::nav_msgs::msg::Odometry & odom);
  /// What the sensors in no group see, each in its frame: read from the NavState.
  PointPerceptionsReader points_;

  /// @brief Leaves the pose and the spread of the estimate in the NavState.
  void leave_pose(NavState & nav_state, const crom::nav_msgs::msg::Odometry & odom);

  /// Room for get_pose() and getEstimatedPose(): the real-time update allocates nothing.
  std::vector<Particle> sorted_particles_;
  mutable std::vector<std::size_t> order_;

  /// @brief Whether to start from the last known pose after a reconfiguration.
  bool use_last_known_pose_ {true};

  /// The last known pose, until an update starts from it.
  std::optional<crom::geometry_msgs::msg::PoseWithCovarianceStamped> last_known_pose_;

  /// List of particles representing the belief distribution.
  std::vector<Particle> particles_;

  /// Guards the particles, the odometry and the outputs: update_rt() runs on the real-time
  /// thread, update() on the other one.
  std::mutex particles_mutex_;

  /// Random number generator used for sampling noise.
  std::mt19937 rng_;

  /// Translational noise standard deviation.
  double noise_translation_ {0.01};

  /// Rotational noise standard deviation.
  double noise_rotation_ {0.01};

  /// Coupling noise between translation and rotation.
  double noise_translation_to_rotation_ {0.01};

  /// Minimum translation noise threshold.
  double min_noise_xy_ {0.05};

  /// Minimum yaw noise threshold.
  double min_noise_yaw_ {0.05};

  /// Points below this height (m, robot footprint frame) are ignored: floor hits
  double min_height_ {0.1};

  /// After an initial pose, for this long (s), the reseeds spread the new particles more: a robot
  /// standing still has no motion noise, and the cloud would settle where it first converged.
  double reset_refine_time_ {3.0};

  /// That extra spread at the start, as a fraction of the initial pose's deviation; it falls to
  /// min_noise_* by the end of reset_refine_time.
  double reset_refine_noise_ {0.25};

  /// Refining after an initial pose: since when, and its starting deviations (m, rad).
  bool refining_ {false};
  crom::Time refine_start_;
  double refine_xy_ {0.0};
  double refine_yaw_ {0.0};

  /// Whether to use TFs to compute odom
  bool compute_odom_from_tf_ {false};

  /// Last odometry transform received.
  Eigen::Isometry3d odom_ {Eigen::Isometry3d::Identity()};

  /// Previous odometry transform (used to compute deltas).
  Eigen::Isometry3d last_odom_ {Eigen::Isometry3d::Identity()};

  /// Flag indicating if the odometry has been initialized.
  bool initialized_odom_ = false;

  /// Robot velocity from the odometry (robot frame), reported in robot_pose.
  crom::geometry_msgs::msg::Twist odom_twist_;

  /// Stamp of odom_ when taken from TF.
  crom::Time odom_tf_stamp_;

  /// Time interval (in seconds) after which the particles should be reseeded; infinity: never.
  double reseed_time_ {std::numeric_limits<double>::infinity()};

  /// Timestamp of the last input message (odometry or transform).
  crom::Time last_input_time_;

  /// Timestamp of the last reseed event.
  crom::Time last_reseed_;

  /// Messages that an update would repeat in every cycle are said once per second.
  crom::Throttle rarely_no_tf_ {std::chrono::seconds(1)};
  crom::Throttle rarely_bad_odom_ {std::chrono::seconds(1)};
  crom::Throttle rarely_no_perceptions_ {std::chrono::seconds(1)};
  crom::Throttle rarely_no_map_ {std::chrono::seconds(1)};
  crom::Throttle rarely_no_points_ {std::chrono::seconds(1)};
  crom::Throttle rarely_not_published_ {std::chrono::seconds(1)};
};

}  // namespace easynav

#endif  // EASYNAV_COSTMAP_LOCALIZER__AMCLLOCALIZER_HPP_
