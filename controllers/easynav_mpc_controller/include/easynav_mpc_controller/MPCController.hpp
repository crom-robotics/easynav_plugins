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

#ifndef EASYNAV_MPC_CONTROLLER__MPCCONTROLLER_HPP_
#define EASYNAV_MPC_CONTROLLER__MPCCONTROLLER_HPP_

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "Eigen/Core"
#include "crom/crom.hpp"
#include "easynav_interfaces/msg/navigation_state.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/path.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"

#include "easynav_common/types/NavState.hpp"
#include "easynav_common/types/TFInfo.hpp"
#include "easynav_core/ControllerMethodBase.hpp"
#include "easynav_core/RobotLimits.hpp"
#include "easynav_sensors/PointPerceptionsReader.hpp"
#include "easynav_mpc_controller/MPCOptimizer.hpp"
#include "easynav_mpc_controller/Obstacles.hpp"
#include "easynav_mpc_controller/Reference.hpp"

namespace easynav
{

/// @brief Model predictive controller: tracks the path with a linear time-varying MPC.
///
/// Each cycle samples a reference along the path ahead (at the speed its curvature, the goal and
/// the obstacles allow), linearizes the motion model (diff, omni, ackermann or aerial) around the
/// previous solution and solves a QP over the horizon with OSQP, with the robot limits as
/// constraints and half-planes keeping the robot's shape off the perceived obstacles.
///
/// For whoever looks, it publishes "<node>/<plugin>/predicted" and ".../reference" (the poses of
/// the horizon) and ".../obstacles" (the points it avoids, at most "obstacles_capacity" bytes).
class MPCController : public ControllerMethodBase
{
public:
  /// Largest "obstacles" message, unless "obstacles_capacity" says otherwise (bytes).
  static constexpr std::int64_t kObstaclesCapacity = 1024 * 1024;

  MPCController() = default;
  ~MPCController() override = default;

  void on_initialize() override;
  void update_rt(crom::Cycle & cycle, NavState & nav_state) override;

  /// The QP status and solve time of the last cycle (tests, diagnostics).
  const mpc::MPCResult & last_result() const {return last_result_;}

protected:
  /// Robot limits to the optimizer's per-axis limits and the reference's speed limits.
  void apply_limits(const RobotLimits & limits);
  /// The path smoothing that goes with the limits, unless "path_smoothing" gives one.
  void apply_path_smoothing();
  /// The limits as the node has them once it runs this plugin: the first cycle after
  /// on_initialize() takes them whole, with this plugin's deprecated ones.
  void check_limits_once();
  /// The perceived points the MPC avoids, in the map frame: not those on the robot itself (its
  /// own body seen by its sensors), at \p pose. \p now (ns) stamps what it publishes.
  std::vector<Eigen::Vector3d> obstacle_points(
    const NavState & nav_state, const Eigen::VectorXd & pose, std::int64_t now);
  /// Gives the command (set_command()), stamped \p now (ns).
  void publish_command(NavState & nav_state, const Eigen::VectorXd & v, std::int64_t now);
  void stop(NavState & nav_state, std::int64_t now);
  /// The velocity braking from the current one within the deceleration limits.
  Eigen::VectorXd braking(double dt) const;
  void publish_paths(
    const std::vector<Eigen::VectorXd> & predicted, const std::vector<Eigen::VectorXd> & reference,
    const std::string & frame, std::int64_t now);

  mpc::MotionModel model_ {mpc::MotionModel::Diff};
  mpc::ModelLayout layout_ {mpc::MotionModel::Diff};
  mpc::MPCOptimizer optimizer_;
  mpc::Reference reference_;
  mpc::Obstacles obstacles_;
  mpc::RobotShape shape_;
  mpc::SpeedLimits speed_limits_;
  RobotLimits limits_;        ///< The ones applied.
  RobotLimits owner_limits_;  ///< What their owner said in the last cycle.
  double robot_height_ {0.5};

  double latency_ {0.0};
  double rotate_to_heading_angle_ {0.785};
  double xy_goal_tolerance_ {0.2};
  double yaw_goal_tolerance_ {0.2};
  double goal_align_gain_ {1.0};
  double min_height_ {0.1};
  bool use_odometry_velocity_ {false};

  Eigen::VectorXd velocity_;  ///< Robot's velocity estimate (model's layout).
  Eigen::VectorXd last_cmd_;
  std::optional<std::int64_t> last_update_;  ///< Time of the last cycle (ns).
  bool aligning_ {false};   ///< At the goal, turning to its heading.
  bool rotating_ {false};   ///< Turning in place towards the path before following it.
  mpc::MPCResult last_result_;

  double path_smoothing_param_ {-1.0};  ///< "path_smoothing"; negative: from the limits.
  bool legacy_limits_given_ {false};    ///< Deprecated limits of this plugin are configured.
  bool limits_checked_ {false};         ///< check_limits_once() ran since on_initialize().

  // Written by the real-time cycle only.
  std::optional<crom::In<nav_msgs::msg::Path>> plan_;  ///< The path to follow: "/plan".
  /// Where the robot is, and how it moves: "/odometry/filtered".
  std::optional<crom::In<nav_msgs::msg::Odometry>> robot_pose_;
  /// What the sensors see, each in its frame: "/perceptions/points".
  std::optional<PointPerceptionsReader> perceptions_;
  /// Is there a mission, and its tolerances: "/navigation_state".
  std::optional<crom::In<easynav_interfaces::msg::NavigationState>> navigation_state_;
  std::optional<crom::Out<nav_msgs::msg::Path>> predicted_pub_;
  std::optional<crom::Out<nav_msgs::msg::Path>> reference_pub_;
  std::optional<crom::Out<sensor_msgs::msg::PointCloud2>> obstacles_pub_;
  geometry_msgs::msg::TwistStamped cmd_vel_;
  TFInfo tf_info_;  ///< The frames of the cycle in progress.
};

}  // namespace easynav

#endif  // EASYNAV_MPC_CONTROLLER__MPCCONTROLLER_HPP_
