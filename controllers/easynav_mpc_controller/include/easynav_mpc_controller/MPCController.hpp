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
#include "crom/geometry_msgs/msg/twist_stamped.hpp"
#include "crom/nav_msgs/msg/odometry.hpp"
#include "crom/nav_msgs/msg/path.hpp"
#include "crom/sensor_msgs/msg/point_cloud2.hpp"
#include "pcl/point_cloud.h"
#include "pcl/point_types.h"

#include "easynav_common/types/NavState.hpp"
#include "easynav_common/types/TFInfo.hpp"
#include "easynav_core/ControllerMethodBase.hpp"
#include "easynav_core/RobotLimits.hpp"
#include "easynav_sensors/types/PointPerception.hpp"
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
/// It reads the navigation state: "path" (nav_msgs/Path), "robot_pose" (nav_msgs/Odometry), the
/// point perceptions of the sensors in no group, "navigation_state" and
/// "goal_tolerance.position" / ".yaw"; and leaves its command there as "cmd_vel"
/// (geometry_msgs/TwistStamped).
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
  void update_rt(NavState & nav_state) override;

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
  /// own body seen by its sensors), at \p pose. \p now stamps what it publishes.
  /// Good until the next call.
  const std::vector<Eigen::Vector3d> & obstacle_points(
    const NavState & nav_state, const mpc::StateVector & pose, crom::Time now);
  /// Leaves the command in the navigation state ("cmd_vel"), stamped \p now.
  void publish_command(NavState & nav_state, const mpc::StateVector & v, crom::Time now);
  void stop(NavState & nav_state, crom::Time now);
  /// The velocity braking from the current one within the deceleration limits.
  mpc::StateVector braking(double dt) const;
  void publish_paths(
    const std::vector<mpc::StateVector> & predicted,
    const std::vector<mpc::StateVector> & reference, const std::string & frame, crom::Time now);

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

  mpc::StateVector velocity_;  ///< Robot's velocity estimate (model's layout).
  mpc::StateVector last_cmd_;
  mpc::StateVector zero_cmd_;  ///< A stop.
  mpc::StateVector turn_cmd_;  ///< A turn in place.
  mpc::StateVector pose_;      ///< The robot's pose (model's layout).
  std::optional<crom::Time> last_update_;  ///< Time of the last cycle.
  bool aligning_ {false};   ///< At the goal, turning to its heading.
  bool rotating_ {false};   ///< Turning in place towards the path before following it.
  mpc::MPCResult last_result_;

  double path_smoothing_param_ {-1.0};  ///< "path_smoothing"; negative: from the limits.
  bool legacy_limits_given_ {false};    ///< Deprecated limits of this plugin are configured.
  bool limits_checked_ {false};         ///< check_limits_once() ran since on_initialize().

  // Written by the real-time cycle only.
  PointPerceptionsReader points_;  ///< What the sensors in no group see, each in its frame.
  std::optional<crom::Out<crom::nav_msgs::msg::Path>> predicted_pub_;
  std::optional<crom::Out<crom::nav_msgs::msg::Path>> reference_pub_;
  std::optional<crom::Out<crom::sensor_msgs::msg::PointCloud2>> obstacles_pub_;
  crom::geometry_msgs::msg::TwistStamped cmd_vel_;
  // What it takes the obstacles from the points with, and what it publishes: kept, so that a
  // cycle allocates nothing once warm.
  PointPerceptionsOpsView view_;
  std::vector<double> box_min_, box_max_;
  std::vector<mpc::AxisLimits> axes_;
  pcl::PointCloud<pcl::PointXYZ> cloud_, kept_;
  std::vector<Eigen::Vector3d> obstacle_points_;
  crom::sensor_msgs::msg::PointCloud2 obstacles_msg_;
  crom::nav_msgs::msg::Path path_msg_;
  TFInfo tf_info_;  ///< The frames of the cycle in progress.
};

}  // namespace easynav

#endif  // EASYNAV_MPC_CONTROLLER__MPCCONTROLLER_HPP_
