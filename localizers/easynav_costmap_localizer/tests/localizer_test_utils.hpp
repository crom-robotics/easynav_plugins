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
/// \brief What the tests of AMCLLocalizer share: a localizer with its insides open, in a
/// component of its own, and the messages they give it.

#ifndef LOCALIZERS__EASYNAV_COSTMAP_LOCALIZER__TESTS__LOCALIZER_TEST_UTILS_HPP_
#define LOCALIZERS__EASYNAV_COSTMAP_LOCALIZER__TESTS__LOCALIZER_TEST_UTILS_HPP_

#include <cmath>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>

#include "gtest/gtest.h"

#include "crom/diagnostic_msgs/msg/diagnostic_array.hpp"
#include "crom/geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "crom/nav_msgs/msg/odometry.hpp"

#include "easynav_common/TFInfo.hpp"
#include "easynav_common/Time.hpp"
#include "easynav_common/Transforms.hpp"
#include "easynav_common/NodeNavState.hpp"
#include "easynav_common/testing/Domain.hpp"
#include "easynav_common/types/NavState.hpp"
#include "easynav_sensors/testing/Sensors.hpp"
#include "easynav_costmap_localizer/AMCLLocalizer.hpp"
#include "easynav_sensors/types/PointPerception.hpp"

namespace localizer_testing
{

class TestAMCLLocalizer : public easynav::AMCLLocalizer
{
public:
  using easynav::AMCLLocalizer::correct;
  using easynav::AMCLLocalizer::estimate_pub_;
  using easynav::AMCLLocalizer::init_pose_in_;
  using easynav::AMCLLocalizer::initialized_odom_;
  using easynav::AMCLLocalizer::last_input_time_;
  using easynav::AMCLLocalizer::odom_in_;
  using easynav::AMCLLocalizer::on_initial_pose;
  using easynav::AMCLLocalizer::on_odometry;
  using easynav::AMCLLocalizer::particles_;
  using easynav::AMCLLocalizer::particles_pub_;
  using easynav::AMCLLocalizer::predict;
  using easynav::AMCLLocalizer::quality_;
  using easynav::AMCLLocalizer::random_particles_to_inject;
  using easynav::AMCLLocalizer::reseed;
  using easynav::AMCLLocalizer::tf_;
  using easynav::AMCLLocalizer::update_odom_from_tf;

  double min_height() const {return min_height_;}
  double reseed_time() const {return reseed_time_;}

  using easynav::AMCLLocalizer::points_;

  /// An initial pose as the update that is not real-time attends it, at time \p now.
  bool set_initial_pose(
    const crom::geometry_msgs::msg::PoseWithCovarianceStamped & msg, crom::Time now = crom::Time())
  {
    return on_initial_pose(msg, now, *tf_);
  }

  /// Every particle at one pose, with the same weight.
  void place_all(double x, double y, double yaw, double z = 0.0)
  {
    for (auto & p : particles_) {
      p.pose = easynav::isometry_from_xy_yaw(x, y, yaw);
      p.pose.translation().z() = z;
      p.weight = 1.0 / static_cast<double>(particles_.size());
    }
  }
};

inline double yaw_of(const Eigen::Isometry3d & pose)
{
  return easynav::get_rpy(pose.linear()).z();
}

/// The smallest turn from \p b to \p a.
inline double angle_diff(double a, double b)
{
  return std::remainder(a - b, 2.0 * M_PI);
}

inline crom::nav_msgs::msg::Odometry odometry_at(
  double x, double y, double yaw, crom::Time stamp = crom::Time())
{
  crom::nav_msgs::msg::Odometry odom;
  odom.header.frame_id = easynav::get_tf_info().odom_frame;
  odom.header.stamp = easynav::to_stamp(stamp);
  odom.child_frame_id = easynav::get_tf_info().robot_footprint_frame;
  odom.pose.pose.position.x = x;
  odom.pose.pose.position.y = y;
  odom.pose.pose.orientation = easynav::quaternion_from_yaw(yaw);
  return odom;
}

/// A pose in the map with the given deviations (m, rad).
inline crom::geometry_msgs::msg::PoseWithCovarianceStamped initial_pose_at(
  double x, double y, double yaw, double std_xy = 0.0, double std_yaw = 0.0)
{
  crom::geometry_msgs::msg::PoseWithCovarianceStamped msg;
  msg.header.frame_id = easynav::get_tf_info().map_frame;
  msg.pose.pose.position.x = x;
  msg.pose.pose.position.y = y;
  msg.pose.pose.orientation = easynav::quaternion_from_yaw(yaw);
  msg.pose.covariance.fill(0.0);
  msg.pose.covariance[0] = std_xy * std_xy;
  msg.pose.covariance[7] = std_xy * std_xy;
  msg.pose.covariance[35] = std_yaw * std_yaw;
  return msg;
}

/// Parameters of a localizer whose particles start at one point and move without noise.
inline easynav::testing::Parameters exact(
  const std::string & plugin, int particles = 20, double x = 0.0, double y = 0.0,
  double yaw = 0.0)
{
  return easynav::testing::Parameters()
         .set(plugin + ".num_particles", particles)
         .set(plugin + ".initial_pose.x", x)
         .set(plugin + ".initial_pose.y", y)
         .set(plugin + ".initial_pose.yaw", yaw)
         .set(plugin + ".initial_pose.std_dev_xy", 1e-12)
         .set(plugin + ".initial_pose.std_dev_yaw", 1e-12)
         .set(plugin + ".noise_translation", 1e-12)
         .set(plugin + ".noise_rotation", 1e-12)
         .set(plugin + ".noise_translation_to_rotation", 1e-12)
         .set(plugin + ".min_noise_xy", 1e-12)
         .set(plugin + ".min_noise_yaw", 1e-12);
}

/// What the maps manager does for a localizer: the static map, "map.base" in the NavState,
/// written as "maps_manager_node".
class MapServer
{
public:
  explicit MapServer(const easynav::NavState & state)
  : nav_state_(state.view("maps_manager_node")) {}

  void tell(const easynav::Costmap2D & map) {nav_state_.set("map.base", map);}

private:
  easynav::NavState nav_state_;
};

/// What a monitor sees of the localizer on "/diagnostics": its last status.
class Diagnostics
{
public:
  Diagnostics()
  : node_("monitor", "/", easynav::testing::Parameters().arguments()),
    in_(node_.connect_in<crom::diagnostic_msgs::msg::DiagnosticArray>("/diagnostics"))
  {}

  /// The last status of the localizer, if it published one.
  std::optional<crom::diagnostic_msgs::msg::DiagnosticStatus> status()
  {
    in_.drain(
      [&](const crom::diagnostic_msgs::msg::DiagnosticArray & array, const crom::SampleInfo &) {
        for (const auto & status : array.status) {
          if (status.name == "localizer") {last_ = status;}
        }
      });
    return last_;
  }

  /// A value of its last status, if there is one.
  std::optional<double> value(const std::string & key)
  {
    const auto last = status();
    if (!last) {return std::nullopt;}
    for (const auto & kv : last->values) {
      if (kv.key == key) {return std::stod(kv.value);}
    }
    return std::nullopt;
  }

private:
  crom::Component node_;
  crom::In<crom::diagnostic_msgs::msg::DiagnosticArray> in_;
  std::optional<crom::diagnostic_msgs::msg::DiagnosticStatus> last_;
};

/// A localizer in a component of its own. The domain goes first: it must outlive them.
class LocalizerTest : public ::testing::Test
{
protected:
  static constexpr char kPlugin[] = "test";

  /// The localizer, in a new component "localizer_node", with a navigation state of its
  /// own: a first start. The ones there were go first.
  std::shared_ptr<TestAMCLLocalizer> make(
    const easynav::testing::Parameters & parameters = easynav::testing::Parameters(),
    const std::string & plugin = kPlugin)
  {
    new_state();
    return make_again(parameters, plugin);
  }

  /// The localizer made again on the navigation state there was: what a reconfiguration does.
  std::shared_ptr<TestAMCLLocalizer> make_again(
    const easynav::testing::Parameters & parameters = easynav::testing::Parameters(),
    const std::string & plugin = kPlugin)
  {
    localizer_.reset();
    node_.reset();
    last_pose_.reset();
    node_ = std::make_unique<crom::Component>("localizer_node", "/", parameters.arguments());
    localizer_ = std::make_shared<TestAMCLLocalizer>();
    localizer_->initialize(*node_, plugin);
    return localizer_;
  }

  /// An empty navigation state, and the views of who writes and reads in it.
  void new_state()
  {
    state_ = easynav::NavState();
    nav_state_.use(state_);
    map_server_ = MapServer(state_);
    sensors_ = easynav::testing::Sensors(state_);
    reader_ = state_.view("controller_node");
  }

  /// Real-time updates, in real-time cycles of the component, as its node runs them.
  void update_rt(std::uint64_t cycles = 1)
  {
    easynav::testing::in_rt_cycles(
      *node_, [&](crom::Cycle & cycle) {
        localizer_->internal_update_rt(cycle, nav_state_.begin_rt());
      }, cycles);
    read_pose();
  }

  /// The other updates, in main cycles of the component, as its node runs them.
  void update(std::uint64_t cycles = 1)
  {
    easynav::testing::in_cycles(
      *node_, [&](crom::Cycle & cycle) {
        localizer_->internal_update(cycle, nav_state_.begin());
      }, cycles);
    read_pose();
  }

  /// One correction alone, on the view of the cycle that is not real-time.
  void correct() {localizer_->correct(nav_state_.begin());}

  /// What another node reads now in the NavState: "robot_pose", if somebody left it.
  void read_pose()
  {
    reader_.begin_cycle();
    if (reader_.has("robot_pose")) {
      last_pose_ = reader_.get<crom::nav_msgs::msg::Odometry>("robot_pose");
    }
  }

  /// The pose another node reads in the NavState ("robot_pose").
  crom::nav_msgs::msg::Odometry last_pose() const
  {
    EXPECT_TRUE(last_pose_.has_value()) << "the localizer gave no pose";
    return last_pose_.value_or(crom::nav_msgs::msg::Odometry());
  }

  /// A metric of the localizer as another node reads it now ("localizer.amcl.<name>").
  std::optional<double> metric(const std::string & name)
  {
    const std::string key = "localizer.amcl." + name;
    reader_.begin_cycle();
    return reader_.has(key) ? std::optional<double>(reader_.get<double>(key)) : std::nullopt;
  }

  /// A component of somebody else: the robot, RViz...
  static crom::Component other(const std::string & name)
  {
    return crom::Component(name, "/", easynav::testing::Parameters().arguments());
  }

  /// The points of a wall \p ahead m in front of the robot, as its laser sees them.
  easynav::PointPerception wall_ahead(float ahead = 1.0f, int half_points = 10) const
  {
    easynav::PointPerception perception;
    perception.frame_id = easynav::get_tf_info().robot_footprint_frame;
    perception.stamp = node_->now();
    perception.valid = true;
    for (int i = -half_points; i <= half_points; ++i) {
      perception.data.push_back(pcl::PointXYZ(ahead, 0.05f * static_cast<float>(i), 0.3f));
    }
    return perception;
  }

  easynav::testing::Domain domain_;
  std::unique_ptr<crom::Component> node_;
  std::shared_ptr<TestAMCLLocalizer> localizer_;
  std::optional<crom::nav_msgs::msg::Odometry> last_pose_;
  /// The state, the views of the node of the localizer, and of who it shares it with.
  easynav::NavState state_;
  easynav::NodeNavState nav_state_ {"localizer_node"};
  MapServer map_server_ {state_};
  easynav::testing::Sensors sensors_ {state_};
  easynav::NavState reader_ {state_.view("controller_node")};
};

}  // namespace localizer_testing

#endif  // LOCALIZERS__EASYNAV_COSTMAP_LOCALIZER__TESTS__LOCALIZER_TEST_UTILS_HPP_
