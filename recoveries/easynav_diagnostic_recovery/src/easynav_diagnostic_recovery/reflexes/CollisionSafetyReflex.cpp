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
/// \brief Implementation of the CollisionSafetyReflex plugin.

#include "easynav_diagnostic_recovery/reflexes/CollisionSafetyReflex.hpp"

#include <algorithm>
#include <cmath>
#include <string>

#include "easynav_common/TFInfo.hpp"
#include "easynav_common/Time.hpp"
#include "easynav_sensors/types/PointPerception.hpp"

namespace easynav
{

namespace
{

// A marker with no points and a short frame name is about 300 bytes on the wire.
constexpr std::size_t kMarkersBytes = 2048;
constexpr std::size_t kPointBytes = 24;
constexpr std::size_t kMarkersWithFrame = 3;

}  // namespace

void
CollisionSafetyReflex::on_initialize()
{
  debug_markers_ = parameter("debug_markers", false);
  brake_acc_ = parameter("brake_acc", 0.5);
  safety_margin_ = parameter("safety_margin", 0.1);
  z_min_filter_ = parameter("z_min_filter", 0.0);
  downsample_leaf_size_ = parameter("downsample_leaf_size", 0.1);

  // The robot's shape: "system_node.robot_geometry".
  const auto geometry = get_robot_geometry();
  robot_radius_ = geometry.radius;
  robot_height_ = geometry.height;
  // Its transforms are made here: later it would be in its first real-time cycle.
  (void)tf();

  // The output there was goes first: a topic has one of each
  collision_marker_pub_.reset();
  if (debug_markers_) {
    // Bounded and reserved whole: it is written from the real-time cycle.
    const std::size_t capacity = kMarkersBytes +
      kMarkersWithFrame * easynav::get_tf_info().robot_frame.size() +
      kPointBytes * kMaxMarkerPoints;
    collision_marker_pub_.emplace(
      get_component().connect_out<crom::visualization_msgs::msg::MarkerArray>(
        "collision_area", crom::Options::with_capacity(capacity).as_fixed()));
  }
}

bool
CollisionSafetyReflex::check(NavState & nav_state)
{
  bool imminent = false;

  // The command about to be sent this cycle (a recovery mitigation's or the controller's).
  const auto commanded = commanded_velocity(nav_state);
  if (!commanded) {return false;}

  const auto & twist = *commanded;
  const auto & perceptions = point_perceptions(nav_state);
  const bool has_data = std::any_of(
    perceptions.begin(), perceptions.end(), [](const auto & p) {return p && p->valid;});
  no_perception_ = !has_data;
  if (!has_data) {
    // Nothing fresh to check against: fail safe, unless only rotating in place.
    return std::hypot(twist.twist.linear.x, twist.twist.linear.y) > 1e-6;
  }

  const auto & robot_frame = easynav::get_tf_info().robot_frame;

  const double vx = twist.twist.linear.x;
  const double vy = twist.twist.linear.y;
  const double wz = twist.twist.angular.z;
  const double v_norm = std::sqrt(vx * vx + vy * vy);

  const double a_brake = std::max(brake_acc_, 1e-3);
  const double t_stop = v_norm / a_brake;

  // Broad phase: the robot, plus its stopping distance in the direction it moves (forward,
  // backward or sideways).
  const double reach = robot_radius_ + safety_margin_;
  const double stop_distance = v_norm * v_norm / (2.0 * a_brake);
  const double ext_x = v_norm > 1e-6 ? stop_distance * vx / v_norm : 0.0;
  const double ext_y = v_norm > 1e-6 ? stop_distance * vy / v_norm : 0.0;
  std::vector<double> & min = box_min_;
  std::vector<double> & max = box_max_;
  min[0] = -reach + std::min(0.0, ext_x);
  min[1] = -reach + std::min(0.0, ext_y);
  min[2] = z_min_filter_;
  max[0] = reach + std::max(0.0, ext_x);
  max[1] = reach + std::max(0.0, ext_y);
  max[2] = robot_height_;

  view_.look_at(perceptions)
  .downsample(downsample_leaf_size_)
  .fuse(tf(), robot_frame)
  .filter(min, max);

  collision_stamp_ = view_.get_latest_stamp();
  view_.as_points(cloud_);
  const auto & cloud = cloud_;

  const double r = robot_radius_;
  const double r_sq = r * r;

  for (const auto & p : cloud.points) {
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) {continue;}

    const double px = p.x;
    const double py = p.y;

    const double v_rel_x = -vx + wz * py;
    const double v_rel_y = -vy - wz * px;

    const double v_rel_sq = v_rel_x * v_rel_x + v_rel_y * v_rel_y;
    if (v_rel_sq < 1e-8) {continue;}

    const double dot = px * v_rel_x + py * v_rel_y;
    const double t_star = -dot / v_rel_sq;

    if (t_star < 0.0) {continue;}
    if (t_star > t_stop) {continue;}

    const double cx = px + v_rel_x * t_star;
    const double cy = py + v_rel_y * t_star;
    const double d_min_sq = cx * cx + cy * cy;

    if (d_min_sq <= r_sq) {
      imminent = true;
      publish_collision_zone_marker(min, max, cloud, imminent, collision_stamp_);

      return true;
    }
  }

  publish_collision_zone_marker(min, max, cloud, imminent, collision_stamp_);
  return imminent;
}

void
CollisionSafetyReflex::mitigate(NavState & nav_state)
{
  if (stopping_log_()) {
    get_component().warn(
      "CollisionSafetyReflex [%s]: %s, stopping", get_plugin_name().c_str(),
      no_perception_ ? "no valid point perception to check against" : "imminent collision");
  }

  stop_robot(nav_state);
}

void
CollisionSafetyReflex::publish_collision_zone_marker(
  const std::vector<double> & min,
  const std::vector<double> & max,
  const pcl::PointCloud<pcl::PointXYZ> & cloud,
  bool imminent_collision,
  crom::Time stamp)
{
  if (!debug_markers_) {return;}
  if (!collision_marker_pub_) {return;}
  // Only built if somebody looks
  if (collision_marker_pub_->readers() == 0) {return;}

  using Marker = crom::visualization_msgs::msg::Marker;
  // Kept: each marker is written again over itself.
  auto & array = markers_;
  array.markers.resize(3);

  const auto & robot_frame = easynav::get_tf_info().robot_frame;

  {
    Marker & clear = array.markers[0];
    clear.header.frame_id = robot_frame;
    clear.header.stamp = easynav::to_stamp(stamp);
    clear.ns = "collision_zone";
    clear.id = 0;
    clear.action = Marker::DELETEALL;
  }

  crom::std_msgs::msg::ColorRGBA color;
  color.r = imminent_collision ? 1.0f : 0.0f;
  color.g = imminent_collision ? 0.0f : 1.0f;
  color.b = 0.0f;
  color.a = 0.25f;

  crom::builtin_interfaces::msg::Duration lifetime;  // 0.2s
  lifetime.sec = 0;
  lifetime.nanosec = 200 * 1000000;

  {
    Marker & box = array.markers[1];
    box.header.frame_id = robot_frame;
    box.header.stamp = easynav::to_stamp(stamp);
    box.ns = "collision_zone";
    box.id = 1;
    box.type = Marker::CUBE;
    box.action = Marker::ADD;

    const double cx = 0.5 * (min[0] + max[0]);
    const double cy = 0.5 * (min[1] + max[1]);
    const double cz = 0.5 * (min[2] + max[2]);

    const double sx = (max[0] - min[0]);
    const double sy = (max[1] - min[1]);
    const double sz = (max[2] - min[2]);

    box.pose.position.x = cx;
    box.pose.position.y = cy;
    box.pose.position.z = cz;
    box.pose.orientation.w = 1.0;

    box.scale.x = sx;
    box.scale.y = sy;
    box.scale.z = sz;

    box.color = color;
    box.lifetime = lifetime;
  }

  {
    Marker & pts = array.markers[2];
    pts.header.frame_id = robot_frame;
    pts.header.stamp = easynav::to_stamp(stamp);
    pts.ns = "collision_zone";
    pts.id = 2;
    pts.type = Marker::SPHERE_LIST;
    pts.action = Marker::ADD;

    pts.pose.orientation.w = 1.0;

    const float point_scale = 0.03f;
    pts.scale.x = point_scale;
    pts.scale.y = point_scale;
    pts.scale.z = point_scale;

    pts.color = color;
    pts.lifetime = lifetime;

    pts.points.clear();
    pts.points.reserve(std::min(cloud.points.size(), kMaxMarkerPoints));
    for (const auto & p : cloud.points) {
      if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) {
        continue;
      }
      // No more than the output has room for.
      if (pts.points.size() >= kMaxMarkerPoints) {break;}
      crom::geometry_msgs::msg::Point gp;
      gp.x = p.x;
      gp.y = p.y;
      gp.z = p.z;
      pts.points.push_back(gp);
    }
  }

  collision_marker_pub_->set(array);
}

}  // namespace easynav

#include <pluginlib/class_list_macros.hpp>  // NOLINT

PLUGINLIB_EXPORT_CLASS(
  easynav::CollisionSafetyReflex,
  easynav_diagnostic_recovery::SafetyReflexBase)
