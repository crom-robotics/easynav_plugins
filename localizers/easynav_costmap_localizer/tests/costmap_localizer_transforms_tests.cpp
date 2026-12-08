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
/// \brief The transforms of the filter: the motion between two odometry poses, the prediction
/// of the particles and map -> odom. The numbers are those tf2 gave, computed here as tf2 did.

#include <array>
#include <cmath>
#include <memory>
#include <random>
#include <string>

#include "gtest/gtest.h"

#include "geometry_msgs/msg/pose_array.hpp"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"

#include "easynav_common/testing/LogCapture.hpp"

#include "localizer_test_utils.hpp"

namespace
{

using easynav::testing::LogCapture;
using easynav::testing::Parameters;
using localizer_testing::angle_diff;
using localizer_testing::exact;
using localizer_testing::odometry_at;
using localizer_testing::yaw_of;

// --- What tf2 did, written out: the reference the port is checked against ---

struct Tf2Transform
{
  std::array<std::array<double, 3>, 3> basis;
  std::array<double, 3> origin;
};

// tf2::Matrix3x3::setRotation
Tf2Transform tf2_transform(double qx, double qy, double qz, double qw, double x, double y, double z)
{
  const double d = qx * qx + qy * qy + qz * qz + qw * qw;
  const double s = 2.0 / d;
  const double xs = qx * s, ys = qy * s, zs = qz * s;
  const double wx = qw * xs, wy = qw * ys, wz = qw * zs;
  const double xx = qx * xs, xy = qx * ys, xz = qx * zs;
  const double yy = qy * ys, yz = qy * zs, zz = qz * zs;
  Tf2Transform t;
  t.basis = {{{1.0 - (yy + zz), xy - wz, xz + wy},
    {xy + wz, 1.0 - (xx + zz), yz - wx},
    {xz - wy, yz + wx, 1.0 - (xx + yy)}}};
  t.origin = {x, y, z};
  return t;
}

// tf2::Quaternion::setRPY
std::array<double, 4> tf2_quaternion(double roll, double pitch, double yaw)
{
  const double cy = std::cos(yaw / 2), sy = std::sin(yaw / 2);
  const double cp = std::cos(pitch / 2), sp = std::sin(pitch / 2);
  const double cr = std::cos(roll / 2), sr = std::sin(roll / 2);
  return {sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy,
    cr * cp * sy - sr * sp * cy, cr * cp * cy + sr * sp * sy};
}

Tf2Transform tf2_transform(
  double x, double y, double z, double roll, double pitch, double yaw)
{
  const auto q = tf2_quaternion(roll, pitch, yaw);
  return tf2_transform(q[0], q[1], q[2], q[3], x, y, z);
}

// tf2::Transform::operator*
Tf2Transform tf2_times(const Tf2Transform & a, const Tf2Transform & b)
{
  Tf2Transform out;
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 3; ++c) {
      out.basis[r][c] = 0.0;
      for (int k = 0; k < 3; ++k) {
        out.basis[r][c] += a.basis[r][k] * b.basis[k][c];
      }
    }
    out.origin[r] = a.origin[r];
    for (int k = 0; k < 3; ++k) {
      out.origin[r] += a.basis[r][k] * b.origin[k];
    }
  }
  return out;
}

// tf2::Transform::inverse
Tf2Transform tf2_inverse(const Tf2Transform & a)
{
  Tf2Transform out;
  for (int r = 0; r < 3; ++r) {
    out.origin[r] = 0.0;
    for (int c = 0; c < 3; ++c) {
      out.basis[r][c] = a.basis[c][r];
      out.origin[r] -= a.basis[c][r] * a.origin[c];
    }
  }
  return out;
}

// tf2::Matrix3x3::getRPY, its yaw (away from the poles)
double tf2_yaw(const Tf2Transform & a)
{
  const double pitch = -std::asin(a.basis[2][0]);
  return std::atan2(a.basis[1][0] / std::cos(pitch), a.basis[0][0] / std::cos(pitch));
}

Eigen::Isometry3d to_isometry(const Tf2Transform & a)
{
  Eigen::Isometry3d out = Eigen::Isometry3d::Identity();
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 3; ++c) {
      out.linear()(r, c) = a.basis[r][c];
    }
    out.translation()(r) = a.origin[r];
  }
  return out;
}

geometry_msgs::msg::Pose pose_msg(
  double x, double y, double z, double roll, double pitch, double yaw)
{
  const auto q = tf2_quaternion(roll, pitch, yaw);
  geometry_msgs::msg::Pose pose;
  pose.position.x = x;
  pose.position.y = y;
  pose.position.z = z;
  pose.orientation.x = q[0];
  pose.orientation.y = q[1];
  pose.orientation.z = q[2];
  pose.orientation.w = q[3];
  return pose;
}

void expect_same(const Eigen::Isometry3d & a, const Eigen::Isometry3d & b, double tolerance)
{
  EXPECT_LT((a.matrix() - b.matrix()).cwiseAbs().maxCoeff(), tolerance) <<
    "\n" << a.matrix() << "\nis not\n" << b.matrix();
}

// ---------------------------------------------------------------------------------------

TEST(AMCLTransforms, AMessagePoseBecomesTheTransformTf2Made)
{
  std::mt19937 rng(11);
  std::uniform_real_distribution<double> place(-50.0, 50.0), angle(-M_PI, M_PI),
  tilt(-1.4, 1.4);
  for (int i = 0; i < 500; ++i) {
    const double x = place(rng), y = place(rng), z = place(rng);
    const double roll = angle(rng), pitch = tilt(rng), yaw = angle(rng);
    const auto expected = tf2_transform(x, y, z, roll, pitch, yaw);
    expect_same(
      easynav::to_eigen(pose_msg(x, y, z, roll, pitch, yaw)), to_isometry(expected), 1e-12);
    // And its yaw is the one getRPY gave
    EXPECT_NEAR(yaw_of(to_isometry(expected)), tf2_yaw(expected), 1e-12);
    EXPECT_NEAR(angle_diff(yaw_of(to_isometry(expected)), yaw), 0.0, 1e-9);
  }
}

TEST(AMCLTransforms, AQuaternionThatIsNotNormalizedGivesTheSameTransform)
{
  // tf2 scaled by the norm of the quaternion; so does the conversion used now
  auto pose = pose_msg(1.0, 2.0, 3.0, 0.2, -0.3, 2.5);
  const Eigen::Isometry3d unit = easynav::to_eigen(pose);
  for (const double scale : {0.01, 0.5, 3.0, 1000.0}) {
    auto scaled = pose;
    scaled.orientation.x *= scale;
    scaled.orientation.y *= scale;
    scaled.orientation.z *= scale;
    scaled.orientation.w *= scale;
    const auto & q = scaled.orientation;
    expect_same(easynav::to_eigen(scaled), unit, 1e-12);
    expect_same(
      easynav::to_eigen(scaled), to_isometry(tf2_transform(q.x, q.y, q.z, q.w, 1.0, 2.0, 3.0)),
      1e-12);
  }
}

TEST(AMCLTransforms, TheOdometryDeltaInThePlane)
{
  // 1 m ahead of a robot that looks along +y, and a turn of 0.3 rad
  const auto delta = easynav::odometry_delta(
    easynav::isometry_from_xy_yaw(1.0, 2.0, M_PI / 2.0),
    easynav::isometry_from_xy_yaw(1.0, 3.0, M_PI / 2.0 + 0.3));
  EXPECT_NEAR(delta.translation.x(), 1.0, 1e-12);
  EXPECT_NEAR(delta.translation.y(), 0.0, 1e-12);
  EXPECT_NEAR(delta.translation.z(), 0.0, 1e-12);
  EXPECT_NEAR(delta.yaw, 0.3, 1e-12);

  // Sideways and backwards, in the frame of the first pose
  const auto back = easynav::odometry_delta(
    easynav::isometry_from_xy_yaw(0.0, 0.0, M_PI), easynav::isometry_from_xy_yaw(1.0, 0.5, M_PI));
  EXPECT_NEAR(back.translation.x(), -1.0, 1e-12);
  EXPECT_NEAR(back.translation.y(), -0.5, 1e-12);
  EXPECT_NEAR(back.yaw, 0.0, 1e-12);

  // No motion
  const auto none = easynav::odometry_delta(
    easynav::isometry_from_xy_yaw(-7.0, 3.0, 2.0), easynav::isometry_from_xy_yaw(-7.0, 3.0, 2.0));
  EXPECT_NEAR(none.translation.norm(), 0.0, 1e-12);
  EXPECT_NEAR(none.yaw, 0.0, 1e-12);
}

TEST(AMCLTransforms, TheTurnAcrossPiIsTheShortOne)
{
  struct Case {double from, to, turn;};
  for (const auto & c : {Case{3.1, -3.1, 2.0 * M_PI - 6.2}, Case{-3.1, 3.1, 6.2 - 2.0 * M_PI},
      Case{M_PI, -M_PI, 0.0}, Case{-M_PI, M_PI, 0.0}, Case{M_PI - 1e-9, -M_PI + 1e-9, 2e-9},
      Case{3.0, -3.0, 2.0 * M_PI - 6.0}, Case{0.0, 3.0, 3.0}, Case{0.0, -3.0, -3.0},
      Case{6.0 * M_PI + 0.2, -8.0 * M_PI + 0.5, 0.3}})
  {
    const auto delta = easynav::odometry_delta(
      easynav::isometry_from_xy_yaw(1.0, 1.0, c.from),
      easynav::isometry_from_xy_yaw(1.0, 1.0, c.to));
    EXPECT_NEAR(delta.yaw, c.turn, 1e-9) << c.from << " -> " << c.to;
    EXPECT_NEAR(delta.translation.norm(), 0.0, 1e-9);
  }
  // Half a turn is half a turn, to either side
  const auto half = easynav::odometry_delta(
    easynav::isometry_from_xy_yaw(0.0, 0.0, 0.5), easynav::isometry_from_xy_yaw(0.0, 0.0,
    0.5 + M_PI));
  EXPECT_NEAR(std::abs(half.yaw), M_PI, 1e-9);
}

TEST(AMCLTransforms, TheOdometryDeltaIsTheOneTf2Gave)
{
  // last_odom.inverseTimes(odom): its origin, and the yaw of getRPY. With roll and pitch.
  std::mt19937 rng(7);
  std::uniform_real_distribution<double> place(-100.0, 100.0), angle(-M_PI, M_PI),
  tilt(-0.6, 0.6);
  for (int i = 0; i < 2000; ++i) {
    const bool flat = i % 4 == 0;
    const double a[6] = {place(rng), place(rng), flat ? 0.0 : place(rng),
      flat ? 0.0 : tilt(rng), flat ? 0.0 : tilt(rng), angle(rng)};
    const double b[6] = {place(rng), place(rng), flat ? 0.0 : place(rng),
      flat ? 0.0 : tilt(rng), flat ? 0.0 : tilt(rng), angle(rng)};
    const auto from = tf2_transform(a[0], a[1], a[2], a[3], a[4], a[5]);
    const auto to = tf2_transform(b[0], b[1], b[2], b[3], b[4], b[5]);
    const auto expected = tf2_times(tf2_inverse(from), to);

    const auto delta = easynav::odometry_delta(
      easynav::to_eigen(pose_msg(a[0], a[1], a[2], a[3], a[4], a[5])),
      easynav::to_eigen(pose_msg(b[0], b[1], b[2], b[3], b[4], b[5])));
    EXPECT_NEAR(delta.translation.x(), expected.origin[0], 1e-10);
    EXPECT_NEAR(delta.translation.y(), expected.origin[1], 1e-10);
    EXPECT_NEAR(delta.translation.z(), expected.origin[2], 1e-10);
    EXPECT_NEAR(angle_diff(delta.yaw, tf2_yaw(expected)), 0.0, 1e-10);
    if (flat) {
      EXPECT_NEAR(delta.translation.z(), 0.0, 1e-12);
      EXPECT_NEAR(angle_diff(delta.yaw, b[5] - a[5]), 0.0, 1e-10);
    }
  }
}

TEST(AMCLTransforms, MapToOdomFromKnownPoses)
{
  // The robot at (2, 1) looking along +y in the map, and at (1, 0) looking along +x in odom:
  // odom's origin is 1 m behind the robot, at (2, 0), turned as the robot is
  const Eigen::Isometry3d map2odom = easynav::compose_map_to_odom(
    easynav::isometry_from_xy_yaw(2.0, 1.0, M_PI / 2.0),
    easynav::isometry_from_xy_yaw(1.0, 0.0, 0.0));
  expect_same(map2odom, easynav::isometry_from_xy_yaw(2.0, 0.0, M_PI / 2.0), 1e-12);

  // The same pose in both: map and odom are one
  expect_same(
    easynav::compose_map_to_odom(
      easynav::isometry_from_xy_yaw(-3.0, 4.0, 2.2), easynav::isometry_from_xy_yaw(-3.0, 4.0, 2.2)),
    Eigen::Isometry3d::Identity(), 1e-12);

  // The robot at the origin of the map: map -> odom is the inverse of odom -> robot
  const Eigen::Isometry3d odom2robot = easynav::isometry_from_xy_yaw(1.0, 2.0, 0.5);
  expect_same(
    easynav::compose_map_to_odom(Eigen::Isometry3d::Identity(), odom2robot),
    odom2robot.inverse(), 1e-12);
  const double c = std::cos(0.5), s = std::sin(0.5);
  const Eigen::Isometry3d inverse = easynav::compose_map_to_odom(
    Eigen::Isometry3d::Identity(), odom2robot);
  EXPECT_NEAR(inverse.translation().x(), -(c * 1.0 + s * 2.0), 1e-12);
  EXPECT_NEAR(inverse.translation().y(), -(-s * 1.0 + c * 2.0), 1e-12);
  EXPECT_NEAR(yaw_of(inverse), -0.5, 1e-12);
}

TEST(AMCLTransforms, MapToOdomAcrossPi)
{
  // Headings on both sides of +-pi: the difference is the short one, 0.2 rad
  const Eigen::Isometry3d map2odom = easynav::compose_map_to_odom(
    easynav::isometry_from_xy_yaw(0.0, 0.0, -M_PI + 0.1),
    easynav::isometry_from_xy_yaw(0.0, 0.0, M_PI - 0.1));
  EXPECT_NEAR(yaw_of(map2odom), 0.2, 1e-12);
  EXPECT_NEAR(map2odom.translation().norm(), 0.0, 1e-12);

  for (const double yaw : {M_PI, -M_PI, 3.14159, -3.14159}) {
    const Eigen::Isometry3d same = easynav::compose_map_to_odom(
      easynav::isometry_from_xy_yaw(1.0, 1.0, yaw), easynav::isometry_from_xy_yaw(1.0, 1.0, yaw));
    expect_same(same, Eigen::Isometry3d::Identity(), 1e-12);
  }
}

TEST(AMCLTransforms, MapToOdomIsTheOneTf2Gave)
{
  // map2bf * odom.inverse(), with the odometry tilted (the estimate never is)
  std::mt19937 rng(21);
  std::uniform_real_distribution<double> place(-100.0, 100.0), angle(-M_PI, M_PI),
  tilt(-0.6, 0.6);
  for (int i = 0; i < 2000; ++i) {
    const double m[3] = {place(rng), place(rng), angle(rng)};
    const double o[6] = {place(rng), place(rng), place(rng), tilt(rng), tilt(rng), angle(rng)};
    const auto map2bf = tf2_transform(m[0], m[1], 0.0, 0.0, 0.0, m[2]);
    const auto odom = tf2_transform(o[0], o[1], o[2], o[3], o[4], o[5]);
    const auto expected = tf2_times(map2bf, tf2_inverse(odom));

    const Eigen::Isometry3d map2robot = easynav::isometry_from_xy_yaw(m[0], m[1], m[2]);
    const Eigen::Isometry3d odom2robot =
      easynav::to_eigen(pose_msg(o[0], o[1], o[2], o[3], o[4], o[5]));
    const Eigen::Isometry3d map2odom = easynav::compose_map_to_odom(map2robot, odom2robot);
    expect_same(map2odom, to_isometry(expected), 1e-9);
    // What it is for: it takes the odometry pose of the robot to its pose in the map
    expect_same(map2odom * odom2robot, map2robot, 1e-9);
  }
}

TEST(AMCLTransforms, TheTransformToldIsTheOneComposed)
{
  // Through the conversion to what is sent on /tf and back
  const Eigen::Isometry3d map2odom = easynav::compose_map_to_odom(
    easynav::isometry_from_xy_yaw(2.0, 1.0, -3.0),
    easynav::to_eigen(pose_msg(4.0, -1.0, 0.2, 0.1, -0.2, 3.0)));
  const crom::Transform told = easynav::to_transform(map2odom);
  const double norm = std::sqrt(
    told.rotation[0] * told.rotation[0] + told.rotation[1] * told.rotation[1] +
    told.rotation[2] * told.rotation[2] + told.rotation[3] * told.rotation[3]);
  EXPECT_NEAR(norm, 1.0, 1e-12);
  expect_same(easynav::to_eigen(told), map2odom, 1e-12);
}

TEST(AMCLTransforms, TheTwistBetweenTwoPoses)
{
  const auto twist = easynav::twist_between(
    easynav::isometry_from_xy_yaw(1.0, 2.0, M_PI / 2.0),
    easynav::isometry_from_xy_yaw(1.1, 2.2, M_PI / 2.0 + 0.3), 0.5);
  EXPECT_NEAR(twist.linear.x, 0.4, 1e-12);
  EXPECT_NEAR(twist.linear.y, -0.2, 1e-12);
  EXPECT_NEAR(twist.angular.z, 0.6, 1e-12);
  EXPECT_EQ(twist.linear.z, 0.0);
  EXPECT_EQ(twist.angular.x, 0.0);

  // Across pi: the short turn
  const auto turn = easynav::twist_between(
    easynav::isometry_from_xy_yaw(0.0, 0.0, M_PI - 0.05),
    easynav::isometry_from_xy_yaw(0.0, 0.0, -M_PI + 0.05), 0.1);
  EXPECT_NEAR(turn.angular.z, 1.0, 1e-9);
}

// ---------------------------------------------------------------------------------------

class AMCLPredictionTest : public localizer_testing::LocalizerTest
{
protected:
  void SetUp() override
  {
    const auto arguments = Parameters().arguments();
    asker_ = std::make_unique<crom::Component>("asker", "/", arguments);
    asker_tf_ = std::make_unique<crom::Tf>(asker_->tf());
    robot_ = std::make_unique<crom::Component>("robot", "/", arguments);
    odom_pub_ = std::make_unique<crom::Out<nav_msgs::msg::Odometry>>(
      robot_->connect_out<nav_msgs::msg::Odometry>("odom"));
  }

  // A stamp of now, later at every call: what an odometry source gives.
  std::int64_t next_stamp()
  {
    stamp_ = std::max(stamp_ + 1'000'000, robot_->now_ns());
    return stamp_;
  }

  // One odometry message and the real-time update that takes it.
  void move_to(const geometry_msgs::msg::Pose & pose)
  {
    nav_msgs::msg::Odometry odom;
    odom.header.stamp = easynav::to_stamp(next_stamp());
    odom.header.frame_id = "odom";
    odom.pose.pose = pose;
    odom_pub_->set(odom);
    update_rt(nav_state_);
  }

  void move_to(double x, double y, double yaw)
  {
    move_to(pose_msg(x, y, 0.0, 0.0, 0.0, yaw));
  }

  // map -> odom as somebody else gets it from /tf.
  std::optional<crom::StampedTransform> map_to_odom()
  {
    asker_tf_->update();
    return asker_tf_->latest("map", "odom");
  }

  void expect_every_particle_at(const Eigen::Isometry3d & pose, double tolerance = 1e-9)
  {
    for (const auto & p : localizer_->particles_) {
      ASSERT_LT((p.pose.matrix() - pose.matrix()).cwiseAbs().maxCoeff(), tolerance) <<
        "\n" << p.pose.matrix() << "\nis not\n" << pose.matrix();
    }
  }

  easynav::NavState nav_state_;
  std::unique_ptr<crom::Component> asker_;
  std::unique_ptr<crom::Tf> asker_tf_;
  std::unique_ptr<crom::Component> robot_;
  std::unique_ptr<crom::Out<nav_msgs::msg::Odometry>> odom_pub_;
  std::int64_t stamp_ {0};
};

TEST_F(AMCLPredictionTest, TheFirstOdometryMovesNothing)
{
  make(exact("test", 20, 2.0, 1.0, M_PI / 2.0));
  move_to(5.0, 5.0, 0.0);
  expect_every_particle_at(easynav::isometry_from_xy_yaw(2.0, 1.0, M_PI / 2.0));
  // But from it on the transform is told: the one that puts the robot where it is estimated
  const auto told = map_to_odom();
  ASSERT_TRUE(told) << asker_tf_->why();
  expect_same(
    easynav::to_eigen(told->transform) * easynav::isometry_from_xy_yaw(5.0, 5.0, 0.0),
    easynav::isometry_from_xy_yaw(2.0, 1.0, M_PI / 2.0), 1e-9);
}

TEST_F(AMCLPredictionTest, WithoutOdometryNoTransformIsToldAndThePoseIsStill)
{
  make(exact("test", 20, 2.0, 1.0, 0.3));
  auto viewer = other("viewer");
  auto poses = viewer.connect<geometry_msgs::msg::PoseWithCovarianceStamped>(
    "localizer_node/test/pose");
  update_rt(nav_state_, 5);
  EXPECT_FALSE(map_to_odom());
  EXPECT_FALSE(poses.get()) << "nor is the estimate published yet";
  const auto pose = nav_state_.get<nav_msgs::msg::Odometry>("robot_pose");
  EXPECT_NEAR(pose.pose.pose.position.x, 2.0, 1e-9);
  EXPECT_NEAR(easynav::get_yaw(pose.pose.pose.orientation), 0.3, 1e-9);
}

TEST_F(AMCLPredictionTest, TheParticlesMoveAsTheOdometryDid)
{
  // The robot is at (2, 1) looking along +y in the map; its odometry says (5, 5, 0)
  make(exact("test", 20, 2.0, 1.0, M_PI / 2.0));
  move_to(5.0, 5.0, 0.0);
  // Half a meter ahead and 0.2 rad to the left, in its own frame
  move_to(5.5, 5.0, 0.2);
  expect_every_particle_at(easynav::isometry_from_xy_yaw(2.0, 1.5, M_PI / 2.0 + 0.2));

  // Then sideways in odom: seen from the robot, turned 0.2 rad, and from the map
  move_to(5.5, 6.0, 0.2);
  expect_every_particle_at(easynav::isometry_from_xy_yaw(1.0, 1.5, M_PI / 2.0 + 0.2));

  const Eigen::Isometry3d estimate = localizer_->getEstimatedPose();
  expect_same(estimate, easynav::isometry_from_xy_yaw(1.0, 1.5, M_PI / 2.0 + 0.2), 1e-9);

  // map -> odom did not change: the odometry and the estimate moved together
  const auto told = map_to_odom();
  ASSERT_TRUE(told) << asker_tf_->why();
  expect_same(
    easynav::to_eigen(told->transform),
    easynav::compose_map_to_odom(
      easynav::isometry_from_xy_yaw(2.0, 1.0, M_PI / 2.0),
      easynav::isometry_from_xy_yaw(5.0, 5.0, 0.0)), 1e-9);
  EXPECT_EQ(told->stamp_ns, stamp_) << "stamped as the odometry it comes from";
  EXPECT_EQ(localizer_->last_input_time_, stamp_);
}

TEST_F(AMCLPredictionTest, ThePredictionIsTheOneTf2Gave)
{
  // p.pose * Transform(setRPY(0, 0, yaw), origin) with the delta of inverseTimes, step by step
  make(exact("test", 5, -4.0, 7.0, 2.9));
  std::mt19937 rng(5);
  std::uniform_real_distribution<double> step(-0.3, 0.3), turn(-0.5, 0.5);
  double ox = 12.0, oy = -3.0, oyaw = -2.0;
  move_to(ox, oy, oyaw);
  auto particle = tf2_transform(-4.0, 7.0, 0.0, 0.0, 0.0, 2.9);
  auto last = tf2_transform(ox, oy, 0.0, 0.0, 0.0, oyaw);
  for (int i = 0; i < 300; ++i) {
    ox += step(rng);
    oy += step(rng);
    oyaw += turn(rng);  // not wrapped: the odometry of a robot that turns goes past pi
    move_to(ox, oy, oyaw);
    const auto odom = tf2_transform(ox, oy, 0.0, 0.0, 0.0, oyaw);
    const auto delta = tf2_times(tf2_inverse(last), odom);
    particle = tf2_times(
      particle,
      tf2_transform(delta.origin[0], delta.origin[1], delta.origin[2], 0.0, 0.0, tf2_yaw(delta)));
    last = odom;
    ASSERT_NO_FATAL_FAILURE(expect_every_particle_at(to_isometry(particle), 1e-7)) << "step " << i;

    const auto told = map_to_odom();
    ASSERT_TRUE(told) << asker_tf_->why();
    const auto expected = tf2_times(
      tf2_transform(
        particle.origin[0], particle.origin[1], particle.origin[2], 0.0, 0.0, tf2_yaw(particle)),
      tf2_inverse(odom));
    ASSERT_LT(
      (easynav::to_eigen(told->transform).matrix() - to_isometry(expected).matrix())
      .cwiseAbs().maxCoeff(), 1e-6) << "step " << i;
  }
}

TEST_F(AMCLPredictionTest, AFullTurnThroughPiComesBackToTheStart)
{
  make(exact("test", 10, 1.0, -2.0, 3.0));
  // The odometry draws a circle of 1 m of radius: 360 steps of one degree
  move_to(0.0, 0.0, 0.0);
  for (int k = 1; k <= 360; ++k) {
    const double a = k * M_PI / 180.0;
    move_to(std::sin(a), 1.0 - std::cos(a), std::remainder(a, 2.0 * M_PI));
    const Eigen::Isometry3d estimate = localizer_->getEstimatedPose();
    ASSERT_TRUE(estimate.matrix().allFinite());
    // The heading goes on turning, through +-pi, without a jump
    ASSERT_NEAR(angle_diff(yaw_of(estimate), 3.0 + a), 0.0, 1e-6) << "step " << k;
    const auto told = map_to_odom();
    ASSERT_TRUE(told);
    ASSERT_NEAR(angle_diff(told->transform.yaw(), 3.0), 0.0, 1e-6) << "step " << k;
  }
  expect_every_particle_at(easynav::isometry_from_xy_yaw(1.0, -2.0, 3.0), 1e-6);
}

TEST_F(AMCLPredictionTest, OfATiltedOdometryTheWholeTranslationAndOnlyTheYaw)
{
  // As ever: the delta keeps its three coordinates, and of its rotation only the yaw. The
  // particles stay level, and take the height the odometry gained.
  make(exact("test", 5, 1.0, 1.0, 0.5));
  const double a[6] = {3.0, 2.0, 0.1, 0.05, -0.1, 1.0};
  const double b[6] = {3.4, 2.3, 0.25, -0.15, 0.2, 1.4};
  move_to(pose_msg(a[0], a[1], a[2], a[3], a[4], a[5]));
  move_to(pose_msg(b[0], b[1], b[2], b[3], b[4], b[5]));

  const auto delta = tf2_times(
    tf2_inverse(tf2_transform(a[0], a[1], a[2], a[3], a[4], a[5])),
    tf2_transform(b[0], b[1], b[2], b[3], b[4], b[5]));
  ASSERT_GT(std::abs(delta.origin[2]), 0.01) << "the case has a change of height";
  const auto expected = tf2_times(
    tf2_transform(1.0, 1.0, 0.0, 0.0, 0.0, 0.5),
    tf2_transform(delta.origin[0], delta.origin[1], delta.origin[2], 0.0, 0.0, tf2_yaw(delta)));
  expect_every_particle_at(to_isometry(expected), 1e-9);
  for (const auto & p : localizer_->particles_) {
    const Eigen::Vector3d rpy = easynav::get_rpy(p.pose.linear());
    EXPECT_NEAR(rpy.x(), 0.0, 1e-12);
    EXPECT_NEAR(rpy.y(), 0.0, 1e-12);
    EXPECT_NEAR(p.pose.translation().z(), delta.origin[2], 1e-9);
  }

  // map -> odom is composed with the whole odometry pose, tilt and all
  const auto told = map_to_odom();
  ASSERT_TRUE(told) << asker_tf_->why();
  const auto map2odom = tf2_times(
    tf2_transform(
      expected.origin[0], expected.origin[1], expected.origin[2], 0.0, 0.0, tf2_yaw(expected)),
    tf2_inverse(tf2_transform(b[0], b[1], b[2], b[3], b[4], b[5])));
  expect_same(easynav::to_eigen(told->transform), to_isometry(map2odom), 1e-9);
  // The estimate that is published has no height, as ever; robot_pose keeps it
  EXPECT_NEAR(localizer_->get_pose().pose.pose.position.z, delta.origin[2], 1e-9);
}

TEST_F(AMCLPredictionTest, TheNoiseGrowsWithTheMotionAndNotWithoutIt)
{
  make(
    Parameters()
    .set("test.num_particles", 4000)
    .set("test.initial_pose.std_dev_xy", 1e-12)
    .set("test.initial_pose.std_dev_yaw", 1e-12)
    .set("test.noise_translation", 0.1)
    .set("test.noise_rotation", 0.2)
    .set("test.noise_translation_to_rotation", 0.05));
  move_to(0.0, 0.0, 0.0);
  // Standing still: no spread at all
  move_to(0.0, 0.0, 0.0);
  expect_every_particle_at(Eigen::Isometry3d::Identity(), 1e-9);

  // 2 m ahead and 0.5 rad: deviations 0.2 m in x, none in y, 0.2 * 0.5 + 0.05 * 2 rad in yaw
  move_to(2.0, 0.0, 0.5);
  double mx = 0.0, sx = 0.0, sy = 0.0, myaw = 0.0, syaw = 0.0;
  const double n = static_cast<double>(localizer_->particles_.size());
  for (const auto & p : localizer_->particles_) {
    mx += p.pose.translation().x() / n;
    myaw += yaw_of(p.pose) / n;
  }
  for (const auto & p : localizer_->particles_) {
    sx += std::pow(p.pose.translation().x() - mx, 2) / n;
    sy += std::pow(p.pose.translation().y(), 2) / n;
    syaw += std::pow(yaw_of(p.pose) - myaw, 2) / n;
    ASSERT_EQ(p.pose.translation().z(), p.pose.translation().z());
    ASSERT_NEAR(p.pose.translation().z(), 0.0, 1e-9);
  }
  EXPECT_NEAR(mx, 2.0, 0.02);
  EXPECT_NEAR(myaw, 0.5, 0.02);
  EXPECT_NEAR(std::sqrt(sx), 0.2, 0.02);
  EXPECT_LT(std::sqrt(sy), 1e-9);
  EXPECT_NEAR(std::sqrt(syaw), 0.2, 0.02);
}

TEST_F(AMCLPredictionTest, TheEstimateAndTheParticlesArePublished)
{
  // More particles than fit in a message of the default size
  make(exact("test", 5000, 2.0, 1.0, -3.0));
  auto viewer = other("viewer");
  auto poses = viewer.connect<geometry_msgs::msg::PoseWithCovarianceStamped>(
    "localizer_node/test/pose");
  auto particles = viewer.connect<geometry_msgs::msg::PoseArray>(
    "localizer_node/test/particles", crom::Options::with_capacity(1024 * 1024));
  EXPECT_GE(localizer_->particles_pub_->capacity(), 5000u * 56u);

  move_to(0.0, 0.0, 0.0);
  move_to(0.5, 0.0, -0.3);
  const auto * pose = poses.get();
  ASSERT_TRUE(pose) << "by the real-time update";
  EXPECT_EQ(pose->header.frame_id, "map");
  EXPECT_EQ(easynav::to_ns(pose->header.stamp), stamp_);
  const Eigen::Isometry3d expected =
    easynav::isometry_from_xy_yaw(2.0, 1.0, -3.0) * easynav::isometry_from_xy_yaw(0.5, 0.0, -0.3);
  EXPECT_NEAR(pose->pose.pose.position.x, expected.translation().x(), 1e-9);
  EXPECT_NEAR(pose->pose.pose.position.y, expected.translation().y(), 1e-9);
  EXPECT_EQ(pose->pose.pose.position.z, 0.0);
  // -3.3 rad is 2.98 rad: the quaternion says the same heading
  EXPECT_NEAR(angle_diff(easynav::get_yaw(pose->pose.pose.orientation), -3.3), 0.0, 1e-9);
  for (const double c : pose->pose.covariance) {
    EXPECT_TRUE(std::isfinite(c));
    EXPECT_NEAR(c, 0.0, 1e-9) << "all the particles are at one point";
  }

  EXPECT_FALSE(particles.get()) << "the particles are for the other update";
  update(nav_state_);
  const auto * cloud = particles.get();
  ASSERT_TRUE(cloud);
  EXPECT_EQ(cloud->header.frame_id, "map");
  EXPECT_EQ(easynav::to_ns(cloud->header.stamp), stamp_);
  ASSERT_EQ(cloud->poses.size(), 5000u);
  for (const auto & p : cloud->poses) {
    ASSERT_NEAR(p.position.x, expected.translation().x(), 1e-9);
    ASSERT_NEAR(p.position.y, expected.translation().y(), 1e-9);
    ASSERT_NEAR(angle_diff(easynav::get_yaw(p.orientation), -3.3), 0.0, 1e-9);
    const double norm = std::sqrt(
      p.orientation.x * p.orientation.x + p.orientation.y * p.orientation.y +
      p.orientation.z * p.orientation.z + p.orientation.w * p.orientation.w);
    ASSERT_NEAR(norm, 1.0, 1e-9);
  }
}

TEST_F(AMCLPredictionTest, TheMostParticlesItAcceptsFitInItsOutput)
{
  make(Parameters().set("test.num_particles", 100000));
  auto viewer = other("viewer");
  auto particles = viewer.connect<geometry_msgs::msg::PoseArray>(
    "localizer_node/test/particles", crom::Options::with_capacity(8 * 1024 * 1024));
  LogCapture log;
  update(nav_state_);
  const auto * cloud = particles.get();
  ASSERT_TRUE(cloud);
  EXPECT_EQ(cloud->poses.size(), 100000u);
  EXPECT_EQ(log.count({"not published"}), 0u);
}

TEST_F(AMCLPredictionTest, TheCovarianceOfThePoseIsThatOfItsBestHalf)
{
  make(exact("test", 4));
  auto & ps = localizer_->particles_;
  // Shuffled: the best half is found by weight, not by place in the vector
  const double x[4] = {2.0, 0.0, 3.0, 1.0}, yaw[4] = {0.5, 0.1, 0.9, -0.1},
    w[4] = {0.2, 0.4, 0.1, 0.3};
  for (int i = 0; i < 4; ++i) {
    ps[i].pose = easynav::isometry_from_xy_yaw(x[i], 10.0, yaw[i]);
    ps[i].weight = w[i];
  }
  const auto pose = localizer_->get_pose();
  // x = 0 (0.4) and x = 1 (0.3): mean 3 / 7, variance 12 / 49
  EXPECT_NEAR(pose.pose.covariance[0], 12.0 / 49.0, 1e-12);
  EXPECT_NEAR(pose.pose.covariance[7], 0.0, 1e-12);
  EXPECT_NEAR(pose.pose.covariance[1], 0.0, 1e-12);
  const double mc = (0.4 * std::cos(0.1) + 0.3 * std::cos(-0.1)) / 0.7;
  const double ms = (0.4 * std::sin(0.1) + 0.3 * std::sin(-0.1)) / 0.7;
  EXPECT_NEAR(pose.pose.covariance[35], -2.0 * std::log(std::hypot(mc, ms)), 1e-12);
  for (const int i : {2, 3, 4, 5, 14, 21, 28}) {
    EXPECT_EQ(pose.pose.covariance[i], 0.0) << i;
  }

  // Headings on both sides of +-pi are close: their variance is small, not that of 6 rad
  ps[1].pose = easynav::isometry_from_xy_yaw(0.0, 10.0, M_PI - 0.1);
  ps[3].pose = easynav::isometry_from_xy_yaw(1.0, 10.0, -M_PI + 0.1);
  const double wrapped = localizer_->get_pose().pose.covariance[35];
  EXPECT_NEAR(wrapped, pose.pose.covariance[35], 1e-9);
}

TEST_F(AMCLPredictionTest, AnInitialPoseTellsTheTransformFromTheOtherUpdate)
{
  make(exact("test", 20, 0.0, 0.0, 0.0));
  auto rviz = other("rviz");
  crom::Options options;
  options.history = 8;
  auto initial = rviz.connect_out<geometry_msgs::msg::PoseWithCovarianceStamped>(
    "initialpose", options);
  auto viewer = other("viewer");
  auto poses = viewer.connect<geometry_msgs::msg::PoseWithCovarianceStamped>(
    "localizer_node/test/pose");
  auto particles = viewer.connect<geometry_msgs::msg::PoseArray>(
    "localizer_node/test/particles");

  // Before the odometry is known: the particles move, but there is no transform to tell
  initial.set(localizer_testing::initial_pose_at(4.0, 4.0, 1.0));
  update(nav_state_);
  EXPECT_FALSE(map_to_odom());
  ASSERT_TRUE(poses.get());
  EXPECT_NEAR(poses.get()->pose.pose.position.x, 4.0, 1e-9);
  ASSERT_TRUE(particles.get());

  move_to(1.0, 0.0, 0.0);
  auto told = map_to_odom();
  ASSERT_TRUE(told);
  expect_same(
    easynav::to_eigen(told->transform) * easynav::isometry_from_xy_yaw(1.0, 0.0, 0.0),
    easynav::isometry_from_xy_yaw(4.0, 4.0, 1.0), 1e-9);

  // With the odometry known, the update that attends it tells the new transform at once
  initial.set(localizer_testing::initial_pose_at(-2.0, 3.0, -3.1));
  update(nav_state_);
  told = map_to_odom();
  ASSERT_TRUE(told);
  expect_same(
    easynav::to_eigen(told->transform) * easynav::isometry_from_xy_yaw(1.0, 0.0, 0.0),
    easynav::isometry_from_xy_yaw(-2.0, 3.0, -3.1), 1e-9);
  EXPECT_NEAR(poses.get()->pose.pose.position.x, -2.0, 1e-9);
  EXPECT_NEAR(
    angle_diff(easynav::get_yaw(poses.get()->pose.pose.orientation), -3.1), 0.0, 1e-9);

  // And the real-time update goes on from there
  move_to(1.5, 0.0, 0.0);
  expect_every_particle_at(
    easynav::isometry_from_xy_yaw(-2.0, 3.0, -3.1) * easynav::isometry_from_xy_yaw(0.5, 0.0, 0.0),
    1e-9);
}

TEST_F(AMCLPredictionTest, TheOdometryFromTFPredictsTheSame)
{
  make(exact("test", 20, 2.0, 1.0, M_PI / 2.0).set("test.compute_odom_from_tf", true));
  const auto tf_info = easynav::get_tf_info();
  auto tell = [&](std::int64_t stamp, double x, double y, double yaw) {
      ASSERT_TRUE(
        localizer_->get_rt_tf().set(
          tf_info.odom_frame, tf_info.robot_footprint_frame, stamp,
          crom::Transform::from_xy_yaw(x, y, yaw)));
    };
  const std::int64_t t0 = node_->now_ns();
  tell(t0, 5.0, 5.0, 0.0);
  update_rt(nav_state_);
  expect_every_particle_at(easynav::isometry_from_xy_yaw(2.0, 1.0, M_PI / 2.0));
  EXPECT_FALSE(map_to_odom()) << "the first sample only starts it";

  tell(t0 + 100'000'000, 5.5, 5.0, 0.2);
  update_rt(nav_state_);
  expect_every_particle_at(easynav::isometry_from_xy_yaw(2.0, 1.5, M_PI / 2.0 + 0.2));
  const auto told = map_to_odom();
  ASSERT_TRUE(told) << asker_tf_->why();
  EXPECT_EQ(told->stamp_ns, t0 + 100'000'000);
  expect_same(
    easynav::to_eigen(told->transform),
    easynav::compose_map_to_odom(
      easynav::isometry_from_xy_yaw(2.0, 1.0, M_PI / 2.0),
      easynav::isometry_from_xy_yaw(5.0, 5.0, 0.0)), 1e-9);
  const auto twist = nav_state_.get<nav_msgs::msg::Odometry>("robot_pose").twist.twist;
  EXPECT_NEAR(twist.linear.x, 5.0, 1e-6);
  EXPECT_NEAR(twist.angular.z, 2.0, 1e-6);

  // The same sample again: nothing moves
  update_rt(nav_state_, 3);
  expect_every_particle_at(easynav::isometry_from_xy_yaw(2.0, 1.5, M_PI / 2.0 + 0.2));
}

}  // namespace
