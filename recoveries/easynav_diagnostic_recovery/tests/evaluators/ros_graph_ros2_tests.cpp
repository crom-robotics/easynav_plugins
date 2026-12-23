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

/// \file
/// \brief Tests of RosGraphEvaluator with nodes of ROS 2 and another machine, seen through
/// cromd: a router, a domain and a store of their own. Skipped without rmw_zenoh.

#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <filesystem>
#include <memory>
#include <string>

#include "./RosGraphTest.hpp"

using namespace graph_testing;  // NOLINT

namespace
{

constexpr int kRouterPort = 7498;

bool answers(int port)
{
  const int fd = socket(AF_INET, SOCK_STREAM, 0);
  sockaddr_in address{};
  address.sin_family = AF_INET;
  address.sin_port = htons(port);
  address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  const bool connected = connect(fd, reinterpret_cast<sockaddr *>(&address), sizeof(address)) == 0;
  close(fd);
  return connected;
}

// A program installed in some prefix of the environment; empty if there is none.
std::string installed(const std::string & path)
{
  const char * prefixes = std::getenv("AMENT_PREFIX_PATH");
  std::stringstream list(prefixes != nullptr ? prefixes : "");
  for (std::string prefix; std::getline(list, prefix, ':'); ) {
    if (std::filesystem::exists(prefix + "/" + path)) {return prefix + "/" + path;}
  }
  return "";
}

}  // namespace

class RosGraphRos2Test : public RosGraphTest
{
protected:
  static void SetUpTestSuite()
  {
    const auto program = installed("lib/rmw_zenoh_cpp/rmw_zenohd");
    if (program.empty() || installed("lib/crom/cromd").empty() ||
      std::system("/usr/bin/python3 -c 'import rclpy' > /dev/null 2>&1") != 0)
    {
      return;
    }
    ASSERT_FALSE(answers(kRouterPort)) << "port " << kRouterPort << " is in use";
    const std::string at = "tcp/127.0.0.1:" + std::to_string(kRouterPort);
    setenv("RMW_IMPLEMENTATION", "rmw_zenoh_cpp", 1);
    setenv("CROM_ZENOH_ROUTER", at.c_str(), 1);
    setenv("CROM_SECURITY_DIR", "/nonexistent", 1);
    setenv("ZENOH_CONFIG_OVERRIDE", ("listen/endpoints=[\"" + at + "\"]").c_str(), 1);
    router_ = std::make_unique<Process>(Names{program});
    for (int i = 0; i < 200 && !answers(kRouterPort); ++i) {
      std::this_thread::sleep_for(50ms);
    }
    ASSERT_TRUE(answers(kRouterPort)) << "the router does not start";
    // From here on, for the nodes: a session of that router.
    setenv("ZENOH_CONFIG_OVERRIDE", ("connect/endpoints=[\"" + at + "\"]").c_str(), 1);
  }

  static void TearDownTestSuite() {router_.reset();}

  void SetUp() override
  {
    if (!router_) {GTEST_SKIP() << "rmw_zenoh, rclpy or cromd is not installed";}
    setenv("ROS_DOMAIN_ID", "58", 1);
    daemon_ = daemon();
    watch();
  }

  static std::unique_ptr<Process> daemon()
  {
    return std::make_unique<Process>(Names{installed("lib/crom/cromd")});
  }

  std::unique_ptr<Process> ros2(const std::string & name, const Names & ports)
  {
    Names command{"/usr/bin/python3", GRAPH_TEST_ROS2_NODE, name, ns_};
    command.insert(command.end(), ports.begin(), ports.end());
    return std::make_unique<Process>(command);
  }

  // Processes start slowly on a busy machine.
  DiagnosticStatus level(std::uint8_t wanted) {return wait_for_level(wanted, 40000ms);}

  static inline std::unique_ptr<Process> router_;
  std::unique_ptr<Process> daemon_;
};

TEST_F(RosGraphRos2Test, NodesOfRos2FeedAndDriveEasyNav)
{
  auto & system = component("system_node");
  writes<Twist>(system, "cmd_vel");
  reads<Odometry>(system, "odom");
  start();
  EXPECT_EQ(level(DiagnosticStatus::ERROR).level, DiagnosticStatus::ERROR);

  auto base = ros2("base_driver", {"in", "cmd_vel", "Twist", "out", "odom", "Odometry"});
  auto status = level(DiagnosticStatus::OK);
  EXPECT_EQ(status.level, DiagnosticStatus::OK) << status.message;
  EXPECT_EQ(status.message, "velocity: " + ns_ + "/cmd_vel [unstamped]");

  // It dies without saying goodbye.
  base->end(SIGKILL);
  status = level(DiagnosticStatus::ERROR);
  EXPECT_TRUE(contains(status.message, "no subscriber for velocity output")) << status.message;
  EXPECT_TRUE(contains(status.message, ns_ + "/odom")) << status.message;

  base = ros2("base_driver", {"in", "cmd_vel", "Twist", "out", "odom", "Odometry"});
  status = level(DiagnosticStatus::OK);
  EXPECT_EQ(status.level, DiagnosticStatus::OK) << status.message;
}

TEST_F(RosGraphRos2Test, ANodeOfRos2WithTheWrongTypeIsAsIfItWereNotThere)
{
  auto & system = component("system_node");
  writes<Twist>(system, "cmd_vel");
  reads<Odometry>(system, "odom");
  start();
  auto right = ros2("base_driver", {"in", "cmd_vel", "Twist", "out", "odom", "Odometry"});
  ASSERT_EQ(level(DiagnosticStatus::OK).level, DiagnosticStatus::OK) << update().message;
  right->end(SIGKILL);
  ASSERT_EQ(level(DiagnosticStatus::ERROR).level, DiagnosticStatus::ERROR);

  // use_cmd_vel_stamped that does not match, and a topic of another type.
  auto wrong = ros2("base_driver", {"in", "cmd_vel", "TwistStamped", "out", "odom", "Twist"});
  const auto deadline = std::chrono::steady_clock::now() + 40s;
  while (!contains(crom::system_view("topic list"), "TwistStamped")) {
    ASSERT_LT(std::chrono::steady_clock::now(), deadline) << "it is not seen";
    std::this_thread::sleep_for(50ms);
  }
  const auto status = settled();
  EXPECT_EQ(status.level, DiagnosticStatus::ERROR) << status.message;
  EXPECT_TRUE(contains(status.message, "no subscriber for velocity output")) << status.message;
  EXPECT_TRUE(contains(status.message, ns_ + "/odom [nav_msgs/Odometry]")) << status.message;
  EXPECT_TRUE(wrong->running());
}

TEST_F(RosGraphRos2Test, AToolOfRos2ThatWatchesDoesNotDriveTheRobot)
{
  writes<Twist>(component("system_node"), "cmd_vel");
  start(no_margins().set("graph.ignored_consumers", Names{"nobody"}));
  auto echo = ros2("_ros2cli_4321", {"in", "cmd_vel", "Twist"});
  // It is seen when it is not one of the ignored...
  ASSERT_EQ(level(DiagnosticStatus::OK).level, DiagnosticStatus::OK) << update().message;
  // ...and by default it is.
  start();
  EXPECT_EQ(level(DiagnosticStatus::ERROR).level, DiagnosticStatus::ERROR);
}

TEST_F(RosGraphRos2Test, WithoutADaemonNodesOfRos2AreMissingAndItSaysWhy)
{
  writes<Twist>(component("system_node"), "cmd_vel");
  start();
  auto base = ros2("base_driver", {"in", "cmd_vel", "Twist"});
  ASSERT_EQ(level(DiagnosticStatus::OK).level, DiagnosticStatus::OK) << update().message;

  daemon_->end(SIGKILL);
  auto status = level(DiagnosticStatus::ERROR);
  EXPECT_TRUE(contains(status.message, "no subscriber for velocity output")) << status.message;
  EXPECT_TRUE(contains(status.message, "(cromd is not running")) << status.message;

  daemon_ = daemon();
  status = level(DiagnosticStatus::OK);
  EXPECT_EQ(status.level, DiagnosticStatus::OK) << status.message;
}

TEST_F(RosGraphRos2Test, AComponentOfAnotherMachineIsSeen)
{
  auto & system = component("system_node");
  writes<Twist>(system, "cmd_vel");
  reads<Odometry>(system, "odom");
  start();
  ASSERT_EQ(level(DiagnosticStatus::ERROR).level, DiagnosticStatus::ERROR);

  // Another store with its daemon is another machine: only the router joins them.
  const std::string there = domain_.dir() + "-there";
  setenv("CROM_SHM_DIR", there.c_str(), 1);
  auto other_daemon = daemon();
  auto base = other("base_driver", "in", "cmd_vel", "Twist");
  auto odom = other("odom_source", "out", "odom", "Odometry");
  setenv("CROM_SHM_DIR", domain_.dir().c_str(), 1);

  auto status = level(DiagnosticStatus::OK);
  EXPECT_EQ(status.level, DiagnosticStatus::OK) << status.message;

  // The whole machine goes.
  base->end(SIGKILL);
  odom->end(SIGKILL);
  other_daemon->end(SIGKILL);
  status = level(DiagnosticStatus::ERROR);
  EXPECT_EQ(status.level, DiagnosticStatus::ERROR) << status.message;
  std::filesystem::remove_all(there);
}
