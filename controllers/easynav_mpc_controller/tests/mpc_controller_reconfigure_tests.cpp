// Copyright 2025 Intelligent Robotics Lab
//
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
/// \brief A plugin is initialized again on the same node at every cleanup and reconfigure.

#include <map>
#include <memory>
#include <string>
#include <variant>

#include "gtest/gtest.h"

#include "crom/nav_msgs/msg/path.hpp"

#include "easynav_common/testing/Domain.hpp"
#include "easynav_mpc_controller/MPCController.hpp"

using easynav::testing::Parameters;

namespace
{

class TestMpc : public easynav::MPCController
{
public:
  int horizon() const {return optimizer_.params().horizon_steps;}
  std::string predicted_topic() const {return predicted_pub_->topic();}
};

}  // namespace

class MPCControllerReconfigureTest : public ::testing::Test
{
protected:
  easynav::testing::Domain domain_;
};

TEST_F(MPCControllerReconfigureTest, InitializeTwiceOnSameNodeDoesNotThrow)
{
  crom::Component node("mpc_controller_reconfigure_test", "/", Parameters().arguments());

  auto plugin1 = std::make_shared<easynav::MPCController>();
  ASSERT_NO_THROW(plugin1->initialize(node, "test_controller"));

  auto plugin2 = std::make_shared<easynav::MPCController>();
  ASSERT_NO_THROW(plugin2->initialize(node, "test_controller"));
}

TEST_F(MPCControllerReconfigureTest, InitializeAgainAfterTheFirstOneIsGone)
{
  crom::Component node("mpc_controller_reconfigure_test", "/", Parameters().arguments());
  for (int round = 0; round < 3; ++round) {
    auto plugin = std::make_shared<easynav::MPCController>();
    ASSERT_NO_THROW(plugin->initialize(node, "test_controller")) << "round " << round;
  }
}

TEST_F(MPCControllerReconfigureTest, TheSamePluginInitializedAgainStartsOver)
{
  crom::Component node(
    "mpc_controller_reconfigure_test", "/",
    Parameters().set("test_controller.horizon_steps", 12).arguments());
  TestMpc plugin;
  for (int round = 0; round < 3; ++round) {
    ASSERT_NO_THROW(plugin.initialize(node, "test_controller")) << "round " << round;
    EXPECT_EQ(plugin.horizon(), 12);
    EXPECT_EQ(plugin.last_result().variables, 0);
  }
  // Its outputs are still there, and read
  auto reader = node.connect_in<crom::nav_msgs::msg::Path>(plugin.predicted_topic());
  EXPECT_EQ(reader.writers(), 1u);
}

TEST_F(MPCControllerReconfigureTest, InitializeWhenAnotherPluginLeftSomeOfItsParameters)
{
  // A plugin of another type under the same name may have left any of them declared.
  std::map<std::string, crom::ParamValue> all;
  {
    crom::Component node("mpc_controller_reconfigure_test", "/", Parameters().arguments());
    easynav::MPCController plugin;
    plugin.initialize(node, "test_controller");
    all = node.param_values();
  }
  std::erase_if(all, [](const auto & one) {return !one.first.starts_with("test_controller.");});
  for (const auto * known : {
    "test_controller.horizon_steps", "test_controller.dt",
    "test_controller.rt_freq"})
  {
    ASSERT_TRUE(all.contains(known)) << known;
  }

  for (const auto & [left, value] : all) {
    crom::Component node("mpc_controller_reconfigure_test", "/", Parameters().arguments());
    std::visit([&, & name = left](const auto & v) {(void)node.param(name, v);}, value);
    easynav::MPCController plugin;
    ASSERT_NO_THROW(plugin.initialize(node, "test_controller")) << "left declared: " << left;
    const auto declared = node.param_values();
    for (const auto & one : all) {
      EXPECT_TRUE(declared.contains(one.first))
        << "left declared: " << left << ", missing: " << one.first;
    }
  }
}

TEST_F(MPCControllerReconfigureTest, AParameterOfAnotherKindUnderItsNameIsRefused)
{
  // Whatever was left declared with another type is not silently taken for its own.
  crom::Component node("mpc_controller_reconfigure_test", "/", Parameters().arguments());
  (void)node.param("test_controller.dt", std::string("fast"));
  easynav::MPCController plugin;
  EXPECT_THROW(plugin.initialize(node, "test_controller"), crom::Error);
}

TEST_F(MPCControllerReconfigureTest, ParametersLeftByAnotherPluginOfTheSameKindAreItsOwn)
{
  // Another plugin under the same name left one of them declared, with another value.
  crom::Component node("mpc_controller_reconfigure_test", "/", Parameters().arguments());
  (void)node.param("test_controller.horizon_steps", 33);
  (void)node.param("test_controller.dt", 0.05);
  TestMpc plugin;
  ASSERT_NO_THROW(plugin.initialize(node, "test_controller"));
  EXPECT_EQ(plugin.horizon(), 33);
}
