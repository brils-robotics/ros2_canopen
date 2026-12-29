// Copyright (c) 2022, StoglRobotics
// Copyright (c) 2022, Stogl Robotics Consulting UG (haftungsbeschränkt) (template)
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

//----------------------------------------------------------------------
/*!\file
 *
 * \author  Lovro Ivanov lovro.ivanov@gmail.com
 * \date    2022-06-29
 *
 */
//----------------------------------------------------------------------

#include <gmock/gmock.h>

#include <memory>
#include <string>

#include <unordered_map>

#include "canopen_ros2_control/canopen_system.hpp"
#include "hardware_interface/component_parser.hpp"
#include "hardware_interface/resource_manager.hpp"
#include "rclcpp/rclcpp.hpp"
#include "ros2_control_test_assets/components_urdfs.hpp"
#include "ros2_control_test_assets/descriptions.hpp"

namespace
{
// The single-argument ResourceManager(urdf) constructor used in older ros2_control no longer
// exists - the installed hardware_interface requires an explicit clock and logger.
std::unique_ptr<hardware_interface::ResourceManager> makeResourceManager(const std::string & urdf)
{
  return std::make_unique<hardware_interface::ResourceManager>(
    urdf, std::make_shared<rclcpp::Clock>(RCL_SYSTEM_TIME),
    rclcpp::get_logger("test_canopen_system"));
}
}  // namespace

class TestCanopenSystem : public ::testing::Test
{
protected:
  void SetUp() override
  {
    // TODO(anyone): Extend this description to your robot
    canopen_system_2dof_ =
      R"(
        <ros2_control name="CanopenSystem2dof" type="system">
          <hardware>
            <plugin>canopen_ros2_control/CanopenSystem</plugin>
          </hardware>
          <joint name="joint1">
            <command_interface name="position"/>
            <state_interface name="position"/>
            <param name="initial_position">1.57</param>
          </joint>
          <joint name="joint2">
            <command_interface name="position"/>
            <state_interface name="position"/>
            <param name="initial_position">0.7854</param>
          </joint>
        </ros2_control>
    )";

    // No joints - keeps this focused on gpio export and avoids having to match
    // CanopenSystem's per-joint rpdo/tpdo/nmt interface names for an unrelated fixture.
    canopen_system_pdo_gate_only_ =
      R"(
        <ros2_control name="CanopenSystemPdoGate" type="system">
          <hardware>
            <plugin>canopen_ros2_control/CanopenSystem</plugin>
          </hardware>
          <gpio name="canopen_pdo_gate">
            <command_interface name="enable"/>
          </gpio>
        </ros2_control>
    )";
  }

  std::string canopen_system_2dof_;
  std::string canopen_system_pdo_gate_only_;
};

TEST_F(TestCanopenSystem, load_canopen_system_2dof)
{
  auto urdf = ros2_control_test_assets::urdf_head + canopen_system_2dof_ +
              ros2_control_test_assets::urdf_tail;
  ASSERT_NO_THROW(makeResourceManager(urdf));
}

// Without the 'canopen_pdo_gate' gpio declared, no gate command interface is exported -
// this is the pre-existing behavior and must not regress for hardware that omits the gpio.
TEST_F(TestCanopenSystem, pdo_gate_not_exported_without_gpio)
{
  auto urdf = ros2_control_test_assets::urdf_head + canopen_system_2dof_ +
              ros2_control_test_assets::urdf_tail;
  auto rm = makeResourceManager(urdf);
  EXPECT_FALSE(rm->command_interface_exists("canopen_pdo_gate/enable"));
}

// With the gpio declared, the command interface must be exported so a controller can claim it.
TEST_F(TestCanopenSystem, pdo_gate_exported_with_gpio)
{
  auto urdf = ros2_control_test_assets::urdf_head + canopen_system_pdo_gate_only_ +
              ros2_control_test_assets::urdf_tail;
  auto rm = makeResourceManager(urdf);
  EXPECT_TRUE(rm->command_interface_exists("canopen_pdo_gate/enable"));
}

namespace
{
class GateSystem : public canopen_ros2_control::CanopenSystem
{
public:
  using CanopenSystem::pdo_gate_enable_cmd_;
  using CanopenSystem::pdoGateStateChanged;

  bool init(const std::string & urdf)
  {
    hardware_interface::HardwareComponentInterfaceParams params;
    params.hardware_info = hardware_interface::parse_control_resources_from_urdf(urdf).front();
    return on_init(params) == hardware_interface::CallbackReturn::SUCCESS;
  }
};
}  // namespace

// Drivers start with their output closed, so nothing has to be applied until a controller opens it.
TEST_F(TestCanopenSystem, pdo_gate_stays_closed_until_a_controller_opens_it)
{
  GateSystem system;
  ASSERT_TRUE(system.init(
    ros2_control_test_assets::urdf_head + canopen_system_pdo_gate_only_ +
    ros2_control_test_assets::urdf_tail));

  bool enabled = true;
  EXPECT_FALSE(system.pdoGateStateChanged(enabled));

  system.pdo_gate_enable_cmd_ = 0.0;
  EXPECT_FALSE(system.pdoGateStateChanged(enabled));

  system.pdo_gate_enable_cmd_ = 1.0;
  ASSERT_TRUE(system.pdoGateStateChanged(enabled));
  EXPECT_TRUE(enabled);
  EXPECT_FALSE(system.pdoGateStateChanged(enabled));

  system.pdo_gate_enable_cmd_ = 0.0;
  ASSERT_TRUE(system.pdoGateStateChanged(enabled));
  EXPECT_FALSE(enabled);
}

TEST_F(TestCanopenSystem, pdo_output_is_never_touched_without_the_gate)
{
  GateSystem system;
  ASSERT_TRUE(system.init(
    ros2_control_test_assets::urdf_head + canopen_system_2dof_ +
    ros2_control_test_assets::urdf_tail));

  bool enabled = false;
  EXPECT_FALSE(system.pdoGateStateChanged(enabled));
  system.pdo_gate_enable_cmd_ = 0.0;
  EXPECT_FALSE(system.pdoGateStateChanged(enabled));
}

TEST(TestExecutorThreads, absent_parameter_defaults_to_zero)
{
  size_t threads = 99;
  EXPECT_TRUE(canopen_ros2_control::parseExecutorThreads({}, threads));
  EXPECT_EQ(threads, 0u);
}

TEST(TestExecutorThreads, valid_values_are_parsed)
{
  size_t threads = 99;
  EXPECT_TRUE(canopen_ros2_control::parseExecutorThreads({{"executor_threads", "4"}}, threads));
  EXPECT_EQ(threads, 4u);
  EXPECT_TRUE(canopen_ros2_control::parseExecutorThreads({{"executor_threads", "0"}}, threads));
  EXPECT_EQ(threads, 0u);
}

TEST(TestExecutorThreads, invalid_values_are_rejected)
{
  for (const std::string value : {"-1", "abc", "4x", "", " 4", "+4", "4.0", "99999999999999999999"})
  {
    size_t threads = 0;
    EXPECT_FALSE(canopen_ros2_control::parseExecutorThreads({{"executor_threads", value}}, threads))
      << "value: '" << value << "'";
  }
}

TEST_F(TestCanopenSystem, load_canopen_system_with_executor_threads)
{
  const std::string hw =
    R"(
        <ros2_control name="CanopenSystemThreads" type="system">
          <hardware>
            <plugin>canopen_ros2_control/CanopenSystem</plugin>
            <param name="executor_threads">4</param>
          </hardware>
          <gpio name="canopen_pdo_gate">
            <command_interface name="enable"/>
          </gpio>
        </ros2_control>
    )";
  auto urdf = ros2_control_test_assets::urdf_head + hw + ros2_control_test_assets::urdf_tail;
  ASSERT_NO_THROW(makeResourceManager(urdf));
}
